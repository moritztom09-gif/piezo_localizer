"""
Piezo impact localizer for the AD7606 + RP2350 acquisition stream.

The firmware (PiezoDrawing.ino) streams continuous 100 kSPS ADC packets over
USB serial, 512 samples per packet:

    char magic[4] = "AD76"
    uint32 first_sample
    uint16 count
    count * int16 channel[4]       # four simultaneous ADC samples

The trigger runs on the PC: a streaming high-pass detector finds each tap and
captures PRE_SAMPLES before it plus POST_SAMPLES starting at the trigger.  The
captured window has PRE_SAMPLES + POST_SAMPLES samples (3600 at 100 kSPS: 6 ms
pre-trigger, 30 ms post-trigger), with the trigger sample at index
PRE_SAMPLES.


Calibration
-----------

Paste the block printed by piezo_calibrate_speed.py below:

    WAVE_SPEED_MPS
    CHANNEL_OFFSETS_S

CHANNEL_OFFSETS_S[ch] is the measured relative delay of that channel compared
with Piezo 1 (channel 0), in seconds.  It is subtracted from each channel's
measured arrival time before solving TDOA:

    t_corrected[i] = t_measured[i] - CHANNEL_OFFSETS_S[ch_i]

This removes the constant ~0.15 ms channel/coupling offset that otherwise
shifts the estimated position by several centimetres.


Math
----

Let v be the propagation speed of the board vibration, t0 the unknown impact
time, and s_i the known position of sensor i.  The wave reaches sensor i at

    t_i = t0 + r_i / v,      r_i = || p - s_i ||,      p = (x, y).

The absolute start time t0 is unknown, so only arrival-time differences are
used:

    dt_i = t_i - t_ref = (r_i - r_ref) / v.

Two sensors, 1D test
--------------------

For two sensors separated by L and an impact on the line between them:

    r_1 + r_2 = L
    dt = t_2 - t_1 = (r_2 - r_1) / v

Solving the two equations:

    r_1 = (L - v * dt) / 2
    r_2 = L - r_1

Three sensors, 2D
-----------------

With sensor 1 as timing reference, the TDOA measurements give

    r_i(p) - r_1(p) = v * (t_i - t_1).

The solver minimizes the squared residuals: grid search for a global starting
point, then Levenberg-Marquardt refinement.


Arrival timing
--------------

The primary TDOA estimator is band-passed analytic-envelope cross-correlation
between each sensor and the reference sensor, with log-parabolic sub-sample
peak interpolation. Using the envelope avoids cycle slips on narrow-band /
oscillatory piezo waveforms, while using the whole waveform is much less
sensitive to amplitude and threshold-crossing bias than picking independent
threshold crossings. If correlation is too weak it falls back to the
threshold onset picker (first crossing of max(floor, fraction * peak,
noise_sigma * pre-trigger noise)).
"""

import sys
import math
import struct
import threading
import queue
import time

import numpy as np
import serial
import serial.tools.list_ports
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore


# ============================================================================
# USER CONFIGURATION
# ============================================================================

# ---- Board and sensor geometry --------------------------------------------

# Physical board dimensions in metres.  Used for the on-screen board and as
# the search area for the 2D solver.  Replace with measured values.
BOARD_WIDTH_M = 0.14
BOARD_HEIGHT_M = 0.30

# Sensor positions as (x, y) in metres, measured from the bottom-left corner
# of the board.  Keys are ADC channel numbers (0 = V1/Piezo 1, ...).
SENSOR_POSITIONS_M = {
    0: (0.0, 0.0),                       # Piezo 1: bottom-left
    1: (0.0, BOARD_HEIGHT_M),            # Piezo 2: top-left
    2: (BOARD_WIDTH_M, BOARD_HEIGHT_M),  # Piezo 3: top-right
    3: (BOARD_WIDTH_M, 0.0),             # Piezo 4: bottom-right
}

# ---- Calibration values ----------------------------------------------------
# ===== BEGIN CALIBRATION BLOCK =====
# Replace this block with the block printed by piezo_calibrate_speed.py.
# Values below are from earlier 10 kSPS runs; recalibrate at 100 kSPS and
# paste the new block here after wiring/layout changes.
WAVE_SPEED_MPS = 525.0

# Relative timing offset of each channel, in seconds, vs Piezo 1 (channel 0).
# Measured arrival = true arrival + offset, so the localizer subtracts these.
CHANNEL_OFFSETS_S = {
    0: 0.0,
    1: 0.0,
    2: 0.0,
    3: 0.000150,
}
# ===== END CALIBRATION BLOCK =====

# ---- Test modes ------------------------------------------------------------

MODES = [
    {
        "label": "2 sensors (1D): Piezo 1 <-> Piezo 4",
        "dimension": 1,
        "channels": [0, 3],
    },
    {
        "label": "3 sensors (2D): Piezo 1, Piezo 2, Piezo 3",
        "dimension": 2,
        "channels": [0, 1, 2],
    },
    {
        "label": "3 sensors (2D): Piezo 1, Piezo 2, Piezo 4",
        "dimension": 2,
        "channels": [0, 1, 3],
    },
]

CHANNEL_NAMES = ["Piezo 1", "Piezo 2", "Piezo 3", "Piezo 4"]
CHANNEL_COLORS = ["#ff6b6b", "#4dabf7", "#51cf66", "#ffd43b"]

# ---- Acquisition protocol --------------------------------------------------

# Must match PiezoDrawing.ino (100 kSPS continuous stream).
SAMPLE_RATE = 100000                # 100 kSPS continuous stream
ADC_RANGE_VOLTS = 5.0
PRE_TRIGGER_S = 0.006
POST_TRIGGER_S = 0.030
PRE_SAMPLES = int(round(PRE_TRIGGER_S * SAMPLE_RATE))    # 600
POST_SAMPLES = int(round(POST_TRIGGER_S * SAMPLE_RATE))  # 3000
WINDOW_SAMPLES = PRE_SAMPLES + POST_SAMPLES              # 3600

MAGIC = b"AD76"
HEADER_SIZE = 10
# The firmware streams 512-sample packets; accept any valid count up to this
# sanity limit.
MAX_FRAMES_PER_PACKET = 20000

# PC-side trigger on the continuous 100 kSPS stream.
TRIGGER_THRESHOLD_MV = 3.0
TRIGGER_THRESHOLD_V = TRIGGER_THRESHOLD_MV / 1000.0
TRIGGER_HIGHPASS_TAU_S = 0.05
TRIGGER_HIT_WINDOW = 100      # 1.0 ms at 100 kSPS (matches the 10 kSPS setup)
TRIGGER_HITS_REQUIRED = 2     # reject isolated noise spikes
REARM_HOLD_S = 0.120          # ignore ringing after a capture
REARM_QUIET_S = 0.030         # then require quiet before re-arming

# ---- Onset / TDOA estimator ------------------------------------------------

# Threshold fallback picker.
ONSET_FRACTION = 0.20
ONSET_FLOOR_V = 0.0003
NOISE_SIGMA = 5.0

# Cross-correlation settings.  Band-pass removes DC/drift and out-of-band
# noise before correlating.  High limit is also clamped below Nyquist.
XCORR_BAND_LOW_HZ = 200.0
XCORR_BAND_HIGH_HZ = 20000.0
XCORR_MIN_CORR = 0.35       # normalized correlation needed to trust xcorr


# ============================================================================
# PURE SIGNAL-PROCESSING AND LOCALIZATION FUNCTIONS
# ============================================================================

def highpass_alpha(tau_s, fs):
    """EMA coefficient for a first-order high-pass x - lowpass(x)."""
    return 1.0 - math.exp(-1.0 / (fs * tau_s))


def remove_dc_window(window_s, pre_samples=None):
    """Subtract each channel's pre-trigger baseline mean.

    Parameters
    ----------
    window_s : ndarray, shape (N, C)
        Raw voltages for C channels.
    pre_samples : int or None
        Number of initial samples used as the baseline. If None, use the whole
        window mean.

    Returns
    -------
    ndarray
        Baseline-removed copy, shape (N, C).
    """
    window = np.asarray(window_s, dtype=float)
    if window.ndim == 1:
        window = window[:, None]
    if pre_samples is not None and 0 < pre_samples <= window.shape[0]:
        baseline = np.mean(window[:pre_samples], axis=0, keepdims=True)
    else:
        baseline = np.mean(window, axis=0, keepdims=True)
    return window - baseline


class StreamTrigger:
    """PC-side high-pass trigger for the continuous 100 kSPS ADC stream.

    Feed each incoming packet as volts, shape (N, 4).  Completed captures are
    returned as arrays of shape (PRE_SAMPLES + POST_SAMPLES, 4) in raw volts
    with the trigger sample at index PRE_SAMPLES.

    One physical tap yields one capture: after a capture the detector waits
    REARM_HOLD_S and then requires REARM_QUIET_S below the trigger level before
    re-arming.  Isolated spikes are ignored by requiring several threshold hits
    within a short sample window.  Packets are processed with vectorized
    baseline/peak detection so the 100 kSPS stream stays responsive.
    """

    def __init__(self, sample_rate=SAMPLE_RATE, pre_samples=PRE_SAMPLES,
                 post_samples=POST_SAMPLES,
                 threshold_v=TRIGGER_THRESHOLD_V,
                 highpass_tau_s=TRIGGER_HIGHPASS_TAU_S,
                 hit_window=TRIGGER_HIT_WINDOW,
                 hits_required=TRIGGER_HITS_REQUIRED,
                 holdoff_s=REARM_HOLD_S, quiet_s=REARM_QUIET_S):
        self.fs = float(sample_rate)
        self.pre_samples = int(pre_samples)
        self.post_samples = int(post_samples)
        self.window_samples = self.pre_samples + self.post_samples
        self.threshold_v = float(threshold_v)
        self.alpha = highpass_alpha(highpass_tau_s, self.fs)
        self.hit_window = int(hit_window)
        self.hit_mask = (1 << self.hit_window) - 1
        self.hits_required = int(hits_required)
        self.holdoff_samples = int(round(holdoff_s * self.fs))
        self.quiet_samples_needed = int(round(quiet_s * self.fs))
        self.reset()

    def reset(self):
        self.baseline = np.zeros(4, dtype=float)
        self.have_baseline = False
        self.history = np.zeros((self.pre_samples, 4), dtype=float)
        self.history_fill = 0
        self.history_index = 0
        self.armed = False
        self.holdoff_remaining = self.holdoff_samples
        self.quiet_count = 0
        self.hit_history = 0
        self.capture_chunks = None
        self.capture_len = 0

    def set_threshold_mv(self, threshold_mv):
        self.threshold_v = float(threshold_mv) / 1000.0

    def _history_append(self, arr):
        arr = np.asarray(arr, dtype=float)
        n = arr.shape[0]
        if n == 0:
            return
        if n >= self.pre_samples:
            self.history[:] = arr[-self.pre_samples:]
            self.history_fill = self.pre_samples
            self.history_index = 0
            return

        start = self.history_index
        end = start + n
        if end <= self.pre_samples:
            self.history[start:end] = arr
        else:
            first = self.pre_samples - start
            self.history[start:] = arr[:first]
            self.history[:end - self.pre_samples] = arr[first:]
        self.history_index = end % self.pre_samples
        if self.history_fill < self.pre_samples:
            self.history_fill = min(
                self.pre_samples, self.history_fill + n
            )

    def _history_snapshot(self):
        if self.history_fill < self.pre_samples:
            return self.history[:self.history_fill].copy()
        idx = self.history_index
        return np.concatenate(
            (self.history[idx:], self.history[:idx]), axis=0
        )

    def _emit_capture(self, windows):
        windows.append(np.concatenate(self.capture_chunks, axis=0))
        self.capture_chunks = None
        self.capture_len = 0
        self.armed = False
        self.holdoff_remaining = self.holdoff_samples
        self.quiet_count = 0
        self.hit_history = 0

    def process(self, samples_v):
        samples_v = np.asarray(samples_v, dtype=float)
        if samples_v.ndim == 1:
            samples_v = samples_v.reshape(-1, 4)
        n_total = samples_v.shape[0]
        if n_total == 0:
            return []

        # High-pass baseline: one IEMA update per packet (the time constant is
        # 50 ms, so a 5.12 ms packet-level update is effectively exact).
        if not self.have_baseline:
            self.baseline = samples_v[0].copy()
            self.have_baseline = True

        alpha_packet = 1.0 - (1.0 - self.alpha) ** n_total
        mean = np.mean(samples_v, axis=0)
        new_baseline = self.baseline + alpha_packet * (mean - self.baseline)
        hp = samples_v - new_baseline
        peaks = np.max(np.abs(hp), axis=1)
        hits = peaks >= self.threshold_v
        self.baseline = new_baseline

        windows = []
        pos = 0
        while pos < n_total:
            if self.capture_chunks is not None:
                need = self.window_samples - self.capture_len
                take = min(need, n_total - pos)
                chunk = samples_v[pos:pos + take]
                self.capture_chunks.append(chunk)
                self._history_append(chunk)
                self.capture_len += take
                pos += take
                if self.capture_len >= self.window_samples:
                    self._emit_capture(windows)
                continue

            if not self.armed:
                if self.holdoff_remaining > 0:
                    take = min(self.holdoff_remaining, n_total - pos)
                    self._history_append(samples_v[pos:pos + take])
                    self.holdoff_remaining -= take
                    pos += take
                    continue

                # Scan for a continuous quiet interval before re-arming.
                i = pos
                while i < n_total:
                    if hits[i]:
                        self.quiet_count = 0
                    else:
                        self.quiet_count += 1
                        if (
                            self.quiet_count >= self.quiet_samples_needed
                            and self.history_fill >= self.pre_samples
                        ):
                            self.armed = True
                            self.hit_history = 0
                            i += 1
                            break
                    i += 1
                if i > pos:
                    self._history_append(samples_v[pos:i])
                pos = i
                continue

            # Armed: scan this packet for the threshold-hit confirmation.
            trigger_at = None
            hit_history = self.hit_history
            for i in range(pos, n_total):
                hit_history = (
                    (hit_history << 1) | (1 if hits[i] else 0)
                ) & self.hit_mask
                if hit_history.bit_count() >= self.hits_required:
                    trigger_at = i
                    break

            if trigger_at is None:
                self._history_append(samples_v[pos:])
                self.hit_history = hit_history
                pos = n_total
                continue

            # history must contain every sample just before this trigger.
            if trigger_at > pos:
                self._history_append(samples_v[pos:trigger_at])

            # history holds the samples just before this trigger; the trigger
            # sample itself is the first post-trigger sample of the window.
            pre = self._history_snapshot()
            trigger_sample = samples_v[trigger_at:trigger_at + 1]
            self.capture_chunks = [pre, trigger_sample]
            self.capture_len = self.pre_samples + 1
            self._history_append(trigger_sample)
            self.armed = False
            self.hit_history = 0
            pos = trigger_at + 1
            if self.capture_len >= self.window_samples:
                self._emit_capture(windows)

        return windows


def estimate_arrival(window_s, fs, pre_samples,
                     onset_fraction=ONSET_FRACTION,
                     onset_floor_v=ONSET_FLOOR_V,
                     noise_sigma=NOISE_SIGMA):
    """Threshold-crossing onset estimator (fallback / display marker).

    Returns (arrival_s, peak_v). arrival_s is measured from the start of the
    window and uses linear interpolation around the first crossing of
    max(floor, fraction * peak, noise_sigma * pre-trigger noise sigma).
    """
    window_s = np.asarray(window_s, dtype=float)
    peak_v = float(np.max(np.abs(window_s)))
    if peak_v < onset_floor_v:
        return None, peak_v

    if pre_samples is not None and pre_samples >= 8:
        noise_sigma_v = float(np.std(window_s[:pre_samples]))
    else:
        noise_sigma_v = 0.0

    threshold = max(onset_floor_v, onset_fraction * peak_v,
                    noise_sigma * noise_sigma_v)
    if threshold > peak_v:
        threshold = max(onset_floor_v, onset_fraction * peak_v)

    above = np.flatnonzero(np.abs(window_s) >= threshold)
    if above.size == 0:
        return None, peak_v

    idx = int(above[0])
    if idx == 0:
        crossing = 0.0
    else:
        before = abs(float(window_s[idx - 1]))
        after = abs(float(window_s[idx]))
        if after <= before:
            crossing = float(idx)
        else:
            fraction = (threshold - before) / (after - before)
            crossing = (idx - 1) + fraction

    return crossing / fs, peak_v


def bandpass_fft(signal, fs, f_low, f_high):
    """Zero-phase FFT band-pass with smooth frequency-domain edges."""
    signal = np.asarray(signal, dtype=float)
    n = signal.size
    if n < 4:
        return signal - np.mean(signal)

    centered = signal - np.mean(signal)
    spectrum = np.fft.rfft(centered)
    freqs = np.fft.rfftfreq(n, d=1.0 / float(fs))

    f_high = min(float(f_high), 0.49 * float(fs))
    f_low = max(0.0, min(float(f_low), f_high * 0.9))

    # Flat pass-band with raised-cosine transitions to reduce ringing.
    low_width = max(0.25 * f_low, 25.0)
    high_width = max(0.15 * (f_high - f_low), 100.0)
    mask = np.ones_like(freqs, dtype=float)

    if f_low > 0.0:
        lo_start = max(0.0, f_low - low_width)
        lo_mask = freqs <= lo_start
        low_trans = (freqs > lo_start) & (freqs < f_low)
        mask[lo_mask] = 0.0
        if np.any(low_trans):
            t = (freqs[low_trans] - lo_start) / (f_low - lo_start)
            mask[low_trans] = 0.5 - 0.5 * np.cos(np.pi * t)

    hi_end = min(0.5 * float(fs), f_high + high_width)
    hi_mask = freqs >= hi_end
    high_trans = (freqs > f_high) & (freqs < hi_end)
    mask[hi_mask] = 0.0
    if np.any(high_trans):
        t = (freqs[high_trans] - f_high) / (hi_end - f_high)
        mask[high_trans] = 0.5 + 0.5 * np.cos(np.pi * t)

    mask[0] = 0.0
    return np.fft.irfft(spectrum * mask, n)


def estimate_tdoa_xcorr(ref_signal, other_signal, fs,
                        f_low=XCORR_BAND_LOW_HZ,
                        f_high=XCORR_BAND_HIGH_HZ,
                        min_corr=XCORR_MIN_CORR):
    """Sub-sample TDOA from analytic-envelope cross-correlation.

    The band-passed signals are cross-correlated in the frequency domain. The
    magnitude of the analytic cross-correlation (its envelope) peaks at the
    group delay without oscillating every carrier cycle, so narrow-band piezo
    waveforms do not cycle-slip. A log-parabolic fit around the envelope peak
    gives the sub-sample delay.

    Convention: a positive returned dt means `other_signal` arrives LATER than
    `ref_signal`, i.e. dt = t_other - t_ref.

    Returns (dt_s or None, normalized_corr_coefficient).
    """
    ref = bandpass_fft(ref_signal, fs, f_low, f_high)
    other = bandpass_fft(other_signal, fs, f_low, f_high)

    n = ref.size
    if n < 4 or other.size != n:
        return None, 0.0

    energy_ref = float(np.dot(ref, ref))
    energy_other = float(np.dot(other, other))
    if energy_ref <= 1e-18 or energy_other <= 1e-18:
        return None, 0.0

    nfft = 1 << (2 * n - 1).bit_length()
    ref_fft = np.fft.rfft(ref, nfft)
    other_fft = np.fft.rfft(other, nfft)

    # corr[k] = sum ref[t] * other[t + k]: positive k -> other is delayed.
    corr = np.fft.irfft(other_fft * np.conj(ref_fft), nfft)

    # Analytic signal of the (real) cross-correlation -> envelope = |analytic|.
    corr_fft = np.fft.fft(corr)
    analytic_filter = np.zeros(nfft, dtype=float)
    analytic_filter[0] = 1.0
    analytic_filter[nfft // 2] = 1.0
    analytic_filter[1:nfft // 2] = 2.0
    envelope = np.abs(np.fft.ifft(corr_fft * analytic_filter))

    peak_idx = int(np.argmax(envelope))
    peak_val = float(envelope[peak_idx])
    corr_coeff = min(1.0, peak_val / math.sqrt(energy_ref * energy_other))

    if corr_coeff < min_corr:
        return None, corr_coeff

    ym = float(envelope[(peak_idx - 1) % nfft])
    y0 = peak_val
    yp = float(envelope[(peak_idx + 1) % nfft])
    if ym > 0.0 and y0 > 0.0 and yp > 0.0:
        lm, l0, lp = math.log(ym), math.log(y0), math.log(yp)
    else:
        lm, l0, lp = ym, y0, yp

    denom = lm - 2.0 * l0 + lp
    delta = 0.0
    if abs(denom) > 1e-20:
        delta = 0.5 * (lm - lp) / denom
        delta = max(-0.5, min(0.5, delta))

    base_idx = peak_idx if peak_idx <= nfft // 2 else peak_idx - nfft
    lag_samples = base_idx + delta
    return float(lag_samples) / float(fs), float(corr_coeff)


def estimate_relative_arrivals(window_s, channels, fs, pre_samples,
                               use_xcorr=True):
    """Measure TDOA relative to channels[0] and optional onset markers.

    `window_s` must already have DC removed.  Returns a dict with:
      arrivals_s        absolute-in-window times, anchored at reference onset
      tdoa_raw_s        array of measured dt = t_i - t_ref (i > 0)
      peaks_v           peak absolute voltage per active channel
      methods           per-channel method string
      corr_coeffs       cross-correlation coefficient per relative channel
      missing           list of channel indices with no usable arrival
    """
    channels = list(channels)
    count = len(channels)
    if count < 2:
        raise ValueError("need at least two channels")

    ref_ch = channels[0]
    ref_signal = np.asarray(window_s[:, ref_ch], dtype=float)

    peaks_v = np.zeros(count, dtype=float)
    threshold_arrivals = np.full(count, np.nan, dtype=float)
    methods = ["threshold"] * count

    ref_arrival, ref_peak = estimate_arrival(ref_signal, fs, pre_samples)
    peaks_v[0] = ref_peak
    if ref_arrival is not None:
        threshold_arrivals[0] = ref_arrival
    else:
        methods[0] = "none"

    for local_idx, ch in enumerate(channels[1:], start=1):
        arrival_s, peak = estimate_arrival(
            np.asarray(window_s[:, ch], dtype=float), fs, pre_samples
        )
        peaks_v[local_idx] = peak
        if arrival_s is not None:
            threshold_arrivals[local_idx] = arrival_s
        else:
            methods[local_idx] = "none"

    tdoa_raw_s = np.full(count - 1, np.nan, dtype=float)
    corr_coeffs = np.zeros(count - 1, dtype=float)
    missing = []

    for j in range(1, count):
        ch = channels[j]
        dt_xcorr = None
        corr = 0.0
        if use_xcorr:
            dt_xcorr, corr = estimate_tdoa_xcorr(
                ref_signal, np.asarray(window_s[:, ch], dtype=float), fs
            )
        corr_coeffs[j - 1] = corr

        if dt_xcorr is not None:
            tdoa_raw_s[j - 1] = dt_xcorr
            methods[j] = "xcorr"
        elif (
            np.isfinite(threshold_arrivals[0])
            and np.isfinite(threshold_arrivals[j])
        ):
            tdoa_raw_s[j - 1] = (
                threshold_arrivals[j] - threshold_arrivals[0]
            )
            methods[j] = "threshold"
        else:
            missing.append(ch)

    # Anchor the arrival-time axis to the reference onset for waveform markers.
    anchor = None
    if np.isfinite(threshold_arrivals[0]):
        anchor = float(threshold_arrivals[0])
    else:
        anchor = float(pre_samples) / float(fs)
        for j in range(1, count):
            if np.isfinite(threshold_arrivals[j]) and np.isfinite(
                tdoa_raw_s[j - 1]
            ):
                anchor = float(threshold_arrivals[j] - tdoa_raw_s[j - 1])
                break
        if count > 1 and not np.all(np.isnan(tdoa_raw_s)):
            methods[0] = "xcorr-anchor"

    arrivals_s = np.full(count, np.nan, dtype=float)
    arrivals_s[0] = anchor
    for j in range(1, count):
        if np.isfinite(tdoa_raw_s[j - 1]):
            arrivals_s[j] = anchor + tdoa_raw_s[j - 1]

    return {
        "arrivals_s": arrivals_s,
        "tdoa_raw_s": tdoa_raw_s,
        "peaks_v": peaks_v,
        "methods": methods,
        "corr_coeffs": corr_coeffs,
        "missing": missing,
    }


def two_sensor_solution(arrival_times_s, sensor_positions_m, wave_speed_mps):
    """Closed-form 1D TDOA solution for two sensors."""
    times = np.asarray(arrival_times_s, dtype=float)
    positions = np.asarray(sensor_positions_m, dtype=float)
    if times.shape != (2,) or positions.shape != (2, 2):
        raise ValueError("two sensors need 2 times and 2 positions")
    if wave_speed_mps <= 0.0:
        raise ValueError("wave speed must be positive")

    p1, p2 = positions[0], positions[1]
    line = p2 - p1
    length = float(np.linalg.norm(line))
    if length <= 0.0:
        raise ValueError("sensors must have different positions")

    dt = float(times[1] - times[0])       # positive: wave reached sensor 2 later
    x = 0.5 * (length - wave_speed_mps * dt)

    point = p1 + (x / length) * line
    distances = np.array([abs(x), abs(length - x)], dtype=float)

    return {
        "point_xy": point,
        "distances_m": distances,
        "tdoa_s": np.array([dt]),
        "inside_line": bool(0.0 <= x <= length),
        "line_length_m": length,
        "x_along_line_m": x,
    }


def tdoa_residuals(point_xy, sensor_positions_m, tdoa_s, wave_speed_mps):
    """Residual vector in metres for the 2D TDOA least-squares problem."""
    point = np.asarray(point_xy, dtype=float)
    positions = np.asarray(sensor_positions_m, dtype=float)
    tdoa = np.asarray(tdoa_s, dtype=float)

    ranges = np.linalg.norm(positions - point, axis=1)
    predicted = ranges[1:] - ranges[:1]
    measured = wave_speed_mps * tdoa
    return predicted - measured


def three_sensor_solution(arrival_times_s, sensor_positions_m, wave_speed_mps,
                          board_width_m, board_height_m, grid_points=41):
    """2D TDOA solution for three or more sensors."""
    times = np.asarray(arrival_times_s, dtype=float)
    positions = np.asarray(sensor_positions_m, dtype=float)
    if times.ndim != 1 or positions.ndim != 2 or positions.shape[1] != 2:
        raise ValueError("bad sensor data")
    if times.size != positions.shape[0] or times.size < 3:
        raise ValueError("2D mode needs at least 3 sensor times/positions")
    if wave_speed_mps <= 0.0:
        raise ValueError("wave speed must be positive")

    tdoa = times[1:] - times[0]
    measured = wave_speed_mps * tdoa

    # Global initial guess on a grid over the board.
    xs = np.linspace(0.0, board_width_m, grid_points)
    ys = np.linspace(0.0, board_height_m, grid_points)
    grid_x, grid_y = np.meshgrid(xs, ys, indexing="xy")
    grid = np.column_stack([grid_x.ravel(), grid_y.ravel()])

    ranges = np.linalg.norm(grid[:, None, :] - positions[None, :, :], axis=2)
    predicted = ranges[:, 1:] - ranges[:, :1]
    costs = np.sum((predicted - measured[None, :]) ** 2, axis=1)
    point = grid[int(np.argmin(costs))].copy()

    # Levenberg-Marquardt refinement with numerical Jacobian.
    damping = 1e-3
    for _ in range(60):
        residual = tdoa_residuals(point, positions, tdoa, wave_speed_mps)
        cost = float(np.dot(residual, residual))

        jacobian = np.empty((residual.size, 2), dtype=float)
        eps = 1e-6
        for axis in range(2):
            step = np.zeros(2)
            step[axis] = eps
            shifted = tdoa_residuals(point + step, positions, tdoa,
                                     wave_speed_mps)
            jacobian[:, axis] = (shifted - residual) / eps

        normal = jacobian.T @ jacobian
        gradient = jacobian.T @ residual
        try:
            delta = np.linalg.solve(
                normal + damping * np.eye(2), -gradient
            )
        except np.linalg.LinAlgError:
            break

        candidate = point + delta
        candidate_residual = tdoa_residuals(candidate, positions, tdoa,
                                            wave_speed_mps)
        candidate_cost = float(np.dot(candidate_residual, candidate_residual))

        if candidate_cost < cost:
            point = candidate
            damping = max(damping * 0.3, 1e-12)
            if np.linalg.norm(delta) < 1e-7:
                break
        else:
            damping *= 10.0
            if damping > 1e9:
                break

    point_clipped = np.clip(point, [0.0, 0.0],
                            [board_width_m, board_height_m])
    clipped = not np.allclose(point, point_clipped)
    final_residual = tdoa_residuals(point_clipped, positions, tdoa,
                                    wave_speed_mps)
    distances = np.linalg.norm(positions - point_clipped, axis=1)
    rms_m = float(np.sqrt(np.mean(final_residual ** 2)))

    return {
        "point_xy": point_clipped,
        "distances_m": distances,
        "tdoa_s": tdoa,
        "residual_m": final_residual,
        "rms_m": rms_m,
        "clipped_to_board": bool(clipped),
    }


# ============================================================================
# SERIAL READER
# ============================================================================

def choose_port():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        raise RuntimeError("No serial ports found.")
    print("Available serial ports:")
    for i, port in enumerate(ports):
        print(f"{i}: {port.device} - {port.description}")
    choice = input("Select port number: ")
    return ports[int(choice)].device


def serial_reader(port, data_queue, stop_event, command_queue=None,
                  status_queue=None):
    """Read binary AD7606 packets and put (first_sample, samples) in a queue."""
    buffer = bytearray()
    header_struct = struct.Struct("<4sIH")
    sample_dtype = np.dtype("<i2")
    sample_bytes = 4 * 2                  # four int16 channels

    try:
        with serial.Serial(port, 115200, timeout=0.1) as ser:
            print(f"Connected to {port}")
            print("Waiting for 100 kSPS ADC stream...")
            while not stop_event.is_set():
                if command_queue is not None:
                    try:
                        command = command_queue.get_nowait()
                    except queue.Empty:
                        pass
                    else:
                        ser.write(command)

                chunk = ser.read(4096)
                if chunk:
                    buffer.extend(chunk)

                while len(buffer) >= HEADER_SIZE:
                    if buffer[:4] != MAGIC:
                        pos = buffer.find(MAGIC)
                        newline = buffer.find(b"\n")
                        if newline >= 0 and (pos < 0 or newline < pos):
                            line = bytes(buffer[:newline]).decode(
                                "ascii", errors="replace"
                            ).strip()
                            del buffer[:newline + 1]
                            if (
                                status_queue is not None
                                and line.startswith(("TRIG_OK:", "TRIG_ERROR:"))
                            ):
                                try:
                                    status_queue.put_nowait(line)
                                except queue.Full:
                                    pass
                            continue
                        if pos < 0:
                            if status_queue is not None and any(
                                prefix.startswith(buffer)
                                for prefix in (b"TRIG_OK:", b"TRIG_ERROR:")
                            ):
                                break
                            del buffer[:-3]
                            break
                        del buffer[:pos]

                    if len(buffer) < HEADER_SIZE:
                        break

                    _magic, first_sample, count = header_struct.unpack_from(
                        buffer, 0
                    )
                    if count == 0 or count > MAX_FRAMES_PER_PACKET:
                        del buffer[0]
                        continue

                    packet_size = HEADER_SIZE + count * sample_bytes
                    if len(buffer) < packet_size:
                        break

                    payload = bytes(buffer[HEADER_SIZE:packet_size])
                    del buffer[:packet_size]

                    samples = np.frombuffer(
                        payload, dtype=sample_dtype
                    ).reshape(count, 4).copy()

                    try:
                        data_queue.put_nowait((first_sample, samples))
                    except queue.Full:
                        try:
                            data_queue.get_nowait()
                        except queue.Empty:
                            pass
                        try:
                            data_queue.put_nowait((first_sample, samples))
                        except queue.Full:
                            pass
    except Exception as exc:
        print("Serial error:", exc)
    finally:
        stop_event.set()


# ============================================================================
# GUI
# ============================================================================

class LocalizerWindow(QtWidgets.QMainWindow):

    def __init__(self, data_queue, stop_event):
        super().__init__()

        self.data_queue = data_queue
        self.stop_event = stop_event
        self.stream_trigger = StreamTrigger(
            threshold_v=TRIGGER_THRESHOLD_V
        )

        self.setWindowTitle("AD7606 Piezo Impact Localizer - 100 kSPS")
        self.resize(1450, 860)

        # ---- Live-tunable parameters --------------------------------------
        self.wave_speed_mps = float(WAVE_SPEED_MPS)
        self.channel_offsets_s = {
            int(ch): float(offset)
            for ch, offset in CHANNEL_OFFSETS_S.items()
        }

        # ---- Runtime state -------------------------------------------------
        self.mode_index = 0
        self.active_channels = []
        self.active_positions = np.empty((0, 2))
        self.event_count = 0
        self.last_packet_time = 0.0
        self.last_event_info = None

        # ---- Build GUI -----------------------------------------------------
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        controls = QtWidgets.QHBoxLayout()

        controls.addWidget(QtWidgets.QLabel("Mode:"))
        self.mode_combo = QtWidgets.QComboBox()
        for mode in MODES:
            self.mode_combo.addItem(mode["label"])
        self.mode_combo.currentIndexChanged.connect(self._on_mode_changed)
        controls.addWidget(self.mode_combo)

        controls.addSpacing(18)
        controls.addWidget(QtWidgets.QLabel("Wave speed:"))
        self.speed_spin = QtWidgets.QDoubleSpinBox()
        self.speed_spin.setRange(50.0, 6000.0)
        self.speed_spin.setDecimals(1)
        self.speed_spin.setSingleStep(5.0)
        self.speed_spin.setValue(self.wave_speed_mps)
        self.speed_spin.setSuffix(" m/s")
        self.speed_spin.setToolTip(
            "Board vibration speed. Use the value from the calibration block "
            "printed by piezo_calibrate_speed.py."
        )
        self.speed_spin.valueChanged.connect(self._on_speed_changed)
        controls.addWidget(self.speed_spin)

        controls.addSpacing(18)
        info_label = QtWidgets.QLabel(
            f"100 kSPS stream | {WINDOW_SAMPLES} samples/capture | "
            f"TDOA: cross-correlation"
        )
        controls.addWidget(info_label)

        controls.addSpacing(18)
        self.clear_button = QtWidgets.QPushButton("Clear last impact")
        self.clear_button.clicked.connect(self._clear_result)
        controls.addWidget(self.clear_button)

        controls.addStretch(1)
        self.connection_label = QtWidgets.QLabel("Waiting for ADC stream...")
        controls.addWidget(self.connection_label)

        root.addLayout(controls)

        trigger_controls = QtWidgets.QHBoxLayout()
        trigger_controls.addWidget(QtWidgets.QLabel("Trigger point (mV):"))
        self.trigger_threshold_spin = QtWidgets.QDoubleSpinBox()
        self.trigger_threshold_spin.setRange(
            0.1, ADC_RANGE_VOLTS * 1000.0
        )
        self.trigger_threshold_spin.setDecimals(1)
        self.trigger_threshold_spin.setSingleStep(0.5)
        self.trigger_threshold_spin.setValue(TRIGGER_THRESHOLD_MV)
        self.trigger_threshold_spin.setToolTip(
            "Software trigger level on the 100 kSPS stream, using the "
            "high-passed signal. Raise it if noise triggers continuously; "
            "lower it if light taps are missed."
        )
        self.trigger_threshold_spin.valueChanged.connect(
            self._on_trigger_threshold_changed
        )
        trigger_controls.addWidget(self.trigger_threshold_spin)

        self.trigger_threshold_status = QtWidgets.QLabel("")
        trigger_controls.addWidget(self.trigger_threshold_status)
        trigger_controls.addStretch(1)
        root.addLayout(trigger_controls)
        self._on_trigger_threshold_changed(
            self.trigger_threshold_spin.value()
        )

        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)

        # ---- Board view ----------------------------------------------------
        self.board_plot = pg.PlotWidget()
        self.board_plot.setAspectLocked(True)
        self.board_plot.setLabel("bottom", "x (m)")
        self.board_plot.setLabel("left", "y (m)")
        self.board_plot.showGrid(x=True, y=True, alpha=0.20)
        self.board_plot.setMinimumWidth(550)
        splitter.addWidget(self.board_plot)

        # ---- Event waveform and numerical result ---------------------------
        right = QtWidgets.QWidget()
        right_layout = QtWidgets.QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)

        right_layout.addWidget(
            QtWidgets.QLabel(
                "Last captured impact (pre-trigger baseline removed)"
            )
        )
        self.event_plot = pg.PlotWidget()
        self.event_plot.setLabel("bottom", "Time relative to trigger (ms)")
        self.event_plot.setLabel("left", "AC signal (mV)")
        self.event_plot.showGrid(x=True, y=True, alpha=0.20)
        self.event_plot.setMinimumWidth(480)
        right_layout.addWidget(self.event_plot, 3)

        self.result_text = QtWidgets.QPlainTextEdit()
        self.result_text.setReadOnly(True)
        self.result_text.setPlaceholderText(
            "Tap the board between the active sensors.\n"
            "The estimated impact point and distances will appear here."
        )
        right_layout.addWidget(self.result_text, 2)
        splitter.addWidget(right)
        splitter.setSizes([850, 600])
        root.addWidget(splitter, 1)

        self._on_mode_changed(0)

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self._on_timer)
        self.timer.start(20)

    # ------------------------------------------------------------------ mode

    def _current_mode(self):
        return MODES[self.mode_index]

    def _on_mode_changed(self, index):
        self.mode_index = int(index)
        mode = self._current_mode()
        self.active_channels = list(mode["channels"])
        self.active_positions = np.asarray(
            [SENSOR_POSITIONS_M[ch] for ch in self.active_channels],
            dtype=float,
        )
        self.event_plot.clear()
        self.result_text.clear()
        self.result_text.setPlaceholderText(
            "Tap the board between the active sensors.\n"
            "The estimated impact point and distances will appear here."
        )
        self._redraw_board(None, reset_view=True)

    # ------------------------------------------------------- live parameters

    def _on_speed_changed(self, value):
        self.wave_speed_mps = float(value)

    def _on_trigger_threshold_changed(self, threshold_mv):
        self.stream_trigger.set_threshold_mv(threshold_mv)
        self.trigger_threshold_status.setText(
            f"Software trigger on PC stream: {threshold_mv:.1f} mV "
            "(updates immediately)."
        )

    def _clear_result(self):
        self.event_plot.clear()
        self.result_text.clear()
        self._redraw_board(None, reset_view=False)

    # ------------------------------------------------------------- streaming

    def _on_timer(self):
        """Drain the incoming 100 kSPS stream and process completed captures."""
        while True:
            try:
                _first_sample, samples = self.data_queue.get_nowait()
            except queue.Empty:
                break

            self.last_packet_time = time.time()
            volts = samples.astype(np.float64) * (
                ADC_RANGE_VOLTS / 32768.0
            )
            for window in self.stream_trigger.process(volts):
                window = remove_dc_window(window, PRE_SAMPLES)
                self._finish_event(window)

        if self.stop_event.is_set():
            self.connection_label.setText("Serial reader stopped")
        elif self.last_packet_time == 0.0:
            self.connection_label.setText("Waiting for ADC stream...")
        elif time.time() - self.last_packet_time < 2.0:
            self.connection_label.setText(
                f"100 kSPS stream live | impacts: {self.event_count}"
            )
        else:
            self.connection_label.setText(
                f"Ready - waiting for tap | impacts: {self.event_count}"
            )

    # ------------------------------------------------------------- event math

    def _finish_event(self, window):
        active = list(self.active_channels)
        channels_count = len(active)

        measurements = estimate_relative_arrivals(
            window, active, SAMPLE_RATE, PRE_SAMPLES
        )
        arrivals_measured = measurements["arrivals_s"]
        raw_tdoa = measurements["tdoa_raw_s"]
        peaks_v = measurements["peaks_v"]
        methods = measurements["methods"]
        corr_coeffs = measurements["corr_coeffs"]
        missing_channels = list(measurements["missing"])

        offsets = np.array(
            [self.channel_offsets_s.get(ch, 0.0) for ch in active],
            dtype=float,
        )
        arrivals_corrected = arrivals_measured - offsets
        corrected_tdoa = arrivals_corrected[1:] - arrivals_corrected[0]

        trigger_time_s = PRE_SAMPLES / float(SAMPLE_RATE)
        arrival_rel_trigger_s = arrivals_measured - trigger_time_s

        self.event_count += 1
        event_info = {
            "number": self.event_count,
            "time": time.strftime("%H:%M:%S"),
            "window": window,
            "channels": active,
            "arrival_s": arrivals_measured,
            "arrival_corrected_s": arrivals_corrected,
            "arrival_rel_trigger_s": arrival_rel_trigger_s,
            "raw_tdoa_s": raw_tdoa,
            "corrected_tdoa_s": corrected_tdoa,
            "offsets_s": offsets,
            "methods": methods,
            "corr_coeffs": corr_coeffs,
            "peaks_v": peaks_v,
            "missing": missing_channels,
            "mode": self._current_mode(),
            "wave_speed": self.wave_speed_mps,
            "sample_rate": SAMPLE_RATE,
        }

        if missing_channels:
            event_info["valid"] = False
            missing_names = [
                CHANNEL_NAMES[ch] for ch in missing_channels
            ]
            event_info["message"] = (
                "No usable arrival found on: " + ", ".join(missing_names) +
                ". Tap harder or check that the sensor is connected."
            )
        else:
            try:
                if self._current_mode()["dimension"] == 1:
                    solution = two_sensor_solution(
                        arrivals_corrected, self.active_positions,
                        self.wave_speed_mps
                    )
                else:
                    solution = three_sensor_solution(
                        arrivals_corrected, self.active_positions,
                        self.wave_speed_mps, BOARD_WIDTH_M, BOARD_HEIGHT_M
                    )
                event_info.update(solution)
                event_info["valid"] = True
                event_info["message"] = ""
            except Exception as exc:
                event_info["valid"] = False
                event_info["message"] = f"Localization error: {exc}"

        self.last_event_info = event_info
        self._update_event_plot(event_info)
        self._redraw_board(event_info, reset_view=False)
        self._update_result_text(event_info)

    # ------------------------------------------------------------ event view

    def _update_event_plot(self, event_info):
        self.event_plot.clear()
        window = event_info["window"]
        if window.size == 0:
            return

        fs = float(SAMPLE_RATE)
        sample_count = window.shape[0]
        time_ms = (
            np.arange(sample_count) - PRE_SAMPLES
        ) / fs * 1000.0

        for local_idx, ch in enumerate(event_info["channels"]):
            color = CHANNEL_COLORS[ch]
            self.event_plot.plot(
                time_ms, window[:, ch] * 1000.0,
                pen=pg.mkPen(color, width=1.2)
            )
            arrival_s = event_info["arrival_s"][local_idx]
            if np.isfinite(arrival_s):
                arrival_ms = (
                    arrival_s - PRE_SAMPLES / fs
                ) * 1000.0
                line = pg.InfiniteLine(
                    pos=arrival_ms,
                    angle=90,
                    pen=pg.mkPen(color, width=1.2,
                                 style=QtCore.Qt.DashLine),
                    movable=False,
                )
                self.event_plot.addItem(line)

        self.event_plot.setXRange(time_ms[0], time_ms[-1], padding=0)

    # ------------------------------------------------------------- board view

    def _redraw_board(self, result, reset_view=False):
        view = self.board_plot
        view.clear()

        width, height = BOARD_WIDTH_M, BOARD_HEIGHT_M

        view.plot(
            [0.0, width, width, 0.0, 0.0],
            [0.0, 0.0, height, height, 0.0],
            pen=pg.mkPen("#9aa0a6", width=2.0)
        )

        channels = list(self.active_channels)
        positions = [np.asarray(SENSOR_POSITIONS_M[ch], dtype=float)
                     for ch in channels]

        if len(positions) == 2:
            a, b = positions
            view.plot(
                [a[0], b[0]], [a[1], b[1]],
                pen=pg.mkPen("#5f6368", width=1.2,
                             style=QtCore.Qt.DashLine)
            )
        elif len(positions) >= 3:
            for i in range(len(positions)):
                a = positions[i]
                b = positions[(i + 1) % len(positions)]
                view.plot(
                    [a[0], b[0]], [a[1], b[1]],
                    pen=pg.mkPen("#5f6368", width=1.2)
                )

        center = np.array([width / 2.0, height / 2.0])

        for ch, pos in zip(channels, positions):
            color = CHANNEL_COLORS[ch]
            marker = pg.ScatterPlotItem(
                [pos[0]], [pos[1]], size=15, symbol="o",
                pen=pg.mkPen("#ffffff", width=1.0),
                brush=pg.mkBrush(color),
            )
            view.addItem(marker)

            direction = center - pos
            norm = float(np.linalg.norm(direction))
            if norm > 1e-9:
                label_pos = pos + (direction / norm) * 0.035
            else:
                label_pos = pos
            label = pg.TextItem(
                CHANNEL_NAMES[ch], color=color, anchor=(0.5, 0.5)
            )
            label.setPos(float(label_pos[0]), float(label_pos[1]))
            view.addItem(label)

        if result is not None and result.get("valid"):
            point = np.asarray(result["point_xy"], dtype=float)

            for local_idx, (ch, pos) in enumerate(zip(channels, positions)):
                color = CHANNEL_COLORS[ch]
                view.plot(
                    [pos[0], point[0]], [pos[1], point[1]],
                    pen=pg.mkPen(color, width=2.0)
                )

                distance_m = float(result["distances_m"][local_idx])
                midpoint = 0.5 * (pos + point)
                vec = point - pos
                seg_len = float(np.linalg.norm(vec))
                if seg_len > 1e-9:
                    perpendicular = np.array([-vec[1], vec[0]]) / seg_len
                    side = 1.0 if local_idx % 2 == 0 else -1.0
                    label_pos = midpoint + perpendicular * (0.022 * side)
                else:
                    label_pos = midpoint

                distance_label = pg.TextItem(
                    f"{CHANNEL_NAMES[ch]}: {distance_m * 1000.0:.0f} mm",
                    color=color, anchor=(0.5, 0.5)
                )
                distance_label.setPos(
                    float(label_pos[0]), float(label_pos[1])
                )
                view.addItem(distance_label)

            impact_marker = pg.ScatterPlotItem(
                [point[0]], [point[1]], size=18, symbol="star",
                pen=pg.mkPen("#ffffff", width=1.0),
                brush=pg.mkBrush("#ffffff"),
            )
            view.addItem(impact_marker)

            point_label = pg.TextItem(
                f"({point[0] * 100.0:.1f}, {point[1] * 100.0:.1f}) cm",
                color="#ffffff", anchor=(0.5, 1.0)
            )
            point_label.setPos(
                float(point[0]), float(point[1]) + 0.012
            )
            view.addItem(point_label)

        if reset_view:
            margin = 0.08 * max(width, height)
            view.setXRange(-margin, width + margin, padding=0)
            view.setYRange(-margin, height + margin, padding=0)

    # ------------------------------------------------------------- result text

    def _update_result_text(self, event_info):
        lines = []
        mode = event_info["mode"]
        channels = event_info["channels"]
        peaks = event_info["peaks_v"]
        methods = event_info["methods"]
        corr_coeffs = event_info["corr_coeffs"]
        arrival_rel = event_info["arrival_rel_trigger_s"]
        raw_tdoa = event_info["raw_tdoa_s"]
        corrected_tdoa = event_info["corrected_tdoa_s"]
        offsets_ms = event_info["offsets_s"] * 1000.0

        lines.append(
            f"Event {event_info['number']} at {event_info['time']}  |  "
            f"{mode['label']}"
        )
        lines.append(
            f"Wave speed: {event_info['wave_speed']:.1f} m/s  |  "
            f"Capture: {event_info['sample_rate'] / 1000.0:.0f} kSPS stream"
        )
        lines.append("")
        lines.append("Channel arrivals (measured, relative to trigger):")
        for local_idx, ch in enumerate(channels):
            arrival_ms = arrival_rel[local_idx] * 1000.0
            method = methods[local_idx]
            if local_idx == 0:
                detail = f"method {method}"
            else:
                detail = (
                    f"method {method}, corr = {corr_coeffs[local_idx - 1]:.2f}"
                )
            if np.isfinite(arrival_ms):
                lines.append(
                    f"  {CHANNEL_NAMES[ch]}: "
                    f"t = {arrival_ms:+.3f} ms, "
                    f"peak = {peaks[local_idx] * 1000.0:.2f} mV  "
                    f"({detail})"
                )
            else:
                lines.append(
                    f"  {CHANNEL_NAMES[ch]}: onset not found, "
                    f"peak = {peaks[local_idx] * 1000.0:.2f} mV  "
                    f"({detail})"
                )
        lines.append("")

        if not event_info.get("valid"):
            lines.append(event_info.get("message", "Event could not be located."))
            self.result_text.setPlainText("\n".join(lines))
            return

        lines.append(f"TDOA relative to {CHANNEL_NAMES[channels[0]]}:")
        lines.append(
            f"  calibration offsets: " + ", ".join(
                f"{CHANNEL_NAMES[ch]} = {offset:+.3f} ms"
                for ch, offset in zip(channels, offsets_ms)
            )
        )
        for local_idx in range(1, len(channels)):
            lines.append(
                f"  {CHANNEL_NAMES[channels[local_idx]]}: "
                f"dt_measured = {raw_tdoa[local_idx - 1] * 1000.0:+.3f} ms -> "
                f"dt_corrected = "
                f"{corrected_tdoa[local_idx - 1] * 1000.0:+.3f} ms"
            )
        lines.append("")

        tdoa = event_info["tdoa_s"]
        lines.append("TDOA used by solver (after offset correction):")
        for local_idx in range(1, len(channels)):
            lines.append(
                f"  {CHANNEL_NAMES[channels[local_idx]]}: "
                f"dt = {tdoa[local_idx - 1] * 1000.0:+.3f} ms"
            )
        lines.append("")

        point = event_info["point_xy"]
        distances = event_info["distances_m"]

        if mode["dimension"] == 1:
            lines.append(
                f"1D result along the sensor line "
                f"(L = {event_info['line_length_m'] * 1000.0:.1f} mm):"
            )
            lines.append(
                f"  x from {CHANNEL_NAMES[channels[0]]} = "
                f"{event_info['x_along_line_m'] * 1000.0:.1f} mm"
            )
            lines.append(
                f"  point = ({point[0] * 100.0:.2f}, "
                f"{point[1] * 100.0:.2f}) cm"
            )
            if not event_info["inside_line"]:
                lines.append(
                    "  WARNING: result is outside the segment between the "
                    "two sensors; check wave speed, offsets, and whether the "
                    "tap was between them."
                )
            lines.append("")
            lines.append("Distances to sensors:")
            for local_idx, ch in enumerate(channels):
                lines.append(
                    f"  {CHANNEL_NAMES[ch]}: "
                    f"{distances[local_idx] * 1000.0:.1f} mm"
                )
        else:
            lines.append("2D result:")
            lines.append(
                f"  x = {point[0] * 100.0:.2f} cm, "
                f"y = {point[1] * 100.0:.2f} cm"
            )
            lines.append(
                f"  TDOA fit residual: "
                f"{event_info['rms_m'] * 1000.0:.2f} mm "
                f"({event_info['rms_m'] / event_info['wave_speed'] * 1e6:.2f} us)"
            )
            if event_info.get("clipped_to_board"):
                lines.append(
                    "  WARNING: raw solution was outside the board and was "
                    "clamped to the edge."
                )
            lines.append("")
            lines.append("Distances to sensors:")
            for local_idx, ch in enumerate(channels):
                lines.append(
                    f"  {CHANNEL_NAMES[ch]}: "
                    f"{distances[local_idx] * 1000.0:.1f} mm"
                )
            if len(channels) >= 3:
                lines.append("")
                lines.append(
                    "Note: 2D modes use the offsets in CHANNEL_OFFSETS_S. "
                    "If a non-reference sensor has not been calibrated, its "
                    "offset is 0 and can bias the result."
                )

        text = "\n".join(lines)
        self.result_text.setPlainText(text)

    def closeEvent(self, event):
        self.stop_event.set()
        self.timer.stop()
        event.accept()


# ============================================================================
# MAIN
# ============================================================================

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else choose_port()

    data_queue = queue.Queue(maxsize=64)
    stop_event = threading.Event()

    reader = threading.Thread(
        target=serial_reader,
        args=(port, data_queue, stop_event),
        daemon=True,
    )
    reader.start()

    app = QtWidgets.QApplication(sys.argv)
    window = LocalizerWindow(data_queue, stop_event)
    window.show()

    try:
        app.exec()
    finally:
        stop_event.set()
        reader.join(timeout=1.0)


if __name__ == "__main__":
    main()
