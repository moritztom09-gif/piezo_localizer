"""
Wave-speed and channel-offset calibration for the AD7606 100 kSPS burst mode.

Run:
    python piezo_calibrate_speed.py
    python piezo_calibrate_speed.py COM5

Workflow:
  1. Edit the tap positions (default: 3, 5, 7, 9, 11 cm from Piezo 1 along
     the line toward the selected "Other sensor", default Piezo 4).
  2. Click "Start / Reset".
  3. Set the minimum tap peak and firmware trigger thresholds, then tap the
     requested number of times at each displayed position (default 10 taps).
     The program auto-advances after each position.
  4. Click "Done - Fit speed" after the last position.
  5. Copy the printed calibration block (or click "Copy calibration block")
     and paste it over the matching block in piezo_localizer.py.

Math (x measured from sensor A toward sensor B, SI units):

    dt(x) = t_B - t_A = (L - 2*x) / v + b

where b is the relative channel/coupling delay offset of sensor B versus A.
A straight-line fit

    dt = m*x + c

gives

    v = -2 / m
    b = c - L / v

The fit uses the median TDOA at each position.  TDOA is measured with the same
band-passed analytic-envelope cross-correlation used by the localizer, with
sub-sample interpolation.  It falls back to threshold onsets only if the
correlation is too weak.  Because firmware now triggers at 100 kSPS and sends
one complete 36 ms burst window per tap, no PC-side streaming trigger is used.

The output block updates WAVE_SPEED_MPS and CHANNEL_OFFSETS_S.  To calibrate a
different sensor's offset vs Piezo 1, select that sensor in "Other sensor" and
tap along the line from Piezo 1 to that sensor; offsets already known for the
other channels are preserved in the pasted block.
"""

import sys
import re
import math
import time
import queue
import threading

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

from piezo_localizer import (
    ADC_RANGE_VOLTS,
    CHANNEL_NAMES,
    CHANNEL_OFFSETS_S,
    PRE_SAMPLES,
    SAMPLE_RATE,
    SENSOR_POSITIONS_M,
    TRIGGER_THRESHOLD_MV,
    WAVE_SPEED_MPS,
    WINDOW_SAMPLES,
    choose_port,
    estimate_relative_arrivals,
    remove_dc_window,
    serial_reader,
)


# ============================================================================
# CALIBRATION CONFIGURATION
# ============================================================================

# Piezo 1 (channel 0) is the timing reference. CHANNEL_B is the initial other
# sensor; it can also be changed in the GUI ("Other sensor" combo box).
CHANNEL_A = 0        # Piezo 1
CHANNEL_B = 3        # Piezo 4

DEFAULT_POSITIONS_CM = "3, 5, 7, 9, 11"
DEFAULT_TAPS_PER_POSITION = 10
DEFAULT_TAP_ACCEPTANCE_THRESHOLD_MV = 0.3

# The graph uses these colors for per-position median points.
POSITION_COLORS = [
    "#ff6b6b", "#4dabf7", "#51cf66", "#ffd43b",
    "#b197fc", "#ffa94d", "#63e6be", "#f783ac",
]


# ============================================================================
# FIT AND PASTEABLE OUTPUT
# ============================================================================

def fit_wave_speed(positions_m, position_taps_s, sensor_spacing_m):
    """Fit dt = m*x + c to the position medians.

    positions_m       : list of tap coordinates [m], measured from sensor A.
    position_taps_s   : list of lists of TDOA measurements [s] at each position.
    sensor_spacing_m  : distance L between sensors A and B, used for offset b.
    """
    xs, medians, counts, stds = [], [], [], []

    for x, taps in zip(positions_m, position_taps_s):
        if not taps:
            continue
        values = np.asarray(taps, dtype=float)
        xs.append(float(x))
        medians.append(float(np.median(values)))
        counts.append(int(values.size))
        stds.append(float(np.std(values, ddof=1)) if values.size > 1 else 0.0)

    if len(xs) < 2:
        raise ValueError(
            "Need taps at at least two different positions before fitting."
        )

    xs = np.asarray(xs, dtype=float)
    medians = np.asarray(medians, dtype=float)

    slope, intercept = np.polyfit(xs, medians, 1)
    if slope >= 0.0:
        raise ValueError(
            "Fitted slope is not negative. Check that x increases from the "
            "reference sensor toward the other sensor and that the TDOA is "
            "t(other) - t(reference)."
        )

    speed = -2.0 / slope
    offset_s = intercept - sensor_spacing_m / speed

    predicted = slope * xs + intercept
    residuals = medians - predicted
    ss_res = float(np.sum(residuals ** 2))
    ss_tot = float(np.sum((medians - np.mean(medians)) ** 2))
    r_squared = 1.0 - ss_res / ss_tot if ss_tot > 0.0 else float("nan")
    rms_ms = math.sqrt(float(np.mean(residuals ** 2))) * 1000.0

    speed_stderr = None
    if len(xs) > 2:
        dof = len(xs) - 2
        sxx = float(np.sum((xs - np.mean(xs)) ** 2))
        if dof > 0 and sxx > 0.0:
            residual_std = math.sqrt(ss_res / dof)
            slope_stderr = residual_std / math.sqrt(sxx)
            speed_stderr = 2.0 * slope_stderr / (slope ** 2)

    return {
        "speed_mps": float(speed),
        "offset_ms": float(offset_s * 1000.0),
        "offset_s": float(offset_s),
        "slope_s_per_m": float(slope),
        "intercept_s": float(intercept),
        "r_squared": float(r_squared),
        "rms_ms": float(rms_ms),
        "speed_stderr_mps": (
            float(speed_stderr) if speed_stderr is not None else None
        ),
        "xs_m": xs,
        "medians_s": medians,
        "counts": counts,
        "stds_s": stds,
    }


def make_calibration_block(speed_mps, channel_offsets_s,
                           channel_a=CHANNEL_A, channel_b=CHANNEL_B,
                           speed_stderr_mps=None, r_squared=None,
                           rms_ms=None):
    """Return a directly pasteable block matching piezo_localizer.py."""
    offsets = {
        int(ch): float(channel_offsets_s.get(int(ch), 0.0))
        for ch in range(4)
    }

    comment = (
        f"# Generated by piezo_calibrate_speed.py at "
        f"{SAMPLE_RATE / 1000.0:.0f} kSPS burst"
    )
    if speed_stderr_mps is not None:
        comment += f"; v 1-sigma fit error +/- {speed_stderr_mps:.1f} m/s"
    if r_squared is not None and math.isfinite(r_squared):
        comment += f"; R^2 = {r_squared:.4f}"
    if rms_ms is not None:
        comment += f"; RMS = {rms_ms:.3f} ms"

    lines = [
        "# ===== BEGIN CALIBRATION BLOCK =====",
        comment,
        f"# Calibrated pair: {CHANNEL_NAMES[channel_a]} -> "
        f"{CHANNEL_NAMES[channel_b]} (line between the two sensors).",
        f"WAVE_SPEED_MPS = {speed_mps:.2f}",
        "",
        "# Relative timing offset of each channel, in seconds, vs "
        "Piezo 1 (channel 0).",
        "# Measured arrival = true arrival + offset, so the localizer "
        "subtracts these.",
        "CHANNEL_OFFSETS_S = {",
    ]

    for ch in range(4):
        note = f"{offsets[ch] * 1000.0:+.4f} ms"
        if ch == channel_a:
            note += " (reference)"
        elif ch == channel_b:
            note += f" (measured vs {CHANNEL_NAMES[channel_a]})"
        else:
            note += " (preserved / not measured in this run)"
        lines.append(f"    {ch}: {offsets[ch]:.9f},  # {note}")
    lines.append("}")
    lines.append("# ===== END CALIBRATION BLOCK =====")
    return "\n".join(lines)


# ============================================================================
# GUI
# ============================================================================

class CalibrationWindow(QtWidgets.QMainWindow):

    def __init__(self, data_queue, stop_event, trigger_command_queue,
                 device_status_queue):
        super().__init__()

        self.data_queue = data_queue
        self.stop_event = stop_event
        self.trigger_command_queue = trigger_command_queue
        self.device_status_queue = device_status_queue

        self.setWindowTitle(
            "Piezo Wave-Speed Calibration - 100 kSPS Burst"
        )
        self.resize(1450, 800)

        self.channel_a = int(CHANNEL_A)
        self.channel_b = int(CHANNEL_B)
        self.channels = [self.channel_a, self.channel_b]
        self.sensor_a = np.asarray(
            SENSOR_POSITIONS_M[self.channel_a], dtype=float
        )
        self.sensor_b = np.asarray(
            SENSOR_POSITIONS_M[self.channel_b], dtype=float
        )
        self.sensor_spacing_m = float(
            np.linalg.norm(self.sensor_b - self.sensor_a)
        )

        # Start from the offsets already loaded in piezo_localizer.py; when a
        # fit completes only the selected channel B is overwritten, so other
        # channels previously calibrated are preserved in the pasted block.
        self.channel_offsets_s = {
            int(ch): float(CHANNEL_OFFSETS_S.get(int(ch), 0.0))
            for ch in range(4)
        }

        self.last_packet_time = 0.0
        self.burst_count = 0

        self.positions_m = []
        self.pos_taps_s = []
        self.pos_index = 0
        self.taps_per_position = DEFAULT_TAPS_PER_POSITION
        self.finished = False
        self.last_fit = None
        self.last_block = None
        self.last_tap_info = "No taps recorded yet."

        # ---- Controls ------------------------------------------------------
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        controls = QtWidgets.QHBoxLayout()

        controls.addWidget(QtWidgets.QLabel("Tap positions from Piezo 1 (cm):"))
        self.positions_edit = QtWidgets.QLineEdit(DEFAULT_POSITIONS_CM)
        self.positions_edit.setMinimumWidth(150)
        self.positions_edit.setToolTip(
            "Comma/space separated distances along the line from Piezo 1 "
            "toward the selected other sensor. Applied on Start / Reset."
        )
        controls.addWidget(self.positions_edit)

        controls.addSpacing(10)
        controls.addWidget(QtWidgets.QLabel("Other sensor:"))
        self.sensor_b_combo = QtWidgets.QComboBox()
        for ch in [1, 2, 3]:
            self.sensor_b_combo.addItem(
                f"{CHANNEL_NAMES[ch]} (channel {ch + 1})", ch
            )
        default_index = self.sensor_b_combo.findData(self.channel_b)
        if default_index >= 0:
            self.sensor_b_combo.setCurrentIndex(default_index)
        self.sensor_b_combo.setToolTip(
            "Sensor whose offset is measured relative to Piezo 1. Tap along "
            "the straight line from Piezo 1 to this sensor."
        )
        self.sensor_b_combo.currentIndexChanged.connect(
            self._on_sensor_b_changed
        )
        controls.addWidget(self.sensor_b_combo)

        controls.addSpacing(10)
        controls.addWidget(QtWidgets.QLabel("Taps/position:"))
        self.taps_spin = QtWidgets.QSpinBox()
        self.taps_spin.setRange(1, 100)
        self.taps_spin.setValue(DEFAULT_TAPS_PER_POSITION)
        self.taps_spin.setToolTip("Applied when Start / Reset is clicked.")
        controls.addWidget(self.taps_spin)

        controls.addSpacing(10)
        self.start_button = QtWidgets.QPushButton("Start / Reset")
        self.start_button.clicked.connect(self._reset_calibration)
        controls.addWidget(self.start_button)

        self.undo_button = QtWidgets.QPushButton("Undo last tap")
        self.undo_button.clicked.connect(self._undo_last_tap)
        controls.addWidget(self.undo_button)

        self.done_button = QtWidgets.QPushButton("Done - Fit speed")
        self.done_button.clicked.connect(self._fit_and_plot)
        controls.addWidget(self.done_button)

        self.copy_button = QtWidgets.QPushButton("Copy calibration block")
        self.copy_button.setEnabled(False)
        self.copy_button.clicked.connect(self._copy_block)
        controls.addWidget(self.copy_button)

        controls.addStretch(1)
        self.connection_label = QtWidgets.QLabel("Waiting for bursts...")
        controls.addWidget(self.connection_label)
        root.addLayout(controls)

        threshold_controls = QtWidgets.QHBoxLayout()
        threshold_controls.addWidget(QtWidgets.QLabel("Count tap from peak (mV):"))
        self.tap_threshold_spin = QtWidgets.QDoubleSpinBox()
        self.tap_threshold_spin.setRange(0.0, ADC_RANGE_VOLTS * 1000.0)
        self.tap_threshold_spin.setDecimals(1)
        self.tap_threshold_spin.setSingleStep(0.1)
        self.tap_threshold_spin.setValue(
            DEFAULT_TAP_ACCEPTANCE_THRESHOLD_MV
        )
        self.tap_threshold_spin.setToolTip(
            "Software filter: a captured burst counts as a calibration tap "
            "only when at least one sensor's peak reaches this level."
        )
        self.tap_threshold_spin.valueChanged.connect(
            self._update_progress_text
        )
        threshold_controls.addWidget(self.tap_threshold_spin)

        threshold_controls.addSpacing(12)
        threshold_controls.addWidget(QtWidgets.QLabel("Device trigger (mV):"))
        self.trigger_threshold_spin = QtWidgets.QDoubleSpinBox()
        self.trigger_threshold_spin.setRange(
            0.1, ADC_RANGE_VOLTS * 1000.0
        )
        self.trigger_threshold_spin.setDecimals(1)
        self.trigger_threshold_spin.setSingleStep(0.5)
        self.trigger_threshold_spin.setValue(TRIGGER_THRESHOLD_MV)
        self.trigger_threshold_spin.setToolTip(
            "Hardware trigger level, sent to the device over serial. "
            "Requires the updated PiezoDrawing firmware."
        )
        self.trigger_threshold_spin.valueChanged.connect(
            self._queue_trigger_threshold
        )
        self.trigger_threshold_spin.valueChanged.connect(
            self._update_progress_text
        )
        threshold_controls.addWidget(self.trigger_threshold_spin)

        self.trigger_threshold_status = QtWidgets.QLabel(
            "Hardware setting lasts until restart; updated firmware required."
        )
        threshold_controls.addWidget(self.trigger_threshold_status)
        threshold_controls.addStretch(1)
        root.addLayout(threshold_controls)
        self._queue_trigger_threshold(self.trigger_threshold_spin.value())

        self.position_label = QtWidgets.QLabel()
        self.position_label.setStyleSheet(
            "font-size: 16px; font-weight: bold; padding: 2px;"
        )
        root.addWidget(self.position_label)

        self.tap_status_label = QtWidgets.QLabel()
        self.tap_status_label.setWordWrap(True)
        root.addWidget(self.tap_status_label)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)

        self.fit_plot = pg.PlotWidget()
        self.fit_plot.setLabel("bottom", "Tap position from Piezo 1 (cm)")
        self.fit_plot.showGrid(x=True, y=True, alpha=0.25)
        self.fit_plot.setMinimumWidth(600)
        splitter.addWidget(self.fit_plot)

        self.result_text = QtWidgets.QPlainTextEdit()
        self.result_text.setReadOnly(True)
        self.result_text.setMinimumWidth(420)
        splitter.addWidget(self.result_text)
        splitter.setSizes([820, 480])
        root.addWidget(splitter, 1)

        self._update_axis_labels()
        self._reset_calibration()

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self._on_timer)
        self.timer.start(20)

    # --------------------------------------------------------- configuration

    def _queue_trigger_threshold(self, threshold_mv):
        command = f"TRIG:{threshold_mv:.1f}\n".encode("ascii")
        try:
            self.trigger_command_queue.put_nowait(command)
        except queue.Full:
            try:
                self.trigger_command_queue.get_nowait()
            except queue.Empty:
                pass
            self.trigger_command_queue.put_nowait(command)
        self.trigger_threshold_status.setText(
            f"Trigger command queued: {threshold_mv:.1f} mV; waiting for device."
        )

    def _update_axis_labels(self):
        self.fit_plot.setLabel(
            "left",
            f"TDOA t({CHANNEL_NAMES[self.channel_b]}) - "
            f"t({CHANNEL_NAMES[self.channel_a]}) (ms)",
        )

    def _on_sensor_b_changed(self, index):
        ch = self.sensor_b_combo.itemData(index)
        if ch is None:
            return
        self.channel_b = int(ch)
        self.channels = [self.channel_a, self.channel_b]
        self.sensor_a = np.asarray(
            SENSOR_POSITIONS_M[self.channel_a], dtype=float
        )
        self.sensor_b = np.asarray(
            SENSOR_POSITIONS_M[self.channel_b], dtype=float
        )
        self.sensor_spacing_m = float(
            np.linalg.norm(self.sensor_b - self.sensor_a)
        )
        self._update_axis_labels()
        self._reset_calibration()

    def _parse_positions(self):
        tokens = [
            tok for tok in re.split(
                r"[\s,;]+", self.positions_edit.text().strip()
            ) if tok
        ]
        if not tokens:
            raise ValueError("Enter at least two tap positions.")
        positions_m = [float(tok) / 100.0 for tok in tokens]
        positions_m = sorted(positions_m)

        if len(positions_m) < 2:
            raise ValueError("Enter at least two different positions.")
        if any(
            b <= a for a, b in zip(positions_m, positions_m[1:])
        ):
            raise ValueError("Positions must be distinct (no duplicates).")
        for x in positions_m:
            if x < 0.0 or x > self.sensor_spacing_m:
                raise ValueError(
                    f"Position {x * 100.0:.1f} cm is outside the sensor line "
                    f"(0 to {self.sensor_spacing_m * 100.0:.1f} cm)."
                )
        return positions_m

    def _reset_calibration(self):
        try:
            positions_m = self._parse_positions()
            taps_per_position = int(self.taps_spin.value())
        except ValueError as exc:
            self.tap_status_label.setText(f"Configuration error: {exc}")
            return

        self.positions_m = positions_m
        self.taps_per_position = taps_per_position
        self.pos_taps_s = [[] for _ in self.positions_m]
        self.pos_index = 0
        self.finished = False
        self.last_fit = None
        self.last_block = None
        self.last_tap_info = "No taps recorded yet."

        self.copy_button.setEnabled(False)
        self.fit_plot.clear()
        self._update_position_label()
        self._update_progress_text()
        self._redraw_graph(None)

    # ------------------------------------------------------------- streaming

    def _on_timer(self):
        while True:
            try:
                status = self.device_status_queue.get_nowait()
            except queue.Empty:
                break
            if status.startswith("TRIG_OK:"):
                threshold = status.partition(":")[2]
                self.trigger_threshold_status.setText(
                    f"Device trigger confirmed: {threshold} mV."
                )
            else:
                self.trigger_threshold_status.setText(
                    f"Device rejected trigger setting: {status.partition(':')[2]}"
                )

        while True:
            try:
                _first_sample, samples = self.data_queue.get_nowait()
            except queue.Empty:
                break

            self.last_packet_time = time.time()
            self.burst_count += 1

            volts = samples.astype(np.float64) * (
                ADC_RANGE_VOLTS / 32768.0
            )
            window = remove_dc_window(volts, PRE_SAMPLES)

            if not self.finished:
                self._on_event(window)

        if self.stop_event.is_set():
            self.connection_label.setText("Serial reader stopped")
        elif self.last_packet_time == 0.0:
            self.connection_label.setText("Waiting for triggered burst...")
        elif time.time() - self.last_packet_time < 2.0:
            self.connection_label.setText(
                f"100 kSPS burst | windows: {self.burst_count}"
            )
        else:
            self.connection_label.setText(
                f"Ready - waiting for tap | windows: {self.burst_count}"
            )

    def _on_event(self, window):
        if self.finished:
            return

        measurements = estimate_relative_arrivals(
            window, self.channels, SAMPLE_RATE, PRE_SAMPLES
        )
        dt_s = float(measurements["tdoa_raw_s"][0])
        peaks = measurements["peaks_v"]
        methods = measurements["methods"]
        corr = float(measurements["corr_coeffs"][0])
        missing = measurements["missing"]

        if missing or not math.isfinite(dt_s):
            missing_names = [CHANNEL_NAMES[ch] for ch in missing]
            if not missing_names:
                missing_names = [CHANNEL_NAMES[ch] for ch in self.channels]
            self.tap_status_label.setText(
                "Tap ignored: no clear arrival on "
                + ", ".join(missing_names)
                + ". Tap a little harder or check the sensor wiring."
            )
            return

        # Reject weak captures even when the arrival estimator finds a match.
        tap_threshold_v = self.tap_threshold_spin.value() / 1000.0
        if max(peaks) < tap_threshold_v:
            self.tap_status_label.setText(
                "Tap ignored: largest sensor peak is below "
                f"{self.tap_threshold_spin.value():.1f} mV."
            )
            return

        x_m = self.positions_m[self.pos_index]
        self.pos_taps_s[self.pos_index].append(dt_s)

        self.last_fit = None
        self.last_block = None
        self.copy_button.setEnabled(False)
        self.last_tap_info = (
            f"Last tap at x = {x_m * 100.0:.1f} cm: "
            f"dt = {dt_s * 1000.0:+.4f} ms | "
            f"{CHANNEL_NAMES[self.channel_a]} peak "
            f"{peaks[0] * 1000.0:.2f} mV, "
            f"{CHANNEL_NAMES[self.channel_b]} peak "
            f"{peaks[1] * 1000.0:.2f} mV | "
            f"method {methods[1]} (corr = {corr:.2f})"
        )
        print(self.last_tap_info)

        if len(self.pos_taps_s[self.pos_index]) >= self.taps_per_position:
            if self.pos_index + 1 < len(self.positions_m):
                self.pos_index += 1
            else:
                self.finished = True

        self._update_position_label()
        self._update_progress_text()
        self._redraw_graph(None)

    # ---------------------------------------------------------------- actions

    def _undo_last_tap(self):
        for idx in range(len(self.pos_taps_s) - 1, -1, -1):
            if self.pos_taps_s[idx]:
                self.pos_taps_s[idx].pop()
                self.pos_index = idx
                self.finished = False
                self.last_fit = None
                self.last_block = None
                self.copy_button.setEnabled(False)
                self.last_tap_info = "Removed the last recorded tap."
                self._update_position_label()
                self._update_progress_text()
                self._redraw_graph(None)
                return

        self.tap_status_label.setText("No taps to undo.")

    def _fit_and_plot(self):
        try:
            fit = fit_wave_speed(
                self.positions_m, self.pos_taps_s, self.sensor_spacing_m
            )
        except ValueError as exc:
            self.tap_status_label.setText(f"Cannot fit yet: {exc}")
            return

        # Update only the selected sensor's offset; keep others intact.
        offsets = {
            int(ch): float(self.channel_offsets_s.get(int(ch), 0.0))
            for ch in range(4)
        }
        offsets[self.channel_a] = 0.0
        offsets[self.channel_b] = float(fit["offset_s"])
        self.channel_offsets_s = offsets

        block = make_calibration_block(
            fit["speed_mps"],
            offsets,
            channel_a=self.channel_a,
            channel_b=self.channel_b,
            speed_stderr_mps=fit["speed_stderr_mps"],
            r_squared=fit["r_squared"],
            rms_ms=fit["rms_ms"],
        )
        self.last_fit = fit
        self.last_block = block
        self.copy_button.setEnabled(True)
        self._update_fit_text(fit, block)
        self._redraw_graph(fit)

        sigma_text = ""
        if fit["speed_stderr_mps"] is not None:
            sigma_text = (
                f" +/- {fit['speed_stderr_mps']:.1f} m/s (1-sigma fit)"
            )
        self.tap_status_label.setText(
            f"Wave speed: {fit['speed_mps']:.1f}{sigma_text} | "
            f"offset b = {fit['offset_ms']:+.4f} ms | "
            "Copy the calibration block and paste it into piezo_localizer.py."
        )
        print(
            f"FIT: v = {fit['speed_mps']:.2f} m/s, "
            f"b = {fit['offset_ms']:+.4f} ms, "
            f"R^2 = {fit['r_squared']:.4f}, "
            f"RMS = {fit['rms_ms']:.4f} ms"
        )
        print(block)

    def _copy_block(self):
        if not self.last_block:
            return
        QtWidgets.QApplication.clipboard().setText(self.last_block)
        self.copy_button.setText("Copied!")
        QtCore.QTimer.singleShot(
            1500,
            lambda: self.copy_button.setText("Copy calibration block")
            if self.copy_button else None,
        )

    # --------------------------------------------------------------- display

    def _update_position_label(self):
        if self.finished:
            self.position_label.setText(
                "All positions complete - click 'Done - Fit speed' "
                "(or 'Start / Reset' to redo)."
            )
            self.tap_status_label.setText(
                self.last_tap_info +
                "   |   Click 'Done - Fit speed' to fit and graph."
            )
            return

        x_cm = self.positions_m[self.pos_index] * 100.0
        count = len(self.pos_taps_s[self.pos_index])
        self.position_label.setText(
            f"Position {self.pos_index + 1}/{len(self.positions_m)}: "
            f"x = {x_cm:.1f} cm from Piezo 1 toward "
            f"{CHANNEL_NAMES[self.channel_b]}   -   "
            f"taps {count}/{self.taps_per_position}"
        )
        self.tap_status_label.setText(
            self.last_tap_info + "   |   Tap every ~0.3-0.5 s."
        )

    def _update_progress_text(self):
        if self.last_fit is not None:
            return

        lines = [
            "Wave-speed / channel-offset calibration (100 kSPS burst)",
            "",
            f"Reference sensor: {CHANNEL_NAMES[self.channel_a]}",
            f"Other sensor: {CHANNEL_NAMES[self.channel_b]}",
            f"Sensor spacing L (from piezo_localizer.py): "
            f"{self.sensor_spacing_m * 100.0:.1f} cm",
            f"Tap positions along the line from "
            f"{CHANNEL_NAMES[self.channel_a]}: "
            + ", ".join(
                f"{x * 100.0:.1f}" for x in self.positions_m
            )
            + " cm",
            f"Taps per position: {self.taps_per_position}",
            f"Minimum peak to count a tap: "
            f"{self.tap_threshold_spin.value():.1f} mV",
            f"Device trigger threshold: "
            f"{self.trigger_threshold_spin.value():.1f} mV",
            f"Current WAVE_SPEED_MPS in localizer: {WAVE_SPEED_MPS:.2f} m/s",
            "",
            "Channel offsets currently loaded in localizer (ms):",
        ]
        for ch in range(4):
            lines.append(
                f"  {CHANNEL_NAMES[ch]}: "
                f"{self.channel_offsets_s.get(ch, 0.0) * 1000.0:+.4f} ms"
            )

        lines += [
            "",
            "Recorded so far:",
        ]

        for i, (x_m, taps) in enumerate(
            zip(self.positions_m, self.pos_taps_s)
        ):
            marker = "  <-- current" if (
                not self.finished and i == self.pos_index
            ) else ""
            if taps:
                values = np.asarray(taps, dtype=float) * 1000.0
                lines.append(
                    f"  x = {x_m * 100.0:5.1f} cm: "
                    f"{len(taps):2d}/{self.taps_per_position} taps, "
                    f"median dt = {np.median(values):+.4f} ms"
                    f"{marker}"
                )
            else:
                lines.append(
                    f"  x = {x_m * 100.0:5.1f} cm: "
                    f" 0/{self.taps_per_position} taps{marker}"
                )

        lines += [
            "",
            "How it fits:",
            "  dt(x) = (L - 2x)/v + b  =  m*x + c",
            "  v = -2/m,  b = c - L/v",
            "",
            "TDOA method: band-passed analytic-envelope cross-correlation",
            "(sub-sample), threshold fallback only if correlation is weak.",
            "",
            "Gray dots = individual taps",
            "Colored dots = median at each position",
            "Orange line = fitted model (after Done)",
            "",
            "Click 'Done - Fit speed' after the last position, then copy the",
            "calibration block and paste it over the matching block in",
            "piezo_localizer.py.",
            "",
            "To calibrate a different sensor offset vs Piezo 1, choose it in",
            "'Other sensor' and tap along the line from Piezo 1 to it; the",
            "other channels' offsets are preserved in the pasted block.",
        ]
        self.result_text.setPlainText("\n".join(lines))

    def _update_fit_text(self, fit, block):
        total_taps = sum(len(taps) for taps in self.pos_taps_s)
        lines = [
            "Wave-speed calibration result",
            "",
            f"Pair: {CHANNEL_NAMES[self.channel_a]} -> "
            f"{CHANNEL_NAMES[self.channel_b]}",
            f"Sensor spacing L = {self.sensor_spacing_m * 100.0:.2f} cm",
            "",
            f"Wave speed v = {fit['speed_mps']:.2f} m/s",
        ]
        if fit["speed_stderr_mps"] is not None:
            lines.append(
                f"Fit 1-sigma error ~ +/- "
                f"{fit['speed_stderr_mps']:.1f} m/s"
            )
        lines += [
            f"Relative delay offset b = {fit['offset_ms']:+.4f} ms",
            f"R^2 (position medians) = {fit['r_squared']:.4f}",
            f"RMS residual (medians) = {fit['rms_ms']:.4f} ms",
            f"Positions used: {len(fit['xs_m'])}",
            f"Taps used: {total_taps}",
            "",
            "Per-position data:",
        ]

        for x_m, med_s, count, std_s in zip(
            fit["xs_m"], fit["medians_s"], fit["counts"], fit["stds_s"]
        ):
            lines.append(
                f"  x = {x_m * 100.0:5.1f} cm | "
                f"n = {count:2d} | "
                f"median dt = {med_s * 1000.0:+.4f} ms | "
                f"std = {std_s * 1000.0:.4f} ms"
            )

        lines += [
            "",
            "How it fits:",
            "  dt(x) = (L - 2x)/v + b = m*x + c",
            "  v = -2/m",
            "  b = c - L/v",
            "",
            "PASTE THIS INTO piezo_localizer.py (replace its calibration block):",
            "",
            block,
            "",
            "Notes:",
            "  - More spread between tap positions improves the slope fit.",
            "  - Offset b is a relative channel/coupling delay of the selected",
            "    sensor versus Piezo 1 and is applied automatically by the",
            "    localizer after you paste the block.",
            "  - Re-run after changing sensor layout, spacing, or wiring; the",
            "    localizer uses the pasted values until you replace them again.",
            "  - Use 'Other sensor' to calibrate a second/third sensor offset;",
            "    tap along the line from Piezo 1 to that sensor.",
        ]
        self.result_text.setPlainText("\n".join(lines))

    def _redraw_graph(self, fit):
        view = self.fit_plot
        view.clear()

        # Individual taps.
        individual_x_cm = []
        individual_y_ms = []
        for x_m, taps in zip(self.positions_m, self.pos_taps_s):
            for dt_s in taps:
                individual_x_cm.append(x_m * 100.0)
                individual_y_ms.append(dt_s * 1000.0)

        if not individual_x_cm and fit is None:
            return

        if individual_x_cm:
            individual = pg.ScatterPlotItem(
                individual_x_cm, individual_y_ms,
                size=7, symbol="o",
                pen=pg.mkPen("#6b7280", width=1),
                brush=pg.mkBrush(150, 156, 166, 110),
            )
            view.addItem(individual)

        y_values = list(individual_y_ms)

        # Per-position medians.
        for i, (x_m, taps) in enumerate(
            zip(self.positions_m, self.pos_taps_s)
        ):
            if not taps:
                continue
            median_ms = float(np.median(taps)) * 1000.0
            color = POSITION_COLORS[i % len(POSITION_COLORS)]
            marker = pg.ScatterPlotItem(
                [x_m * 100.0], [median_ms],
                size=13, symbol="o",
                pen=pg.mkPen("#ffffff", width=1.0),
                brush=pg.mkBrush(color),
            )
            view.addItem(marker)
            y_values.append(median_ms)

        x_lo_cm = min(self.positions_m) * 100.0
        x_hi_cm = max(self.positions_m) * 100.0
        x_span = max(x_hi_cm - x_lo_cm, 1.0)
        x_lo_cm -= 0.12 * x_span
        x_hi_cm += 0.12 * x_span

        if fit is not None:
            # Fit line in graph units: x in cm, dt in ms.
            x_line_cm = np.linspace(x_lo_cm, x_hi_cm, 100)
            x_line_m = x_line_cm / 100.0
            dt_line_ms = (
                fit["slope_s_per_m"] * x_line_m + fit["intercept_s"]
            ) * 1000.0
            view.plot(
                x_line_cm, dt_line_ms,
                pen=pg.mkPen("#ffa94d", width=2.5),
            )
            y_values.extend(
                [float(dt_line_ms[0]), float(dt_line_ms[-1])]
            )

        if y_values:
            y_min = min(y_values)
            y_max = max(y_values)
            y_span = max(y_max - y_min, 0.02)
            y_min -= 0.12 * y_span
            y_max += 0.12 * y_span
            view.setYRange(y_min, y_max, padding=0)

        view.setXRange(x_lo_cm, x_hi_cm, padding=0)

    def closeEvent(self, event):
        self.stop_event.set()
        self.timer.stop()
        event.accept()


# ============================================================================
# MAIN
# ============================================================================

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else choose_port()

    data_queue = queue.Queue(maxsize=32)
    trigger_command_queue = queue.Queue(maxsize=1)
    device_status_queue = queue.Queue(maxsize=8)
    stop_event = threading.Event()

    reader = threading.Thread(
        target=serial_reader,
        args=(
            port,
            data_queue,
            stop_event,
            trigger_command_queue,
            device_status_queue,
        ),
        daemon=True,
    )
    reader.start()

    app = QtWidgets.QApplication(sys.argv)
    window = CalibrationWindow(
        data_queue,
        stop_event,
        trigger_command_queue,
        device_status_queue,
    )
    window.show()

    try:
        app.exec()
    finally:
        stop_event.set()
        reader.join(timeout=1.0)


if __name__ == "__main__":
    main()
