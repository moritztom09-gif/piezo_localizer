# Piezo Writing / Impact Localizer

AD7606 4-channel piezo acquisition and impact/drawing localizer using a
Waveshare RP2350 Zero Mini.

## Contents

- `PiezoDrawing/` — Arduino firmware for the RP2350 and AD7606.
  - `PiezoDrawing.ino` — 100 kSPS PIO/DMA continuous-stream acquisition.
  - `ad7606_sampler.pio` — fixed-rate PIO sampler.
  - `ad7606_sampler.pio.h` — generated PIO header.
- `piezo_localizer.py` — live localizer for 2-sensor 1D and 3-sensor 2D modes.
- `piezo_calibrate_speed.py` — tap-position calibration for wave speed and
  channel offsets, with a copy/paste calibration block.
- `ad7606_plot.py` — live continuous waveform viewer (100 kSPS, 50 ms window).

## Acquisition

The firmware samples four AD7606 channels in serial mode at **100 kSPS** using
PIO + DMA and streams packets continuously over USB serial:

- ±5 V range, no oversampling
- PIO generates CONVST/CS/SCLK at exactly 100 kSPS (1500-cycle loop at the
  150 MHz PIO reference); no BUSY wait is needed
- **Dual DOUT** on the 8-channel AD7606: the first 32 SCLK cycles carry
  V1,V2 on DOUTA (GP0) and V5,V6 on DOUTB (GP7) in parallel, read as
  channels 1-4 = V1, V2, V5, V6 (2.56 µs read instead of 5.12 µs at
  12.5 MHz)
- Continuous `AD76` packets, 512 samples per packet (~5.12 ms, ~400 KB/s):
  - `char magic[4]` = `AD76`
  - `uint32 firstSample`
  - `uint16 count`
  - `count` frames of four little-endian `int16` channel values
- The firmware does not trigger or buffer captures; it simply streams samples.
  A tap is found on the PC by `piezo_localizer.py` and
  `piezo_calibrate_speed.py`.

### PC-side trigger

The localizer and calibrator keep a rolling pre-trigger history and run a
high-pass trigger detector on the 100 kSPS stream:

- Default trigger point: **3 mV** on the high-passed signal, adjustable live
  with the **Trigger point (mV)** control in either GUI
- Requires 2 threshold hits within 100 samples (1 ms) to reject isolated spikes
- After a capture, waits a 120 ms holdoff and then 30 ms continuously below the
  threshold before re-arming, so one tap normally produces one capture
- Captured windows are 6 ms pre-trigger + 30 ms post-trigger = 3600 samples,
  with the trigger sample at index 600

`ad7606_plot.py` consumes the same continuous stream without triggering and
shows a rolling waveform window.

The PC tools must match the firmware constants in `PiezoDrawing.ino`.

## Wiring

- `D7/DOUTA` → `GP0`
- `D8/DOUTB` → `GP7`
- `CS` → `GP1`
- `RD/SCLK` → `GP2`
- `CONVST` → `GP4`
- `BUSY` → `GP5` (not used by the fixed PIO timing loop)
- `RESET` → `GP6`
- `RANGE` → `GND` (±5 V)
- `OS0/OS1/OS2` → `GND`
- `5V` → `5V`, `GND` → `GND`
- Analog inputs (8-channel AD7606):
  - `V1` → Piezo 1
  - `V2` → Piezo 2
  - `V5` → Piezo 3
  - `V6` → Piezo 4
  - `V3`, `V4`, `V7`, `V8` → AGND/GND (unused; do not leave floating)
- `GP3` is unused and driven low by the firmware (the PIO samples GP0–GP7
  together; only GP0 and GP7 are data).

## Running the PC tools

Install dependencies:

```powershell
python -m pip install pyserial numpy pyqtgraph
```

Run:

```powershell
python ad7606_plot.py COM5
python piezo_calibrate_speed.py COM5
python piezo_localizer.py COM5
```

The port can be omitted to choose interactively. Only one tool can use the
serial port at a time.

- `ad7606_plot.py` shows live waveforms with a rolling 50 ms window,
  per-channel DC removal, linked Y-axes, a shared manual Y range, and raw
  voltage display.
- `piezo_localizer.py` and `piezo_calibrate_speed.py` use the PC-side trigger.
  The **Trigger point (mV)** control takes effect immediately and is not sent
  to the firmware. If captures fill the display immediately without a tap,
  raise the trigger point until captures stop; if a tap is missed, lower it.

## Calibration

1. Flash the current 100 kSPS firmware.
2. Open `piezo_calibrate_speed.py`.
3. Enter tap positions, select the other sensor, and click **Start / Reset**.
4. Set **Count tap from peak (mV)** and **Trigger point (mV)** as needed; tap
   the requested number of times at each position.
5. Click **Done - Fit speed**.
6. Copy the printed calibration block and paste it over the matching block in
   `piezo_localizer.py`.

The calibration block updates `WAVE_SPEED_MPS` and `CHANNEL_OFFSETS_S`. Offsets
for channels not calibrated in that run are preserved.

## Notes

- The 100 kSPS PIO/DMA triggered-burst experiment was reverted to the known
  10 kSPS SPI stream after taps were not registering reliably, then converted
  to 100 kSPS continuous streaming with the trigger moved to the PC.
- Replace the placeholder board dimensions and sensor positions in
  `piezo_localizer.py` with measured values.
- The calibration values currently in `piezo_localizer.py` are from earlier
  10 kSPS runs and are placeholders at 100 kSPS; re-run calibration.
- Verify AD7606 timing and signal integrity on the physical board before
  relying on measurements.
