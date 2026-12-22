# Piezo Writing / Impact Localizer

AD7606 4-channel piezo acquisition and impact/drawing localizer using a
Waveshare RP2350 Zero Mini.

## Contents

- `PiezoDrawing/` — Arduino firmware for the RP2350 and AD7606.
  - `PiezoDrawing.ino` — 100 kSPS PIO/DMA triggered-burst acquisition.
  - `ad7606_sampler.pio` — fixed-rate PIO sampler.
  - `ad7606_sampler.pio.h` — generated PIO header.
- `piezo_localizer.py` — live localizer for 2-sensor 1D and 3-sensor 2D modes.
- `piezo_calibrate_speed.py` — tap-position calibration for wave speed and
  channel offsets, with a copy/paste calibration block.
- `ad7606_plot.py` — live viewer for the latest triggered burst.

## Acquisition

The firmware samples four AD7606 channels in serial mode at **100 kSPS**:

- ±5 V range, no oversampling
- 6 ms pre-trigger + 30 ms post-trigger = 3600 samples per burst
- 3 mV high-pass trigger threshold
- One `AD76` packet per triggered burst:
  - `char magic[4]` = `AD76`
  - `uint32 firstSample`
  - `uint16 count`
  - `count` frames of four little-endian `int16` channel values

The PC tools must match the firmware constants in `PiezoDrawing.ino`.

## Wiring

- `D7/DOUTA` → `GP0`
- `CS` → `GP1`
- `RD/SCLK` → `GP2`
- `CONVST` → `GP4`
- `BUSY` → `GP5` (not used by the fixed timing loop)
- `RESET` → `GP6`
- `RANGE` → `GND` (±5 V)
- `OS0/OS1/OS2` → `GND`
- `5V` → `5V`, `GND` → `GND`
- `D8/DOUTB` should be left unconnected in serial mode.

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

The port can be omitted to choose interactively.

## Calibration

1. Flash the current firmware.
2. Open `piezo_calibrate_speed.py`.
3. Enter tap positions, select the other sensor, and click **Start / Reset**.
4. Tap the requested number of times at each position.
5. Click **Done - Fit speed**.
6. Copy the printed calibration block and paste it over the matching block in
   `piezo_localizer.py`.

The calibration block updates `WAVE_SPEED_MPS` and `CHANNEL_OFFSETS_S`. Offsets
for channels not calibrated in that run are preserved.

## Notes

- Replace the placeholder board dimensions and sensor positions in
  `piezo_localizer.py` with measured values.
- The current sampler is designed for 100 kSPS. Higher rates require
  overlapping/pipelined reads and timing verification with a scope.
- Verify AD7606 timing and signal integrity on the physical board before
  relying on measurements.
