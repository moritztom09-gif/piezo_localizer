"""
AD7606 live waveform viewer.

The firmware samples at 100 kSPS. This viewer asks the firmware for continuous
waveforms with "MODE:STREAM\\n" and displays the newest window of all four
channels on four linked plots. The firmware decimates 2:1 (50 kSPS display
rate) and sends AD76 packets of 512 samples, keeping USB bandwidth manageable.

Controls in the status bar:
  - Remove DC per channel: subtract each channel's mean over the visible window.
    Uncheck to show raw ADC voltages.
  - Manual Y range: lock all four plots to one common range entered in mV.
"""

import sys
import struct
import threading
import queue
import time

import serial
import serial.tools.list_ports
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

# ---------------- CONFIGURATION ----------------

ADC_SAMPLE_RATE = 100000
STREAM_DECIMATION = 2  # keep in sync with PiezoDrawing.ino
DISPLAY_SAMPLE_RATE = ADC_SAMPLE_RATE // STREAM_DECIMATION
DISPLAY_WINDOW_S = 0.10
DISPLAY_SAMPLES = int(round(DISPLAY_WINDOW_S * DISPLAY_SAMPLE_RATE))

ADC_RANGE_VOLTS = 5.0
STREAM_COMMAND = b"MODE:STREAM\n"

# Subtract each channel's mean over the visible window so all traces sit at 0 V.
# Uncheck the box in the status bar to see the raw ADC voltages again.
REMOVE_DC_DEFAULT = True

MAGIC = b"AD76"
HEADER_SIZE = 10
MAX_FRAMES_PER_PACKET = 20000

data_queue = queue.Queue(maxsize=32)
running = True


# ---------------- SERIAL CONNECTION ----------------

def choose_port():
    ports = list(serial.tools.list_ports.comports())

    if not ports:
        raise RuntimeError("No serial ports found.")

    print("Available serial ports:")
    for i, port in enumerate(ports):
        print(f"{i}: {port.device} - {port.description}")

    choice = input("Select port number: ")
    return ports[int(choice)].device


# ---------------- DATA READER ----------------

def serial_reader(port, command_queue=None):
    global running

    buffer = bytearray()
    header_struct = struct.Struct("<4sIH")
    sample_dtype = np.dtype("<i2")

    try:
        with serial.Serial(port, 115200, timeout=0.1) as ser:
            print(f"Connected to {port}")
            print("Waiting for waveform stream...")

            while running:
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

                        # Drop ASCII status/startup lines without treating them
                        # as waveform samples.
                        if newline >= 0 and (pos < 0 or newline < pos):
                            line = bytes(buffer[:newline]).decode(
                                "ascii", errors="replace"
                            ).strip()
                            del buffer[:newline + 1]
                            if line.startswith(("ERROR", "MODE_ERROR")):
                                print(line)
                            continue

                        if pos < 0:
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

                    packet_size = HEADER_SIZE + count * 8

                    if len(buffer) < packet_size:
                        break

                    payload = bytes(buffer[HEADER_SIZE:packet_size])
                    del buffer[:packet_size]

                    samples = np.frombuffer(
                        payload, dtype=sample_dtype
                    ).reshape(count, 4).copy()

                    try:
                        data_queue.put_nowait(
                            (first_sample, samples)
                        )
                    except queue.Full:
                        # Discard oldest data if the GUI falls behind.
                        try:
                            data_queue.get_nowait()
                        except queue.Empty:
                            pass
                        try:
                            data_queue.put_nowait(
                                (first_sample, samples)
                            )
                        except queue.Full:
                            pass

    except Exception as exc:
        print("Serial error:", exc)
        running = False


# ---------------- PLOT WINDOW ----------------

class PlotWindow(QtWidgets.QMainWindow):

    def __init__(self, command_queue=None):
        super().__init__()

        if command_queue is None:
            command_queue = queue.Queue(maxsize=1)
        self.command_queue = command_queue
        self._queue_stream_command()

        self.setWindowTitle("AD7606 Live Waveforms")
        self.resize(1150, 850)

        self.plot_widget = pg.GraphicsLayoutWidget()
        self.setCentralWidget(self.plot_widget)

        self.plots = []
        self.curves = []

        # Rolling voltage buffer, newest sample at the end.
        self.buffer = np.zeros((DISPLAY_SAMPLES, 4), dtype=np.float32)
        self.buffer_fill = 0
        self.total_samples = 0
        self.last_packet_time = 0.0

        self.status = QtWidgets.QLabel("Waiting for waveform data...")
        self.statusBar().addWidget(self.status)

        self.y_range_checkbox = QtWidgets.QCheckBox("Manual Y range")
        self.y_range_checkbox.setChecked(False)
        self.y_range_checkbox.setToolTip(
            "Use one common Y range for all four linked plots."
        )
        self.y_range_checkbox.toggled.connect(self._refresh_curves)
        self.statusBar().addPermanentWidget(self.y_range_checkbox)

        self.y_min_spin = QtWidgets.QDoubleSpinBox()
        self.y_min_spin.setRange(-5000.0, 5000.0)
        self.y_min_spin.setDecimals(1)
        self.y_min_spin.setSingleStep(10.0)
        self.y_min_spin.setValue(-200.0)
        self.y_min_spin.setSuffix(" mV")
        self.y_min_spin.setToolTip("Shared lower Y limit (mV).")
        self.y_min_spin.valueChanged.connect(self._refresh_curves)
        self.statusBar().addPermanentWidget(self.y_min_spin)

        self.y_max_spin = QtWidgets.QDoubleSpinBox()
        self.y_max_spin.setRange(-5000.0, 5000.0)
        self.y_max_spin.setDecimals(1)
        self.y_max_spin.setSingleStep(10.0)
        self.y_max_spin.setValue(200.0)
        self.y_max_spin.setSuffix(" mV")
        self.y_max_spin.setToolTip("Shared upper Y limit (mV).")
        self.y_max_spin.valueChanged.connect(self._refresh_curves)
        self.statusBar().addPermanentWidget(self.y_max_spin)

        self.dc_checkbox = QtWidgets.QCheckBox("Remove DC per channel")
        self.dc_checkbox.setChecked(REMOVE_DC_DEFAULT)
        self.dc_checkbox.setToolTip(
            "Subtract each channel's mean over the visible window.\n"
            "Uncheck to display raw ADC voltages."
        )
        self.statusBar().addPermanentWidget(self.dc_checkbox)

        y_label = "Voltage - DC" if REMOVE_DC_DEFAULT else "Voltage"

        for channel in range(4):

            plot = self.plot_widget.addPlot(
                row=channel, col=0,
                title=f"Piezo {channel + 1}"
            )

            plot.setLabel("left", y_label, units="V")
            plot.setLabel(
                "bottom", "Time relative to now", units="s"
            )
            plot.showGrid(x=True, y=True, alpha=0.3)

            # Linked Y axes, shared X axis.
            plot.enableAutoRange(axis="y", enable=False)

            curve = plot.plot(pen=pg.mkPen(width=1.5))

            self.plots.append(plot)
            self.curves.append(curve)

            if channel > 0:
                plot.setXLink(self.plots[0])
                plot.setYLink(self.plots[0])

        self.dc_checkbox.toggled.connect(self._on_dc_toggled)
        self._update_manual_controls()
        self._refresh_curves()

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_plots)
        self.timer.start(33)

    def _queue_stream_command(self):
        try:
            self.command_queue.put_nowait(STREAM_COMMAND)
        except queue.Full:
            try:
                self.command_queue.get_nowait()
            except queue.Empty:
                pass
            self.command_queue.put_nowait(STREAM_COMMAND)

    def _update_manual_controls(self):
        enabled = self.y_range_checkbox.isChecked()
        self.y_min_spin.setEnabled(enabled)
        self.y_max_spin.setEnabled(enabled)

    def _on_dc_toggled(self, checked):
        label = "Voltage - DC" if checked else "Voltage"
        for plot in self.plots:
            plot.setLabel("left", label, units="V")
        self._refresh_curves()

    def _refresh_curves(self):
        self._update_manual_controls()

        if self.buffer_fill <= 0:
            for curve in self.curves:
                curve.setData([], [])
            if self.y_range_checkbox.isChecked():
                y_low = min(
                    self.y_min_spin.value(), self.y_max_spin.value()
                ) / 1000.0
                y_high = max(
                    self.y_min_spin.value(), self.y_max_spin.value()
                ) / 1000.0
                if y_high <= y_low:
                    y_high = y_low + 1e-4
            else:
                y_low, y_high = -1e-4, 1e-4
            self.plots[0].setYRange(y_low, y_high, padding=0)
            return

        n = self.buffer_fill
        volts = self.buffer[-n:]
        time_s = (
            np.arange(n, dtype=np.float64) - (n - 1)
        ) / float(DISPLAY_SAMPLE_RATE)

        display = volts.copy()
        if self.dc_checkbox.isChecked():
            # Per-channel DC removal over the visible window.
            display = display - display.mean(axis=0, keepdims=True)

        for channel in range(4):
            self.curves[channel].setData(
                time_s, display[:, channel]
            )

        if self.y_range_checkbox.isChecked():
            y_low = min(
                self.y_min_spin.value(), self.y_max_spin.value()
            ) / 1000.0
            y_high = max(
                self.y_min_spin.value(), self.y_max_spin.value()
            ) / 1000.0
            if y_high <= y_low:
                y_high = y_low + 1e-4
        elif self.dc_checkbox.isChecked():
            # Symmetric range around 0 V, wide enough for all channels.
            y_abs = float(np.nanmax(np.abs(display)))
            if not np.isfinite(y_abs) or y_abs <= 0.0:
                y_abs = 1e-4
            y_abs *= 1.15
            y_low, y_high = -y_abs, y_abs
        else:
            # Raw voltages: one common range spanning every channel.
            y_low = float(np.nanmin(display))
            y_high = float(np.nanmax(display))
            span = max(y_high - y_low, 1e-3)
            y_low -= 0.05 * span
            y_high += 0.05 * span

        # Plot 0 owns the linked Y axis; the other plots follow it.
        self.plots[0].setYRange(y_low, y_high, padding=0)
        if n > 1:
            self.plots[0].setXRange(
                time_s[0], time_s[-1], padding=0
            )
        else:
            half = 0.5 / float(DISPLAY_SAMPLE_RATE)
            self.plots[0].setXRange(
                time_s[0] - half, time_s[0] + half, padding=0
            )

    def update_plots(self):

        received = False

        while True:
            try:
                _first_sample, samples = data_queue.get_nowait()
            except queue.Empty:
                break

            volts = samples.astype(np.float32)
            volts *= ADC_RANGE_VOLTS / 32768.0

            n = volts.shape[0]
            if n >= DISPLAY_SAMPLES:
                self.buffer[:] = volts[-DISPLAY_SAMPLES:]
                self.buffer_fill = DISPLAY_SAMPLES
            else:
                self.buffer[:-n] = self.buffer[n:]
                self.buffer[-n:] = volts
                self.buffer_fill = min(
                    DISPLAY_SAMPLES, self.buffer_fill + n
                )

            self.total_samples += n
            self.last_packet_time = time.time()
            received = True

        if received:
            self._refresh_curves()

        elapsed = time.time() - self.last_packet_time

        if self.last_packet_time > 0 and elapsed < 2.0:
            self.status.setText(
                f"Live waveforms | display: "
                f"{DISPLAY_SAMPLE_RATE / 1000.0:.0f} kSPS | window: "
                f"{DISPLAY_WINDOW_S * 1000.0:.0f} ms | "
                f"{self.total_samples:,} samples"
            )
        elif self.last_packet_time == 0:
            self.status.setText("Waiting for waveform data...")
        else:
            self.status.setText(
                "No waveform data - check device and port"
            )

    def closeEvent(self, event):
        global running
        running = False
        self.timer.stop()
        event.accept()


# ---------------- MAIN ----------------

def main():

    global running

    port = sys.argv[1] if len(sys.argv) > 1 else choose_port()
    command_queue = queue.Queue(maxsize=1)

    reader = threading.Thread(
        target=serial_reader,
        args=(port, command_queue),
        daemon=True
    )

    reader.start()

    app = QtWidgets.QApplication(sys.argv)

    window = PlotWindow(command_queue)
    window.show()

    try:
        app.exec()
    finally:
        running = False
        reader.join(timeout=1)


if __name__ == "__main__":
    main()
