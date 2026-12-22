"""
AD7606 live burst viewer for the 100 kSPS firmware.

Each triggered packet is one complete 36 ms window (6 ms pre-trigger, 30 ms
post-trigger, 3600 samples at 100 kSPS). The viewer shows the most recent
burst on four linked plots with a shared Y range.

Controls in the status bar:
  - Remove DC per channel: subtract each channel's mean over the burst.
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

SAMPLE_RATE = 100000
ADC_RANGE_VOLTS = 5.0
PRE_TRIGGER_S = 0.006
PRE_SAMPLES = 600
WINDOW_SAMPLES = 3600
TRIGGER_THRESHOLD_MV = 3.0

# Subtract each channel's mean over the visible burst so all traces sit at 0 V.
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

    try:
        with serial.Serial(port, 115200, timeout=0.1) as ser:
            print(f"Connected to {port}")
            print("Waiting for triggered ADC bursts...")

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

                    # Find packet synchronization marker.
                    if buffer[:4] != MAGIC:
                        pos = buffer.find(MAGIC)

                        if pos < 0:
                            del buffer[:-3]
                            break

                        del buffer[:pos]

                    if len(buffer) < HEADER_SIZE:
                        break

                    _magic, first_sample, count = struct.unpack_from(
                        "<4sIH", buffer, 0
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
                        payload, dtype="<i2"
                    ).reshape(count, 4).copy()

                    try:
                        data_queue.put_nowait(
                            (first_sample, samples)
                        )
                    except queue.Full:
                        # Discard oldest display burst if GUI falls behind.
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
        self.trigger_command_queue = command_queue

        self.setWindowTitle("AD7606 Burst Viewer - 100 kSPS")
        self.resize(1150, 850)

        self.plot_widget = pg.GraphicsLayoutWidget()
        self.setCentralWidget(self.plot_widget)

        self.plots = []
        self.curves = []

        self.latest_volts = None
        self.burst_count = 0
        self.total_samples = 0
        self.last_packet_time = 0.0

        self.status = QtWidgets.QLabel("Waiting for triggered burst...")
        self.statusBar().addWidget(self.status)

        self.trigger_label = QtWidgets.QLabel("Trigger (mV):")
        self.statusBar().addPermanentWidget(self.trigger_label)

        self.trigger_threshold_spin = QtWidgets.QDoubleSpinBox()
        self.trigger_threshold_spin.setRange(
            0.1, ADC_RANGE_VOLTS * 1000.0
        )
        self.trigger_threshold_spin.setDecimals(1)
        self.trigger_threshold_spin.setSingleStep(0.5)
        self.trigger_threshold_spin.setValue(TRIGGER_THRESHOLD_MV)
        self.trigger_threshold_spin.setToolTip(
            "Firmware trigger level, sent to the device over serial. "
            "Raise it if noise triggers continuously. Requires the updated "
            "PiezoDrawing firmware."
        )
        self.trigger_threshold_spin.valueChanged.connect(
            self._queue_trigger_threshold
        )
        self.statusBar().addPermanentWidget(self.trigger_threshold_spin)
        self._queue_trigger_threshold(self.trigger_threshold_spin.value())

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
            "Subtract each channel's mean over the visible burst.\n"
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
                "bottom", "Time relative to trigger", units="ms"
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

        if self.latest_volts is None:
            for curve in self.curves:
                curve.setData([], [])
            if self.y_range_checkbox.isChecked():
                self.plots[0].setYRange(
                    self.y_min_spin.value() / 1000.0,
                    self.y_max_spin.value() / 1000.0,
                    padding=0,
                )
            else:
                self.plots[0].setYRange(-1e-4, 1e-4, padding=0)
            return

        volts = self.latest_volts
        sample_count = volts.shape[0]
        time_ms = (
            np.arange(sample_count) - PRE_SAMPLES
        ) / float(SAMPLE_RATE) * 1000.0

        display = volts.copy()
        if self.dc_checkbox.isChecked():
            # Per-channel DC removal over the visible burst.
            display = display - display.mean(axis=0, keepdims=True)

        for channel in range(4):
            self.curves[channel].setData(
                time_ms, display[:, channel]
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
        self.plots[0].setXRange(
            time_ms[0], time_ms[-1], padding=0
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
            self.latest_volts = volts
            self.burst_count += 1
            self.total_samples += len(volts)
            self.last_packet_time = time.time()
            received = True

        if received:
            self._refresh_curves()

        elapsed = time.time() - self.last_packet_time

        if elapsed < 2.0:
            self.status.setText(
                f"Burst mode | bursts: {self.burst_count} | "
                f"last window: {WINDOW_SAMPLES} samples | "
                f"{SAMPLE_RATE:,} samples/s/channel"
            )
        elif self.burst_count == 0:
            self.status.setText("Waiting for triggered burst...")
        else:
            self.status.setText(
                f"Ready - waiting for tap | bursts: {self.burst_count} | "
                f"total samples: {self.total_samples:,}"
            )


# ---------------- MAIN ----------------

def main():

    global running

    port = sys.argv[1] if len(sys.argv) > 1 else choose_port()
    trigger_command_queue = queue.Queue(maxsize=1)

    reader = threading.Thread(
        target=serial_reader,
        args=(port, trigger_command_queue),
        daemon=True
    )

    reader.start()

    app = QtWidgets.QApplication(sys.argv)

    window = PlotWindow(trigger_command_queue)
    window.show()

    try:
        app.exec()
    finally:
        running = False
        reader.join(timeout=1)


if __name__ == "__main__":
    main()
