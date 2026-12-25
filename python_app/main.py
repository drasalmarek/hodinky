
import asyncio
import collections
import sys
import threading
import time
import struct

from PyQt5.QtCore import QObject, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPalette
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QGridLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QCheckBox,
    QSpinBox,
    QWidget,
)
import pyqtgraph as pg
from bleak import BleakClient, BleakScanner


NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
BATTERY_SERVICE_UUID = "0000180f-0000-1000-8000-00805f9b34fb"
BATTERY_LEVEL_UUID = "00002a19-0000-1000-8000-00805f9b34fb"
BATTERY_READ_INTERVAL_SECONDS = 2.0


def parse_sensor_message(message):
    message = message.strip()
    if not message:
        return None

    parts = message.split(";")
    sensor = parts[0].upper()
    values = {}
    for part in parts[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        try:
            values[key] = float(value)
        except ValueError:
            values[key] = value

    if sensor not in {"BNO", "BMI", "BATTERY"}:
        return None
    return sensor, values


def parse_binary_sample(payload):
    if len(payload) < 7:
        return None
    if payload[0] != 0xA5 or payload[1] != 0x5A:
        return None

    sensor_mask = payload[2]
    if sensor_mask & 0xFC:
        return None

    timestamp = struct.unpack_from("<I", payload, 3)[0]

    offset = 7
    sample = {}

    if sensor_mask & (1 << 0):
        if offset + 6 > len(payload):
            return None
        ox, oy, oz = struct.unpack_from("<hhh", payload, offset)
        offset += 6
        if ox != 0x7FFF:
            sample["ox"] = ox / 10.0
        if oy != 0x7FFF:
            sample["oy"] = oy / 10.0
        if oz != 0x7FFF:
            sample["oz"] = oz / 10.0

    if sensor_mask & (1 << 1):
        if offset + 6 > len(payload):
            return None
        ax, ay, az = struct.unpack_from("<hhh", payload, offset)
        offset += 6
        if ax != 0x7FFF:
            sample["ax"] = ax / 1000.0
        if ay != 0x7FFF:
            sample["ay"] = ay / 1000.0
        if az != 0x7FFF:
            sample["az"] = az / 1000.0

    if offset != len(payload):
        return None

    return sensor_mask, timestamp, sample


class BluetoothWorker(QObject):
    status_changed = pyqtSignal(str)
    data_received = pyqtSignal(bytes)
    battery_level_received = pyqtSignal(int)
    disconnected = pyqtSignal()

    def __init__(self, address, sensor_mask=3):
        super().__init__()
        if sensor_mask not in (1, 2, 3):
            raise ValueError("sensor_mask must enable at least one motion sensor")
        self.address = address
        self.sensor_mask = sensor_mask
        self._thread = None
        self._stop_event = threading.Event()

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()

    def _run(self):
        asyncio.run(self._connect())

    async def _connect(self):
        try:
            self.status_changed.emit("Finding watch...")
            device = await BleakScanner.find_device_by_address(
                self.address,
                timeout=10.0,
            )
            if device is None:
                raise RuntimeError(
                    "Watch not found; scan again and reconnect"
                )

            self.status_changed.emit("Connecting...")
            client_options = {}
            if sys.platform == "win32":
                client_options["winrt"] = {
                    "use_cached_services": False
                }

            async with BleakClient(
                device,
                **client_options,
            ) as client:
                if not client.is_connected:
                    self.status_changed.emit("Connection failed")
                    return

                service = client.services.get_service(
                    NUS_SERVICE_UUID
                )
                if service is None:
                    raise RuntimeError(
                        "Nordic UART service not found"
                    )

                tx_char = next(
                    (
                        char
                        for char in service.characteristics
                        if char.uuid.lower() == NUS_TX_UUID
                    ),
                    None,
                )
                rx_char = next(
                    (
                        char
                        for char in service.characteristics
                        if char.uuid.lower() == NUS_RX_UUID
                    ),
                    None,
                )
                if tx_char is None or "notify" not in tx_char.properties:
                    raise RuntimeError(
                        "Nordic UART TX notify characteristic unavailable"
                    )
                if rx_char is None or not (
                    "write" in rx_char.properties
                    or "write-without-response" in rx_char.properties
                ):
                    raise RuntimeError(
                        "Nordic UART RX write characteristic unavailable"
                    )

                rx_buffer = bytearray()

                def notification_handler(_sender, payload):
                    nonlocal rx_buffer
                    rx_buffer.extend(payload)

                    while True:
                        start = rx_buffer.find(b"\xa5\x5a")
                        if start < 0:
                            if len(rx_buffer) > 4096:
                                rx_buffer.clear()
                            else:
                                rx_buffer = rx_buffer[-1:]
                            return

                        if start > 0:
                            del rx_buffer[:start]

                        if len(rx_buffer) < 3:
                            return

                        sensor_mask = rx_buffer[2]
                        if sensor_mask & 0xFC:
                            del rx_buffer[0]
                            continue

                        frame_length = 7 + (
                            (6 if sensor_mask & (1 << 0) else 0)
                            + (6 if sensor_mask & (1 << 1) else 0)
                        )

                        if len(rx_buffer) < frame_length:
                            return

                        frame = bytes(rx_buffer[:frame_length])
                        del rx_buffer[:frame_length]
                        self.data_received.emit(frame)

                await client.start_notify(
                    tx_char,
                    notification_handler,
                )
                await client.write_gatt_char(
                    rx_char,
                    str(self.sensor_mask).encode("ascii"),
                    response=False,
                )
                self.status_changed.emit("Connected")

                battery_service = client.services.get_service(
                    BATTERY_SERVICE_UUID
                )
                battery_characteristic = None
                if battery_service is not None:
                    battery_characteristic = next(
                        (
                            char.uuid
                            for char in battery_service.characteristics
                            if char.uuid.lower() == BATTERY_LEVEL_UUID
                        ),
                        None,
                    )

                async def read_battery_level():
                    try:
                        value = await client.read_gatt_char(
                            battery_characteristic
                        )
                    except Exception as exc:
                        self.status_changed.emit(
                            f"Battery level read failed: {exc}"
                        )
                        return

                    if value and value[0] <= 100:
                        self.battery_level_received.emit(value[0])

                if battery_characteristic is not None:
                    await asyncio.sleep(1)
                    await read_battery_level()
                last_battery_read = time.monotonic()
                while not self._stop_event.is_set():
                    now = time.monotonic()
                    if (
                        battery_characteristic is not None
                        and now - last_battery_read
                        >= BATTERY_READ_INTERVAL_SECONDS
                    ):
                        last_battery_read = now
                        await read_battery_level()
                    await asyncio.sleep(0.1)
        except Exception as exc:
            self.status_changed.emit(f"Connection error: {exc}")
        finally:
            self.disconnected.emit()


class ScanWorker(QObject):
    devices_found = pyqtSignal(list)
    status_changed = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        asyncio.run(self._scan())

    async def _scan(self):
        self.status_changed.emit("Scanning...")
        try:
            devices = await BleakScanner.discover(timeout=5.0)
            self.devices_found.emit([
                (device.address, device.name or "Unnamed")
                for device in devices
                if (device.name or "").startswith(
                    "MotionWatch"
                )
            ])
        except Exception as exc:
            self.devices_found.emit([])
            self.status_changed.emit(f"Scan error: {exc}")


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Sensor Watch")
        self.resize(1600, 1000)

        self.bluetooth_worker = None
        self.history_size = 300
        self.enable_bno055 = True
        self.enable_bmi270 = True
        self.sample_timestamps = collections.deque(maxlen=100)
        self.last_device_timestamp_ms = None
        self.unwrapped_device_timestamp_ms = 0
        self.frequency_timer = QTimer(self)
        self.frequency_timer.timeout.connect(
            self.update_sampling_frequency
        )
        self.frequency_timer.start(500)
        self.plot_timer = QTimer(self)
        self.plot_timer.timeout.connect(
            self.update_all_plots
        )
        self.plot_timer.start(100)
        self.bno_history = collections.defaultdict(
            lambda: collections.deque(maxlen=self.history_size)
        )
        self.bmi_history = collections.defaultdict(
            lambda: collections.deque(maxlen=self.history_size)
        )
        self.battery_history = collections.deque(
            maxlen=self.history_size
        )

        central = QWidget()
        self.setCentralWidget(central)
        layout = QGridLayout(central)

        self.device_combo = QComboBox()
        self.scan_button = QPushButton("Scan")
        self.connect_button = QPushButton("Connect")
        self.status_label = QLabel("Disconnected")
        self.battery_status_label = QLabel("Battery: --%")
        self.sample_count_spin = QSpinBox()
        self.sample_count_spin.setRange(10, 10000)
        self.sample_count_spin.setValue(self.history_size)
        self.sample_count_spin.setSuffix(" samples")
        self.frequency_label = QLabel(
            "Estimated sampling rate: -- Hz"
        )
        self.bno_checkbox = QCheckBox("BNO055")
        self.bmi_checkbox = QCheckBox("BMI270")
        self.bno_checkbox.setChecked(self.enable_bno055)
        self.bmi_checkbox.setChecked(self.enable_bmi270)

        control_font = QFont()
        control_font.setPointSize(12)
        for control in (
            self.device_combo,
            self.scan_button,
            self.connect_button,
            self.status_label,
            self.battery_status_label,
            self.sample_count_spin,
            self.frequency_label,
            self.bno_checkbox,
            self.bmi_checkbox,
        ):
            control.setFont(control_font)

        self.scan_button.setMinimumHeight(38)
        self.connect_button.setMinimumHeight(38)
        self.device_combo.setMinimumHeight(38)
        self.device_combo.setMinimumWidth(350)
        self.sample_count_spin.setMinimumHeight(38)

        layout.addWidget(QLabel("Device"), 0, 0)
        layout.addWidget(self.device_combo, 0, 1)
        layout.addWidget(self.scan_button, 0, 2)
        layout.addWidget(self.connect_button, 1, 2)
        layout.addWidget(self.status_label, 0, 3)
        layout.addWidget(self.battery_status_label, 1, 3)
        layout.addWidget(QLabel("Visible samples"), 0, 4)
        layout.addWidget(self.sample_count_spin, 0, 5)
        layout.addWidget(self.frequency_label, 0, 6)
        layout.addWidget(self.bno_checkbox, 1, 0)
        layout.addWidget(self.bmi_checkbox, 1, 1)

        pg.setConfigOptions(antialias=True)
        pg.setConfigOption("background", "w")
        pg.setConfigOption("foreground", "k")
        self.bno_plot = pg.PlotWidget(title="BNO055")
        self.bmi_plot = pg.PlotWidget(
            title="BMI270 - acceleration"
        )
        self.battery_plot = pg.PlotWidget(title="Battery")

        plot_font = QFont()
        plot_font.setPointSize(13)
        title_specs = (
            (self.bno_plot, "BNO055"),
            (self.bmi_plot, "BMI270 - acceleration"),
            (self.battery_plot, "Battery"),
        )
        for plot, title in title_specs:
            plot.getPlotItem().setTitle(
                title,
                size="13pt",
            )
            plot.getAxis("bottom").setTickFont(plot_font)
            plot.getAxis("left").setTickFont(plot_font)
            plot.getAxis("bottom").setStyle(
                tickTextOffset=10
            )
            plot.getAxis("left").setStyle(
                tickTextOffset=10
            )

        self.bno_plot.showGrid(x=True, y=True, alpha=0.25)
        self.bmi_plot.showGrid(x=True, y=True, alpha=0.25)
        self.battery_plot.showGrid(x=True, y=True, alpha=0.25)
        bno_legend_item = self.bno_plot.getPlotItem()
        bmi_legend_item = self.bmi_plot.getPlotItem()
        bno_legend_item.addLegend()
        bmi_legend_item.addLegend()
        bno_legend_item.legend.setLabelTextSize("13pt")
        bmi_legend_item.legend.setLabelTextSize("13pt")
        self.battery_plot.setYRange(0, 100)
        self.bno_plot.setYRange(-360, 360)
        self.bmi_plot.setYRange(-4, 4)
        self.bno_plot.setLabel("left", "Value", size="13pt")
        self.bmi_plot.setLabel("left", "Acceleration", units="g", size="13pt")
        self.battery_plot.setLabel("left", "Charge", units="%", size="13pt")
        self.bno_plot.setLabel("bottom", "Samples", size="13pt")
        self.bmi_plot.setLabel("bottom", "Samples", size="13pt")
        self.battery_plot.setLabel("bottom", "Samples", size="13pt")

        layout.addWidget(self.bno_plot, 2, 0, 1, 11)
        layout.addWidget(self.bmi_plot, 3, 0, 1, 11)
        layout.addWidget(self.battery_plot, 4, 0, 1, 11)

        self.bno_curves = {}
        self.bmi_curves = {}
        self.battery_curve = self.battery_plot.plot(
            pen=pg.mkPen("#2ecc71", width=4),
            name="Battery",
        )

        self.scan_button.clicked.connect(self.scan_devices)
        self.connect_button.clicked.connect(self.toggle_connection)
        self.sample_count_spin.valueChanged.connect(
            self.set_history_size
        )
        self.bno_checkbox.toggled.connect(
            self.update_active_sensors
        )
        self.bmi_checkbox.toggled.connect(
            self.update_active_sensors
        )
        self.scan_devices()

    def update_active_sensors(self):
        self.enable_bno055 = self.bno_checkbox.isChecked()
        self.enable_bmi270 = self.bmi_checkbox.isChecked()

    def set_history_size(self, sample_count):
        self.history_size = sample_count

        old_bno_history = {
            key: list(values)[-sample_count:]
            for key, values in self.bno_history.items()
        }
        old_bmi_history = {
            key: list(values)[-sample_count:]
            for key, values in self.bmi_history.items()
        }

        self.bno_history = collections.defaultdict(
            lambda: collections.deque(maxlen=sample_count)
        )
        self.bmi_history = collections.defaultdict(
            lambda: collections.deque(maxlen=sample_count)
        )
        for key, values in old_bno_history.items():
            self.bno_history[key].extend(values)
        for key, values in old_bmi_history.items():
            self.bmi_history[key].extend(values)

        old_battery = list(self.battery_history)[-sample_count:]
        self.battery_history = collections.deque(
            old_battery,
            maxlen=sample_count,
        )

        self.update_bno_plot()
        self.update_bmi_plot()
        self.update_battery_plot()

    def scan_devices(self):
        self.scan_worker = ScanWorker()
        self.scan_worker.status_changed.connect(
            self.status_label.setText
        )
        self.scan_worker.devices_found.connect(
            self.populate_devices
        )
        self.scan_worker.start()

    def populate_devices(self, devices):
        self.device_combo.clear()
        for address, name in devices:
            self.device_combo.addItem(
                f"{name} ({address})",
                address,
            )
        if devices:
            self.status_label.setText(
                f"Found {len(devices)} device(s)"
            )
        else:
            self.status_label.setText("No sensor found")

    def toggle_connection(self):
        if self.bluetooth_worker is not None:
            self.bluetooth_worker.stop()
            self.bluetooth_worker = None
            self.connect_button.setText("Connect")
            self.status_label.setText("Disconnected")
            self.bno_checkbox.setEnabled(True)
            self.bmi_checkbox.setEnabled(True)
            return

        address = self.device_combo.currentData()
        if not address:
            self.status_label.setText("Select a device")
            return

        sensor_mask = 0
        if self.enable_bno055:
            sensor_mask |= 1 << 0
        if self.enable_bmi270:
            sensor_mask |= 1 << 1
        if sensor_mask == 0:
            self.status_label.setText(
                "Select at least one motion sensor"
            )
            return

        self.bluetooth_worker = BluetoothWorker(
            address,
            sensor_mask,
        )
        self.last_device_timestamp_ms = None
        self.unwrapped_device_timestamp_ms = 0
        self.bno_checkbox.setEnabled(False)
        self.bmi_checkbox.setEnabled(False)
        self.bluetooth_worker.status_changed.connect(
            self.status_label.setText
        )
        self.bluetooth_worker.battery_level_received.connect(
            self.receive_battery_level
        )
        self.bluetooth_worker.data_received.connect(
            self.process_message
        )
        self.bluetooth_worker.disconnected.connect(
            self.on_disconnected
        )
        self.bluetooth_worker.start()
        self.connect_button.setText("Disconnect")

    def on_disconnected(self):
        if self.bluetooth_worker is not None:
            self.bluetooth_worker = None
            self.connect_button.setText("Connect")
            self.bno_checkbox.setEnabled(True)
            self.bmi_checkbox.setEnabled(True)

    def process_message(self, message):
        if isinstance(message, bytes):
            parsed_sample = parse_binary_sample(message)
            if parsed_sample is None:
                return

            sensor_mask, timestamp, sample = parsed_sample
            if sensor_mask & (1 << 0):
                for key in ("ox", "oy", "oz"):
                    if key in sample:
                        self.bno_history[key].append(sample[key])
            if sensor_mask & (1 << 1):
                for key in ("ax", "ay", "az"):
                    if key in sample:
                        self.bmi_history[key].append(sample[key])
            self.record_sample_timestamp(timestamp)
            return

        parsed = parse_sensor_message(message)
        if parsed is None:
            return

        sensor, values = parsed
        if sensor == "BNO" and "status" not in values:
            self.record_sample_timestamp()
            for key, value in values.items():
                if isinstance(value, float):
                    self.bno_history[key].append(value)

        if sensor == "BMI" and "status" not in values:
            if not self.bno_history:
                self.record_sample_timestamp()
            for key, value in values.items():
                if isinstance(value, float):
                    self.bmi_history[key].append(value)

        if sensor == "BATTERY" and "status" not in values:
            if not self.bno_history and not self.bmi_history:
                self.record_sample_timestamp()
            soc = values.get("soc")
            if isinstance(soc, float):
                self.battery_history.append(soc)

    def record_sample_timestamp(self, device_timestamp_ms=None):
        received_at = time.monotonic()
        if device_timestamp_ms is None:
            sample_time = received_at
        else:
            if self.last_device_timestamp_ms is None:
                self.unwrapped_device_timestamp_ms = device_timestamp_ms
            else:
                self.unwrapped_device_timestamp_ms += (
                    device_timestamp_ms - self.last_device_timestamp_ms
                ) & 0xFFFFFFFF
            self.last_device_timestamp_ms = device_timestamp_ms
            sample_time = self.unwrapped_device_timestamp_ms / 1000.0

        self.sample_timestamps.append((received_at, sample_time))

    def receive_battery_level(self, level):
        self.battery_history.append(float(level))
        self.battery_status_label.setText(
            f"Battery: {level}%"
        )

    def update_all_plots(self):
        self.update_bno_plot()
        self.update_bmi_plot()
        self.update_battery_plot()

    def update_sampling_frequency(self):
        now = time.monotonic()
        while (
            self.sample_timestamps
            and now - self.sample_timestamps[0][0] > 2.0
        ):
            self.sample_timestamps.popleft()

        if len(self.sample_timestamps) < 2:
            self.frequency_label.setText(
                "Estimated sampling rate: -- Hz"
            )
            return

        elapsed = (
            self.sample_timestamps[-1][1]
            - self.sample_timestamps[0][1]
        )
        if elapsed <= 0:
            frequency = 0
        else:
            frequency = (
                (len(self.sample_timestamps) - 1) / elapsed
            )
        self.frequency_label.setText(
            f"Estimated sampling rate: {frequency:.1f} Hz"
        )

    def update_bno_plot(self):
        for key, values in self.bno_history.items():
            if key not in self.bno_curves:
                color = pg.intColor(
                    len(self.bno_curves),
                    hues=16,
                )
                self.bno_curves[key] = self.bno_plot.plot(
                    pen=pg.mkPen(color, width=3),
                    name=key,
                )
            self.bno_curves[key].setData(list(values))

    def update_bmi_plot(self):
        colors = {
            "ax": "#3498db",
            "ay": "#e67e22",
            "az": "#2ecc71",
        }
        labels = {"ax": "X", "ay": "Y", "az": "Z"}
        for key, values in self.bmi_history.items():
            if key not in self.bmi_curves:
                self.bmi_curves[key] = self.bmi_plot.plot(
                    pen=pg.mkPen(
                        colors.get(key, "#ffffff"),
                        width=4,
                    ),
                    name=labels.get(key, key),
                )
            self.bmi_curves[key].setData(list(values))

    def update_battery_plot(self):
        self.battery_curve.setData(
            list(self.battery_history)
        )


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setFont(QFont("Segoe UI", 12))
    palette = QPalette()
    palette.setColor(QPalette.Window, QColor("#f5f6f8"))
    palette.setColor(QPalette.WindowText, QColor("#20242a"))
    palette.setColor(QPalette.Base, QColor("#ffffff"))
    palette.setColor(QPalette.AlternateBase, QColor("#eef1f4"))
    palette.setColor(QPalette.ToolTipBase, QColor("#ffffff"))
    palette.setColor(QPalette.ToolTipText, QColor("#20242a"))
    palette.setColor(QPalette.Text, QColor("#20242a"))
    palette.setColor(QPalette.Button, QColor("#ffffff"))
    palette.setColor(QPalette.ButtonText, QColor("#20242a"))
    palette.setColor(QPalette.Highlight, QColor("#4a90e2"))
    palette.setColor(QPalette.HighlightedText, QColor("#ffffff"))
    app.setPalette(palette)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
