"""One BLE-to-REST controller process for one MotionWatch device."""

from __future__ import annotations

import argparse
import asyncio
from collections import deque
from datetime import datetime, timezone
import json
import signal
import sys
import time
import traceback
from typing import Any
from urllib.parse import urlsplit

try:
    from bleak import BleakClient, BleakScanner
except ImportError as exc:  # Keep a useful message in the parent process log.
    BleakClient = None  # type: ignore[assignment,misc]
    BleakScanner = None  # type: ignore[assignment,misc]
    BLEAK_IMPORT_ERROR = exc
else:
    BLEAK_IMPORT_ERROR = None


NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
BATTERY_SERVICE_UUID = "0000180f-0000-1000-8000-00805f9b34fb"
BATTERY_LEVEL_UUID = "00002a19-0000-1000-8000-00805f9b34fb"
FRAME_MAGIC = b"\xA5\x5A"
VALID_SENSOR_MASK = 0x03
MAX_HTTP_BODY = 64 * 1024
MAX_POP_COUNT = 10_000

SENSOR_SELECTION_ACKS = (
    ("BNO055 enabled", "BNO055 disabled", 0x01),
    ("BMI270 enabled", "BMI270 disabled", 0x02),
)


def emit_event(event: str, **fields: Any) -> None:
    """Write one machine-readable line for a parent process to consume."""
    print(json.dumps({"event": event, "time": utc_now(), **fields}, separators=(",", ":")), flush=True)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _scaled_value(raw: int, scale: float) -> float | None:
    # The firmware uses 0x7fff to mark a sensor read that failed.
    if raw == 0x7FFF:
        return None
    return raw / scale


def decode_frame(frame: bytes, device_id: str, sequence: int) -> dict[str, Any]:
    """Decode one complete firmware frame (little endian, A5 5A header)."""
    if len(frame) < 7 or frame[:2] != FRAME_MAGIC:
        raise ValueError("Invalid frame header")

    sensor_mask = frame[2]
    if sensor_mask & ~VALID_SENSOR_MASK:
        raise ValueError(f"Unsupported sensor mask 0x{sensor_mask:02x}")

    expected_length = 7 + 6 * sensor_mask.bit_count()
    if len(frame) != expected_length:
        raise ValueError("Frame length does not match sensor mask")

    device_timestamp_ms = int.from_bytes(frame[3:7], "little", signed=False)
    offset = 7
    block: dict[str, Any] = {
        "device_id": device_id,
        "sequence": sequence,
        "received_at": utc_now(),
        "device_timestamp_ms": device_timestamp_ms,
        "sensor_mask": sensor_mask,
    }

    if sensor_mask & 0x01:
        raw = [int.from_bytes(frame[offset + i:offset + i + 2], "little", signed=True)
               for i in (0, 2, 4)]
        offset += 6
        block["bno055"] = {
            "orientation_deg": [_scaled_value(value, 10.0) for value in raw]
        }

    if sensor_mask & 0x02:
        raw = [int.from_bytes(frame[offset + i:offset + i + 2], "little", signed=True)
               for i in (0, 2, 4)]
        block["bmi270"] = {
            "acceleration_g": [_scaled_value(value, 1000.0) for value in raw]
        }

    return block


def parse_sensor_selection_ack(payload: bytes) -> set[str]:
    """Return the sensor-selection confirmations present in a UART notification."""
    text = payload.decode("ascii", errors="ignore")
    return {
        phrase
        for enabled, disabled, _bit in SENSOR_SELECTION_ACKS
        for phrase in (enabled, disabled)
        if phrase in text
    }


def expected_sensor_selection_acks(sensor_mask: int) -> set[str]:
    if sensor_mask not in (1, 2, 3):
        raise ValueError("sensor_mask must be 1 (BNO), 2 (BMI), or 3 (both)")
    return {
        (enabled if sensor_mask & bit else disabled)
        for enabled, disabled, bit in SENSOR_SELECTION_ACKS
    }


class FrameParser:
    """Reassemble fragmented/coalesced Nordic UART notifications."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.bytes_discarded = 0
        self.invalid_masks = 0

    def reset(self) -> None:
        self._buffer.clear()

    def feed(self, data: bytes, device_id: str, first_sequence: int) -> list[dict[str, Any]]:
        self._buffer.extend(data)
        blocks: list[dict[str, Any]] = []

        while True:
            start = self._buffer.find(FRAME_MAGIC)
            if start < 0:
                # Keep a trailing 0xA5 in case the magic header is split.
                keep = 1 if self._buffer.endswith(FRAME_MAGIC[:1]) else 0
                self.bytes_discarded += len(self._buffer) - keep
                if keep:
                    self._buffer[:] = self._buffer[-1:]
                else:
                    self._buffer.clear()
                break

            if start:
                self.bytes_discarded += start
                del self._buffer[:start]

            if len(self._buffer) < 3:
                break

            sensor_mask = self._buffer[2]
            if sensor_mask & ~VALID_SENSOR_MASK:
                self.invalid_masks += 1
                self.bytes_discarded += 1
                del self._buffer[0]
                continue

            frame_length = 7 + 6 * sensor_mask.bit_count()
            if len(self._buffer) < frame_length:
                break

            frame = bytes(self._buffer[:frame_length])
            del self._buffer[:frame_length]
            blocks.append(decode_frame(frame, device_id, first_sequence + len(blocks)))

        # A corrupt stream must not let an incomplete packet grow forever.
        if len(self._buffer) > 4096:
            self._buffer[:] = self._buffer[-1:]
        return blocks


class WatchController:
    def __init__(
        self,
        address: str,
        sensor_mask: int,
        device_id: str,
        queue_capacity: int,
        scan_timeout: float,
        reconnect_min: float,
        reconnect_max: float,
    ) -> None:
        self.address = address
        self.sensor_mask = sensor_mask
        self.device_id = device_id
        self.queue_capacity = queue_capacity
        self.scan_timeout = scan_timeout
        self.reconnect_min = reconnect_min
        self.reconnect_max = reconnect_max

        self.blocks: deque[dict[str, Any]] = deque()
        self.queue_dropped = 0
        self.frames_received = 0
        self.device_frames_received = 0
        self.bno055_frames_received = 0
        self.bmi270_frames_received = 0
        self.sensor_mask_mismatches = 0
        self.last_device_sensor_mask: int | None = None
        self.preselection_frames_discarded = 0
        self._selection_confirmed = False
        self._selection_acknowledgements: set[str] = set()
        self._selection_ack_event = asyncio.Event()
        self._measurement_active = True
        self._measurement_stop_pending = False
        self._measurement_stop_ack_event = asyncio.Event()
        self.connection_attempts = 0
        self.status = "starting"
        self.stage = "startup"
        self.last_error: str | None = None
        self.last_received_at: str | None = None
        self.battery_percent: int | None = None
        self.notifications_received = 0
        self.notification_bytes = 0
        self._last_stats_time = 0.0
        self._parser = FrameParser()
        self._stop_event = asyncio.Event()
        self._server: asyncio.AbstractServer | None = None
        self.api_host = "127.0.0.1"
        self.api_port = 0
        self._ble_client: Any | None = None
        self._ble_rx_char: Any | None = None
        self._gatt_lock = asyncio.Lock()

    @property
    def connected(self) -> bool:
        return self.status == "connected"

    def health(self) -> dict[str, Any]:
        return {
            "device_id": self.device_id,
            "address": self.address,
            "sensor_mask": self.sensor_mask,
            "status": self.status,
            "stage": self.stage,
            "connected": self.connected,
            "measurement_active": self.connected and self._measurement_active,
            "api_host": self.api_host,
            "api_port": self.api_port,
            "queue_size": len(self.blocks),
            "queue_capacity": self.queue_capacity,
            "queue_dropped": self.queue_dropped,
            "frames_received": self.frames_received,
            "device_frames_received": self.device_frames_received,
            "sensor_frames_received": {
                "bno055": self.bno055_frames_received,
                "bmi270": self.bmi270_frames_received,
            },
            "sensor_mask_mismatches": self.sensor_mask_mismatches,
            "last_device_sensor_mask": self.last_device_sensor_mask,
            "preselection_frames_discarded": self.preselection_frames_discarded,
            "notifications_received": self.notifications_received,
            "notification_bytes": self.notification_bytes,
            "parser_bytes_discarded": self._parser.bytes_discarded,
            "parser_invalid_masks": self._parser.invalid_masks,
            "connection_attempts": self.connection_attempts,
            "last_received_at": self.last_received_at,
            "battery_percent": self.battery_percent,
            "last_error": self.last_error,
        }

    def _set_status(self, status: str, error: str | None = None) -> None:
        self.status = status
        self.stage = status
        if error is not None:
            self.last_error = error
        emit_event(
            "status",
            status=status,
            address=self.address,
            device_id=self.device_id,
            error=error,
        )

    def _set_stage(self, stage: str, **details: Any) -> None:
        self.stage = stage
        emit_event("ble_stage", stage=stage, address=self.address, **details)

    def _on_notification(self, _sender: Any, payload: bytearray) -> None:
        self.notifications_received += 1
        self.notification_bytes += len(payload)
        text = bytes(payload).decode("ascii", errors="ignore")
        if "Measurement stopped; waiting for sensor selection" in text:
            self._measurement_active = False
            self._measurement_stop_pending = False
            self._selection_confirmed = False
            self._measurement_stop_ack_event.set()
            self._set_stage("waiting_sensor_selection")
            emit_event("measurement_stopped", address=self.address, device_id=self.device_id)
            return

        acknowledgements = parse_sensor_selection_ack(bytes(payload))
        if acknowledgements:
            self._selection_acknowledgements.update(acknowledgements)
            if expected_sensor_selection_acks(self.sensor_mask).issubset(
                self._selection_acknowledgements
            ):
                self._selection_confirmed = True
            self._selection_ack_event.set()
        if not self._measurement_active or self._measurement_stop_pending:
            return
        if self.notifications_received == 1:
            emit_event(
                "first_notification",
                address=self.address,
                payload_length=len(payload),
                payload_hex=bytes(payload[:64]).hex(),
            )
        try:
            new_blocks = self._parser.feed(
                bytes(payload), self.device_id, self.device_frames_received + 1
            )
        except Exception as exc:
            self.last_error = f"Frame parse error: {exc}"
            emit_event("warning", message=self.last_error)
            self._parser.reset()
            return

        for block in new_blocks:
            if not self._selection_confirmed:
                self.preselection_frames_discarded += 1
                continue
            self.device_frames_received += 1
            device_mask = int(block["sensor_mask"])
            self.last_device_sensor_mask = device_mask
            if device_mask & 0x01:
                self.bno055_frames_received += 1
            if device_mask & 0x02:
                self.bmi270_frames_received += 1
            if device_mask != self.sensor_mask:
                self.sensor_mask_mismatches += 1
                if self.sensor_mask_mismatches == 1:
                    emit_event(
                        "sensor_mask_mismatch",
                        address=self.address,
                        requested_mask=self.sensor_mask,
                        device_mask=device_mask,
                        message="The watch is sending data for a different sensor selection",
                    )

            if len(self.blocks) >= self.queue_capacity:
                self.blocks.popleft()
                self.queue_dropped += 1
            self.blocks.append(block)
            self.frames_received += 1
            self.last_received_at = block["received_at"]

    async def _send_sensor_mask(self, client: Any, rx_char: Any, sensor_mask: int) -> bool:
        self._selection_confirmed = False
        self._selection_acknowledgements.clear()
        self._selection_ack_event.clear()
        self._parser.reset()
        self._set_stage("sensor_mask_write", sensor_mask=sensor_mask, characteristic=NUS_RX_UUID)
        async with self._gatt_lock:
            if not client.is_connected:
                raise ConnectionError("BLE connection ended before sensor selection was sent")
            await client.write_gatt_char(
                rx_char,
                str(sensor_mask).encode("ascii"),
                response="write" in rx_char.properties,
            )
        emit_event("sensor_mask_sent", address=self.address, sensor_mask=sensor_mask)

        expected_acknowledgements = expected_sensor_selection_acks(sensor_mask)
        ack_deadline = time.monotonic() + 3.0
        while not expected_acknowledgements.issubset(self._selection_acknowledgements):
            remaining = ack_deadline - time.monotonic()
            if remaining <= 0:
                break
            self._selection_ack_event.clear()
            if expected_acknowledgements.issubset(self._selection_acknowledgements):
                break
            try:
                await asyncio.wait_for(self._selection_ack_event.wait(), timeout=remaining)
            except asyncio.TimeoutError:
                break

        confirmed = expected_acknowledgements.issubset(self._selection_acknowledgements)
        if confirmed:
            emit_event(
                "sensor_mask_confirmed",
                address=self.address,
                sensor_mask=sensor_mask,
                acknowledgements=sorted(self._selection_acknowledgements),
            )
        else:
            emit_event(
                "sensor_mask_unconfirmed",
                address=self.address,
                sensor_mask=sensor_mask,
                acknowledgements=sorted(self._selection_acknowledgements),
                message="Firmware did not confirm both sensor enable states",
            )
        return confirmed

    async def run_ble(self) -> None:
        if BLEAK_IMPORT_ERROR is not None:
            self._set_status("error", f"Bleak is not installed: {BLEAK_IMPORT_ERROR}")
            return

        delay = self.reconnect_min
        while not self._stop_event.is_set():
            self.connection_attempts += 1
            attempt = self.connection_attempts
            stage = "scan"
            self._set_stage(stage, attempt=attempt, timeout_seconds=self.scan_timeout)
            self._set_status("scanning")
            try:
                device = await BleakScanner.find_device_by_address(
                    self.address, timeout=self.scan_timeout
                )
                if device is None:
                    raise ConnectionError(
                        f"BLE device {self.address} was not found during scan"
                    )

                emit_event(
                    "device_found",
                    address=self.address,
                    device_address=getattr(device, "address", None),
                    device_name=getattr(device, "name", None),
                )
                stage = "connect"
                self._set_stage(stage, attempt=attempt)
                self._set_status("connecting")
                disconnected = asyncio.Event()

                def on_disconnect(_client: Any) -> None:
                    disconnected.set()
                    if self._ble_client is _client:
                        self._ble_client = None
                        self._ble_rx_char = None
                    emit_event("ble_disconnected", address=self.address, attempt=attempt)

                client_options: dict[str, Any] = {
                    "disconnected_callback": on_disconnect
                }
                if sys.platform == "win32":
                    client_options["winrt"] = {"use_cached_services": False}

                async with BleakClient(device, **client_options) as client:
                    if not client.is_connected:
                        raise ConnectionError("BLE connection did not complete")

                    emit_event(
                        "ble_connected",
                        address=self.address,
                        backend=type(client).__name__,
                        mtu_size=getattr(client, "mtu_size", None),
                    )
                    stage = "service_discovery"
                    self._set_stage(stage, attempt=attempt)
                    service = client.services.get_service(NUS_SERVICE_UUID)
                    if service is None:
                        raise RuntimeError("Nordic UART service is missing")

                    tx_char = next(
                        (c for c in service.characteristics
                         if c.uuid.lower() == NUS_TX_UUID),
                        None,
                    )
                    rx_char = next(
                        (c for c in service.characteristics
                         if c.uuid.lower() == NUS_RX_UUID),
                        None,
                    )
                    if tx_char is None or "notify" not in tx_char.properties:
                        raise RuntimeError("Nordic UART TX notify is unavailable")
                    if rx_char is None or not (
                        "write" in rx_char.properties
                        or "write-without-response" in rx_char.properties
                    ):
                        raise RuntimeError("Nordic UART RX write is unavailable")
                    self._ble_client = client
                    self._ble_rx_char = rx_char

                    self._parser.reset()
                    stage = "start_notify"
                    self._set_stage(stage, characteristic=NUS_TX_UUID)
                    await client.start_notify(tx_char, self._on_notification)
                    if self._measurement_active:
                        await self._send_sensor_mask(client, rx_char, self.sensor_mask)
                    else:
                        self._selection_confirmed = False
                        self._set_stage("waiting_sensor_selection")
                        emit_event("waiting_sensor_selection", address=self.address)

                    self.last_error = None
                    self._set_status("connected")
                    stage = "stream" if self._measurement_active else "waiting_sensor_selection"
                    self._set_stage(stage, attempt=attempt)
                    delay = self.reconnect_min
                    battery_char = self._find_battery_characteristic(client)
                    emit_event(
                        "battery_characteristic",
                        address=self.address,
                        available=battery_char is not None,
                    )
                    next_battery_read = 0.0
                    next_stats = time.monotonic() + 5.0

                    while client.is_connected and not self._stop_event.is_set():
                        now = time.monotonic()
                        if battery_char is not None and now >= next_battery_read:
                            next_battery_read = now + 2.0
                            try:
                                async with self._gatt_lock:
                                    battery = await client.read_gatt_char(battery_char)
                                if battery and battery[0] <= 100:
                                    self.battery_percent = int(battery[0])
                            except Exception as exc:
                                self.last_error = f"Battery read failed: {exc}"
                                emit_event(
                                    "battery_read_error",
                                    address=self.address,
                                    error_type=type(exc).__name__,
                                    error=str(exc),
                                    traceback=traceback.format_exc(),
                                )

                        if now >= next_stats:
                            next_stats = now + 5.0
                            emit_event(
                                "stream_stats",
                                address=self.address,
                                status=self.status,
                                notifications=self.notifications_received,
                                notification_bytes=self.notification_bytes,
                                frames=self.frames_received,
                                bno055_frames=self.bno055_frames_received,
                                bmi270_frames=self.bmi270_frames_received,
                                queue_size=len(self.blocks),
                                queue_capacity=self.queue_capacity,
                                queue_dropped=self.queue_dropped,
                                parser_buffered_bytes=len(self._parser._buffer),
                                parser_bytes_discarded=self._parser.bytes_discarded,
                                parser_invalid_masks=self._parser.invalid_masks,
                            )

                        if disconnected.is_set():
                            break
                        try:
                            await asyncio.wait_for(self._stop_event.wait(), timeout=0.25)
                        except asyncio.TimeoutError:
                            pass

                if not self._stop_event.is_set():
                    raise ConnectionError("BLE device disconnected")

            except asyncio.CancelledError:
                self._ble_client = None
                self._ble_rx_char = None
                raise
            except Exception as exc:
                self._ble_client = None
                self._ble_rx_char = None
                if not self._stop_event.is_set():
                    error_text = f"{type(exc).__name__}: {exc}"
                    self.last_error = error_text
                    self._set_status("reconnecting", error_text)
                    emit_event(
                        "ble_error",
                        address=self.address,
                        attempt=attempt,
                        stage=stage,
                        error_type=type(exc).__name__,
                        error=str(exc),
                        error_repr=repr(exc),
                        traceback=traceback.format_exc(),
                        retry_in_seconds=delay,
                    )

            if not self._stop_event.is_set():
                self._set_stage("reconnect_wait", retry_in_seconds=delay, attempt=attempt)
                try:
                    await asyncio.wait_for(self._stop_event.wait(), timeout=delay)
                except asyncio.TimeoutError:
                    pass
                delay = min(delay * 2.0, self.reconnect_max)

        self._set_status("stopped")

    @staticmethod
    def _find_battery_characteristic(client: Any) -> str | None:
        try:
            service = client.services.get_service(BATTERY_SERVICE_UUID)
            if service is None:
                return None
            characteristic = next(
                (c for c in service.characteristics
                 if c.uuid.lower() == BATTERY_LEVEL_UUID),
                None,
            )
            return characteristic.uuid if characteristic is not None else None
        except Exception:
            return None

    def pop_blocks(self, count: int) -> list[dict[str, Any]]:
        amount = min(count, len(self.blocks))
        return [self.blocks.popleft() for _ in range(amount)]

    async def stop_measurement(self) -> dict[str, Any]:
        client = self._ble_client
        rx_char = self._ble_rx_char
        if not self.connected or client is None or rx_char is None or not client.is_connected:
            raise RuntimeError("The watch must be BLE-connected before measurement can be stopped")
        if not self._measurement_active:
            return {"device_id": self.device_id, "measurement_stopped": True, "already_stopped": True}
        if self._measurement_stop_pending:
            raise RuntimeError("A measurement stop command is already in progress")

        self._measurement_stop_pending = True
        self._measurement_stop_ack_event.clear()
        write_sent = False
        try:
            async with self._gatt_lock:
                if client is not self._ble_client or not client.is_connected:
                    raise RuntimeError("The BLE connection ended before the stop command was sent")
                await client.write_gatt_char(
                    rx_char,
                    b"S",
                    response="write" in rx_char.properties,
                )
            write_sent = True
            self._measurement_active = False
            self._selection_confirmed = False
            try:
                await asyncio.wait_for(self._measurement_stop_ack_event.wait(), timeout=3.0)
            except asyncio.TimeoutError:
                self._measurement_stop_pending = False
                self._set_stage("waiting_sensor_selection")
                emit_event("measurement_stop_unconfirmed", address=self.address)
                return {
                    "device_id": self.device_id,
                    "measurement_stopped": True,
                    "already_stopped": False,
                    "confirmed": False,
                }
        except Exception:
            self._measurement_stop_pending = False
            if not write_sent:
                self._measurement_active = True
            raise

        return {
            "device_id": self.device_id,
            "measurement_stopped": True,
            "already_stopped": False,
            "confirmed": True,
        }

    async def select_sensors(self, sensor_mask: int) -> dict[str, Any]:
        if isinstance(sensor_mask, bool) or sensor_mask not in (1, 2, 3):
            raise ValueError("sensor_mask must be 1 (BNO), 2 (BMI), or 3 (both)")
        client = self._ble_client
        rx_char = self._ble_rx_char
        if not self.connected or client is None or rx_char is None or not client.is_connected:
            raise RuntimeError("The watch must be BLE-connected before sensors can be selected")
        if self._measurement_stop_pending:
            raise RuntimeError("The measurement stop command is still in progress")

        previous_mask = self.sensor_mask
        previous_active = self._measurement_active
        self.sensor_mask = sensor_mask
        self._measurement_active = True
        try:
            confirmed = await self._send_sensor_mask(client, rx_char, sensor_mask)
        except Exception:
            self.sensor_mask = previous_mask
            self._measurement_active = previous_active
            raise

        self._set_stage("stream")
        return {
            "device_id": self.device_id,
            "sensor_mask": sensor_mask,
            "measurement_active": True,
            "confirmed": confirmed,
        }

    async def handle_http(self, reader: asyncio.StreamReader,
                          writer: asyncio.StreamWriter) -> None:
        status_code = 200
        response: dict[str, Any]
        try:
            request_line = await asyncio.wait_for(reader.readline(), timeout=5.0)
            if not request_line or len(request_line) > 8192:
                raise ValueError("Invalid request line")
            parts = request_line.decode("ascii", errors="strict").strip().split()
            if len(parts) != 3:
                raise ValueError("Malformed HTTP request line")
            method, target, _version = parts

            headers: dict[str, str] = {}
            while True:
                line = await asyncio.wait_for(reader.readline(), timeout=5.0)
                if not line:
                    raise ValueError("Incomplete HTTP headers")
                if line in (b"\r\n", b"\n"):
                    break
                if len(line) > 8192 or b":" not in line:
                    raise ValueError("Malformed HTTP header")
                name, value = line.decode("latin-1").split(":", 1)
                headers[name.strip().lower()] = value.strip()

            try:
                content_length = int(headers.get("content-length", "0"))
            except ValueError as exc:
                raise ValueError("Invalid Content-Length") from exc
            if content_length < 0:
                raise ValueError("Invalid Content-Length")
            if content_length > MAX_HTTP_BODY:
                status_code = 413
                raise ValueError("Request body is too large")
            body = await reader.readexactly(content_length) if content_length else b""

            path = urlsplit(target).path
            if method == "GET" and path == "/":
                response = {
                    "service": "MotionWatch controller",
                    "endpoints": {
                        "GET /health": "Controller and BLE state",
                        "GET /queue": "Current queued block count",
                        "POST /pop": "Remove up to count blocks; JSON body: {count: n}",
                        "POST /stop-measurement": "Stop sampling and wait for a new sensor selection",
                        "POST /select-sensors": "Select sensors and resume sampling; JSON body: {sensor_mask: 1|2|3}",
                        "POST /shutdown": "Stop this controller process",
                    },
                }
            elif method == "GET" and path == "/health":
                response = self.health()
            elif method == "GET" and path == "/queue":
                response = {
                    "device_id": self.device_id,
                    "queue_size": len(self.blocks),
                    "queue_capacity": self.queue_capacity,
                    "queue_dropped": self.queue_dropped,
                    "connected": self.connected,
                }
            elif method == "POST" and path == "/pop":
                try:
                    request_data = json.loads(body.decode("utf-8")) if body else {}
                except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                    status_code = 400
                    raise ValueError("Body must be a JSON object") from exc
                if not isinstance(request_data, dict):
                    status_code = 400
                    raise ValueError("Body must be a JSON object")
                count = request_data.get("count", 1)
                if isinstance(count, bool) or not isinstance(count, int):
                    status_code = 400
                    raise ValueError("count must be an integer")
                if count < 0 or count > MAX_POP_COUNT:
                    status_code = 400
                    raise ValueError(f"count must be between 0 and {MAX_POP_COUNT}")
                blocks = self.pop_blocks(count)
                response = {
                    "device_id": self.device_id,
                    "requested": count,
                    "popped": len(blocks),
                    "queue_size": len(self.blocks),
                    "blocks": blocks,
                }
            elif method == "POST" and path == "/stop-measurement":
                try:
                    response = await self.stop_measurement()
                except RuntimeError as exc:
                    status_code = 409
                    response = {"error": str(exc)}
            elif method == "POST" and path == "/select-sensors":
                try:
                    request_data = json.loads(body.decode("utf-8")) if body else {}
                except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                    status_code = 400
                    raise ValueError("Body must be a JSON object") from exc
                if not isinstance(request_data, dict):
                    status_code = 400
                    raise ValueError("Body must be a JSON object")
                try:
                    response = await self.select_sensors(request_data.get("sensor_mask"))
                except RuntimeError as exc:
                    status_code = 409
                    response = {"error": str(exc)}
            elif method == "POST" and path == "/shutdown":
                response = {"stopping": True, "device_id": self.device_id}
                self._stop_event.set()
            else:
                status_code = 404
                response = {"error": "Not found"}

        except ValueError as exc:
            if status_code < 400:
                status_code = 400
            response = {"error": str(exc)}
        except asyncio.TimeoutError:
            status_code = 408
            response = {"error": "Request timed out"}
        except asyncio.IncompleteReadError:
            status_code = 400
            response = {"error": "Incomplete request body"}
        except Exception as exc:
            status_code = 500
            response = {"error": str(exc)}

        await self._write_http_response(writer, status_code, response)

    @staticmethod
    async def _write_http_response(writer: asyncio.StreamWriter, status_code: int,
                                   payload: dict[str, Any]) -> None:
        phrases = {
            200: "OK",
            400: "Bad Request",
            409: "Conflict",
            404: "Not Found",
            408: "Request Timeout",
            413: "Payload Too Large",
            500: "Internal Server Error",
        }
        body = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        header = (
            f"HTTP/1.1 {status_code} {phrases.get(status_code, 'Error')}\r\n"
            "Content-Type: application/json; charset=utf-8\r\n"
            f"Content-Length: {len(body)}\r\n"
            "Connection: close\r\n"
            "Cache-Control: no-store\r\n\r\n"
        ).encode("ascii")
        writer.write(header + body)
        try:
            await writer.drain()
        finally:
            writer.close()
            try:
                await writer.wait_closed()
            except Exception:
                pass

    async def serve(self, host: str, port: int) -> None:
        self.api_host = host
        self._server = await asyncio.start_server(self.handle_http, host, port)
        sockets = self._server.sockets or []
        self.api_port = int(sockets[0].getsockname()[1]) if sockets else port

        ble_task = asyncio.create_task(self.run_ble(), name="ble-reconnect-loop")
        emit_event(
            "ready",
            address=self.address,
            device_id=self.device_id,
            sensor_mask=self.sensor_mask,
            host=self.api_host,
            port=self.api_port,
            api_url=f"http://{self.api_host}:{self.api_port}",
        )

        async with self._server:
            await self._stop_event.wait()
            self._set_status("stopping")
            self._server.close()
            await self._server.wait_closed()
            ble_task.cancel()
            try:
                await ble_task
            except asyncio.CancelledError:
                pass


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--address", required=True, help="BLE MAC address of the watch")
    parser.add_argument("--sensor-mask", type=int, choices=(1, 2, 3), default=3,
                        help="1=BNO055, 2=BMI270, 3=both (default: 3)")
    parser.add_argument("--device-id", help="ID placed into data blocks (default: address)")
    parser.add_argument("--host", default="127.0.0.1", help="REST bind address (default: loopback)")
    parser.add_argument("--port", type=int, default=0,
                        help="REST port; 0 selects a free port (default: 0)")
    parser.add_argument("--queue-capacity", type=int, default=20_000,
                        help="Maximum queued blocks; oldest is dropped when full")
    parser.add_argument("--scan-timeout", type=float, default=8.0,
                        help="Seconds to scan per connection attempt")
    parser.add_argument("--reconnect-min", type=float, default=1.0,
                        help="Initial reconnect delay in seconds")
    parser.add_argument("--reconnect-max", type=float, default=15.0,
                        help="Maximum reconnect delay in seconds")
    args = parser.parse_args()
    if not args.address.strip():
        parser.error("--address cannot be empty")
    if args.port < 0 or args.port > 65535:
        parser.error("--port must be between 0 and 65535")
    if args.queue_capacity < 1:
        parser.error("--queue-capacity must be positive")
    if args.scan_timeout <= 0 or args.reconnect_min <= 0:
        parser.error("timeouts and reconnect delays must be positive")
    if args.reconnect_max < args.reconnect_min:
        parser.error("--reconnect-max must be >= --reconnect-min")
    return args


async def async_main(args: argparse.Namespace) -> None:
    controller = WatchController(
        address=args.address,
        sensor_mask=args.sensor_mask,
        device_id=args.device_id or args.address,
        queue_capacity=args.queue_capacity,
        scan_timeout=args.scan_timeout,
        reconnect_min=args.reconnect_min,
        reconnect_max=args.reconnect_max,
    )
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, controller._stop_event.set)
        except (NotImplementedError, RuntimeError, AttributeError):
            pass
    await controller.serve(args.host, args.port)


def main() -> int:
    args = parse_args()
    try:
        asyncio.run(async_main(args))
    except OSError as exc:
        emit_event("fatal", error=f"Could not start REST server: {exc}")
        return 2
    except KeyboardInterrupt:
        return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
