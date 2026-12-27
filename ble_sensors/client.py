"""Async BLE controller for multiple MotionWatch devices."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
import time
from typing import Any

from bleak import BleakClient, BleakScanner

NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
FRAME_MAGIC = b"\xa5\x5a"
VALID_SENSOR_MASK = 0x03
DEFAULT_SENSOR_ADDRESSES = {
    "sensor1": "DD:27:95:D8:8E:F4",
    "sensor2": "FD:BE:CC:DB:7B:22",
    "sensor3": "FF:3C:21:E3:BB:7E",
}


@dataclass(frozen=True, slots=True)
class MotionSample:
    """One decoded sample from a MotionWatch BLE notification."""

    sensor_id: str
    sequence: int
    device_timestamp_ms: int
    received_at: float
    sensor_mask: int
    bno_orientation_deg: tuple[float | None, float | None, float | None] | None
    bmi_acceleration_g: tuple[float | None, float | None, float | None] | None


def _scaled_triplet(data: bytes, scale: float) -> tuple[float | None, float | None, float | None]:
    values = (int.from_bytes(data[i:i + 2], "little", signed=True) for i in (0, 2, 4))
    return tuple(None if value == 0x7FFF else value / scale for value in values)  # type: ignore[return-value]


class _FrameParser:
    """Reassemble variable-width frames across BLE notification boundaries."""

    def __init__(self) -> None:
        self.buffer = bytearray()

    def feed(self, payload: bytes) -> list[tuple[int, int, bytes, bytes | None]]:
        self.buffer.extend(payload)
        frames: list[tuple[int, int, bytes, bytes | None]] = []
        while True:
            start = self.buffer.find(FRAME_MAGIC)
            if start < 0:
                keep = 1 if self.buffer.endswith(FRAME_MAGIC[:1]) else 0
                self.buffer[:] = self.buffer[-1:] if keep else b""
                return frames
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 3:
                return frames
            mask = self.buffer[2]
            if mask == 0 or mask & ~VALID_SENSOR_MASK:
                del self.buffer[0]
                continue
            frame_length = 7 + 6 * mask.bit_count()
            if len(self.buffer) < frame_length:
                return frames
            frame = bytes(self.buffer[:frame_length])
            del self.buffer[:frame_length]
            timestamp_ms = int.from_bytes(frame[3:7], "little")
            offset = 7
            bno = None
            bmi = None
            if mask & 1:
                bno = frame[offset:offset + 6]
                offset += 6
            if mask & 2:
                bmi = frame[offset:offset + 6]
            frames.append((mask, timestamp_ms, bno, bmi))


class Sensor:
    """One BLE device with its own bounded asyncio sample queue."""

    def __init__(
        self,
        sensor_id: str,
        address: str,
        *,
        sensor_mask: int = 3,
        queue_capacity: int = 100_000,
        scan_timeout: float = 10.0,
        reconnect_delay: float = 0.5,
        frame_timeout: float = 1.0,
        startup_grace: float = 8.0,
    ) -> None:
        if not sensor_id or not sensor_id.strip():
            raise ValueError("sensor_id cannot be empty")
        if not address or not address.strip():
            raise ValueError("address cannot be empty")
        if sensor_mask not in (1, 2, 3):
            raise ValueError("sensor_mask must be 1 (BNO), 2 (BMI), or 3 (both)")
        if queue_capacity <= 0:
            raise ValueError("queue_capacity must be positive")
        self.sensor_id = sensor_id
        self.address = address.strip()
        self.sensor_mask = sensor_mask
        self.queue: asyncio.Queue[MotionSample] = asyncio.Queue(queue_capacity)
        self.queue_dropped = 0
        self.scan_timeout = scan_timeout
        self.reconnect_delay = reconnect_delay
        self.frame_timeout = frame_timeout
        self.startup_grace = startup_grace

        self.connected = False
        self.last_error: str | None = None
        self._client: BleakClient | None = None
        self._rx_uuid: str | None = None
        self._task: asyncio.Task[None] | None = None
        self._running = False
        self._measuring = False
        self._sequence = 0
        self._connected_event = asyncio.Event()
        self._disconnect_event = asyncio.Event()
        self._parser = _FrameParser()
        self._connected_at = 0.0
        self._last_frame_at = 0.0
        self._received_first_frame = False

    @property
    def measuring(self) -> bool:
        """Whether this sensor is currently configured to stream samples."""
        return self._measuring

    async def start(self) -> None:
        """Connect and measure; automatically reconnect after BLE loss."""
        self._measuring = True
        if self._task is not None and not self._task.done():
            if self.connected:
                await self._send_command(str(self.sensor_mask).encode("ascii"))
            return
        self._running = True
        self._task = asyncio.create_task(self._connection_loop(), name=f"ble-{self.sensor_id}")
        try:
            await asyncio.wait_for(self._connected_event.wait(), timeout=self.scan_timeout + 5.0)
        except asyncio.TimeoutError:
            # The background task keeps scanning and reconnecting.
            return

    async def stop(self) -> None:
        """Stop motion sampling while keeping the BLE connection open."""
        self._measuring = False
        if self.connected:
            try:
                await self._send_command(b"S")
            except Exception as exc:
                self.last_error = f"{type(exc).__name__}: {exc}"

    async def close(self) -> None:
        """Stop the reconnect task and disconnect this device."""
        self._running = False
        self._measuring = False
        task = self._task
        if task is not None:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
        self._task = None
        await self._disconnect_client()

    async def _send_command(self, command: bytes) -> None:
        client = self._client
        rx_uuid = self._rx_uuid
        if client is None or rx_uuid is None or not client.is_connected:
            raise ConnectionError(f"{self.sensor_id} is disconnected")
        await client.write_gatt_char(rx_uuid, command, response=False)

    async def _connection_loop(self) -> None:
        while self._running:
            client: BleakClient | None = None
            try:
                self._disconnect_event.clear()
                self._parser = _FrameParser()
                device = await BleakScanner.find_device_by_address(
                    self.address,
                    timeout=self.scan_timeout,
                )
                if device is None:
                    raise TimeoutError(f"BLE device {self.address} was not found")
                client = BleakClient(
                    device,
                    disconnected_callback=lambda _client: self._disconnect_event.set(),
                )
                await client.connect()
                if not client.is_connected:
                    raise ConnectionError(f"Could not connect to {self.address}")
                service = client.services.get_service(NUS_SERVICE_UUID)
                if service is None:
                    raise RuntimeError("Nordic UART service not found")
                characteristics = {char.uuid.lower(): char for char in service.characteristics}
                tx_char = characteristics.get(NUS_TX_UUID)
                rx_char = characteristics.get(NUS_RX_UUID)
                if tx_char is None or "notify" not in tx_char.properties:
                    raise RuntimeError("Nordic UART TX notify characteristic unavailable")
                if rx_char is None or not (
                    "write" in rx_char.properties
                    or "write-without-response" in rx_char.properties
                ):
                    raise RuntimeError("Nordic UART RX write characteristic unavailable")

                self._client = client
                self._rx_uuid = rx_char.uuid
                self.connected = True
                self.last_error = None
                self._connected_at = time.monotonic()
                self._last_frame_at = self._connected_at
                self._received_first_frame = False
                await client.start_notify(tx_char, self._notification_handler)
                await self._send_command(
                    str(self.sensor_mask).encode("ascii") if self._measuring else b"S"
                )
                self._connected_event.set()
                await self._monitor_connection(client)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.last_error = f"{type(exc).__name__}: {exc}"
            finally:
                self.connected = False
                self._connected_event.clear()
                if self._client is client:
                    self._client = None
                    self._rx_uuid = None
                if client is not None:
                    try:
                        if client.is_connected:
                            await client.stop_notify(NUS_TX_UUID)
                    except Exception:
                        pass
                    try:
                        if client.is_connected:
                            await client.disconnect()
                    except Exception as exc:
                        self.last_error = f"{type(exc).__name__}: {exc}"
            if self._running:
                await asyncio.sleep(self.reconnect_delay)

    async def _monitor_connection(self, client: BleakClient) -> None:
        while self._running and client.is_connected:
            try:
                await asyncio.wait_for(self._disconnect_event.wait(), timeout=0.2)
                raise ConnectionError(f"BLE connection to {self.address} was lost")
            except asyncio.TimeoutError:
                pass
            if not self._measuring:
                continue
            now = time.monotonic()
            if not self._received_first_frame and now - self._connected_at < self.startup_grace:
                continue
            if now - self._last_frame_at >= self.frame_timeout:
                raise ConnectionError(f"{self.address} stopped sending sample frames")
        if self._running:
            raise ConnectionError(f"BLE connection to {self.address} was lost")

    def _notification_handler(self, _sender: Any, payload: bytearray) -> None:
        for mask, timestamp_ms, bno_raw, bmi_raw in self._parser.feed(bytes(payload)):
            self._received_first_frame = True
            self._last_frame_at = time.monotonic()
            if not self._measuring:
                continue
            sample = MotionSample(
                sensor_id=self.sensor_id,
                sequence=self._sequence,
                device_timestamp_ms=timestamp_ms,
                received_at=time.time(),
                sensor_mask=mask,
                bno_orientation_deg=_scaled_triplet(bno_raw, 10.0) if bno_raw else None,
                bmi_acceleration_g=_scaled_triplet(bmi_raw, 1000.0) if bmi_raw else None,
            )
            self._sequence += 1
            if self.queue.full():
                try:
                    self.queue.get_nowait()
                    self.queue.task_done()
                except asyncio.QueueEmpty:
                    pass
                self.queue_dropped += 1
            self.queue.put_nowait(sample)

    async def _disconnect_client(self) -> None:
        client, self._client = self._client, None
        self._rx_uuid = None
        self.connected = False
        self._connected_event.clear()
        if client is not None and client.is_connected:
            try:
                await client.stop_notify(NUS_TX_UUID)
            except Exception:
                pass
            try:
                await client.disconnect()
            except Exception:
                pass


class SensorArray:
    """Group of BLE devices with concurrent start/stop and per-device queues."""

    def __init__(self, sensors: list[Sensor]) -> None:
        ids = [sensor.sensor_id for sensor in sensors]
        if len(set(ids)) != len(ids):
            raise ValueError("sensor_id values must be unique")
        addresses = [sensor.address.casefold() for sensor in sensors]
        if len(set(addresses)) != len(addresses):
            raise ValueError("BLE addresses must be unique")
        self.sensors = {sensor.sensor_id: sensor for sensor in sensors}

    @classmethod
    def from_default_addresses(cls, **sensor_options: Any) -> SensorArray:
        """Create the three devices listed in controller_testing/app.py."""
        return cls([
            Sensor(sensor_id, address, **sensor_options)
            for sensor_id, address in DEFAULT_SENSOR_ADDRESSES.items()
        ])

    async def start_all(self) -> None:
        """Start all BLE devices concurrently."""
        await asyncio.gather(*(sensor.start() for sensor in self.sensors.values()))

    async def stop_all(self) -> None:
        """Stop sampling on all connected BLE devices concurrently."""
        await asyncio.gather(*(sensor.stop() for sensor in self.sensors.values()))

    async def close(self) -> None:
        """Stop reconnect tasks and disconnect all devices concurrently."""
        await asyncio.gather(*(sensor.close() for sensor in self.sensors.values()))
