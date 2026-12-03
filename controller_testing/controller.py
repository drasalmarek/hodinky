
import asyncio
from datetime import datetime, timezone
from dataclasses import dataclass


@dataclass
class SensorData:
    device_id: str
    timestamp: datetime
    value: int


class WatchController:

    def __init__(self, device_id: str):
        self.device_id = device_id

        self.value = 0

        # Fronta pro naměřená data
        self.buffer = asyncio.Queue()

        # Úloha, která bude simulovat měření
        self.task = None

        self.running = False

    async def start(self):
        if self.running:
            return

        self.running = True

        self.task = asyncio.create_task(self._measurement_loop())

    async def stop(self):
        self.running = False

        if self.task is not None:
            self.task.cancel()

            try:
                await self.task
            except asyncio.CancelledError:
                pass

            self.task = None

    async def _measurement_loop(self):

        while self.running:
            self.value += 1
            sample = SensorData(
                device_id=self.device_id,
                timestamp=datetime.now(timezone.utc),
                value=self.value
            )
            await self.buffer.put(sample)
            await asyncio.sleep(0.1)

    def data_size(self) -> int:
        return self.buffer.qsize()

    async def read_data(self, data_size: int) -> SensorData:
        if self.buffer.qsize() < data_size:
            raise ValueError("Not enough data in buffer")

        data = []
        for _ in range(data_size):
            data.append(await self.buffer.get())
        return data
