# MotionWatch BLE asyncio library

The library controls multiple MotionWatch boards over Nordic UART Service (NUS). Each board has its own bounded `asyncio.Queue`. Devices start and stop concurrently; a lost BLE connection or a stalled sample stream triggers reconnect and reapplies that board's sensor selection.

The default addresses come from `controller_testing/app.py`:

| Sensor | BLE address |
| --- | --- |
| sensor1 | `DD:27:95:D8:8E:F4` |
| sensor2 | `FD:BE:CC:DB:7B:22` |
| sensor3 | `FF:3C:21:E3:BB:7E` |

For older system Python installs, update the user-level packaging tools first. The upper setuptools bound keeps compatibility with the `colcon-core` version installed on this machine.

```sh
python3 -m pip install --user --upgrade "pip>=23" "setuptools>=68,<80"
```

Then install from the repository root:

```sh
python3 -m pip install --user -e ./ble_sensors
```

Launch the tester:

```sh
python -m ble_sensors.app
```

The tester shows each device's BLE state, measured sample rate, queue depth, dropped samples, and latest readings. Select BNO055 and/or BMI270 before clicking **Start all**. Starting measurement automatically creates one timestamped CSV per sensor in `measured_data/ble/`; rows are flushed every half-second and files are closed when the app exits. Stop and start actions, plus BLE reconnects, continue writing to the same files for that app run. Each row includes the device timestamp, receive time, sensor mask, and BNO/BMI values; disabled sensor columns are left blank.

Example:

```python
import asyncio
from ble_sensors import SensorArray

async def main():
    devices = SensorArray.from_default_addresses(sensor_mask=3)
    await devices.start_all()
    try:
        async def consume(sensor):
            while True:
                sample = await sensor.queue.get()
                try:
                    print(sample)
                finally:
                    sensor.queue.task_done()

        consumers = [asyncio.create_task(consume(sensor)) for sensor in devices.sensors.values()]
        try:
            await asyncio.Event().wait()
        finally:
            for task in consumers:
                task.cancel()
            await asyncio.gather(*consumers, return_exceptions=True)
    finally:
        await devices.stop_all()
        await devices.close()

asyncio.run(main())
```

`start_all()` and `stop_all()` issue operations concurrently. Frames use the firmware's BLE format: magic, sensor mask, 32-bit device timestamp, followed by the enabled BNO055 orientation and BMI270 acceleration groups. The firmware targets a shared 125 samples per second on every board with both sensors enabled. A `0x7fff` reading is decoded as `None`. Each sensor's `queue_dropped` counter reports old samples discarded when its bounded queue fills. The default mask is `3` (both sensors); use `1` for BNO055 or `2` for BMI270.
