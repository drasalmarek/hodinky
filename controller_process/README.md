# MotionWatch controller process

Each controller is one Python child process for one watch. It owns its BLE
connection and exposes a small REST API on `127.0.0.1`. The REST server stays
alive while BLE is disconnected; the process scans and reconnects in the
background, and queued blocks remain available to pop.

## Install and run one process

From the project root:

```powershell
python -m pip install -r controller_process/requirements.txt
python controller_process/main.py --address AA:BB:CC:DD:EE:FF --sensor-mask 3
```

`--sensor-mask` matches `main.cpp`: `1` enables BNO055, `2` enables BMI270,
and `3` enables both. The process prints a JSON `ready` line with its assigned
REST port, followed by JSON status lines. Port `0` (the default) asks Windows
to assign an available port. Use `--port 8765` to choose a fixed port.

The selected mask is sent on every BLE connection. Updated firmware confirms
the enabled/disabled state of both sensors before streaming; the process emits
`sensor_mask_confirmed` or `sensor_mask_unconfirmed` events. A frame mask that
does not match the requested selection is reported as `sensor_mask_mismatch`.

## Use it from a parent Python application

```python
from controller_process import ControllerProcess

watch = ControllerProcess("AA:BB:CC:DD:EE:FF", sensor_mask=3)
watch.start()

print(watch.health())
print("queued:", watch.queue_length())
blocks = watch.pop_blocks(32)  # pops up to 32 blocks
watch.stop_measurement()       # keeps BLE connected and waits for a new selection
watch.select_sensors(1)        # resumes with BNO055 only

watch.stop()
```

Create another `ControllerProcess` with the other watch's BLE address to run
another independent child and API. For a GUI or asyncio parent, call these
synchronous helper methods on a worker thread.

## REST API

The process binds to loopback by default. `Content-Type` for POST requests is
`application/json`.

| Request | Purpose |
| --- | --- |
| `GET /health` | BLE status, address, sensor mask, counters, queue size, battery level |
| `GET /queue` | Queue size, capacity and dropped-block counter |
| `POST /pop` with `{"count": 32}` | Pop up to 32 blocks; returns `blocks`, `popped`, and remaining `queue_size` |
| `POST /stop-measurement` | Stop sensor sampling while leaving BLE connected; the watch waits for a new selection |
| `POST /select-sensors` with `{"sensor_mask": 1}` | Select BNO055 (`1`), BMI270 (`2`), or both (`3`) and resume sampling |
| `POST /shutdown` | Gracefully stop the process |

Each block contains the device ID, local receive time, wrapping device
`millis()` timestamp, sensor mask, and whichever sensor values were enabled.
BNO055 orientation is reported in degrees. BMI270 acceleration is reported
in g. Firmware sentinel values (`0x7fff`) are represented as JSON `null`.

The queue is bounded (20,000 blocks by default). If it fills, the oldest
blocks are discarded and `queue_dropped` increases. BLE disconnects do not
clear the queue; reconnecting does not duplicate or synthesize samples.

The child process also writes structured JSON debug events to stdout. These
include the current BLE stage, scan/connect errors with traceback, the first
notification payload, and a five-second stream/queue counter summary. The
test GUI displays these child-process events in its lower log pane.

## Test GUI

Run the multi-controller GUI from the project root:

```powershell
python controller_testing/app.py
```

Add each watch by BLE address, select its sensor mask, start it, inspect queue
health, and pop blocks. The GUI starts and stops independent child processes.
Call `select_sensors(mask)` while connected to apply a new selection.
`stop_measurement()` sends the single-byte BLE command `S`; the BLE link and
REST process remain active and the watch waits for a new sensor mask. The
controller reapplies its configured selection after reconnect only while
measurement is active.
