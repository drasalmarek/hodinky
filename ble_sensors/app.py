"""Small Tkinter tester for the MotionWatch BLE asyncio library."""

from __future__ import annotations

import asyncio
import csv
from concurrent.futures import Future
from datetime import datetime, timezone
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Any, Coroutine

from ble_sensors import SensorArray


class BleWorker:
    """Own the BLE event loop on a worker thread and publish UI snapshots."""

    def __init__(self, output_directory: Path | None = None) -> None:
        self.events: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=32)
        self.loop: asyncio.AbstractEventLoop | None = None
        self.array: SensorArray | None = None
        self.thread = threading.Thread(target=self._thread_main, name="motionwatch-ble", daemon=True)
        self.ready = threading.Event()
        self._running = True
        self._background_tasks: list[asyncio.Task[Any]] = []
        self._counts: dict[str, int] = {}
        self._rates: dict[str, float] = {}
        self._last_counts: dict[str, int] = {}
        self._last_report_at = time.monotonic()
        self._last_errors: dict[str, str | None] = {}
        self.output_directory = output_directory or Path.cwd() / "measured_data" / "ble"
        self._csv_files: dict[str, Any] = {}
        self._csv_writers: dict[str, csv.DictWriter] = {}
        self._csv_suffix: str | None = None

    def start_thread(self) -> None:
        self.thread.start()
        if not self.ready.wait(timeout=5.0):
            raise RuntimeError("BLE worker did not initialize")

    def _thread_main(self) -> None:
        loop = asyncio.new_event_loop()
        self.loop = loop
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._initialize())
            loop.run_forever()
        finally:
            pending = asyncio.all_tasks(loop)
            for task in pending:
                task.cancel()
            if pending:
                loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            loop.close()

    async def _initialize(self) -> None:
        self.array = SensorArray.from_default_addresses(queue_capacity=10_000)
        for sensor in self.array.sensors.values():
            self._counts[sensor.sensor_id] = 0
            self._rates[sensor.sensor_id] = 0.0
            self._last_counts[sensor.sensor_id] = 0
            self._last_errors[sensor.sensor_id] = None
            self._background_tasks.append(asyncio.create_task(self._consume(sensor)))
        self._background_tasks.append(asyncio.create_task(self._report()))
        self.ready.set()
        self._emit({"type": "message", "text": "Ready. Choose sensors and start measurement."})

    def _emit(self, event: dict[str, Any]) -> None:
        try:
            self.events.put_nowait(event)
        except queue.Full:
            try:
                self.events.get_nowait()
            except queue.Empty:
                pass
            try:
                self.events.put_nowait(event)
            except queue.Full:
                pass

    async def _consume(self, sensor: Any) -> None:
        while self._running:
            sample = await sensor.queue.get()
            try:
                self._counts[sensor.sensor_id] += 1
                self._latest[sensor.sensor_id] = sample
                self._write_csv_sample(sample)
            finally:
                sensor.queue.task_done()

    async def _report(self) -> None:
        self._latest: dict[str, Any] = {}
        while self._running:
            await asyncio.sleep(0.5)
            now = time.monotonic()
            elapsed = max(now - self._last_report_at, 0.001)
            rows: dict[str, dict[str, Any]] = {}
            for sensor in self.array.sensors.values():
                count = self._counts[sensor.sensor_id]
                self._rates[sensor.sensor_id] = (count - self._last_counts[sensor.sensor_id]) / elapsed
                self._last_counts[sensor.sensor_id] = count
                sample = self._latest.get(sensor.sensor_id)
                rows[sensor.sensor_id] = {
                    "address": sensor.address,
                    "status": (
                        "measuring" if sensor.connected and sensor.measuring
                        else "connected" if sensor.connected
                        else "reconnecting" if sensor.measuring
                        else "stopped"
                    ),
                    "rate": self._rates[sensor.sensor_id],
                    "received": count,
                    "queue": sensor.queue.qsize(),
                    "dropped": sensor.queue_dropped,
                    "latest": sample,
                    "error": sensor.last_error,
                }
            self._last_report_at = now
            self._flush_csv_files()
            self._emit({"type": "snapshot", "rows": rows})

    def _open_csv_files(self) -> None:
        if self._csv_files:
            return
        self.output_directory.mkdir(parents=True, exist_ok=True)
        self._csv_suffix = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        columns = (
            "sensor_id", "ble_address", "sequence", "received_at_utc",
            "device_timestamp_ms", "sensor_mask",
            "bno_orientation_x_deg", "bno_orientation_y_deg", "bno_orientation_z_deg",
            "bmi_acceleration_x_g", "bmi_acceleration_y_g", "bmi_acceleration_z_g",
        )
        try:
            for sensor in self.array.sensors.values():
                path = self.output_directory / f"{sensor.sensor_id}_{self._csv_suffix}.csv"
                file = path.open("x", newline="", encoding="utf-8")
                writer = csv.DictWriter(file, fieldnames=columns)
                writer.writeheader()
                self._csv_files[sensor.sensor_id] = file
                self._csv_writers[sensor.sensor_id] = writer
                file.flush()
        except Exception:
            self._close_csv_files()
            raise

    def _write_csv_sample(self, sample: Any) -> None:
        writer = self._csv_writers.get(sample.sensor_id)
        if writer is None:
            return
        bno = sample.bno_orientation_deg or (None, None, None)
        bmi = sample.bmi_acceleration_g or (None, None, None)
        try:
            writer.writerow({
                "sensor_id": sample.sensor_id,
                "ble_address": self.array.sensors[sample.sensor_id].address,
                "sequence": sample.sequence,
                "received_at_utc": datetime.fromtimestamp(
                    sample.received_at, timezone.utc
                ).isoformat(),
                "device_timestamp_ms": sample.device_timestamp_ms,
                "sensor_mask": sample.sensor_mask,
                "bno_orientation_x_deg": bno[0],
                "bno_orientation_y_deg": bno[1],
                "bno_orientation_z_deg": bno[2],
                "bmi_acceleration_x_g": bmi[0],
                "bmi_acceleration_y_g": bmi[1],
                "bmi_acceleration_z_g": bmi[2],
            })
        except Exception as exc:
            self._emit({"type": "message", "text": f"CSV write failed: {exc}"})
            self._close_csv_files()

    def _flush_csv_files(self) -> None:
        try:
            for file in self._csv_files.values():
                file.flush()
        except OSError as exc:
            self._emit({"type": "message", "text": f"CSV flush failed: {exc}"})
            self._close_csv_files()

    def _close_csv_files(self) -> None:
        for file in self._csv_files.values():
            try:
                file.close()
            except OSError:
                pass
        self._csv_files.clear()
        self._csv_writers.clear()

    def _submit(self, coroutine: Coroutine[Any, Any, Any]) -> Future[Any] | None:
        if self.loop is None or self.loop.is_closed():
            coroutine.close()
            return None
        future = asyncio.run_coroutine_threadsafe(coroutine, self.loop)

        def report_error(done: Future[Any]) -> None:
            try:
                done.result()
            except Exception as exc:
                self._emit({"type": "message", "text": f"Operation failed: {exc}"})

        future.add_done_callback(report_error)
        return future

    async def _start_all(self, sensor_mask: int) -> None:
        for sensor in self.array.sensors.values():
            sensor.sensor_mask = sensor_mask
        if not self._csv_files:
            try:
                self._open_csv_files()
            except OSError as exc:
                self._emit({"type": "message", "text": f"Could not open CSV files: {exc}"})
        await self.array.start_all()
        self._emit({
            "type": "message",
            "text": f"Start requested for all BLE devices. CSV files: {self.output_directory}",
        })

    def start_all(self, sensor_mask: int) -> None:
        if self.array is not None:
            self._submit(self._start_all(sensor_mask))

    def stop_all(self) -> None:
        if self.array is not None:
            self._submit(self.array.stop_all())

    async def _shutdown(self) -> None:
        self._running = False
        if self.array is not None:
            await self.array.close()
        self._flush_csv_files()
        self._close_csv_files()
        for task in self._background_tasks:
            task.cancel()
        if self._background_tasks:
            await asyncio.gather(*self._background_tasks, return_exceptions=True)

    def close(self) -> None:
        if self.loop is None or self.loop.is_closed():
            return
        future = asyncio.run_coroutine_threadsafe(self._shutdown(), self.loop)
        try:
            future.result(timeout=5.0)
        except Exception:
            future.cancel()
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(timeout=5.0)


class MotionWatchApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("MotionWatch BLE tester")
        self.root.geometry("1060x480")
        self.worker = BleWorker()
        self.status_var = tk.StringVar(value="Starting BLE worker…")
        self.bno_var = tk.BooleanVar(value=True)
        self.bmi_var = tk.BooleanVar(value=True)
        self.rows: dict[str, str] = {}
        self._build_ui()
        self.worker.start_thread()
        self.root.after(150, self._poll_events)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        outer = ttk.Frame(self.root, padding=12)
        outer.pack(fill="both", expand=True)

        controls = ttk.LabelFrame(outer, text="Measurement", padding=8)
        controls.pack(fill="x", pady=(0, 10))
        ttk.Checkbutton(controls, text="BNO055", variable=self.bno_var).pack(side="left")
        ttk.Checkbutton(controls, text="BMI270", variable=self.bmi_var).pack(side="left", padx=(8, 16))
        ttk.Button(controls, text="Start all", command=self._start_all).pack(side="left")
        ttk.Button(controls, text="Stop all", command=self.worker.stop_all).pack(side="left", padx=(8, 0))

        columns = ("sensor", "address", "status", "rate", "received", "queue", "dropped", "latest", "error")
        self.table = ttk.Treeview(outer, columns=columns, show="headings", height=8)
        headings = {
            "sensor": "Sensor", "address": "BLE address", "status": "Status",
            "rate": "Samples/s", "received": "Received", "queue": "Queue",
            "dropped": "Dropped", "latest": "Latest sample", "error": "Last error",
        }
        widths = {
            "sensor": 80, "address": 155, "status": 100, "rate": 85,
            "received": 80, "queue": 65, "dropped": 65, "latest": 250, "error": 190,
        }
        for column in columns:
            self.table.heading(column, text=headings[column])
            self.table.column(column, width=widths[column], minwidth=55,
                              anchor="w" if column in ("sensor", "address", "status", "latest", "error") else "center",
                              stretch=column in ("latest", "error"))
        self.table.pack(fill="both", expand=True)
        for sensor_id in ("sensor1", "sensor2", "sensor3"):
            self.rows[sensor_id] = self.table.insert(
                "", "end", values=(sensor_id, "", "waiting", "0.0", "0", "0", "0", "—", "")
            )

        ttk.Label(outer, textvariable=self.status_var, anchor="w").pack(fill="x", pady=(10, 0))

    def _start_all(self) -> None:
        sensor_mask = (1 if self.bno_var.get() else 0) | (2 if self.bmi_var.get() else 0)
        if sensor_mask == 0:
            messagebox.showwarning("No sensors selected", "Select BNO055, BMI270, or both.", parent=self.root)
            return
        self.status_var.set("Starting all BLE devices…")
        self.worker.start_all(sensor_mask)

    @staticmethod
    def _format_sample(sample: Any) -> str:
        if sample is None:
            return "—"
        parts = []
        if sample.bno_orientation_deg is not None:
            parts.append("BNO " + ", ".join("—" if v is None else f"{v:.1f}" for v in sample.bno_orientation_deg))
        if sample.bmi_acceleration_g is not None:
            parts.append("BMI " + ", ".join("—" if v is None else f"{v:.3f}" for v in sample.bmi_acceleration_g))
        return " | ".join(parts) or "—"

    def _poll_events(self) -> None:
        latest_snapshot: dict[str, Any] | None = None
        while True:
            try:
                event = self.worker.events.get_nowait()
            except queue.Empty:
                break
            if event["type"] == "snapshot":
                latest_snapshot = event["rows"]
            else:
                self.status_var.set(event.get("text", ""))
        if latest_snapshot is not None:
            for sensor_id, values in latest_snapshot.items():
                self.table.item(self.rows[sensor_id], values=(
                    sensor_id,
                    values["address"],
                    values["status"],
                    f"{values['rate']:.1f}",
                    values["received"],
                    values["queue"],
                    values["dropped"],
                    self._format_sample(values["latest"]),
                    values["error"] or "",
                ))
        self.root.after(150, self._poll_events)

    def _on_close(self) -> None:
        self.worker.close()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    MotionWatchApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
