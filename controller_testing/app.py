"""Tkinter GUI for starting several real MotionWatch controller processes."""

from __future__ import annotations

import csv
from dataclasses import dataclass
import json
from pathlib import Path
import queue
import sys
import threading
import time
import uuid
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk
from typing import Any


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from controller_process import ControllerProcess  # noqa: E402

DEVICE_ADDRESS = ["DD:27:95:D8:8E:F4", "00:00:00:00:00:00", "FF:3C:21:E3:BB:7E"]


def sensor_mask_from_checks(enable_bno: bool, enable_bmi: bool) -> int:
    return (1 if enable_bno else 0) | (2 if enable_bmi else 0)

@dataclass
class ControllerEntry:
    key: str
    address: str
    sensor_mask: int
    controller: ControllerProcess | None = None
    polling: bool = False
    stop_requested: bool = False
    last_rate_sample_at: float | None = None
    last_bno_frames: int = 0
    last_bmi_frames: int = 0
    bno_rate_hz: float = 0.0
    bmi_rate_hz: float = 0.0
    csv_path: str | None = None


class ControllerTestApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("MotionWatch Controller Tester")
        self.root.geometry("1220x720")
        self.root.minsize(1024, 560)

        self.entries: dict[str, ControllerEntry] = {}
        self.events: queue.Queue[tuple[str, str, Any]] = queue.Queue()
        self.csv_write_lock = threading.Lock()
        self.closing = False
        self._close_done = threading.Event()

        self.address_var = tk.StringVar()
        self.enable_bno_var = tk.BooleanVar(value=False)
        self.enable_bmi_var = tk.BooleanVar(value=True)
        self.pop_count_var = tk.StringVar(value="10")
        self.save_pop_to_csv_var = tk.BooleanVar(value=False)
        self.info_var = tk.StringVar(value="Controller processes bind their REST API to 127.0.0.1.")

        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(150, self._drain_events)
        self.root.after(1000, self._periodic_poll)

    def _build_ui(self) -> None:
        outer = ttk.Frame(self.root, padding=12)
        outer.pack(fill="both", expand=True)

        form = ttk.LabelFrame(outer, text="Start a watch controller", padding=10)
        form.pack(fill="x")
        ttk.Label(form, text="BLE address / MAC").grid(row=0, column=0, sticky="w")
        address = ttk.Combobox(form, textvariable=self.address_var, values=DEVICE_ADDRESS)
        address.grid(row=1, column=0, sticky="ew", padx=(0, 12))
        address.bind("<Return>", lambda _event: self.add_controller())

        ttk.Label(form, text="Sensor selection").grid(row=0, column=1, sticky="w")
        sensor_frame = ttk.Frame(form)
        sensor_frame.grid(row=1, column=1, sticky="w", padx=(0, 12))
        ttk.Checkbutton(sensor_frame, text="BNO055", variable=self.enable_bno_var).pack(side="left")
        ttk.Checkbutton(sensor_frame, text="BMI270", variable=self.enable_bmi_var).pack(side="left", padx=(8, 0))
        ttk.Button(form, text="Start controller", command=self.add_controller).grid(row=1, column=2)
        form.columnconfigure(0, weight=1)

        table_frame = ttk.LabelFrame(outer, text="Running controller processes", padding=8)
        table_frame.pack(fill="both", expand=True, pady=(12, 8))

        columns = (
            "address", "sensors", "pid", "port", "status", "stage",
            "queue", "dropped", "frames", "bno_rate", "bmi_rate", "error",
        )
        self.table = ttk.Treeview(table_frame, columns=columns, show="headings", selectmode="browse", height=9)
        headings = {
            "address": "BLE address",
            "sensors": "Sensors",
            "pid": "PID",
            "port": "REST port",
            "status": "Status",
            "stage": "BLE stage",
            "queue": "Queue",
            "dropped": "Dropped",
            "frames": "Received",
            "bno_rate": "BNO Sa/s",
            "bmi_rate": "BMI Sa/s",
            "error": "Last error",
        }
        widths = {
            "address": 130, "sensors": 90, "pid": 55, "port": 70,
            "status": 85, "stage": 100, "queue": 60, "dropped": 60,
            "frames": 70, "bno_rate": 75, "bmi_rate": 75, "error": 190,
        }
        for column in columns:
            self.table.heading(column, text=headings[column])
            self.table.column(column, width=widths[column], minwidth=55,
                              anchor="w" if column in ("address", "status", "stage", "error") else "center",
                              stretch=column == "error")
        self.table.pack(side="left", fill="both", expand=True)
        yscroll = ttk.Scrollbar(table_frame, orient="vertical", command=self.table.yview)
        yscroll.pack(side="right", fill="y")
        self.table.configure(yscrollcommand=yscroll.set)

        actions = ttk.Frame(outer)
        actions.pack(fill="x", pady=(0, 8))
        ttk.Button(actions, text="Refresh status", command=self._poll_controllers).pack(side="left")
        ttk.Button(actions, text="Stop measurement", command=self.stop_measurement_selected).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="Apply sensor selection", command=self.select_sensors_selected).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="Stop selected controller", command=self.stop_selected).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="Stop all", command=self.stop_all).pack(side="left", padx=(8, 16))
        ttk.Label(actions, text="Pop up to").pack(side="left")
        ttk.Spinbox(actions, from_=1, to=10000, width=8, textvariable=self.pop_count_var).pack(side="left", padx=6)
        ttk.Checkbutton(
            actions,
            text="Save popped blocks to CSV",
            variable=self.save_pop_to_csv_var,
        ).pack(side="left", padx=(12, 4))
        ttk.Button(actions, text="Choose CSV…", command=self.choose_csv_file).pack(side="left", padx=4)
        ttk.Button(actions, text="Pop blocks", command=self.pop_selected).pack(side="left", padx=4)

        output_frame = ttk.LabelFrame(outer, text="Popped data / process events", padding=8)
        output_frame.pack(fill="both", expand=True)
        self.output = scrolledtext.ScrolledText(output_frame, height=12, wrap="none", state="disabled")
        self.output.pack(fill="both", expand=True)
        ttk.Label(outer, textvariable=self.info_var, anchor="w").pack(fill="x", pady=(8, 0))

    def add_controller(self) -> None:
        address = self.address_var.get().strip()
        sensor_mask = sensor_mask_from_checks(
            self.enable_bno_var.get(), self.enable_bmi_var.get()
        )
        if not address:
            messagebox.showwarning("Missing BLE address", "Enter the watch's BLE MAC address.", parent=self.root)
            return
        if sensor_mask == 0:
            messagebox.showwarning("No sensor selected", "Select BNO055, BMI270, or both.", parent=self.root)
            return
        if any(entry.address.casefold() == address.casefold() for entry in self.entries.values()):
            messagebox.showwarning("Already running", "A controller for this address already exists.", parent=self.root)
            return

        key = uuid.uuid4().hex[:10]
        controller = ControllerProcess(address, sensor_mask=sensor_mask)
        entry = ControllerEntry(
            key=key,
            address=address,
            sensor_mask=sensor_mask,
            controller=controller,
        )
        self.entries[key] = entry
        sensors = self._sensor_label(sensor_mask)
        self.table.insert("", "end", iid=key,
                          values=(address, sensors, "—", "—", "starting", "startup",
                                  "—", "—", "—",
                                  "0.0" if sensor_mask & 1 else "—",
                                  "0.0" if sensor_mask & 2 else "—", ""))
        self.info_var.set(f"Starting controller for {address}…")
        self.address_var.set("")
        threading.Thread(target=self._start_worker, args=(key, controller), daemon=True).start()

    @staticmethod
    def _sensor_label(mask: int) -> str:
        names = []
        if mask & 1:
            names.append("BNO055")
        if mask & 2:
            names.append("BMI270")
        return "+".join(names)

    def _start_worker(self, key: str, controller: ControllerProcess) -> None:
        entry = self.entries.get(key)
        if self.closing or entry is None or entry.stop_requested:
            self.events.put(("stopped", key, None))
            return
        try:
            ready = controller.start()
            entry = self.entries.get(key)
            if self.closing or entry is None or entry.stop_requested:
                controller.stop()
                self.events.put(("stopped", key, None))
                return
            self.events.put(("started", key, (controller, ready)))
        except Exception as exc:
            controller.stop()
            self.events.put(("start_failed", key, str(exc)))

    def stop_selected(self) -> None:
        selection = self.table.selection()
        if not selection:
            self.info_var.set("Select a controller row first.")
            return
        self._stop_entry(selection[0])

    def stop_measurement_selected(self) -> None:
        selection = self.table.selection()
        if not selection:
            self.info_var.set("Select a controller row first.")
            return
        entry = self.entries.get(selection[0])
        if entry is None or entry.controller is None or entry.stop_requested:
            self.info_var.set("The selected controller is not ready.")
            return
        threading.Thread(
            target=self._stop_measurement_worker,
            args=(entry.key, entry.controller),
            daemon=True,
        ).start()
        self.info_var.set(f"Stopping measurement on {entry.address}…")

    def _stop_measurement_worker(self, key: str, controller: ControllerProcess) -> None:
        try:
            result = controller.stop_measurement()
            self.events.put(("measurement_stopped", key, result))
        except Exception as exc:
            self.events.put(("measurement_command_failed", key, str(exc)))

    def select_sensors_selected(self) -> None:
        selection = self.table.selection()
        if not selection:
            self.info_var.set("Select a controller row first.")
            return
        entry = self.entries.get(selection[0])
        if entry is None or entry.controller is None or entry.stop_requested:
            self.info_var.set("The selected controller is not ready.")
            return
        sensor_mask = sensor_mask_from_checks(
            self.enable_bno_var.get(), self.enable_bmi_var.get()
        )
        if sensor_mask == 0:
            messagebox.showwarning("No sensor selected", "Select BNO055, BMI270, or both.", parent=self.root)
            return
        threading.Thread(
            target=self._select_sensors_worker,
            args=(entry.key, entry.controller, sensor_mask),
            daemon=True,
        ).start()
        self.info_var.set(f"Applying sensor selection to {entry.address}…")

    def _select_sensors_worker(
        self, key: str, controller: ControllerProcess, sensor_mask: int
    ) -> None:
        try:
            result = controller.select_sensors(sensor_mask)
            self.events.put(("sensor_selection_applied", key, result))
        except Exception as exc:
            self.events.put(("measurement_command_failed", key, str(exc)))

    def _stop_entry(self, key: str) -> None:
        entry = self.entries.get(key)
        if entry is None:
            return
        entry.stop_requested = True
        if entry.controller is None:
            self._set_row(key, status="stopping")
            return
        self._set_row(key, status="stopping")
        threading.Thread(target=self._stop_worker, args=(key, entry.controller), daemon=True).start()

    def _stop_worker(self, key: str, controller: ControllerProcess) -> None:
        controller.stop()
        self.events.put(("stopped", key, None))

    def stop_all(self) -> None:
        for key in list(self.entries):
            self._stop_entry(key)

    def pop_selected(self) -> None:
        selection = self.table.selection()
        if not selection:
            self.info_var.set("Select a controller row first.")
            return
        key = selection[0]
        entry = self.entries.get(key)
        if entry is None or entry.controller is None:
            self.info_var.set("The selected controller is not ready yet.")
            return
        try:
            count = int(self.pop_count_var.get())
        except ValueError:
            messagebox.showwarning("Invalid count", "Pop count must be an integer.", parent=self.root)
            return
        if count < 1:
            messagebox.showwarning("Invalid count", "Pop count must be at least 1.", parent=self.root)
            return

        csv_path = entry.csv_path if self.save_pop_to_csv_var.get() else None
        if self.save_pop_to_csv_var.get() and not csv_path:
            csv_path = self._ask_csv_path(entry)
            if not csv_path:
                return
            entry.csv_path = csv_path
        threading.Thread(
            target=self._pop_worker,
            args=(key, entry.controller, count, csv_path),
            daemon=True,
        ).start()

    def choose_csv_file(self) -> None:
        selection = self.table.selection()
        if not selection:
            self.info_var.set("Select a controller row first.")
            return
        entry = self.entries.get(selection[0])
        if entry is None:
            return
        path = self._ask_csv_path(entry)
        if path:
            entry.csv_path = path
            self.info_var.set(f"CSV export for {entry.address}: {path}")

    def _ask_csv_path(self, entry: ControllerEntry) -> str:
        address = entry.address.replace(":", "-")
        return filedialog.asksaveasfilename(
            parent=self.root,
            title="Choose CSV file for popped sensor blocks",
            initialfile=f"MotionWatch_{address}.csv",
            defaultextension=".csv",
            filetypes=(("CSV files", "*.csv"), ("All files", "*.*")),
        )

    def _append_blocks_to_csv(self, path: str, blocks: list[dict[str, Any]]) -> None:
        fields = (
            "device_id", "sequence", "received_at", "device_timestamp_ms", "sensor_mask",
            "bno055_orientation_x_deg", "bno055_orientation_y_deg", "bno055_orientation_z_deg",
            "bmi270_acceleration_x_g", "bmi270_acceleration_y_g", "bmi270_acceleration_z_g",
        )
        file_path = Path(path)
        with self.csv_write_lock:
            file_is_empty = not file_path.exists() or file_path.stat().st_size == 0
            with file_path.open("a", newline="", encoding="utf-8-sig" if file_is_empty else "utf-8") as csv_file:
                writer = csv.DictWriter(csv_file, fieldnames=fields)
                if file_is_empty:
                    writer.writeheader()
                for block in blocks:
                    row: dict[str, Any] = {
                        key: block.get(key, "")
                        for key in fields[:5]
                    }
                    for sensor_name, value_name, prefix in (
                        ("bno055", "orientation_deg", "bno055_orientation"),
                        ("bmi270", "acceleration_g", "bmi270_acceleration"),
                    ):
                        sensor = block.get(sensor_name) or {}
                        values = sensor.get(value_name) or []
                        for axis, value in zip(("x", "y", "z"), values):
                            row[f"{prefix}_{axis}_{'deg' if sensor_name == 'bno055' else 'g'}"] = (
                                "" if value is None else value
                            )
                    writer.writerow(row)

    def _pop_worker(
        self,
        key: str,
        controller: ControllerProcess,
        count: int,
        csv_path: str | None,
    ) -> None:
        try:
            result = controller.pop_response(count)
            blocks = result.get("blocks", [])
            if csv_path and blocks:
                try:
                    self._append_blocks_to_csv(csv_path, blocks)
                    result["csv_path"] = csv_path
                    result["csv_saved"] = len(blocks)
                except Exception as exc:
                    result["csv_error"] = str(exc)
                    result["csv_path"] = csv_path
            self.events.put(("pop_result", key, result))
        except Exception as exc:
            self.events.put(("api_error", key, str(exc)))

    def _poll_controllers(self) -> None:
        if self.closing:
            return
        for key, entry in list(self.entries.items()):
            if entry.controller is None or entry.polling or not entry.controller.is_running:
                continue
            entry.polling = True
            threading.Thread(target=self._health_worker, args=(key, entry.controller), daemon=True).start()

    def _periodic_poll(self) -> None:
        if self.closing:
            return
        self._poll_controllers()
        self.root.after(1000, self._periodic_poll)

    def _health_worker(self, key: str, controller: ControllerProcess) -> None:
        try:
            result = controller.health()
            self.events.put(("health", key, result))
        except Exception as exc:
            self.events.put(("api_error", key, str(exc)))

    def _drain_events(self) -> None:
        if self.closing:
            return
        while True:
            try:
                kind, key, payload = self.events.get_nowait()
            except queue.Empty:
                break

            if kind == "started":
                controller, ready = payload
                entry = self.entries.get(key)
                if entry is None:
                    controller.stop()
                    continue
                entry.controller = controller
                self._set_row(key, pid=controller.pid or "—", port=ready.get("port", "—"), status="reconnecting")
                self.info_var.set(f"REST API for {entry.address}: {ready.get('api_url')}")
                if entry.stop_requested:
                    self._stop_entry(key)
                else:
                    self._poll_controllers()
            elif kind == "start_failed":
                self.entries.pop(key, None)
                if self.table.exists(key):
                    self.table.delete(key)
                self.info_var.set(f"Controller failed to start: {payload}")
                self._append_output({"event": "start_failed", "error": str(payload)})
            elif kind == "health":
                entry = self.entries.get(key)
                if entry is not None:
                    entry.polling = False
                    data = payload
                    now = time.monotonic()
                    sensor_counts = data.get("sensor_frames_received") or {}
                    bno_frames = int(sensor_counts.get("bno055", 0))
                    bmi_frames = int(sensor_counts.get("bmi270", 0))
                    if entry.last_rate_sample_at is not None:
                        elapsed = now - entry.last_rate_sample_at
                        if elapsed > 0:
                            entry.bno_rate_hz = max(0, bno_frames - entry.last_bno_frames) / elapsed
                            entry.bmi_rate_hz = max(0, bmi_frames - entry.last_bmi_frames) / elapsed
                    entry.last_rate_sample_at = now
                    entry.last_bno_frames = bno_frames
                    entry.last_bmi_frames = bmi_frames
                    self._set_row(
                        key,
                        status=data.get("status", "unknown"),
                        stage=data.get("stage", "—"),
                        port=data.get("api_port", "—"),
                        queue=data.get("queue_size", 0),
                        dropped=data.get("queue_dropped", 0),
                        frames=data.get("frames_received", 0),
                        bno_rate=f"{entry.bno_rate_hz:.1f}",
                        bmi_rate=f"{entry.bmi_rate_hz:.1f}",
                        error=(
                            f"Mask mismatch: requested {entry.sensor_mask}, "
                            f"watch sent {data.get('last_device_sensor_mask')}"
                            if data.get("sensor_mask_mismatches")
                            else (data.get("last_error") or "")
                        )[:100],
                    )
                    if data.get("last_error"):
                        self.info_var.set(f"{entry.address}: {data['last_error']}")
            elif kind == "pop_result":
                self._append_output(payload)
                message = f"Popped {payload.get('popped', 0)} block(s); {payload.get('queue_size', 0)} remain."
                if payload.get("csv_saved"):
                    message += f" Saved {payload['csv_saved']} row(s) to {payload['csv_path']}"
                elif payload.get("csv_error"):
                    message += f" CSV save failed: {payload['csv_error']}"
                self.info_var.set(message)
                self._poll_controllers()
            elif kind == "measurement_stopped":
                entry = self.entries.get(key)
                if entry is not None:
                    self._set_row(key, stage="waiting_sensor_selection")
                    if payload.get("confirmed", True):
                        self.info_var.set(
                            f"{entry.address}: measurement stopped; BLE remains connected and is waiting for sensor selection."
                        )
                    else:
                        self.info_var.set(
                            f"{entry.address}: stop command sent, but the watch did not confirm it."
                        )
                self._append_output(payload)
                self._poll_controllers()
            elif kind == "sensor_selection_applied":
                entry = self.entries.get(key)
                if entry is not None:
                    sensor_mask = int(payload.get("sensor_mask", entry.sensor_mask))
                    entry.sensor_mask = sensor_mask
                    self._set_row(key, sensors=self._sensor_label(sensor_mask), stage="stream")
                    confirmation = "confirmed" if payload.get("confirmed") else "sent; firmware did not confirm both sensors"
                    self.info_var.set(
                        f"{entry.address}: sensor selection {self._sensor_label(sensor_mask)} {confirmation}."
                    )
                self._append_output(payload)
                self._poll_controllers()
            elif kind == "measurement_command_failed":
                entry = self.entries.get(key)
                address = entry.address if entry is not None else key
                self.info_var.set(f"Measurement command failed for {address}: {payload}")
                self._append_output({"event": kind, "address": address, "error": str(payload)})
            elif kind == "api_error":
                entry = self.entries.get(key)
                if entry is not None:
                    entry.polling = False
                self.info_var.set(f"Controller API error: {payload}")
                self._append_output({"event": "api_error", "error": str(payload)})
            elif kind == "stopped":
                self.entries.pop(key, None)
                if self.table.exists(key):
                    self.table.delete(key)
                self.info_var.set("Controller process stopped.")

        # Child stdout is captured by ControllerProcess; surface it continuously
        # so scan/connect failures and periodic stream counters appear in this UI.
        for entry in list(self.entries.values()):
            if entry.controller is None:
                continue
            for event in entry.controller.drain_events(limit=100):
                self._append_output({
                    "source": "controller_process",
                    "address": entry.address,
                    "log": event,
                })

        self.root.after(150, self._drain_events)

    def _set_row(self, key: str, **updates: Any) -> None:
        if not self.table.exists(key):
            return
        current = list(self.table.item(key, "values"))
        index_map = {
            "address": 0, "sensors": 1, "pid": 2, "port": 3, "status": 4,
            "stage": 5, "queue": 6, "dropped": 7, "frames": 8,
            "bno_rate": 9, "bmi_rate": 10, "error": 11,
        }
        for name, value in updates.items():
            if name in index_map:
                current[index_map[name]] = value
        self.table.item(key, values=current)

    def _append_output(self, value: Any) -> None:
        self.output.configure(state="normal")
        self.output.insert("end", json.dumps(value, ensure_ascii=False, indent=2, default=str) + "\n\n")
        self.output.see("end")
        self.output.configure(state="disabled")

    def close(self) -> None:
        if self.closing:
            return
        self.closing = True
        for entry in self.entries.values():
            entry.stop_requested = True
        controllers = [entry.controller for entry in self.entries.values() if entry.controller is not None]
        self.info_var.set("Stopping controller processes…")

        def stop_children() -> None:
            for controller in controllers:
                try:
                    controller.stop(timeout=1.0)
                except Exception:
                    pass
            self._close_done.set()

        threading.Thread(target=stop_children, daemon=True).start()
        self.root.after(100, self._finish_close)

    def _finish_close(self) -> None:
        if self._close_done.is_set():
            self.root.destroy()
        else:
            self.root.after(100, self._finish_close)


def main() -> None:
    root = tk.Tk()
    ControllerTestApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
