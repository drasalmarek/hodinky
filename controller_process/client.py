"""Parent-side helper that launches one controller process and calls its REST API."""

from __future__ import annotations

from collections import deque
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


class ControllerProcess:
    """Launch and control a separate BLE/REST process for one watch.

    Example::

        controller = ControllerProcess("AA:BB:CC:DD:EE:FF", sensor_mask=3)
        controller.start()                   # Chooses an available local port
        print(controller.queue_info())
        new_blocks = controller.pop_blocks(32)
        controller.stop()

    The REST methods are synchronous. GUI or asyncio applications should call
    them from a worker thread instead of their UI/event-loop thread.
    """

    def __init__(
        self,
        address: str,
        sensor_mask: int = 3,
        *,
        device_id: str | None = None,
        host: str = "127.0.0.1",
        port: int = 0,
        python_executable: str | None = None,
        queue_capacity: int = 20_000,
        startup_timeout: float = 25.0,
        request_timeout: float = 3.0,
    ) -> None:
        if not address or not address.strip():
            raise ValueError("address cannot be empty")
        if sensor_mask not in (1, 2, 3):
            raise ValueError("sensor_mask must be 1 (BNO), 2 (BMI), or 3 (both)")
        if not 0 <= port <= 65535:
            raise ValueError("port must be between 0 and 65535")

        self.address = address.strip()
        self.sensor_mask = sensor_mask
        self.device_id = device_id or self.address
        self.host = host
        self.port = port
        self.python_executable = python_executable or sys.executable
        self.queue_capacity = queue_capacity
        self.startup_timeout = startup_timeout
        self.request_timeout = request_timeout

        self.process: subprocess.Popen[str] | None = None
        self._reader_thread: threading.Thread | None = None
        self._events: queue.Queue[dict[str, Any] | str] = queue.Queue()
        self._recent_logs: deque[dict[str, Any] | str] = deque(maxlen=500)
        self._ready = threading.Event()
        self._lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._stop_requested = False
        self._ready_info: dict[str, Any] | None = None
        self._start_error: str | None = None
        self.status = "stopped"

    @property
    def is_running(self) -> bool:
        return self.process is not None and self.process.poll() is None

    @property
    def api_url(self) -> str:
        if self.port <= 0:
            raise RuntimeError("Controller process has not published its API port")
        return f"http://{self.host}:{self.port}"

    @property
    def pid(self) -> int | None:
        return self.process.pid if self.process is not None else None

    def start(self, timeout: float | None = None) -> dict[str, Any]:
        """Start the child process and wait until its REST API is listening."""
        script = Path(__file__).with_name("main.py")
        command = [
            self.python_executable,
            str(script),
            "--address", self.address,
            "--sensor-mask", str(self.sensor_mask),
            "--device-id", self.device_id,
            "--host", self.host,
            "--port", str(self.port),
            "--queue-capacity", str(self.queue_capacity),
        ]
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0) if os.name == "nt" else 0
        with self._lifecycle_lock:
            if self._stop_requested:
                raise RuntimeError("This controller process has been stopped")
            if self.is_running:
                if self._ready_info is not None:
                    return dict(self._ready_info)
                raise RuntimeError("Controller process is already starting")
            self._ready.clear()
            self._start_error = None
            self._ready_info = None
            self.status = "starting"
            self.process = subprocess.Popen(
                command,
                cwd=str(script.parent.parent),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                creationflags=creationflags,
            )
        self._reader_thread = threading.Thread(
            target=self._read_child_output,
            name=f"controller-log-{self.address}",
            daemon=True,
        )
        self._reader_thread.start()

        wait_seconds = self.startup_timeout if timeout is None else timeout
        # Polling the process as well as the ready event catches early import
        # errors promptly instead of waiting for the full startup timeout.
        elapsed = 0.0
        while elapsed < wait_seconds:
            if self._ready.wait(timeout=0.1):
                if self._ready_info is None:
                    raise RuntimeError(self._start_error or "Controller failed to start")
                self.status = "reconnecting"
                return dict(self._ready_info)
            if self.process.poll() is not None:
                raise RuntimeError(self._start_error or "Controller process exited before API startup")
            elapsed += 0.1

        self.stop()
        raise TimeoutError(f"Controller API did not start within {wait_seconds:g} seconds")

    def _read_child_output(self) -> None:
        process = self.process
        if process is None or process.stdout is None:
            return
        for line in process.stdout:
            stripped = line.strip()
            if not stripped:
                continue
            try:
                item: dict[str, Any] | str = json.loads(stripped)
            except json.JSONDecodeError:
                item = stripped
            with self._lock:
                self._recent_logs.append(item)
            self._events.put(item)

            if isinstance(item, dict):
                event = item.get("event")
                if event == "ready":
                    with self._lock:
                        self._ready_info = item
                        self.host = str(item.get("host", self.host))
                        self.port = int(item["port"])
                    self._ready.set()
                elif event == "status":
                    self.status = str(item.get("status", self.status))
                elif event == "fatal":
                    self._start_error = str(item.get("error", "Controller process failed"))
                    self._ready.set()

    def drain_events(self, limit: int = 100) -> list[dict[str, Any] | str]:
        events: list[dict[str, Any] | str] = []
        for _ in range(max(0, limit)):
            try:
                events.append(self._events.get_nowait())
            except queue.Empty:
                break
        return events

    def recent_logs(self) -> list[dict[str, Any] | str]:
        with self._lock:
            return list(self._recent_logs)

    def _request(self, method: str, path: str,
                 payload: dict[str, Any] | None = None) -> dict[str, Any]:
        body = None if payload is None else json.dumps(payload).encode("utf-8")
        headers = {"Accept": "application/json"}
        if body is not None:
            headers["Content-Type"] = "application/json"
        request = Request(self.api_url + path, data=body, headers=headers, method=method)
        try:
            with urlopen(request, timeout=self.request_timeout) as response:
                result = json.loads(response.read().decode("utf-8"))
        except HTTPError as exc:
            details = exc.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"Controller API returned HTTP {exc.code}: {details}") from exc
        except URLError as exc:
            raise RuntimeError(f"Controller API unavailable: {exc.reason}") from exc
        if not isinstance(result, dict):
            raise RuntimeError("Controller API returned an invalid response")
        return result

    def health(self) -> dict[str, Any]:
        return self._request("GET", "/health")

    def queue_info(self) -> dict[str, Any]:
        return self._request("GET", "/queue")

    def queue_length(self) -> int:
        return int(self.queue_info()["queue_size"])

    def pop_response(self, count: int = 1) -> dict[str, Any]:
        if isinstance(count, bool) or not isinstance(count, int) or count < 0:
            raise ValueError("count must be a non-negative integer")
        return self._request("POST", "/pop", {"count": count})

    def pop_blocks(self, count: int = 1) -> list[dict[str, Any]]:
        return list(self.pop_response(count).get("blocks", []))

    def stop_measurement(self) -> dict[str, Any]:
        """Stop sampling while keeping the BLE connection open for a new selection."""
        return self._request("POST", "/stop-measurement", {})

    def select_sensors(self, sensor_mask: int) -> dict[str, Any]:
        """Select sensors on the active BLE connection and resume sampling."""
        if isinstance(sensor_mask, bool) or sensor_mask not in (1, 2, 3):
            raise ValueError("sensor_mask must be 1 (BNO), 2 (BMI), or 3 (both)")
        result = self._request("POST", "/select-sensors", {"sensor_mask": sensor_mask})
        self.sensor_mask = sensor_mask
        return result

    def stop(self, timeout: float = 3.0) -> None:
        with self._lifecycle_lock:
            self._stop_requested = True
            process = self.process
        if process is None:
            self.status = "stopped"
            return

        if process.poll() is None and self.port > 0:
            try:
                self._request("POST", "/shutdown", {})
            except Exception:
                pass
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=timeout)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=timeout)
        elif process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=timeout)

        self.status = "stopped"
        if self._reader_thread is not None and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=0.2)

    def __enter__(self) -> "ControllerProcess":
        self.start()
        return self

    def __exit__(self, _exc_type: Any, _exc: Any, _tb: Any) -> None:
        self.stop()
