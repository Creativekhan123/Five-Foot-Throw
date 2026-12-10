"""Background-threaded TCP client for wireless ESP32 communication."""

from __future__ import annotations

import json
import queue
import socket
import threading
import time
from dataclasses import dataclass
from typing import Optional

import config


@dataclass
class TelemetryData:
    sensor: str = "MPU6050"
    state: str = "IDLE"
    sensor_ok: bool = False
    valid: bool = True
    stationary: bool = True
    max_height_m: float = 0.0
    sample_hz: float = 0.0
    warning: str = ""
    uptime_ms: int = 0


@dataclass
class ClientEvent:
    """Message passed from the background network thread to the GUI thread."""

    kind: str  # "connection" | "telemetry" | "ack" | "error"
    status: str = ""
    message: str = ""
    telemetry: Optional[TelemetryData] = None
    cmd: str = ""
    ok: bool = True


class ESP32Client:
    """Manages a persistent newline-delimited JSON TCP link with the ESP32.

    All blocking socket I/O runs on a daemon thread so the CustomTkinter UI
    never freezes. Unexpected Wi-Fi drops trigger automatic reconnection
    without resetting the measurement on the ESP32.
    """

    def __init__(self) -> None:
        self.events: queue.Queue[ClientEvent] = queue.Queue()
        self._cmd_queue: queue.Queue[str] = queue.Queue()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._sock: Optional[socket.socket] = None
        self._host: str = config.DEFAULT_ESP32_IP
        self._port: int = config.ESP32_TCP_PORT
        self._connected: bool = False

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    def connect(self, host: str, port: int = config.ESP32_TCP_PORT) -> None:
        """Start connecting to the ESP32 on a background thread."""
        self.disconnect(silent=True)
        self._host = host.strip()
        self._port = port
        self._stop_event.clear()
        self._clear_cmd_queue()

        self._thread = threading.Thread(
            target=self._worker_loop,
            name="ESP32-TCP-Client",
            daemon=True,
        )
        self._thread.start()

    def disconnect(self, silent: bool = False) -> None:
        """Stop the background thread and close the socket cleanly."""
        self._stop_event.set()
        self._close_socket()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None
        self._set_connected(False)
        if not silent:
            self._emit(ClientEvent(kind="connection", status="DISCONNECTED", message="Disconnected"))

    def send_command(self, cmd: str) -> bool:
        """Queue a command (START, STOP, RESET, STATUS, PING) to send to the ESP32."""
        if not self.is_connected:
            return False
        self._cmd_queue.put(cmd.strip().upper())
        return True

    def send_start(self) -> bool:
        return self.send_command("START")

    def send_stop(self) -> bool:
        return self.send_command("STOP")

    def send_reset(self) -> bool:
        return self.send_command("RESET")

    # ------------------------------------------------------------------
    # Internal networking loop (runs on background thread only)
    # ------------------------------------------------------------------
    def _set_connected(self, value: bool) -> None:
        with self._lock:
            self._connected = value

    def _close_socket(self) -> None:
        with self._lock:
            sock = self._sock
            self._sock = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    def _clear_cmd_queue(self) -> None:
        while not self._cmd_queue.empty():
            try:
                self._cmd_queue.get_nowait()
            except queue.Empty:
                break

    def _emit(self, event: ClientEvent) -> None:
        self.events.put(event)

    def _worker_loop(self) -> None:
        first_attempt = True

        while not self._stop_event.is_set():
            status_label = "CONNECTING" if first_attempt else "RECONNECTING"
            self._emit(
                ClientEvent(
                    kind="connection",
                    status=status_label,
                    message=f"{'Connecting' if first_attempt else 'Reconnecting'} to {self._host}:{self._port}...",
                )
            )
            first_attempt = False

            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(config.CONNECT_TIMEOUT_S)
            try:
                sock.connect((self._host, self._port))
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(config.SOCKET_READ_TIMEOUT_S)
            except OSError as exc:
                try:
                    sock.close()
                except OSError:
                    pass
                self._set_connected(False)
                self._emit(
                    ClientEvent(
                        kind="connection",
                        status="RECONNECTING",
                        message=f"Unable to reach {self._host}:{self._port} ({exc})",
                    )
                )
                self._wait_or_stop(config.RECONNECT_DELAY_S)
                continue

            with self._lock:
                self._sock = sock
            self._set_connected(True)
            self._emit(
                ClientEvent(
                    kind="connection",
                    status="CONNECTED",
                    message=f"Connected to {self._host}:{self._port}",
                )
            )

            self._session_loop(sock)

            self._close_socket()
            self._set_connected(False)
            if not self._stop_event.is_set():
                self._emit(
                    ClientEvent(
                        kind="connection",
                        status="RECONNECTING",
                        message="Connection lost; reconnecting (ESP32 measurement preserved)...",
                    )
                )
                self._wait_or_stop(config.RECONNECT_DELAY_S)

    def _session_loop(self, sock: socket.socket) -> None:
        rx_buf = ""
        last_rx_time = time.monotonic()
        last_ping_time = last_rx_time

        while not self._stop_event.is_set():
            # 1. Flush any queued outbound commands
            while not self._cmd_queue.empty():
                try:
                    cmd = self._cmd_queue.get_nowait()
                except queue.Empty:
                    break
                try:
                    sock.sendall((cmd + "\n").encode("ascii"))
                except OSError:
                    return

            # 2. Periodic keep-alive ping
            now = time.monotonic()
            if now - last_ping_time >= config.HEARTBEAT_INTERVAL_S:
                last_ping_time = now
                try:
                    sock.sendall(b"PING\n")
                except OSError:
                    return

            # 3. Read incoming bytes with short timeout
            try:
                chunk = sock.recv(2048)
                if not chunk:
                    return  # Clean remote close
                last_rx_time = time.monotonic()
                rx_buf += chunk.decode("utf-8", errors="replace")

                while "\n" in rx_buf:
                    line, rx_buf = rx_buf.split("\n", 1)
                    line = line.strip()
                    if line:
                        self._handle_json_line(line)
            except socket.timeout:
                if time.monotonic() - last_rx_time > config.LINK_STALE_TIMEOUT_S:
                    return  # Link silently stalled (e.g. Wi-Fi out of range)
            except OSError:
                return

    def _handle_json_line(self, line: str) -> None:
        try:
            payload = json.loads(line)
        except json.JSONDecodeError:
            return

        msg_type = payload.get("type")
        if msg_type == "telemetry":
            t = TelemetryData(
                sensor=str(payload.get("sensor", "MPU6050")),
                state=str(payload.get("state", "UNKNOWN")),
                sensor_ok=bool(payload.get("sensor_ok", False)),
                valid=bool(payload.get("valid", True)),
                stationary=bool(payload.get("stationary", True)),
                max_height_m=float(payload.get("max_height_m", 0.0)),
                sample_hz=float(payload.get("sample_hz", 0.0)),
                warning=str(payload.get("warning", "")),
                uptime_ms=int(payload.get("uptime_ms", 0)),
            )
            self._emit(ClientEvent(kind="telemetry", telemetry=t))
        elif msg_type == "ack":
            self._emit(
                ClientEvent(
                    kind="ack",
                    cmd=str(payload.get("cmd", "")),
                    ok=bool(payload.get("ok", False)),
                    message=str(payload.get("note", "")),
                )
            )

    def _wait_or_stop(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while not self._stop_event.is_set() and time.monotonic() < deadline:
            time.sleep(0.1)
