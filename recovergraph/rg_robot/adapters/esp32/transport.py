"""Transports for the ESP32 protocol (platform spec §6.3).

USB serial and TCP carry newline-framed JSON. ``PipeTransport`` provides
an in-memory pair so the host adapter and the simulated device (or the
conformance tests) can be wired together without hardware — the same
pattern IRobots used for its arm emulator, absorbed here as first-class
test infrastructure.
"""
from __future__ import annotations

import queue
import threading
from abc import ABC, abstractmethod


class TransportError(RuntimeError):
    """Transport-level failure (open, write or read)."""


class Transport(ABC):
    """One end of a newline-framed link."""

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def is_open(self) -> bool: ...

    @abstractmethod
    def send_line(self, line: str) -> None: ...

    @abstractmethod
    def read_line(self, timeout: float | None = 1.0) -> str | None:
        """Return one line, or ``None`` on timeout. Raises
        ``TransportError`` when the link fails while waiting."""

    @property
    @abstractmethod
    def name(self) -> str: ...


class SerialTransport(Transport):
    """USB serial transport (pyserial; optional at test time)."""

    def __init__(self, port: str, baud_rate: int = 115200):
        self.port = port
        self.baud_rate = baud_rate
        self._serial = None

    @staticmethod
    def discover() -> list[dict]:
        """List serial ports visible to this local runtime process."""
        try:
            from serial.tools import list_ports
        except ImportError as exc:  # pragma: no cover - optional hardware extra
            raise TransportError(
                "pyserial is required for serial discovery (pip install pyserial)"
            ) from exc
        devices = []
        for port in list_ports.comports():
            devices.append({
                "device": port.device,
                "description": port.description,
                "manufacturer": port.manufacturer,
                "product": port.product,
                "serial_number": port.serial_number,
                "vid": port.vid,
                "pid": port.pid,
            })
        return devices

    def open(self) -> None:
        try:
            import serial  # pyserial
        except ImportError as exc:  # pragma: no cover - environment
            raise TransportError(
                "pyserial is required for serial transport "
                "(pip install pyserial)") from exc
        self._serial = serial.Serial(self.port, self.baud_rate, timeout=0.05)
        self._serial.reset_input_buffer()

    def close(self) -> None:
        if self._serial is not None:
            self._serial.close()
            self._serial = None

    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def send_line(self, line: str) -> None:
        if self._serial is None:
            raise TransportError("serial transport not open")
        self._serial.write((line + "\n").encode("utf-8"))
        self._serial.flush()

    def read_line(self, timeout: float | None = 1.0) -> str | None:
        if self._serial is None:
            raise TransportError("serial transport not open")
        previous_timeout = self._serial.timeout
        try:
            self._serial.timeout = timeout
            raw = self._serial.readline()
        finally:
            self._serial.timeout = previous_timeout
        if not raw:
            return None
        try:
            return raw.decode("utf-8").rstrip("\\r\\n")
        except UnicodeDecodeError as exc:
            raise TransportError("serial device emitted non-UTF-8 data") from exc

    @property
    def name(self) -> str:
        return f"serial://{self.port}@{self.baud_rate}"


class TcpTransport(Transport):
    """TCP transport for WiFi-attached controllers (§6.3)."""

    def __init__(self, host: str, port: int = 3333):
        self.host = host
        self.port = port
        self._sock = None
        self._buffer = b""

    def open(self) -> None:
        import socket
        self._sock = socket.create_connection((self.host, self.port),
                                              timeout=5.0)
        self._buffer = b""

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def is_open(self) -> bool:
        return self._sock is not None

    def send_line(self, line: str) -> None:
        if self._sock is None:
            raise TransportError("tcp transport not open")
        self._sock.sendall((line + "\n").encode("utf-8"))

    def read_line(self, timeout: float | None = 1.0) -> str | None:
        if self._sock is None:
            raise TransportError("tcp transport not open")
        if timeout is not None:
            self._sock.settimeout(timeout)
        while b"\n" not in self._buffer:
            chunk = self._sock.recv(4096)
            if not chunk:
                raise TransportError("tcp link closed by peer")
            self._buffer += chunk
        line, _, self._buffer = self._buffer.partition(b"\n")
        return line.decode("utf-8").strip()

    @property
    def name(self) -> str:
        return f"tcp://{self.host}:{self.port}"


class PipeTransport(Transport):
    """In-memory transport end; ``PipeTransport.pair()`` yields two ends of
    the same wire. Used by tests and the simulated device (§17.2 fake
    hardware adapter)."""

    def __init__(self, inbox: queue.Queue[str], peer: queue.Queue[str]):
        self._inbox = inbox
        self._outbox = peer
        self._open = True
        self._lock = threading.Lock()

    @staticmethod
    def pair() -> tuple[PipeTransport, PipeTransport]:
        a_to_b: queue.Queue[str] = queue.Queue()
        b_to_a: queue.Queue[str] = queue.Queue()
        return PipeTransport(b_to_a, a_to_b), PipeTransport(a_to_b, b_to_a)

    def open(self) -> None:
        self._open = True

    def close(self) -> None:
        with self._lock:
            self._open = False

    def is_open(self) -> bool:
        return self._open

    def send_line(self, line: str) -> None:
        if not self._open:
            raise TransportError("pipe transport closed")
        self._outbox.put(line)

    def read_line(self, timeout: float | None = 1.0) -> str | None:
        if not self._open:
            raise TransportError("pipe transport closed")
        try:
            return self._inbox.get(timeout=timeout)
        except queue.Empty:
            return None

    @property
    def name(self) -> str:
        return "pipe://in-memory"
