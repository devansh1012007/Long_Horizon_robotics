"""Cross-process exclusive ownership lock for a local robot runtime.

The lock coordinates cooperating processes on one host. It is not a physical
emergency stop, a distributed lock, or protection against programs that bypass
this runtime and talk directly to the robot controller.
"""
from __future__ import annotations

import errno
import hashlib
import json
import os
import socket
import tempfile
import threading
import time
from pathlib import Path
from typing import Any


class RuntimeInstanceLockError(RuntimeError):
    """Another process owns the robot, or its ownership lock cannot be used."""


def default_runtime_instance_lock_path(robot_id: str) -> Path:
    """Return a stable per-user lock path for a robot on this host."""
    if not isinstance(robot_id, str) or not robot_id.strip():
        raise ValueError("robot_id is required for a runtime ownership lock")
    digest = hashlib.sha256(robot_id.encode("utf-8")).hexdigest()
    xdg_runtime = os.environ.get("XDG_RUNTIME_DIR")
    if xdg_runtime:
        root = Path(xdg_runtime).expanduser() / "recovergraph" / "robot-locks"
    else:
        uid = str(os.getuid()) if hasattr(os, "getuid") else "user"
        root = Path(tempfile.gettempdir()) / f"recovergraph-runtime-locks-{uid}"
    root.mkdir(parents=True, exist_ok=True, mode=0o700)
    if os.name != "nt":
        try:
            os.chmod(root, 0o700)
        except OSError:
            pass
    return root / f"{digest}.lock"


class RuntimeInstanceLock:
    """Non-blocking advisory lock held while one runtime owns an adapter."""

    def __init__(self, path: str | Path):
        self.path = Path(path).expanduser()
        self._fd: int | None = None
        self._metadata: dict[str, Any] | None = None
        self._guard = threading.RLock()

    @property
    def held(self) -> bool:
        return self._fd is not None

    def _read_holder(self, fd: int) -> dict[str, Any] | None:
        try:
            if hasattr(os, "pread"):
                raw = os.pread(fd, 4096, 0)
            else:
                position = os.lseek(fd, 0, os.SEEK_CUR)
                os.lseek(fd, 0, os.SEEK_SET)
                raw = os.read(fd, 4096)
                os.lseek(fd, position, os.SEEK_SET)
            value = json.loads(raw.decode("utf-8"))
            return value if isinstance(value, dict) else None
        except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValueError):
            return None

    def acquire(self, *, robot_id: str, runtime_id: str) -> dict[str, Any]:
        if not isinstance(robot_id, str) or not robot_id.strip():
            raise ValueError("robot_id is required")
        if not isinstance(runtime_id, str) or not runtime_id.strip():
            raise ValueError("runtime_id is required")

        with self._guard:
            if self._fd is not None:
                current = self._metadata or {}
                if (
                    current.get("robot_id") != robot_id
                    or current.get("runtime_id") != runtime_id
                ):
                    raise RuntimeInstanceLockError(
                        "this lock object already owns a different robot/runtime identity"
                    )
                raise RuntimeInstanceLockError(
                    "this lock object already holds its runtime ownership lock"
                )

            try:
                self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
                flags = os.O_CREAT | os.O_RDWR
                if hasattr(os, "O_CLOEXEC"):
                    flags |= os.O_CLOEXEC
                if hasattr(os, "O_NOFOLLOW"):
                    flags |= os.O_NOFOLLOW
                fd = os.open(self.path, flags, 0o600)
            except OSError as exc:
                raise RuntimeInstanceLockError(
                    f"cannot open runtime ownership lock {self.path}: {exc}"
                ) from exc

            try:
                if os.name == "nt":
                    import msvcrt

                    if os.fstat(fd).st_size == 0:
                        os.write(fd, b"\0")
                    os.lseek(fd, 0, os.SEEK_SET)
                    msvcrt.locking(fd, msvcrt.LK_NBLCK, 1)
                else:
                    import fcntl

                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as exc:
                holder = self._read_holder(fd)
                os.close(fd)
                details = ""
                if holder:
                    details = (
                        f"; owner pid={holder.get('pid')}, "
                        f"runtime_id={holder.get('runtime_id')}"
                    )
                if exc.errno in {errno.EACCES, errno.EAGAIN} or isinstance(
                    exc, BlockingIOError
                ):
                    raise RuntimeInstanceLockError(
                        f"robot {robot_id!r} already has an active local runtime "
                        f"(lock {self.path}{details})"
                    ) from exc
                raise RuntimeInstanceLockError(
                    f"cannot acquire runtime ownership lock {self.path}: {exc}"
                ) from exc

            metadata = {
                "robot_id": robot_id,
                "runtime_id": runtime_id,
                "pid": os.getpid(),
                "host": socket.gethostname(),
                "acquired_at_unix": time.time(),
            }
            try:
                encoded = json.dumps(
                    metadata,
                    sort_keys=True,
                    separators=(",", ":"),
                    ensure_ascii=False,
                    allow_nan=False,
                ).encode("utf-8")
                if os.name != "nt" and hasattr(os, "fchmod"):
                    os.fchmod(fd, 0o600)
                os.ftruncate(fd, 0)
                os.lseek(fd, 0, os.SEEK_SET)
                written = 0
                while written < len(encoded):
                    count = os.write(fd, encoded[written:])
                    if count <= 0:
                        raise OSError("short write while recording runtime lock owner")
                    written += count
                os.fsync(fd)
            except (OSError, TypeError, ValueError) as exc:
                try:
                    if os.name == "nt":
                        import msvcrt
                        os.lseek(fd, 0, os.SEEK_SET)
                        msvcrt.locking(fd, msvcrt.LK_UNLCK, 1)
                    else:
                        import fcntl
                        fcntl.flock(fd, fcntl.LOCK_UN)
                finally:
                    os.close(fd)
                raise RuntimeInstanceLockError(
                    f"cannot persist runtime ownership metadata: {exc}"
                ) from exc

            self._fd = fd
            self._metadata = metadata
            return dict(metadata)

    def release(self) -> None:
        with self._guard:
            fd = self._fd
            if fd is None:
                return
            try:
                if os.name == "nt":
                    import msvcrt
                    os.lseek(fd, 0, os.SEEK_SET)
                    msvcrt.locking(fd, msvcrt.LK_UNLCK, 1)
                else:
                    import fcntl
                    fcntl.flock(fd, fcntl.LOCK_UN)
            except OSError:
                # Closing the descriptor also releases the OS advisory lock.
                pass
            finally:
                os.close(fd)
                self._fd = None
                self._metadata = None

    def diagnostics(self) -> dict[str, Any]:
        with self._guard:
            return {
                "enabled": True,
                "held": self._fd is not None,
                "path": str(self.path),
                "owner": dict(self._metadata) if self._metadata else None,
            }

    # Do not release from __del__. The runtime may be discarded while an adapter
    # is still physically connected. Explicit teardown releases the lock; OS
    # process exit closes the descriptor if the host process crashes.
