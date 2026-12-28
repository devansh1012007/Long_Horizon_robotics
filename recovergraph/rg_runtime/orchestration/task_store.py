"""Crash-safe SQLite persistence for Robot Studio manipulation tasks."""
from __future__ import annotations

import json
import sqlite3
import threading
import time
from pathlib import Path
from typing import Any


class TaskStoreError(RuntimeError):
    """The durable task journal could not be read or updated safely."""


class TaskStoreConflictError(TaskStoreError):
    """A task snapshot was updated from a stale revision."""


def _encode_json(value: Any) -> str:
    try:
        return json.dumps(
            value,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            allow_nan=False,
        )
    except (TypeError, ValueError) as exc:
        raise TaskStoreError(f"task state is not finite JSON: {exc}") from exc


class TaskRunStore:
    """Per-robot SQLite snapshot + append-only task transition journal."""

    def __init__(self, path: str | Path, *, robot_id: str):
        if not isinstance(robot_id, str) or not robot_id.strip():
            raise ValueError("robot_id is required for task persistence")
        self.path = Path(path).expanduser()
        if self.path.exists() and self.path.is_dir():
            raise TaskStoreError(f"task store path is a directory: {self.path}")
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            raise TaskStoreError(f"cannot create task store directory: {exc}") from exc
        self.robot_id = robot_id
        self._lock = threading.RLock()
        self._initialize()

    def _connect(self) -> sqlite3.Connection:
        connection = None
        try:
            connection = sqlite3.connect(
                self.path,
                timeout=10.0,
                isolation_level=None,
            )
            connection.row_factory = sqlite3.Row
            connection.execute("PRAGMA busy_timeout = 10000")
            connection.execute("PRAGMA foreign_keys = ON")
            connection.execute("PRAGMA synchronous = FULL")
            return connection
        except sqlite3.Error as exc:
            if connection is not None:
                connection.close()
            raise TaskStoreError(f"cannot open task store {self.path}: {exc}") from exc

    def _initialize(self) -> None:
        with self._lock:
            connection = self._connect()
            try:
                connection.execute("PRAGMA journal_mode = WAL")
                connection.execute(
                    """
                    CREATE TABLE IF NOT EXISTS task_runs (
                        robot_id TEXT NOT NULL,
                        task_id TEXT NOT NULL,
                        owner_id TEXT NOT NULL,
                        revision INTEGER NOT NULL CHECK (revision > 0),
                        status TEXT NOT NULL,
                        created_at REAL NOT NULL,
                        updated_at REAL NOT NULL,
                        snapshot_json TEXT NOT NULL,
                        PRIMARY KEY (robot_id, task_id)
                    )
                    """
                )
                connection.execute(
                    """
                    CREATE TABLE IF NOT EXISTS task_events (
                        event_id INTEGER PRIMARY KEY AUTOINCREMENT,
                        robot_id TEXT NOT NULL,
                        task_id TEXT NOT NULL,
                        owner_id TEXT NOT NULL,
                        revision INTEGER NOT NULL CHECK (revision > 0),
                        event_type TEXT NOT NULL,
                        created_at REAL NOT NULL,
                        payload_json TEXT NOT NULL,
                        UNIQUE (robot_id, task_id, revision),
                        FOREIGN KEY (robot_id, task_id)
                            REFERENCES task_runs(robot_id, task_id)
                    )
                    """
                )
                connection.execute(
                    """
                    CREATE INDEX IF NOT EXISTS idx_task_events_owner
                    ON task_events(robot_id, owner_id, task_id, revision)
                    """
                )
                connection.execute("PRAGMA user_version = 1")
            except sqlite3.Error as exc:
                raise TaskStoreError(f"cannot initialize task store: {exc}") from exc
            finally:
                connection.close()

    def save_task(
        self,
        *,
        task_id: str,
        owner_id: str,
        snapshot: dict,
        expected_revision: int,
        event_type: str,
        event_payload: dict | None = None,
    ) -> int:
        if not isinstance(task_id, str) or not task_id:
            raise TaskStoreError("task_id is required")
        if not isinstance(owner_id, str) or not owner_id:
            raise TaskStoreError("owner_id is required")
        if (
            isinstance(expected_revision, bool)
            or not isinstance(expected_revision, int)
            or expected_revision < 0
        ):
            raise TaskStoreError("expected_revision must be a non-negative integer")
        if not isinstance(event_type, str) or not event_type.strip():
            raise TaskStoreError("event_type is required")
        if event_payload is not None and not isinstance(event_payload, dict):
            raise TaskStoreError("event_payload must be a JSON object")
        if not isinstance(snapshot, dict) or snapshot.get("task_id") != task_id:
            raise TaskStoreError("snapshot task_id does not match the requested task")
        if snapshot.get("owner_id") != owner_id or snapshot.get("robot_id") != self.robot_id:
            raise TaskStoreError("snapshot owner or robot identity does not match the task store")
        schema_version = snapshot.get("schema_version")
        if isinstance(schema_version, bool) or schema_version != 1 or not isinstance(schema_version, int):
            raise TaskStoreError("snapshot schema_version must be integer 1")
        status = snapshot.get("status")
        if not isinstance(status, str) or not status.strip():
            raise TaskStoreError("snapshot status must be a non-empty string")
        snapshot_json = _encode_json(snapshot)
        payload_json = _encode_json(event_payload or {})
        now = time.time()

        with self._lock:
            connection = self._connect()
            try:
                connection.execute("BEGIN IMMEDIATE")
                row = connection.execute(
                    """
                    SELECT revision, created_at, owner_id
                    FROM task_runs
                    WHERE robot_id = ? AND task_id = ?
                    """,
                    (self.robot_id, task_id),
                ).fetchone()
                if row is None:
                    if expected_revision != 0:
                        raise TaskStoreConflictError(
                            "task disappeared before its next revision could be committed"
                        )
                    revision = 1
                    created_at = float(snapshot.get("created_at", now))
                    connection.execute(
                        """
                        INSERT INTO task_runs(
                            robot_id, task_id, owner_id, revision, status,
                            created_at, updated_at, snapshot_json
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                        """,
                        (
                            self.robot_id, task_id, owner_id, revision,
                            str(snapshot.get("status", "ready")),
                            created_at, now, snapshot_json,
                        ),
                    )
                else:
                    if row["owner_id"] != owner_id:
                        raise TaskStoreConflictError(
                            "task is already owned by a different operator"
                        )
                    current_revision = int(row["revision"])
                    if current_revision != expected_revision:
                        raise TaskStoreConflictError(
                            f"task revision conflict: expected {expected_revision}, "
                            f"stored {current_revision}"
                        )
                    revision = current_revision + 1
                    updated = connection.execute(
                        """
                        UPDATE task_runs
                        SET revision = ?, status = ?, updated_at = ?, snapshot_json = ?
                        WHERE robot_id = ? AND task_id = ? AND owner_id = ? AND revision = ?
                        """,
                        (
                            revision, str(snapshot.get("status", "ready")), now,
                            snapshot_json, self.robot_id, task_id, owner_id,
                            current_revision,
                        ),
                    )
                    if updated.rowcount != 1:
                        raise TaskStoreConflictError(
                            "task revision changed while its snapshot was being updated"
                        )
                connection.execute(
                    """
                    INSERT INTO task_events(
                        robot_id, task_id, owner_id, revision,
                        event_type, created_at, payload_json
                    ) VALUES (?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        self.robot_id, task_id, owner_id, revision,
                        event_type.strip(), now, payload_json,
                    ),
                )
                connection.execute("COMMIT")
                return revision
            except TaskStoreError:
                if connection.in_transaction:
                    connection.execute("ROLLBACK")
                raise
            except sqlite3.Error as exc:
                if connection.in_transaction:
                    connection.execute("ROLLBACK")
                raise TaskStoreError(f"task transaction failed: {exc}") from exc
            finally:
                connection.close()

    def load_tasks(self) -> list[dict[str, Any]]:
        with self._lock:
            connection = self._connect()
            try:
                rows = connection.execute(
                    """
                    SELECT task_id, owner_id, revision, status,
                           created_at, updated_at, snapshot_json
                    FROM task_runs
                    WHERE robot_id = ?
                    ORDER BY created_at DESC, task_id
                    """,
                    (self.robot_id,),
                ).fetchall()
                result = []
                for row in rows:
                    try:
                        snapshot = json.loads(row["snapshot_json"])
                    except (json.JSONDecodeError, TypeError) as exc:
                        raise TaskStoreError(
                            f"stored task {row['task_id']} has invalid snapshot JSON"
                        ) from exc
                    if not isinstance(snapshot, dict):
                        raise TaskStoreError(
                            f"stored task {row['task_id']} snapshot is not an object"
                        )
                    if (
                        snapshot.get("task_id") != row["task_id"]
                        or snapshot.get("owner_id") != row["owner_id"]
                        or snapshot.get("robot_id") != self.robot_id
                        or snapshot.get("status") != row["status"]
                        or snapshot.get("schema_version") != 1
                    ):
                        raise TaskStoreError(
                            f"stored task {row['task_id']} identity does not match its database row"
                        )
                    result.append({
                        "task_id": row["task_id"],
                        "owner_id": row["owner_id"],
                        "revision": int(row["revision"]),
                        "status": row["status"],
                        "created_at": float(row["created_at"]),
                        "updated_at": float(row["updated_at"]),
                        "snapshot": snapshot,
                    })
                return result
            except sqlite3.Error as exc:
                raise TaskStoreError(f"cannot load persisted tasks: {exc}") from exc
            finally:
                connection.close()

    def list_events(self, task_id: str, *, owner_id: str) -> list[dict[str, Any]]:
        with self._lock:
            connection = self._connect()
            try:
                row = connection.execute(
                    """
                    SELECT 1 FROM task_runs
                    WHERE robot_id = ? AND task_id = ? AND owner_id = ?
                    """,
                    (self.robot_id, task_id, owner_id),
                ).fetchone()
                if row is None:
                    raise KeyError("task is not available to this operator")
                rows = connection.execute(
                    """
                    SELECT revision, event_type, created_at, payload_json
                    FROM task_events
                    WHERE robot_id = ? AND task_id = ? AND owner_id = ?
                    ORDER BY revision ASC
                    """,
                    (self.robot_id, task_id, owner_id),
                ).fetchall()
                events = []
                for row in rows:
                    try:
                        payload = json.loads(row["payload_json"])
                    except (json.JSONDecodeError, TypeError) as exc:
                        raise TaskStoreError(
                            f"stored task event revision {row['revision']} is invalid"
                        ) from exc
                    events.append({
                        "revision": int(row["revision"]),
                        "event_type": row["event_type"],
                        "created_at": float(row["created_at"]),
                        "payload": payload,
                    })
                return events
            except sqlite3.Error as exc:
                raise TaskStoreError(f"cannot read task history: {exc}") from exc
            finally:
                connection.close()
