"""Unit tests for the crash-safe per-robot task journal."""
from __future__ import annotations

import pytest

from rg_runtime.orchestration.task_store import (
    TaskRunStore,
    TaskStoreConflictError,
    TaskStoreError,
)


def _snapshot(robot_id="robot-a", owner_id="operator-a", task_id="task-" + "a" * 32):
    return {
        "schema_version": 1,
        "robot_id": robot_id,
        "task_id": task_id,
        "owner_id": owner_id,
        "created_at": 1700000000.0,
        "status": "ready",
        "steps": {},
    }


def test_task_run_store_commits_snapshot_and_event_together(tmp_path):
    store = TaskRunStore(tmp_path / "tasks.sqlite3", robot_id="robot-a")
    revision = store.save_task(
        task_id="task-" + "a" * 32,
        owner_id="operator-a",
        snapshot=_snapshot(),
        expected_revision=0,
        event_type="task_created",
        event_payload={"source": "test"},
    )
    assert revision == 1
    task = store.load_tasks()[0]
    assert task["revision"] == 1
    assert task["snapshot"]["status"] == "ready"
    events = store.list_events(task["task_id"], owner_id="operator-a")
    assert len(events) == 1
    assert events[0]["revision"] == 1
    assert events[0]["event_type"] == "task_created"


def test_stale_revision_cannot_overwrite_task_or_append_event(tmp_path):
    store = TaskRunStore(tmp_path / "tasks.sqlite3", robot_id="robot-a")
    task_id = "task-" + "b" * 32
    store.save_task(
        task_id=task_id,
        owner_id="operator-a",
        snapshot=_snapshot(task_id=task_id),
        expected_revision=0,
        event_type="task_created",
    )
    changed = _snapshot(task_id=task_id)
    changed["status"] = "blocked"
    with pytest.raises(TaskStoreConflictError, match="revision conflict"):
        store.save_task(
            task_id=task_id,
            owner_id="operator-a",
            snapshot=changed,
            expected_revision=0,
            event_type="stale_update",
        )
    task = store.load_tasks()[0]
    assert task["revision"] == 1
    assert task["status"] == "ready"
    assert [event["event_type"] for event in store.list_events(
        task_id, owner_id="operator-a"
    )] == ["task_created"]


def test_task_owner_cannot_be_changed_by_snapshot_update(tmp_path):
    store = TaskRunStore(tmp_path / "tasks.sqlite3", robot_id="robot-a")
    task_id = "task-" + "c" * 32
    store.save_task(
        task_id=task_id,
        owner_id="operator-a",
        snapshot=_snapshot(task_id=task_id),
        expected_revision=0,
        event_type="task_created",
    )
    changed = _snapshot(owner_id="operator-b", task_id=task_id)
    with pytest.raises(TaskStoreConflictError, match="different operator"):
        store.save_task(
            task_id=task_id,
            owner_id="operator-b",
            snapshot=changed,
            expected_revision=1,
            event_type="owner_transfer",
        )
    assert store.list_events(task_id, owner_id="operator-a")[0]["revision"] == 1
    with pytest.raises(KeyError):
        store.list_events(task_id, owner_id="operator-b")


def test_task_store_scopes_same_task_id_by_robot(tmp_path):
    path = tmp_path / "tasks.sqlite3"
    task_id = "task-" + "d" * 32
    robot_a = TaskRunStore(path, robot_id="robot-a")
    robot_b = TaskRunStore(path, robot_id="robot-b")
    robot_a.save_task(
        task_id=task_id,
        owner_id="operator-a",
        snapshot=_snapshot(robot_id="robot-a", task_id=task_id),
        expected_revision=0,
        event_type="task_created",
    )
    robot_b.save_task(
        task_id=task_id,
        owner_id="operator-a",
        snapshot=_snapshot(robot_id="robot-b", task_id=task_id),
        expected_revision=0,
        event_type="task_created",
    )
    assert len(robot_a.load_tasks()) == 1
    assert len(robot_b.load_tasks()) == 1
    assert robot_a.load_tasks()[0]["snapshot"]["robot_id"] == "robot-a"
    assert robot_b.load_tasks()[0]["snapshot"]["robot_id"] == "robot-b"


def test_task_store_rejects_non_object_event_payload(tmp_path):
    store = TaskRunStore(tmp_path / "tasks.sqlite3", robot_id="robot-a")
    task_id = "task-" + "e" * 32
    with pytest.raises(TaskStoreError, match="event_payload"):
        store.save_task(
            task_id=task_id,
            owner_id="operator-a",
            snapshot=_snapshot(task_id=task_id),
            expected_revision=0,
            event_type="task_created",
            event_payload=["not", "an", "object"],
        )
    assert store.load_tasks() == []





def test_task_store_rejects_invalid_snapshot_schema_and_status(tmp_path):
    store = TaskRunStore(tmp_path / "tasks.sqlite3", robot_id="robot-a")
    task_id = "task-" + "f" * 32
    bad_schema = _snapshot(task_id=task_id)
    bad_schema["schema_version"] = True
    with pytest.raises(TaskStoreError, match="schema_version"):
        store.save_task(
            task_id=task_id,
            owner_id="operator-a",
            snapshot=bad_schema,
            expected_revision=0,
            event_type="task_created",
        )

    bad_status = _snapshot(task_id=task_id)
    bad_status["status"] = ""
    with pytest.raises(TaskStoreError, match="status"):
        store.save_task(
            task_id=task_id,
            owner_id="operator-a",
            snapshot=bad_status,
            expected_revision=0,
            event_type="task_created",
        )
    assert store.load_tasks() == []
