"""Tests for cross-process local robot runtime ownership locks."""
from __future__ import annotations

import multiprocessing
import os

import pytest

from rg_runtime.local.instance_lock import (
    RuntimeInstanceLock,
    RuntimeInstanceLockError,
    default_runtime_instance_lock_path,
)


def _hold_runtime_lock(path: str, acquired, release):
    lock = RuntimeInstanceLock(path)
    lock.acquire(robot_id="arm-lock-test", runtime_id="runtime-child")
    acquired.set()
    if not release.wait(timeout=15):
        raise RuntimeError("parent did not release child lock in time")
    lock.release()


def test_runtime_instance_lock_blocks_another_lock_holder(tmp_path):
    path = tmp_path / "runtime.lock"
    first = RuntimeInstanceLock(path)
    second = RuntimeInstanceLock(path)
    metadata = first.acquire(
        robot_id="arm-lock-test",
        runtime_id="runtime-first",
    )
    assert metadata["pid"] == os.getpid()
    assert first.diagnostics()["held"] is True

    with pytest.raises(
        RuntimeInstanceLockError,
        match="already has an active local runtime",
    ):
        second.acquire(
            robot_id="arm-lock-test",
            runtime_id="runtime-second",
        )

    first.release()
    metadata = second.acquire(
        robot_id="arm-lock-test",
        runtime_id="runtime-second",
    )
    assert metadata["runtime_id"] == "runtime-second"
    second.release()
    assert not second.held


def test_runtime_instance_lock_is_exclusive_across_processes(tmp_path):
    context = multiprocessing.get_context("spawn")
    path = str(tmp_path / "process-runtime.lock")
    acquired = context.Event()
    release = context.Event()
    process = context.Process(
        target=_hold_runtime_lock,
        args=(path, acquired, release),
    )
    process.start()
    try:
        assert acquired.wait(timeout=10)
        parent_lock = RuntimeInstanceLock(path)
        with pytest.raises(
            RuntimeInstanceLockError,
            match="already has an active local runtime",
        ):
            parent_lock.acquire(
                robot_id="arm-lock-test",
                runtime_id="runtime-parent",
            )
    finally:
        release.set()
        process.join(timeout=10)
        if process.is_alive():
            process.terminate()
            process.join(timeout=5)
    assert process.exitcode == 0

    parent_lock = RuntimeInstanceLock(path)
    parent_lock.acquire(robot_id="arm-lock-test", runtime_id="runtime-parent")
    parent_lock.release()


def test_default_lock_path_is_stable_per_robot_and_separates_robot_ids():
    first = default_runtime_instance_lock_path("arm-a")
    second = default_runtime_instance_lock_path("arm-a")
    other = default_runtime_instance_lock_path("arm-b")
    assert first == second
    assert first != other



def test_lock_object_cannot_be_reused_for_a_different_owner(tmp_path):
    lock = RuntimeInstanceLock(tmp_path / "runtime.lock")
    lock.acquire(robot_id="arm-a", runtime_id="runtime-a")
    with pytest.raises(RuntimeInstanceLockError, match="already holds"):
        lock.acquire(robot_id="arm-a", runtime_id="runtime-a")
    with pytest.raises(RuntimeInstanceLockError, match="different robot/runtime"):
        lock.acquire(robot_id="arm-b", runtime_id="runtime-b")
    assert lock.diagnostics()["owner"]["robot_id"] == "arm-a"
    lock.release()


def test_operating_system_releases_lock_after_child_process_crash(tmp_path):
    context = multiprocessing.get_context("spawn")
    path = str(tmp_path / "crashed-runtime.lock")
    acquired = context.Event()
    release = context.Event()
    process = context.Process(
        target=_hold_runtime_lock,
        args=(path, acquired, release),
    )
    process.start()
    assert acquired.wait(timeout=10)
    process.terminate()
    process.join(timeout=10)
    assert not process.is_alive()
    assert process.exitcode is not None

    parent_lock = RuntimeInstanceLock(path)
    parent_lock.acquire(robot_id="arm-lock-test", runtime_id="runtime-after-crash")
    parent_lock.release()
