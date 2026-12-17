"""Headless FAST-LIO candidate ordering and fallback."""
import asyncio
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import mission_backend as backend
from auto_relocalization import LastPoseStore


@pytest.mark.parametrize("lock_on", [1, 2, None])
def test_fast_lio_candidate_order(monkeypatch, tmp_path, lock_on):
    async def inline(fn, *args):
        return fn(*args)

    monkeypatch.setattr(backend, "asyncio", SimpleNamespace(to_thread=inline))
    path = str(tmp_path / "active.pcd")
    store = LastPoseStore(tmp_path / "poses.json")
    assert store.save(path, 1, 0, 0)
    state = SimpleNamespace(lock=threading.Lock(), ros_ready=True, loc={"map_path": path})
    worker = Mock()
    runtime = SimpleNamespace(
        get_state=lambda: state, get_processes=lambda: SimpleNamespace(desk_mode="loc"),
        get_worker=lambda: worker, active_backend=lambda: "fast_lio",
        get_pose_store=lambda: store, get_saved_route=lambda: None,
        get_grid=lambda: (np.zeros((4, 4)), 0, 0, 1),
        report_candidate=lambda candidate: "map", report_localization=Mock(),
        push_log=Mock(), notice=Mock())
    monkeypatch.setattr(backend, "_runtime", runtime, raising=False)
    scan = AsyncMock(return_value=np.zeros((20, 2)))
    monkeypatch.setattr(backend, "_capture_body_scan_2d", scan)
    result = SimpleNamespace(ambiguous=False, candidates=[SimpleNamespace(x=2, y=0, yaw=0)])
    monkeypatch.setattr(backend, "global_scan_search_2d", Mock(return_value=result))
    locks = [{"valid": True} if i == lock_on else None for i in (1, 2)]
    monkeypatch.setattr(backend, "_wait_for_fast_lio_valid", AsyncMock(side_effect=locks))

    assert asyncio.run(backend.run_auto_relocalization()) is (lock_on is not None)
    calls = worker.request_initialpose.call_args_list
    assert [call.args[0] for call in calls] == ([1] if lock_on == 1 else [1, 2])
    assert scan.await_count == (0 if lock_on == 1 else 1)
    assert runtime.notice.call_args.args[1] == ("success" if lock_on else "warning")
