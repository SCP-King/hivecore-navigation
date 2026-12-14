"""Regression tests ensuring auto-relocalization enters relocalization session automatically."""
import asyncio
import importlib
import sys
from pathlib import Path
from types import SimpleNamespace

APP_DIR = Path(__file__).resolve().parents[1]
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))


def _load_gui_module():
    return importlib.import_module("slam_lite_gui")


def test_auto_reloc_from_idle_calls_activate_localization_before_initialpose(monkeypatch):
    gui = _load_gui_module()
    calls = []
    sent_poses = []

    class FakeWorker:
        def call_service(self, key, label, cb):
            calls.append(key)
            with gui.STATE.lock:
                gui.STATE.loc["session"] = "relocalization"
            cb(True, "ok")

        def request_initialpose(self, x, y, yaw, frame):
            sent_poses.append((x, y, yaw, frame))
            with gui.STATE.lock:
                gui.STATE.loc["reloc_ok"] = True
                gui.STATE.loc["reloc_fitness"] = gui.FITNESS_THRESHOLD * 0.5

    monkeypatch.setattr(gui, "WORKER", FakeWorker())
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode="loc", running=lambda *_: False))
    monkeypatch.setattr(gui, "UI", SimpleNamespace(get=lambda *_: None))
    monkeypatch.setattr(gui, "notify_user", lambda *a, **kw: None)
    monkeypatch.setattr(gui, "push_log", lambda *a, **kw: None)
    monkeypatch.setattr(gui, "request_enter_tracking", lambda: calls.append("enter_tracking"))
    monkeypatch.setattr(
        gui,
        "collect_tier1_candidates",
        lambda *a, **kw: [SimpleNamespace(x=1.0, y=2.0, yaw=0.0, source="last_pose")],
    )
    with gui.STATE.lock:
        gui.STATE.ros_ready = True
        gui.STATE.loc = {"session": "idle", "reloc_ok": False, "reloc_fitness": 99.0}

    ok = asyncio.run(gui.run_auto_relocalization(auto_enter_tracking=True))
    assert ok is True
    assert calls[0] == "activate_localization"
    assert len(sent_poses) == 1
    assert "enter_tracking" in calls


def test_auto_reloc_already_in_relocalization_skips_redundant_service(monkeypatch):
    gui = _load_gui_module()
    calls = []

    class FakeWorker:
        def call_service(self, key, label, cb):
            calls.append(key)
            cb(True, "ok")

        def request_initialpose(self, x, y, yaw, frame):
            with gui.STATE.lock:
                gui.STATE.loc["reloc_ok"] = True
                gui.STATE.loc["reloc_fitness"] = gui.FITNESS_THRESHOLD * 0.5

    monkeypatch.setattr(gui, "WORKER", FakeWorker())
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode="loc", running=lambda *_: False))
    monkeypatch.setattr(gui, "UI", SimpleNamespace(get=lambda *_: None))
    monkeypatch.setattr(gui, "notify_user", lambda *a, **kw: None)
    monkeypatch.setattr(gui, "push_log", lambda *a, **kw: None)
    monkeypatch.setattr(gui, "request_enter_tracking", lambda: None)
    monkeypatch.setattr(
        gui,
        "collect_tier1_candidates",
        lambda *a, **kw: [SimpleNamespace(x=0.5, y=0.5, yaw=0.0, source="last_pose")],
    )
    with gui.STATE.lock:
        gui.STATE.ros_ready = True
        gui.STATE.loc = {"session": "relocalization", "reloc_ok": False, "reloc_fitness": 99.0}

    ok = asyncio.run(gui.run_auto_relocalization(auto_enter_tracking=False))
    assert ok is True
    assert calls == []


def test_auto_reloc_from_unconverged_tracking_calls_enter_relocalization(monkeypatch):
    gui = _load_gui_module()
    calls = []

    class FakeWorker:
        def call_service(self, key, label, cb):
            calls.append(key)
            with gui.STATE.lock:
                gui.STATE.loc["session"] = "relocalization"
            cb(True, "ok")

        def request_initialpose(self, x, y, yaw, frame):
            with gui.STATE.lock:
                gui.STATE.loc["reloc_ok"] = True
                gui.STATE.loc["reloc_fitness"] = 0.03

    monkeypatch.setattr(gui, "WORKER", FakeWorker())
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode="loc", running=lambda *_: False))
    monkeypatch.setattr(gui, "UI", SimpleNamespace(get=lambda *_: None))
    monkeypatch.setattr(gui, "notify_user", lambda *a, **kw: None)
    monkeypatch.setattr(gui, "push_log", lambda *a, **kw: None)
    monkeypatch.setattr(gui, "request_enter_tracking", lambda: None)
    monkeypatch.setattr(
        gui,
        "collect_tier1_candidates",
        lambda *a, **kw: [SimpleNamespace(x=0.0, y=0.0, yaw=0.0, source="last_pose")],
    )
    with gui.STATE.lock:
        gui.STATE.ros_ready = True
        gui.STATE.loc = {"session": "tracking", "reloc_ok": False, "reloc_fitness": 99.0}

    ok = asyncio.run(gui.run_auto_relocalization(auto_enter_tracking=False))
    assert ok is True
    assert calls == ["enter_relocalization"]


def test_auto_reloc_aborts_cleanly_when_activate_service_fails(monkeypatch):
    gui = _load_gui_module()
    sent_poses = []

    class FakeWorker:
        def call_service(self, key, label, cb):
            cb(False, "map not loaded")

        def request_initialpose(self, x, y, yaw, frame):
            sent_poses.append((x, y, yaw, frame))

    monkeypatch.setattr(gui, "WORKER", FakeWorker())
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode="loc", running=lambda *_: False))
    monkeypatch.setattr(gui, "UI", SimpleNamespace(get=lambda *_: None))
    monkeypatch.setattr(gui, "notify_user", lambda *a, **kw: None)
    monkeypatch.setattr(gui, "push_log", lambda *a, **kw: None)
    with gui.STATE.lock:
        gui.STATE.ros_ready = True
        gui.STATE.loc = {"session": "idle", "reloc_ok": False, "reloc_fitness": 99.0}

    ok = asyncio.run(gui.run_auto_relocalization(auto_enter_tracking=True))
    assert ok is False
    assert sent_poses == []
