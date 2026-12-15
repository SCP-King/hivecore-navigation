"""Regression tests ensuring auto-relocalization enters relocalization session automatically."""
import asyncio
import importlib
import sys

import pytest
from pathlib import Path
from types import SimpleNamespace

APP_DIR = Path(__file__).resolve().parents[1]
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))


def _load_gui_module():
    return importlib.import_module("slam_lite_gui")


@pytest.mark.parametrize("session,after_load,expected", [
    ("idle", True, ["activate_localization"]),
    ("relocalization", False, []),
    ("tracking", False, ["enter_relocalization"]),
    ("tracking", True, []),
])
def test_vendor_native_relocalization(monkeypatch, session, after_load, expected):
    gui = _load_gui_module()
    calls = []
    logs = []

    class FakeWorker:
        def call_service(self, key, label, cb):
            calls.append(key)
            gui.STATE.loc["session"] = "relocalization"
            cb(True, "ok")

        def request_initialpose(self, *args):
            pytest.fail("Native search must not receive GUI candidates")

    monkeypatch.setattr(gui, "WORKER", FakeWorker())
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode="loc"))
    monkeypatch.setattr(gui, "UI", {})
    monkeypatch.setattr(gui, "push_log", lambda level, msg: logs.append(msg))
    monkeypatch.setattr(gui.STATE, "ros_ready", True)
    monkeypatch.setattr(gui.STATE, "loc", {
        "session": session, "reloc_ok": session == "tracking", "reloc_fitness": 0.01,
    })

    assert asyncio.run(gui.run_auto_relocalization(after_load=after_load))
    assert calls == expected
    assert ("已进入跟踪" if after_load and session == "tracking" else "全图自动重定位") in logs[-1]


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
