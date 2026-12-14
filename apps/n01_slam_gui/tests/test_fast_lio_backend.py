"""FAST-LIO2 GUI backend-specific regression tests."""
import asyncio
import importlib
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

APP_DIR = Path(__file__).resolve().parents[1]
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))


def _gui():
    return importlib.import_module("slam_lite_gui")


def test_fast_lio_valid_status_auto_reloc_never_calls_vendor_service(monkeypatch):
    gui = _gui()
    service_calls = []

    class Worker:
        def call_service(self, *args):
            service_calls.append(args)

    monkeypatch.setattr(gui, "WORKER", Worker())
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode="fast_lio_loc", running=lambda *_: True))
    monkeypatch.setattr(gui, "UI", SimpleNamespace(get=lambda *_: None, available=False))
    monkeypatch.setattr(gui, "notify_user", lambda *a, **kw: None)
    monkeypatch.setattr(gui, "push_log", lambda *a, **kw: None)
    with gui.STATE.lock:
        gui.STATE.ros_ready = True
        gui.STATE.fast_lio_relocalization = {
            "state": "AUTO_GLOBAL_OK", "valid": True, "fitness": 0.82,
            "inlier_rmse": 0.031, "received_at": time.monotonic(),
        }
    assert asyncio.run(gui.run_auto_relocalization()) is True
    assert service_calls == []


def test_fast_lio_body_cloud_is_throttled_and_only_falls_back_when_vendor_stale(monkeypatch):
    gui = _gui()
    worker = gui.RosWorker()
    decoded = []
    monkeypatch.setattr(gui, "pc2_to_xyz", lambda msg: decoded.append(msg) or np.ones((20, 3)))
    msg = SimpleNamespace(header=SimpleNamespace(frame_id="body"))

    with gui.STATE.lock:
        gui.STATE.recv_t["input_cloud_vendor"] = time.monotonic()
        gui.STATE.auto_reloc_capture_scan = True
        gui.STATE.input_cloud = None
    worker._on_fast_lio_body_cloud(msg)
    assert gui.STATE.input_cloud is None

    worker._cloud_decode_ts = {}
    with gui.STATE.lock:
        gui.STATE.recv_t["input_cloud_vendor"] = time.monotonic() - 2.0
    worker._on_fast_lio_body_cloud(msg)
    assert gui.STATE.input_cloud is msg
    assert gui.STATE.input_cloud_source == "/n01/fast_lio/cloud_registered_body"
    assert len(decoded) == 1
    worker._on_fast_lio_body_cloud(msg)
    assert len(decoded) == 1


def test_fast_lio_localization_map_cloud_is_ignored_and_display_stays_localization(monkeypatch):
    gui = _gui()
    worker = gui.RosWorker()
    received = []
    decoded = []
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode="fast_lio_loc"))
    monkeypatch.setattr(gui.STATE, "recv", lambda key: received.append(key))
    monkeypatch.setattr(gui, "pc2_to_xyz", lambda msg: decoded.append(msg) or np.ones((20, 3)))

    msg = SimpleNamespace(header=SimpleNamespace(frame_id="map"))
    worker._on_cloud(msg)

    assert received == []
    assert decoded == []
    assert gui.choose_map(
        "自动", navigation_live=False, mapping_live=True,
        localization_live=True, localization_locked=True,
    ) == "定位地图"
    assert gui.choose_map(
        "自动", navigation_live=True, mapping_live=True,
        localization_live=True, localization_locked=True,
    ) == "导航栅格"
