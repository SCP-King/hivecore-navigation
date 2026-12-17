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


def test_fast_lio_mapping_refreshes_map_cloud_during_decode_throttle(monkeypatch):
    gui = _gui()
    worker = gui.RosWorker()
    received = []
    decoded = []
    points = np.ones((20, 3))
    msg = SimpleNamespace(header=SimpleNamespace(frame_id="n01_fast_lio_map"))
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode="fast_lio_mapping"))
    monkeypatch.setattr(gui, "STATE", SimpleNamespace(
        lock=gui.STATE.lock, loc={"session": "tracking"}, cloud_seq=0, recv=received.append))
    monkeypatch.setattr(gui, "pc2_to_xyz", lambda msg: decoded.append(msg) or points)

    worker._on_cloud(msg)
    assert received == ["cloud_map"]
    assert decoded == [msg]
    assert gui.STATE.cloud_pts is points
    assert gui.STATE.cloud_frame == "n01_fast_lio_map"

    worker._on_cloud(msg)
    assert received == ["cloud_map", "cloud_map"]
    assert decoded == [msg]

    gui.PROCS.desk_mode = "loc"
    worker._cloud_decode_ts = {}
    worker._on_cloud(msg)
    assert received == ["cloud_map", "cloud_map"]
    assert decoded == [msg]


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


def test_external_mapper_accepts_cloud_without_saving_tracking_pose(monkeypatch):
    gui = _gui()
    received, saved = [], []
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode=""))
    monkeypatch.setattr(gui, "STATE", SimpleNamespace(
        lock=gui.STATE.lock, mapping={"session": "mapping"}, loc={"session": "tracking"},
        age_of=lambda key: 0.1 if key == "mapping_status" else 10.0,
        pose=(1, 2, 3), cloud_seq=0, recv=received.append))
    monkeypatch.setattr(gui, "pc2_to_xyz", lambda msg: np.ones((20, 3)))
    monkeypatch.setattr(gui, "loc_converged", lambda *args: True)
    monkeypatch.setattr(gui, "UI", {"map_path": SimpleNamespace(value="test.pcd")})
    monkeypatch.setitem(gui._AUTO_RELOC_STATE, "last_saved_s", 0.0)
    monkeypatch.setattr(gui._LAST_POSE_STORE, "save", lambda *args: saved.append(args))

    assert gui.effective_session_mode() == "mapping"
    gui.RosWorker()._on_cloud(SimpleNamespace(header=SimpleNamespace(frame_id="n01_fast_lio_map")))
    assert received == ["cloud_map"]
    assert gui.STATE.cloud_frame == "n01_fast_lio_map"
    gui._persist_last_reliable_pose()
    assert not saved


def test_fast_lio_mapping_status_contract():
    root = APP_DIR.parents[1]
    script = (root / "scripts/runtime/start_fast_lio_gui_backend.sh").read_text()
    assert "operation_mode:=mapping" in script.split("  mapping)")[1].split(";;")[0]
    package = root / "src/n01_fast_lio"
    launch = (package / "launch/fast_lio_realtime_nav_bridge.launch.py").read_text()
    assert '"operation_mode": LaunchConfiguration("operation_mode")' in launch
    adapter = (package / "n01_fast_lio/pose_adapter.py").read_text()
    mapping, localization = adapter.split('if self.operation_mode == "mapping":', 1)[1].split(
        "elif LocStatus is not None:", 1)
    assert "MappingStatus," in mapping and "LocStatus," not in mapping
    assert "self.status_pub = self.create_publisher" in localization
    assert 'self._publish_mapping_status("mapping")' in adapter
    assert "self.mapping_status_pub.publish(status)" in adapter


def test_tracking_uses_backend_fitness_threshold(monkeypatch):
    gui = _gui()
    notices = []
    label = SimpleNamespace()
    backend = SimpleNamespace(value=gui.BACKEND_FAST_LIO)
    monkeypatch.setattr(gui, "STATE", SimpleNamespace(
        lock=gui.STATE.lock, loc={"reloc_ok": True, "reloc_fitness": 0.06435}))
    monkeypatch.setattr(gui, "PROCS", SimpleNamespace(desk_mode=None))
    monkeypatch.setattr(gui, "WORKER", SimpleNamespace())
    monkeypatch.setattr(gui, "UI", {"slam_backend": backend, "loc_track_result": label})
    monkeypatch.setattr(gui, "_set", lambda el, msg, color: setattr(el, "text", msg))
    monkeypatch.setattr(gui, "notify_user", lambda msg, type: notices.append((msg, type)))
    monkeypatch.setattr(gui, "push_log", lambda *args: None)

    assert gui._active_fitness_threshold() == 0.075
    gui.request_enter_tracking()
    assert "FAST-LIO2 已自动进入 tracking（RMSE=0.06435" in label.text
    assert notices[-1] == (label.text, "positive")

    backend.value = gui.BACKEND_VENDOR
    gui.request_enter_tracking()
    assert "被拒绝" in label.text and "阈值 0.03" in label.text
    assert notices[-1] == (label.text, "warning")


def test_saved_map_without_ground_refreshes_selector(monkeypatch, tmp_path):
    from unittest.mock import Mock

    gui = _gui()
    new_pcd = tmp_path / "new.pcd"
    new_pcd.touch()
    selector = SimpleNamespace(value="", set_options=Mock())
    nav = SimpleNamespace(value="")
    coordinator = Mock()
    monkeypatch.setattr(gui, "UI", {"map_path": selector, "nav_pcd": nav})
    monkeypatch.setattr(gui, "COORDINATOR", coordinator)
    monkeypatch.setattr(gui, "SLAM_MAPS_DIR", tmp_path)
    monkeypatch.setattr(gui, "DEFAULT_MAP_PATH", "")

    gui._apply_saved_map((str(new_pcd), None))
    selector.set_options.assert_called_once_with([str(new_pcd)], value=str(new_pcd))
    assert nav.value == str(new_pcd)
    coordinator.set_fallback_map_path.assert_called_once_with(str(new_pcd))
