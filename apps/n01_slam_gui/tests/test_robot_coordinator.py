import ast
from pathlib import Path
import sys
import threading
import pytest
from types import SimpleNamespace
from unittest.mock import Mock

APP = Path(__file__).resolve().parents[1]
if str(APP) not in sys.path:
    sys.path.insert(0, str(APP))

from robot_coordinator import RobotCoordinator


def test_backend_independent():
    tree = ast.parse((APP / 'robot_coordinator.py').read_text())
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            assert (node.module or '').split('.')[0] != 'nicegui'
        if isinstance(node, ast.Import):
            assert all(alias.name.split('.')[0] != 'nicegui' for alias in node.names)
        assert not isinstance(node, ast.Name) or node.id != 'UI'


def tracking():
    return SimpleNamespace(lock=threading.Lock(), ros_ready=True, pose=(1, 2, 0),
                           loc=dict(session='tracking', map_path='actual.pcd'), scene_status={})


def test_save_authoritative_pose():
    coordinator = RobotCoordinator()
    state, store = tracking(), Mock()
    args = store, 0.5, lambda *_: True
    assert coordinator.persist_last_reliable_pose(state, 'localization', *args, 'other.pcd', now=10)
    assert not coordinator.persist_last_reliable_pose(state, 'localization', *args, now=14)
    assert not coordinator.persist_last_reliable_pose(state, 'mapping', *args, now=20)
    store.save.assert_called_once_with('actual.pcd', 1., 2., 0.)


def test_sustained_alignment_and_cooldown():
    coordinator = RobotCoordinator()
    state, request, log = tracking(), Mock(), Mock()
    state.scene_status.update(align_suggestion_ready=True, align_correction_xyyaw=[.3, 0, .1],
                              prior_inlier_ratio=.3, aligned_inlier_ratio=.8)

    def step(now):
        return coordinator.maybe_auto_align_to_prior(
            state, 'localization', lambda *_: True, request, log, now=now)

    assert step(100) is None and step(102.4) is None
    event = step(102.5)
    assert event == coordinator.last_align_event == dict(
        x=1.3, y=2., yaw_deg=5.7, message=log.call_args.args[1])
    assert step(103) is None and step(117.4) is None
    assert coordinator.last_align_seq == 1
    request.assert_called_once_with(1.3, 2., pytest.approx(.1), 'map')


def test_console_only_mirrors():
    tree = ast.parse((APP / 'slam_lite_gui.py').read_text())
    refresh = next(n for n in tree.body if getattr(n, 'name', '') == 'refresh_console')
    calls = {ast.unparse(n.func) for n in ast.walk(refresh) if isinstance(n, ast.Call)}
    assert calls.isdisjoint({'_maybe_auto_align_to_prior', '_maybe_auto_sync_nav_context'})


def test_chain_demand(monkeypatch):
    import slam_lite_gui as gui

    class Widgets(dict):
        available = True

    tabs = SimpleNamespace(value='建图')
    widgets = Widgets(task_tabs=tabs, chain_html=SimpleNamespace(content=''), chain_hint=Mock())
    render = Mock(return_value='active')
    monkeypatch.setattr(gui, 'UI', widgets)
    monkeypatch.setattr(gui, '_chain_html', render)
    monkeypatch.setattr(gui, '_chain_hint', lambda: 'hint')
    gui.refresh_chain()
    render.assert_not_called()
    tabs.value = '系统与诊断'
    gui.refresh_chain()
    render.assert_called_once_with()


def test_headless_ground_sync(tmp_path):
    coordinator = RobotCoordinator()
    state = tracking()
    path = tmp_path / 'local.pcd'
    path.touch()
    state.loc.update(map_path=str(path), map_loaded=True, reloc_ok=True)
    state.age_of = lambda _: 0.2
    threads = []

    def fit(pcd, pose):
        threads.append(threading.current_thread())
        started.set()
        return 0.42

    started = threading.Event()
    coordinator.maybe_auto_sync_nav_context(state, 'localization', fit, Mock(), now=10)
    assert started.wait(2)
    threads[0].join(timeout=2)
    assert coordinator.snapshot()[:2] == (str(path), 0.42)
    assert coordinator.synced_key == str(path)
    assert not coordinator.sync_busy
