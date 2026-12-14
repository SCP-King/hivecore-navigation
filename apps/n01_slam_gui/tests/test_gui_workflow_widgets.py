"""Build actual NiceGUI widgets without starting a server, ROS or actuators."""
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def test_both_backends_show_pcd_controls_and_block_driving_during_mapping(monkeypatch):
    pytest.importorskip('nicegui')
    pytest.importorskip('rclpy')
    import slam_lite_gui as g
    monkeypatch.setattr(g.PROCS, 'running', lambda _:False)
    monkeypatch.setattr(g.WORKER, 'start', Mock(side_effect=AssertionError('ROS must not start')))
    monkeypatch.setattr(g.ProcManager, '_spawn', Mock(side_effect=AssertionError('process must not start')))
    monkeypatch.setattr(g.PROCS, 'desk_mode', '')
    monkeypatch.setattr(g.PROCS, 'slam_selection', {})
    view=g.UI.attach(g.ui.context.client)
    try:
        g.build_console_page()
        assert 'slam_map_mode' not in g.UI
        for backend in (g.BACKEND_VENDOR, g.BACKEND_FAST_LIO):
            g.UI['slam_backend'].value = backend
            g.refresh_backend_descriptions()
            assert backend in g.UI['backend_help'].text
            assert g.UI['offline_map_start'].visible
            assert g.UI['offline_loc_start'].visible
            assert g.UI['map_path'].visible and g.UI['map_path'].enabled

        monkeypatch.setattr(g.PROCS, 'running', lambda key: key == 'desk')
        monkeypatch.setattr(g.STATE, 'goal_target', (1.0, 0.0))
        monkeypatch.setattr(g.STATE, 'nav_ready', True)
        monkeypatch.setattr(g.STATE, 'age_of', lambda _: 0.1)
        for desk_mode in ('mapping', 'fast_lio_mapping'):
            monkeypatch.setattr(g.PROCS, 'desk_mode', desk_mode)
            g.refresh_panels()
            assert not g.UI['drive_button'].enabled
            assert not g.UI['offline_map_start'].enabled
            assert not g.UI['offline_loc_start'].enabled
        g.WORKER.start.assert_not_called()
        g.ProcManager._spawn.assert_not_called()
    finally:
        g.ui.context.client.content.clear()
        g.UI.release(view)
