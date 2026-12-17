"""Focused HCI, deadlock and render-efficiency contracts."""
import asyncio
import inspect
import io
import json
from pathlib import Path
import re
import sys
import threading
from types import SimpleNamespace as S

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import slam_lite_gui as gui


SOURCE = Path(gui.__file__).read_text(encoding="utf-8")


def _slice(start: str, end: str) -> str:
    return SOURCE.split(start, 1)[1].split(end, 1)[0]


def test_four_primary_tabs_and_controls_are_task_local():
    assert all(f'ui.tab("{name}"' in SOURCE for name in
               ("建图", "定位", "导航", "系统与诊断"))
    mapping = _slice('with ui.tab_panel("建图"):', 'with ui.tab_panel("定位"):')
    localization = _slice('with ui.tab_panel("定位"):', 'with ui.tab_panel("导航"):')
    assert "UI['offline_map_start']" in mapping and "guarded_stop_desk" in mapping
    assert "UI['offline_loc_start']" in localization
    assert "UI['slam_stop']" in localization and "UI['map_reload']" in localization


def test_only_one_smart_rviz_button_exists_in_layout():
    layout = SOURCE.split("def build_console_page()", 1)[1].split("def build_page()", 1)[0]
    assert layout.count('on_click=start_selected_rviz') == 1
    assert 'ui.button("建图 RViz"' not in layout
    assert 'ui.button("定位 RViz"' not in layout
    assert 'ui.button("导航 RViz"' not in layout


def test_reentrancy_guard_prevents_callback_cycle():
    assert gui.ui_callback_allowed("backend")
    with gui.ui_sync_guard("backend") as entered:
        assert entered
        assert not gui.ui_callback_allowed("backend")
        with gui.ui_sync_guard("backend") as nested:
            assert not nested
    assert gui.ui_callback_allowed("backend")


def test_emergency_stop_bypasses_lifecycle_busy_guard(monkeypatch):
    calls = []
    monkeypatch.setattr(gui.WORKER, "set_navigation_pause", lambda value: calls.append(value))

    async def immediate_stop(*, emergency=False):
        calls.append(("stop", emergency))

    monkeypatch.setattr(gui, "_stop_owned_motion", immediate_stop)
    monkeypatch.setattr(gui, "_teach_view", lambda _message: None)
    monkeypatch.setattr(gui, "push_log", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(gui, "_slow_notice", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(gui, "UI", {})
    gui._ACTION_BUSY.update(("slam", "navigation"))
    try:
        asyncio.run(gui.stop_navigation_motion())
    finally:
        gui._ACTION_BUSY.clear()
    assert ("stop", True) in calls
    assert "run_with_busy_guard" not in inspect.getsource(gui.stop_navigation_motion)


def test_dirty_status_update_skips_redundant_dom_writes():
    class Element:
        def __init__(self):
            self.text_writes = 0
            self.class_writes = 0

        def set_text(self, _text):
            self.text_writes += 1

        def classes(self, **_kwargs):
            self.class_writes += 1

    element = Element()
    assert gui.update_cached_status(element, "导航 · READY", "green")
    assert not gui.update_cached_status(element, "导航 · READY", "green")
    assert (element.text_writes, element.class_writes) == (1, 1)
    assert gui.update_cached_status(element, "导航 · MOVING", "cyan")
    assert (element.text_writes, element.class_writes) == (2, 2)


def test_mapping_record_bag_checkbox_defaults_off_and_controls_start(monkeypatch):
    mapping = _slice('with ui.tab_panel("建图"):', 'with ui.tab_panel("定位"):')
    assert "UI['map_record_bag'] = ui.checkbox(" in mapping
    assert "'同步录包', value=False" in mapping

    calls = []
    procs = S(running=lambda _key: False, slam_selection={})
    state = S(lock=threading.Lock(), mapping={}, mapping_floor_cells=set(),
              search_grid=None, loc={}, recv_t={})
    widgets = {key: S(value=value) for key, value in (
        ('slam_backend', gui.BACKEND_FAST_LIO), ('mg_enable', False),
        ('mg_mode', ''), ('map_path', ''), ('fast_lio_map', '/tmp/map.pcd'),
        ('map_record_bag', False))}

    monkeypatch.setattr(gui, 'PROCS', procs)
    monkeypatch.setattr(gui, 'STATE', state)
    monkeypatch.setattr(gui, 'UI', widgets)
    monkeypatch.setattr(gui, 'LIFECYCLE', None)
    monkeypatch.setattr(gui, 'notify_user', lambda *_args, **_kwargs: None)
    monkeypatch.setattr(gui, 'push_log', lambda *_args, **_kwargs: None)
    monkeypatch.setattr(
        gui.ProcManager, 'start_fast_lio',
        lambda manager, mode, saved, output, record_bag: calls.append(record_bag) or True)

    assert asyncio.run(gui.lifecycle_start_slam('mapping'))
    assert calls == [False]
    widgets['map_record_bag'].value = True
    assert asyncio.run(gui.lifecycle_start_slam('mapping'))
    assert calls == [False, True]


def test_running_log_is_a_global_panel_outside_task_tabs():
    layout = SOURCE.split('def build_console_page()', 1)[1].split('def build_page()', 1)[0]
    task_panels, global_log = layout.split('# 全局日志是地图与四个任务页共享的持久视口', 1)
    assert 'ui.expansion("运行日志"' not in task_panels
    assert 'ui.expansion("运行日志", icon="terminal", value=True)' in global_log
    assert '"清空日志"' in global_log and 'h-[180px]' in global_log


def test_format_2d_scale_info_includes_canvas_extent_resolution_and_grid():
    text = gui.format_2d_scale_info(
        640, 20.0, grid_width=606, grid_height=299, grid_resolution_m=0.05)
    assert text == ('画布 640×640 px · 视野 20.0×20.0 m · 3.1 cm/px · '
                    '底图 606×299 格 · 5.0 cm/格')


def test_warn_dedup_collapses_noise_and_translates_ground_json():
    dedup = gui.GuiLogDeduplicator(window_s=15.0)
    raw = r'n01_ground_reference: {"reason":"waiting_for_body_pose_and_map_floor"}'
    first = dedup.process('warn', raw, now=0.0)
    assert first == [('warn', '地面基准等待机身位姿和地图地面数据')]
    assert dedup.process('warn', raw, now=1.0) == []
    assert dedup.process('warn', raw, now=2.0) == []
    collapsed = dedup.flush(now=15.0)
    assert collapsed == [('warn', '地面基准等待机身位姿和地图地面数据（已折叠 2 条重复）')]
    changed = dedup.process(
        'warn', '{"reason":"floor_unavailable_or_stale"}', now=16.0)
    assert changed == [('warn', '地面基准暂不可用或数据已过期')]
    assert all('{' not in text and '\\u' not in text for _sev, text in first + changed)


def test_timer_and_ros_subscription_counts_stay_fixed():
    assert SOURCE.count('ui.timer(') == 3
    assert SOURCE.count('create_subscription(') == 0
    bridge = Path(gui.__file__).with_name('ros_bridge.py').read_text(encoding='utf-8')
    assert bridge.count('create_subscription(') == 3


def test_desk_raw_output_is_persisted_before_filtering_and_closed(tmp_path, monkeypatch):
    logs = []
    monkeypatch.setattr(gui, "push_log", lambda level, text: logs.append((level, text)))
    manager = gui.ProcManager(runtime_logs_dir=tmp_path)
    manager.desk_mode = "mapping"
    stream, path = manager._open_desk_log()
    raw = ("MRPT CTimeLogger report\n"
           "-----------------------\n"
           "ICP.alignPDF                         12.34 ms\n"
           "TOTAL                                56.78 ms\n")

    class ExitedProc:
        @staticmethod
        def poll():
            return 0

    manager._reader("desk", ExitedProc(), io.StringIO(raw), stream, path)

    assert stream.closed
    assert manager.active_desk_log_path is None
    assert manager.last_desk_log_path == str(path)
    persisted = path.read_text(encoding="utf-8")
    # Removing only the required wall-clock prefix recovers every vendor line verbatim.
    assert re.sub(r"^\[[^]]+\] ", "", persisted, flags=re.MULTILINE) == raw
    assert any("desk 完整日志落盘" in text and "已关闭" in text
               for _level, text in logs)


def test_runtime_perf_logger_filters_rate_limits_and_skips_idle(tmp_path):
    logger = gui.RuntimePerfLogger(tmp_path, interval_s=5.0)
    snapshot = [
        {"pid": 11, "comm": "mapping_lite", "cmd": "mapping_lite_node",
         "pcpu": 3.5, "pmem": 1.25, "rss_kb": 20480},
        {"pid": 12, "comm": "bash", "cmd": "bash unrelated.sh",
         "pcpu": 8.0, "pmem": 2.0, "rss_kb": 4096},
        {"pid": 13, "comm": "ros2", "cmd": "ros2 bag record /points",
         "pcpu": 0.5, "pmem": 0.25, "rss_kb": 10240},
    ]
    assert not logger.sample(snapshot=snapshot, now_mono=0.0, now_wall=1000.0)
    assert not list(tmp_path.iterdir())
    assert logger.sample(desk_mode="mapping", snapshot=snapshot,
                         now_mono=0.0, now_wall=1000.0)
    assert not logger.sample(desk_mode="mapping", snapshot=snapshot,
                             now_mono=4.999, now_wall=1004.999)
    assert logger.sample(nav_active=True, snapshot=snapshot,
                         now_mono=5.0, now_wall=1005.0)
    logger.close()

    records = [json.loads(line) for line in logger.path.read_text().splitlines()]
    assert len(records) == 2
    assert records[0]["desk_mode"] == "mapping"
    assert records[1]["nav_active"] is True
    assert [proc["pid"] for proc in records[0]["procs"]] == [11, 13]
    assert records[0]["procs"][0]["rss_mb"] == 20.0


def test_map_layout_change_guards_deleted_client_from_deferred_run_javascript():
    assert "def _safe_run_javascript(" in SOURCE
    assert 'outbox.enqueue_message("run_javascript"' in SOURCE
    assert "if not UI.available or not ui_callback_allowed(\"view-layout\"):" in SOURCE
