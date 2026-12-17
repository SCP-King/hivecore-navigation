"""Behavioral console contracts for the four-task HCI introduced in 2026-12."""
import ast
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "slam_lite_gui.py").read_text(encoding="utf-8")
BRIDGE = (ROOT / "ros_bridge.py").read_text(encoding="utf-8")
TREE = ast.parse(SOURCE + "\n" + BRIDGE)


def _calls(attribute: str):
    return [node for node in ast.walk(TREE) if isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute) and node.func.attr == attribute]


def test_four_task_console_and_global_header_contract():
    assert all(f'ui.tab("{name}"' in SOURCE for name in
               ("建图", "定位", "导航", "系统与诊断"))
    assert 'ui.tab("总控 / 适配器"' not in SOURCE
    assert 'ui.tab("参数管理"' not in SOURCE
    assert 'ui.tab("节点管理"' not in SOURCE
    assert all(text in SOURCE for text in
               ("N-01 导航避障控制台", "智能 RViz", "急停 / 停车", "停止全部模块"))


def test_real_map_and_navigation_behavior_remains_wired():
    assert "ui.interactive_image(" in SOURCE
    assert "on_map_click" in SOURCE and "request_goal(" in SOURCE
    assert 'GOAL_TOPIC = "/move_base_simple/goal"' in SOURCE
    assert "compute_localization_health(" in SOURCE
    assert "build_teaching_panel()" in SOURCE


def test_no_actuator_publisher_was_added():
    allowed = {"/n01/navigation/enable", "/n01/navigation/pause",
               "/n01/navigation/speed_limit"}
    for call in _calls("create_publisher"):
        if not call.args:
            continue
        msg = ast.unparse(call.args[0])
        if msg in ("PoseWithCovarianceStamped", "PoseStamped"):
            continue
        assert msg in ("Bool", "Float64")
        assert len(call.args) > 1 and isinstance(call.args[1], ast.Constant)
        assert call.args[1].value in allowed


def test_no_new_runtime_sources_or_polling_architecture():
    assert SOURCE.count("ui.timer(") == 3
    assert (SOURCE + BRIDGE).count("SingleThreadedExecutor(") == 1
    assert "update_cached_status(" in SOURCE
    assert "ui_sync_guard(" in SOURCE


def test_localization_controls_are_outside_advanced_panel():
    main = SOURCE.split("UI['loc_map_action'] = ui.button", 1)[1].split('ui.expansion("高级手动干预"', 1)[0]
    assert 'ui.button("自动重定位"' in main
    assert 'ui.button("进入跟踪"' in main
    assert 'UI["auto_reloc_on"] = ui.checkbox("加载后自动重定位"' in main


def test_low_frequency_tools_are_collapsed():
    assert all(label in SOURCE for label in (
        "图层与视图微调", "建图路径与详情",
        "高级手动干预", "多点巡航路线",
        "高级导航设置与恢复策略", "实时话题与节点链路",
        "参数管理与一键标定", "节点普查与停止工具",
        "Foxglove 桥", "完整诊断信息", "运行日志",
    ))


def test_localization_lite_tracking_and_search_policy():
    import yaml
    config = ROOT / "config/n01_localization_lite.yaml"
    params = yaml.safe_load(config.read_text(encoding="utf-8"))["/**"]["ros__parameters"]
    assert params["auto_enter_relocalization_enable"] is False
    assert params["auto_enter_tracking_enable"] is True
    assert params["milestone_oneshot_strong_fitness_ratio"] == 0.65
    assert params["milestone_linear_m"] == 1.0
    assert params["milestone_angular_deg"] == 20.0
    assert params["reloc_unseated_hunt_async_enable"] is True
    assert params["reloc_unseated_hunt_fcsm_search"] == "full"
