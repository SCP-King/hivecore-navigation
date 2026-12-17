"""AST boundaries for the console and its backend modules."""
import ast
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "slam_lite_gui.py").read_text(encoding="utf-8")
GUI = ast.parse(SOURCE)
BACKENDS = (
    "process_supervisor", "ros_bridge", "mission_backend", "robot_coordinator",
    "slam_backend_profiles", "map_pipeline", "auto_relocalization",
    "coverage_analysis", "navigation_flow", "teach_routes", "param_manager",
    "recovery_tuner",
)


@pytest.mark.parametrize("module", BACKENDS)
def test_backend_has_no_widget_dependencies(module):
    tree = ast.parse((ROOT / f"{module}.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            names = [alias.name for alias in node.names]
            if isinstance(node, ast.ImportFrom):
                names.append(node.module or "")
            assert all("nicegui" not in name.split(".") for name in names), node.lineno
        if isinstance(node, ast.Name):
            assert node.id != "UI", node.lineno


def test_console_size_and_backend_ownership():
    assert len(SOURCE.splitlines()) <= 5600
    classes = {node.name for node in ast.walk(GUI) if isinstance(node, ast.ClassDef)}
    assert not classes & {"RosWorker", "ProcManager", "GlobalLifecycleManager", "RobotCoordinator"}


def test_refresh_console_is_presentation_only():
    refresh = [node for node in ast.walk(GUI)
               if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
               and node.name == "refresh_console"]
    assert refresh
    forbidden = {"_maybe_auto_align_to_prior", "_maybe_auto_sync_nav_context",
                 "save_fast_lio_map", "deactivate_mapping"}
    for function in refresh:
        for node in ast.walk(function):
            if isinstance(node, ast.Call):
                assert ast.unparse(node.func).split(".")[-1] not in forbidden, node.lineno


def test_console_does_not_spawn_processes():
    for node in ast.walk(GUI):
        if isinstance(node, ast.Call):
            assert ast.unparse(node.func) != "subprocess.Popen", node.lineno


def test_headless_startup_does_not_enable_script_mode(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT))
    import slam_lite_gui as gui
    import ros_bridge
    from nicegui import core

    assert not gui.UI.views
    monkeypatch.setattr(core, "script_mode", False)
    assert not gui.UI.available
    ros_bridge._runtime.diagnostics_tab_active()
    gui.active_backend()
    gui.effective_session_mode()
    gui._backend_coordinator_step()
    assert core.script_mode is False


def test_backend_selection_survives_detach_and_respects_current_view(monkeypatch):
    from types import SimpleNamespace

    monkeypatch.syspath_prepend(str(ROOT))
    import slam_lite_gui as gui

    monkeypatch.setattr(gui, "STATE", gui.AppState())
    monkeypatch.setattr(gui.PROCS, "running", lambda _: False)
    monkeypatch.setattr(gui, "_selected_backend", gui.BACKEND_VENDOR)
    monkeypatch.setattr(gui, "refresh_backend_descriptions", lambda: None)
    gui._backend_changed(SimpleNamespace(value=gui.BACKEND_FAST_LIO))
    assert gui.active_backend() == "fast_lio"
    widgets = {"slam_backend": SimpleNamespace(value=gui.BACKEND_VENDOR)}
    monkeypatch.setattr(gui, "UI", SimpleNamespace(available=True, get=widgets.get))
    assert gui.active_backend() == "vendor"
