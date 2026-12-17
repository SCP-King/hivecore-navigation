import ast
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import slam_backend_profiles as profiles


def test_profiles_are_ui_independent():
    tree = ast.parse(Path(profiles.__file__).read_text())
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            assert "nicegui" not in (node.module or "")
        if isinstance(node, ast.alias):
            assert "nicegui" not in node.name
        if isinstance(node, ast.Name):
            assert node.id.lower() not in ("ui", "nicegui")


def test_runtime_precedence():
    resolve = profiles.resolve_runtime_backend
    for mode in ("fast_lio_loc", "fast_lio_mapping"):
        assert resolve(mode, True, [], False, True, False) == "fast_lio"
    assert resolve("loc", True, [], True, False, False) == "vendor"
    assert resolve("", False, ["/n01/fast_lio/mapping"], False, False, False) == "fast_lio"
    assert resolve("", False, [], True, False, False) == "fast_lio"
    assert resolve("", False, ["/mapping_lite_node"], False, False, False, "fast_lio") == "vendor"
    assert resolve("", False, [], False, False, False, "fast_lio") == "fast_lio"
    assert resolve("", False, [], False, False, False) == "vendor"


@pytest.mark.parametrize("mode", ["localization", "mapping"])
def test_fast_chain_and_census(mode):
    import slam_lite_gui as gui
    columns = profiles.chain_columns_for("fast_lio", mode, gui.CHAIN_COLUMNS)
    rows = [row for _, group in columns for row in group]
    assert [r[3] for r in rows if r[1] == "/n01/fast_lio/cloud_registered_body"] == [
        "/n01/fast_lio/mapping"]
    required = profiles.required_census_topics("fast_lio", mode)
    for token in ("lite_node", "geo_filtered", "preprocess_node", "/loc_status",
                  "/cloud_map", "/localization_map", "complementary_filter"):
        assert token not in repr((rows, required))
    assert ("/n01/fast_lio/map" in required) == (mode == "mapping")
    assert ("/n01/fast_lio/reference_map" in required) == (mode == "localization")


def test_synthetic_status_preserves_native(monkeypatch):
    import slam_lite_gui as gui
    state = type(gui.STATE)()
    monkeypatch.setattr(gui, "STATE", state)
    state.fast_lio_relocalization = {"valid": True}
    state.recv("fast_lio_relocalization")
    state.loc.update(map_loaded=True, reloc_ok=True, reloc_fitness=0.0644)
    before = state.loc.copy()
    gui.RosWorker()._on_loc_status(SimpleNamespace(
        session="tracking", map_loaded=False, reloc_ok=False, reloc_fitness=0.0))
    assert state.loc == before
    assert state.age_of("loc_status") is not None
    assert profiles.format_metric(gui.active_profile(), 0.0644) == "RMSE=0.0644 m / 阈值 0.075 m"


def test_shutdown_saves_fast_map(monkeypatch):
    import slam_lite_gui as gui
    for name in ("PROCS", "LIFECYCLE", "WORKER", "COORDINATOR", "PERF_LOGGER",
                 "push_log", "_finalize_saved_map_pcd"):
        monkeypatch.setattr(gui, name, Mock())
    monkeypatch.setattr(gui, "_SHUTDOWN_DONE", False)
    gui.PROCS.desk_mode = "fast_lio_mapping"
    gui.PROCS.save_fast_lio_map.return_value = True, "saved"
    gui.LIFECYCLE.shutdown.return_value = True, ""
    gui._shutdown_app()
    gui.PROCS.save_fast_lio_map.assert_called_once_with(timeout=60)
    gui._finalize_saved_map_pcd.assert_called_once()
    gui.PROCS.deactivate_mapping.assert_not_called()


def test_neutral_indicators():
    import slam_lite_gui as gui
    for mode, expected in [("", "未启动"), ("mapping", "建图不适用")]:
        label, style = gui._navigation_pill(False, None, mode)
        assert label == expected and "slate" in style
    assert gui._navigation_pill(False, False, "localization")[0] == "BLOCKED"
    assert gui._localization_match({"reloc_ok": True}, "mapping") == (
        "建图模式（未启用定位）", gui.MUTED)


def test_stop_clears_native_even_after_desk_exited(monkeypatch):
    import slam_lite_gui as gui
    state = type(gui.STATE)()
    monkeypatch.setattr(gui, "STATE", state)
    monkeypatch.setattr(gui, "push_log", Mock())
    state.fast_lio_relocalization = {"valid": True}
    state.recv("fast_lio_relocalization")
    gui.ProcManager().stop("desk")
    assert not state.fast_lio_relocalization
    assert state.age_of("fast_lio_relocalization") is None
