"""Regression tests for SSOT config, modular GUI decomposition, and zero hardcoded paths."""
from pathlib import Path
import sys
import numpy as np
import yaml

GUI_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = GUI_DIR.parents[1]
sys.path.insert(0, str(GUI_DIR))
sys.path.insert(0, str(REPO_ROOT / "src" / "n01_live_navigation"))

import gui_config
import gui_map_render
import gui_process_census
import gui_state


def test_fitness_threshold_single_source_of_truth(tmp_path):
    config = GUI_DIR / "config" / "n01_localization_lite.yaml"
    params = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    assert gui_config.FITNESS_THRESHOLD == params["reloc_fitness_score_threshold"]
    custom = tmp_path / "loc.yaml"
    custom.write_text("localization_lite_node:\n  ros__parameters:\n    reloc_fitness_score_threshold: 0.12\n")
    assert abs(gui_config.load_fitness_threshold(custom) - 0.12) < 1e-6
    assert abs(gui_config.load_fitness_threshold(tmp_path / "missing.yaml", 0.09) - 0.09) < 1e-6


def test_no_hardcoded_user_home_in_refactored_core_files():
    core_files = [
        GUI_DIR / "slam_lite_gui.py",
        GUI_DIR / "gui_config.py",
        GUI_DIR / "gui_process_census.py",
        GUI_DIR / "gui_state.py",
        GUI_DIR / "gui_map_render.py",
        GUI_DIR / "tools" / "node_census_once.py",
        REPO_ROOT / "src/n01_live_navigation/launch/live_scan.launch.py",
        REPO_ROOT / "src/n01_live_navigation/launch/n01_localization_stack.launch.py",
        REPO_ROOT / "src/n01_live_navigation/n01_live_navigation/calibration_store.py",
        REPO_ROOT / "src/n01_live_navigation/n01_live_navigation/navigation_diagnostics.py",
        REPO_ROOT / "src/n01_static_map/launch/static_map.launch.py",
        REPO_ROOT / "src/scan_planner/plan_manage/src/planner_manager.cpp",
        REPO_ROOT / "src/scan_planner/plan_manage/src/navigation_controller.cpp",
    ]
    for path in core_files:
        text = path.read_text(encoding="utf-8")
        # Ignore comment-only doc lines
        code_lines = [ln for ln in text.splitlines() if not ln.lstrip().startswith(("#", "//", "*"))]
        assert "/home/demo" not in "\n".join(code_lines), f"hardcoded /home/demo in {path}"


def test_process_census_protects_chassis_and_computes_kill_plan():
    assert gui_process_census._is_protected("/opt/hivecore/bin/steer_drive_node")
    assert not gui_process_census._is_protected("/usr/bin/python3 scan_planner_node")
    snap = [
        {"pid": 1001, "ppid": 1, "pgid": 1001, "etime": "01:00", "cmd": "ros2 launch live_scan.launch.py", "start_ticks": 11},
        {"pid": 1002, "ppid": 1001, "pgid": 1001, "etime": "01:00", "cmd": "/app/scan_planner_node", "start_ticks": 12},
        {"pid": 1003, "ppid": 1, "pgid": 1003, "etime": "05:00", "cmd": "/opt/hivecore/steer_drive_node", "start_ticks": 13},
    ]
    plan = gui_process_census.compute_node_kill_plan("/scan_planner_node", snap=snap, manager=None)
    assert plan["supported"] is True
    assert [r["pid"] for r in plan["unmanaged"]] == [1002]
    assert [r["pid"] for r in plan["external_launch"]] == [1001]


def test_gui_state_reset_helpers():
    st = gui_state.AppState()
    st.plan_xy = [(0.0, 0.0), (1.0, 1.0)]
    st.plan_pts = 2
    st.plan_active = True
    st.goal_target = (2.0, 3.0)
    st.clear_path_display()
    assert st.plan_xy == [] and st.plan_active is False and st.goal_target == (2.0, 3.0)
    st.clear_task_display()
    assert st.goal_target is None and st.motion_result == "尚未执行"


def test_gui_map_render_primitives():
    png = gui_map_render._placeholder_png("standby")
    assert png.startswith("data:image/png;base64,")
    pts = np.array([[0.0, 0.0, 0.3], [0.5, 0.5, 0.4]], dtype=np.float32)
    layer = gui_map_render._points_to_grid_layer(pts, res=0.1)
    assert layer is not None and int((layer[0] == 100).sum()) >= 2
    view = {"x0": -2.0, "y0": -2.0, "size_m": 4.0}
    rgb, zmin, zmax = gui_map_render.rasterize_points(pts, view, ground=0.0, dynamic_points=None)
    assert rgb is not None and zmin < zmax


def test_posterior_erasure_and_save_new_map(tmp_path):
    # Prior 10x10 PGM (res 0.1 m, origin 0,0): free (254) everywhere except obstacle (0) at (2,2) and (7,7).
    base_data = np.full((10, 10), 254, dtype=np.uint8)
    base_data[2, 2] = 0
    base_data[7, 7] = 0
    base_grid = (base_data, 0.0, 0.0, 0.1, [])

    # Posterior grid erases (2,2) -> 0 (free), keeps (7,7) -> 100, and adds new obstacle at (5,5) -> 100.
    post_data = np.full((10, 10), -1, dtype=np.int8)
    post_data[2, 2] = 0
    post_data[7, 7] = 100
    post_data[5, 5] = 100
    post_grid = (post_data, 0.0, 0.0, 0.1, 0.0)

    # Verify _project_occupancy immediately erases (2,2) to warm-white reachable free space,
    # keeps (7,7) and (5,5) as purple posterior obstacles.
    view = {"x0": 0.0, "y0": 0.0, "size_m": 1.0}
    rgb = gui_map_render._project_occupancy(
        ref=None, live=None, view=view, max_n=100,
        reach_layer=post_grid, base_grid=base_grid,
    )
    n = rgb.shape[0]
    px = lambda m: int(round((m - 0.0) / 1.0 * n))
    assert tuple(rgb[px(0.25), px(0.25)]) == gui_map_render._GRID_REACHABLE
    assert tuple(rgb[px(0.75), px(0.75)]) == gui_map_render._GRID_REF
    assert tuple(rgb[px(0.55), px(0.55)]) == gui_map_render._GRID_REF

    # Build a synthetic prior PCD with ground + obstacle points at (0.25,0.25) and (0.75,0.75).
    src_pcd = tmp_path / "prior_map.pcd"
    pts = np.array([
        [0.25, 0.25, 0.0],   # ground (must survive)
        [0.25, 0.25, 0.50],  # erased obstacle (must be pruned)
        [0.75, 0.75, 0.50],  # surviving obstacle (must survive)
    ], dtype=np.float32)
    gui_map_render._write_binary_pcd_xyz(src_pcd, pts)
    orig_bytes = src_pcd.read_bytes()

    sys.path.insert(0, str(REPO_ROOT / "src" / "n01_static_map"))
    from n01_static_map.pcd_xyz import parse_pcd_xyz

    res = gui_map_render.save_posterior_map(
        post_grid,
        "prior_map_updated_test",
        source_pcd=src_pcd,
        base_grid=base_grid,
        ground_plane=(0.0, 0.0, 0.0),
        grid_out_dir=tmp_path / "grids",
        maps_out_dir=tmp_path / "maps",
        pcd_reader=parse_pcd_xyz,
    )
    # Original prior PCD must remain byte-identical!
    assert src_pcd.read_bytes() == orig_bytes
    stem = "prior_map_updated_test"
    assert Path(res["pgm"]) == tmp_path / "grids" / stem / f"{stem}.pgm"
    assert Path(res["png"]) == tmp_path / "grids" / stem / f"{stem}.png"
    assert Path(res["yaml"]) == tmp_path / "grids" / stem / f"{stem}.yaml"
    assert Path(res["json"]) == tmp_path / "grids" / stem / f"{stem}.json"
    assert Path(res["pcd"]) == tmp_path / "maps" / stem / f"{stem}.pcd"
    assert Path(res["pgm"]).is_file()
    assert Path(res["png"]).is_file()
    assert Path(res["yaml"]).is_file()
    assert Path(res["json"]).is_file()
    assert Path(res["pcd"]).is_file()
    # Loader must find nested occupancy folder first, and still load legacy flat layout.
    nested_grid, _ = gui_map_render.load_occupancy_base_for_pcd(res["pcd"], grid_root=tmp_path / "grids")
    assert nested_grid is not None
    flat_root = tmp_path / "legacy_grids"
    flat_root.mkdir()
    (flat_root / f"{stem}.pgm").write_bytes(Path(res["pgm"]).read_bytes())
    (flat_root / f"{stem}.json").write_bytes(Path(res["json"]).read_bytes())
    flat_grid, _ = gui_map_render.load_occupancy_base_for_pcd(res["pcd"], grid_root=flat_root)
    assert flat_grid is not None
    assert res["erased_pixels"] >= 1
    assert res["added_pixels"] >= 1
    xs, ys, zs = parse_pcd_xyz(res["pcd"])
    # Erased (0.25,0.25,0.50) gone; ground (0.25,0.25,0.0), (0.75,0.75,0.50), and added (0.55,0.55) present.
    assert not any((abs(x - 0.25) < 0.05 and abs(y - 0.25) < 0.05 and z > 0.2) for x, y, z in zip(xs, ys, zs))
    assert any((abs(x - 0.25) < 0.05 and abs(y - 0.25) < 0.05 and abs(z) < 0.05) for x, y, z in zip(xs, ys, zs))
    assert any((abs(x - 0.55) < 0.06 and abs(y - 0.55) < 0.06 and z > 0.2) for x, y, z in zip(xs, ys, zs))
