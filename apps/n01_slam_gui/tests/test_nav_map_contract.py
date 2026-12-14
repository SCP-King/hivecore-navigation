#!/usr/bin/env python3
"""Contract checks: one map/ground for localization, nav and grid."""
import ast
import asyncio
import os
import sys
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import numpy as np
import pytest

GUI = Path(__file__).resolve().parents[1]
NAV = GUI.parents[1]
sys.path.insert(0, str(GUI))
from teach_routes import map_identity
gui = (GUI / "slam_lite_gui.py").read_text()
nav_script = (NAV / "scripts" / "n01_navigation.sh").read_text()
nav_launch = (NAV / "src" / "n01_live_navigation" / "launch" /
              "live_scan.launch.py").read_text()
loc_cfg = (GUI / "config" / "n01_localization_lite.yaml").read_text()
monitor = (NAV / "src" / "n01_live_navigation" / "n01_live_navigation" /
           "trajectory_monitor.py").read_text()
checks = {
    "candidate path replay while active": "last_path_active" in monitor
                                           and "self.path_pub.publish(self.last_path)" in monitor,
    "nav PCD env override": "N01_NAV_PCD" in nav_script
                            and 'PCD="${N01_NAV_PCD:-$DEFAULT_PCD}"' in nav_script,
    "nav ground env override": "N01_NAV_GROUND_Z" in nav_script
                               and 'ground_z_map_m:="$NAV_GROUND_Z"' in nav_script,
    "nav rviz headless default": 'NAV_RVIZ="${N01_NAV_RVIZ:-false}"' in nav_script
                                 and 'rviz:="$NAV_RVIZ"' in nav_script,
    "GUI loads a static PCD into live navigation": (
        'map_mode:="$NAV_MAP_MODE"' in nav_script
        and '"grid_map.static_cloud_enabled": map_mode == "offline"' in nav_launch
        and '"N01_NAV_MAP_MODE": "offline"' in gui),
    "GUI passes nav PCD/ground": all(x in gui for x in (
        '"N01_NAV_PCD"', '"N01_NAV_GROUND_Z"', '"N01_NAV_RVIZ"', 'nav_pcd', 'nav_ground_z')),
    "GUI shows map/ground consistency": "nav_pcd_match" in gui
                                       and "nav_ground_match" in gui,
    "localization default map is valid or explicitly selected at runtime": any(
        (line.split("map_path:", 1)[1].strip() in ('""',"''")
         or Path(line.split("map_path:", 1)[1].strip()).is_file())
        for line in loc_cfg.splitlines() if "map_path:" in line),
}
failed = []
for name, ok in checks.items():
    print(("PASS " if ok else "FAIL ") + name)
    if not ok:
        failed.append(name)
def test_contract_checks():
    assert not failed, failed


@pytest.mark.parametrize('mapping,localization', [('mapping', 'loc'), ('fast_lio_mapping', 'fast_lio_loc')])
def test_navigation_uses_the_localization_pcd_and_offers_to_save_the_fused_map(
        tmp_path, mapping, localization):
    pcd = tmp_path / 'reference.pcd'
    pcd.write_bytes(b'PCD fixture')
    identity = map_identity(pcd, NAV / 'config/n01_sensor_geometry.json')
    loc = dict(session='tracking', map_loaded=True, reloc_ok=True, map_path=str(pcd))
    state = SimpleNamespace(lock=Lock(), loc=loc, pose=(0.0, 0.0, 0.0),
                            age_of=lambda key: 0.1 if key == 'pose' else None)
    manager = SimpleNamespace(desk_mode=mapping, running=lambda key: key == 'desk')
    plane = SimpleNamespace(a=0.0, b=0.0, c=0.0, residual=0.0, height=lambda *_: 0.0)
    widgets = dict(nav_result=Mock(), nav_pcd=SimpleNamespace(value=''),
                   slow_speed=SimpleNamespace(value=0.4))
    lifecycle = Mock(return_value=(True, ''))
    ground_model = AsyncMock(return_value=(plane, (0.0, 0.0)))
    offer_save = AsyncMock()
    scope = dict(UI=widgets, STATE=state, PROCS=manager,
                 LIFECYCLE=SimpleNamespace(navigation=lifecycle),
                 REPO_ROOT=NAV, DEFAULT_NAV_GROUND=0.0, asyncio=asyncio, os=os, np=np,
                 map_identity=map_identity, push_log=Mock(), notify_user=Mock(),
                 navigation_ground_model=ground_model,
                 _prompt_save_posterior_map=offer_save,
                 _selected_pcd_path=lambda: widgets['nav_pcd'].value,
                 _load_occupancy_base=lambda: (None, None))
    action = next(node for node in ast.parse(gui).body
                  if isinstance(node, ast.AsyncFunctionDef) and node.name == 'navigation_action')
    exec(compile(ast.Module(body=[action], type_ignores=[]), 'navigation_action', 'exec'), scope)
    run = scope['navigation_action']

    asyncio.run(run('start'))
    lifecycle.assert_not_called()
    manager.desk_mode = localization
    loc['map_loaded'] = False
    asyncio.run(run('start'))
    lifecycle.assert_not_called()
    loc['map_loaded'] = True

    asyncio.run(run('start'))
    ground_model.assert_awaited_once_with(str(pcd))
    assert lifecycle.call_args.args == ('start',)
    env = lifecycle.call_args.kwargs['env_extra']
    assert env['N01_NAV_MAP_MODE'] == 'offline'
    assert env['N01_NAV_PCD'] == widgets['nav_pcd'].value == str(pcd)
    assert env['N01_NAV_MAP_ID'] == identity['sha256'] + ':' + identity['geometry_sha256']

    grid = np.array([[0, 100]], dtype=np.int8)
    state.global_grid = (grid, 0.0, 0.0, 0.05, 0.0)
    state.ground_model = (plane, (0.0, 0.0))
    asyncio.run(run('stop'))
    lifecycle.assert_called_with('stop', env_extra=None)
    assert state.global_grid is None
    offer_save.assert_awaited_once()
    saved_grid, source_pcd, *_ = offer_save.await_args.args
    np.testing.assert_array_equal(saved_grid[0], grid)
    assert source_pcd == str(pcd)


if __name__ == "__main__":
    raise SystemExit(1 if failed else 0)
