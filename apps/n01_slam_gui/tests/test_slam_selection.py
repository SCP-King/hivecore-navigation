"""Mapping and PCD localization through both GUI backends."""
import ast
import asyncio
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import Mock

import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation_ui import localization_help, mapping_ready, slam_selection, workflow_help

CASES = [(fast, task) for fast in (False, True) for task in ('建图', '定位')]
SOURCE = (Path(__file__).resolve().parents[1]/'slam_lite_gui.py').read_text()


def function(name):
    return next(n for n in ast.parse(SOURCE).body
                if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and n.name == name)


@pytest.mark.parametrize('fast,task', CASES)
def test_both_backends_support_mapping_and_pcd_localization(fast, task):
    selection = slam_selection(fast, task)
    assert selection['task'] == task
    assert selection['record_bag'] == (task == '建图')
    assert selection['needs_pcd'] == (task == '定位')
    assert selection['navigation_allowed'] == (task == '定位')


@pytest.mark.parametrize('fast', [False, True])
def test_workflow_help_describes_pcd_and_live_map_updates(fast):
    help_text = workflow_help(fast)
    assert ('FAST-LIO2' if fast else 'SLAM3D Lite') in help_text['summary']
    assert '加载 PCD' in help_text['workflow']
    assert '实时融合地图' in help_text['workflow']
    assert '停止导航时可保存' in help_text['workflow']
    assert 'PCD' in localization_help(fast)['summary']


@pytest.mark.parametrize('age,ready', [(0.1, True), (1.1, False), (None, False)])
def test_mapping_status_still_reports_pose_readiness(age, ready):
    status = dict(readiness_semantics='mapping_session_and_fresh_pose',
                  session='mapping', status_mapping_valid='true',
                  mapping_pose_fresh='true', source_status_age_s='0.1')
    assert mapping_ready(status, age) is ready


@pytest.mark.parametrize('fast,task', CASES)
def test_each_gui_combination_starts_selected_backend_without_starting_navigation(fast, task):
    state = S(lock=threading.Lock(),loc={},mapping={},recv_t={})
    procs = S(running=lambda _:False,slam_selection={})
    started=[]
    async def vendor_start():
        started.append(('vendor',dict(procs.slam_selection)));return True
    def fast_start(manager, mode, saved, output, record_bag):
        assert manager is procs
        started.append(('fast',dict(procs.slam_selection),mode,record_bag));return True
    ui = {key:S(value=value) for key,value in [('slam_backend','fast' if fast else 'vendor'),
          ('mg_enable',False),
          ('mg_mode',''),('map_path','/tmp/reference.pcd'),('fast_lio_map','/tmp/output.pcd')]}
    scope = dict(PROCS=procs,STATE=state,UI=ui,ProcManager=S(start_fast_lio=fast_start),
                 BACKEND_VENDOR='vendor',BACKEND_FAST_LIO='fast',
                 DEFAULT_FAST_LIO_MAP='/tmp/output.pcd',slam_selection=slam_selection,
                 start_desk=vendor_start,asyncio=asyncio,ui=S(notify=Mock()),notify_user=Mock(),push_log=Mock())
    exec(compile(ast.Module(body=[function('_clear_fast_status_locked'), function('lifecycle_start_slam')],type_ignores=[]),'startup','exec'),scope)
    engine_mode = 'mapping' if task == '建图' else 'loc'
    asyncio.run(scope['lifecycle_start_slam'](engine_mode))
    assert len(started)==1 and started[0][0]==('fast' if fast else 'vendor')
    assert started[0][1]['task']==task
    assert procs.slam_selection['engine_mode'] == engine_mode
    if fast:
        assert started[0][2:] == (engine_mode, task == '建图')
        assert state.loc['map_path'] == ('/tmp/reference.pcd' if task == '定位' else '')
    assert state.recv_t['pose']==0 and state.recv_t['n01_status']==0
