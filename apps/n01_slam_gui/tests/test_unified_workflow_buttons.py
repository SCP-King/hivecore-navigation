"""Focused regressions for the unified backend workflow and UI semantics."""
import asyncio
import importlib
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as S

import pytest

APP_DIR = Path(__file__).resolve().parents[1]
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))


def _gui():
    return importlib.import_module('slam_lite_gui')


class Widgets(dict):
    available = False


class Field:
    def __init__(self, value=None):
        self.value = value
        self.text = ''

    def set_text(self, text):
        self.text = text


@pytest.mark.parametrize('backend_name', ['BACKEND_VENDOR', 'BACKEND_FAST_LIO'])
def test_localization_start_requires_existing_selected_map(monkeypatch, backend_name):
    g = _gui()
    started = []
    ui = Widgets(
        map_path=Field('/definitely/missing/unified-map.pcd'),
        slam_backend=Field(getattr(g, backend_name)),
    )
    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'PROCS', S(running=lambda _key: False, slam_selection={}))
    monkeypatch.setattr(g, 'start_desk', lambda: started.append('vendor'))
    monkeypatch.setattr(g.ProcManager, 'start_fast_lio',
                        lambda *a, **kw: started.append('fast'))
    monkeypatch.setattr(g, 'notify_user', lambda *a, **kw: None)
    assert asyncio.run(g.lifecycle_start_slam('loc')) is False
    assert started == []


@pytest.mark.parametrize('fast', [False, True])
def test_localization_start_dispatches_unified_selected_map(monkeypatch, tmp_path, fast):
    g = _gui()
    selected = tmp_path / 'selected.pcd'
    selected.write_text('# pcd fixture\n')
    calls = []
    backend = g.BACKEND_FAST_LIO if fast else g.BACKEND_VENDOR
    ui = Widgets(
        map_path=Field(str(selected)), slam_backend=Field(backend),
        fast_lio_map=Field(str(tmp_path / 'output.pcd')),
        mg_enable=Field(False), mg_mode=Field(''),
    )
    procs = S(running=lambda _key: False, slam_selection={})

    async def vendor_start():
        calls.append(('vendor_start',))
        return True

    async def vendor_reload(*, activate=True, **_kwargs):
        calls.append(('vendor_reload', str(selected), activate))
        return True

    def fast_start(manager, mode, saved, output, record_bag):
        calls.append(('fast_start', manager, mode, saved, output, record_bag))
        return True

    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'PROCS', procs)
    monkeypatch.setattr(g, 'start_desk', vendor_start)
    monkeypatch.setattr(g, 'apply_map_path', vendor_reload)
    monkeypatch.setattr(g.ProcManager, 'start_fast_lio', fast_start)
    monkeypatch.setattr(g, 'notify_user', lambda *a, **kw: None)
    async def direct_call(fn, *args, **kwargs):
        return fn(*args, **kwargs)
    monkeypatch.setattr(g.asyncio, 'to_thread', direct_call)
    with g.STATE.lock:
        g.STATE.mapping = {}
        g.STATE.loc = {}
        g.STATE.recv_t = {}
    assert asyncio.run(g.lifecycle_start_slam('loc')) is True
    if fast:
        assert calls[0][0] == 'fast_start'
        assert calls[0][2:4] == ('loc', str(selected))
    else:
        assert calls == [('vendor_start',), ('vendor_reload', str(selected), True)]


def test_vendor_reload_sets_parameter_then_loads_and_activates(monkeypatch, tmp_path):
    g = _gui()
    selected = tmp_path / 'vendor.pcd'
    selected.write_text('# pcd fixture\n')
    services = []
    ui = Widgets(
        map_path=Field(str(selected)), slam_backend=Field(g.BACKEND_VENDOR),
        svc_result=Field(), nav_pcd=Field(), auto_reloc_on=Field(False),
    )
    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'PROCS', S(
        desk_mode='loc', running=lambda key: key == 'desk'))
    monkeypatch.setattr(g, 'notify_user', lambda *a, **kw: None)
    monkeypatch.setattr(g.subprocess, 'run', lambda *a, **kw: S(
        returncode=0, stdout='Set parameter successful', stderr=''))
    async def direct_call(fn, *args, **kwargs):
        return fn(*args, **kwargs)
    monkeypatch.setattr(g.asyncio, 'to_thread', direct_call)

    async def service(name):
        services.append(name)

    monkeypatch.setattr(g, 'srv_click', service)
    g.TASK_STATE.active = False
    with g.STATE.lock:
        g.STATE.ros_ready = True
        g.STATE.loc_node_up = True
    assert asyncio.run(g.apply_map_path()) is True
    assert services == ['load_map', 'activate_localization']
    assert ui['nav_pcd'].value == str(selected)


def test_fast_lio_reload_stops_only_desk_and_restarts_with_new_map(monkeypatch, tmp_path):
    g = _gui()
    selected = tmp_path / 'fast.pcd'
    selected.write_text('# pcd fixture\n')
    stopped, started = [], []
    procs = S(
        desk_mode='fast_lio_loc', fast_lio_map_path='',
        running=lambda key: key == 'desk',
        stop=lambda key: stopped.append(key),
    )
    ui = Widgets(
        fast_lio_map=Field(str(tmp_path / 'out.pcd')),
        svc_result=Field(), nav_pcd=Field(),
    )

    def start(manager, mode, saved, output, record_bag, allow_navigation_nodes=False):
        started.append((manager, mode, saved, output, record_bag,
                        allow_navigation_nodes))
        return True

    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'PROCS', procs)
    monkeypatch.setattr(g.ProcManager, 'start_fast_lio', start)
    async def direct_call(fn, *args, **kwargs):
        return fn(*args, **kwargs)
    monkeypatch.setattr(g.asyncio, 'to_thread', direct_call)
    with g.STATE.lock:
        g.STATE.node_rows = []
        g.STATE.loc = {}
    assert asyncio.run(g._restart_fast_lio_localization(str(selected))) is True
    assert stopped == ['desk']
    assert started == [(procs, 'loc', str(selected), str(tmp_path / 'out.pcd'),
                        False, True)]


def test_map_mode_second_click_and_cancel_reset_pending_state(monkeypatch):
    g = _gui()
    monkeypatch.setattr(g, 'UI', Widgets(goal_result=Field()))
    monkeypatch.setattr(g, 'notify_user', lambda *a, **kw: None)
    monkeypatch.setattr(g, 'draw_grid', lambda *a, **kw: None)
    monkeypatch.setattr(g, '_MAP_INTERACTION', {'mode': None})
    assert g.toggle_map_interaction('nav_goal') is True
    assert g._MAP_INTERACTION['mode'] == 'nav_goal'
    assert g.toggle_map_interaction('nav_goal') is False
    assert g._MAP_INTERACTION['mode'] is None
    with g.STATE.lock:
        g.STATE.pending_goal = {'x': 1.0, 'y': 2.0}
        g.STATE.plan_pending = True
        g.STATE.global_pending = True
        old_seq = g.STATE.goal_seq
    g._MAP_INTERACTION['mode'] = 'initialpose'
    assert g.cancel_active_interaction() is True
    with g.STATE.lock:
        assert g.STATE.pending_goal is None
        assert not g.STATE.plan_pending and not g.STATE.global_pending
        assert g.STATE.goal_seq == old_seq + 1
    assert g._MAP_INTERACTION['mode'] is None


def test_busy_guard_blocks_reentry_and_releases_after_error(monkeypatch):
    g = _gui()
    monkeypatch.setattr(g, 'UI', Widgets())
    monkeypatch.setattr(g, 'notify_user', lambda *a, **kw: None)
    g._ACTION_BUSY.clear()

    async def scenario():
        entered = asyncio.Event()
        release = asyncio.Event()
        calls = []

        async def slow():
            calls.append('start')
            entered.set()
            await release.wait()
            return 'done'

        first = asyncio.create_task(g.run_with_busy_guard('slam', slow))
        await entered.wait()
        assert await g.run_with_busy_guard('slam', slow) is False
        release.set()
        assert await first == 'done'
        assert calls == ['start']

        async def fail():
            raise RuntimeError('boom')

        with pytest.raises(RuntimeError, match='boom'):
            await g.run_with_busy_guard('slam', fail)
        assert 'slam' not in g._ACTION_BUSY

    asyncio.run(scenario())

def test_pick_goal_uses_visible_map_and_preserves_the_current_goal(monkeypatch):
    g = _gui()
    ui = Widgets(goal_x=Field(), goal_y=Field(), goal_result=Field(),
                 view_layout=S(value='3D'),
                 navigation_mode=S(value='手动记录路线'))
    notices = []
    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'notify_user', lambda text, **_: notices.append(text))
    monkeypatch.setattr(g, '_MAP_INTERACTION', {'mode': None})
    monkeypatch.setattr(g, '_GRID_VIEW', {'x0': 1., 'y0': 2., 'size_m': 10.})
    monkeypatch.setattr(g, '_GRID_BASE_PTS', {})
    monkeypatch.setattr(g, 'draw_grid', lambda **_: None)
    monkeypatch.setattr(g, 'STATE', g.AppState())
    g.STATE.pose = (3., 4., .6)
    assert not g.toggle_map_interaction('nav_goal')
    assert '地图选点移动' in notices[-1]
    ui['navigation_mode'].value = '地图选点移动'
    assert g.toggle_map_interaction('nav_goal')
    assert ui['view_layout'].value == '2D'
    monkeypatch.setattr(g.STATE, 'goal_target', (3., 4.))
    g.on_map_click(S(image_x=g.GRID_IMAGE_PX / 2, image_y=g.GRID_IMAGE_PX / 2))
    assert (ui['goal_x'].value, ui['goal_y'].value) == (6., 7.)
    assert g.STATE.goal_target == (3., 4.)
    assert g.STATE.goal_yaw_frozen == .6
    assert '已选目标点' in notices[-1]


def test_patrol_clicks_append_numbered_stations_without_sending_a_goal(monkeypatch, tmp_path):
    from teach_routes import TeachingSession, RouteStore, map_identity

    g = _gui()
    pcd = tmp_path / 'map.pcd'
    pcd.write_bytes(b'map')
    session = TeachingSession()
    identity = map_identity(pcd)
    session.begin(identity, source='map')
    mode = Field('地图巡航路线')
    overlays = []
    ui = Widgets(navigation_mode=mode, view_layout=Field('3D'), map_path=Field(str(pcd)),
                 teach_yaw=Field(None), teach_wait=Field(1), teach_point_name=Field(''))
    ui['map_image'] = S(set_content=overlays.append)
    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'TEACH_SESSION', session)
    monkeypatch.setattr(g, 'TASK_STATE', S(active=False, context=None))
    monkeypatch.setattr(g, 'STATE', g.AppState())
    monkeypatch.setattr(g, '_MAP_INTERACTION', {'mode': None})
    monkeypatch.setattr(g, '_GRID_VIEW', {'x0': 1., 'y0': 2., 'size_m': 10.})
    monkeypatch.setattr(g, '_GRID_CACHE', {})
    monkeypatch.setattr(g, 'notify_user', lambda *_a, **_kw: None)
    monkeypatch.setattr(g, '_teach_view', g._update_route_overlay)
    g.STATE.pose = (3., 4., .6)
    assert g.toggle_map_interaction('route_point')
    g.on_map_click(S(image_x=g.GRID_IMAGE_PX / 2, image_y=g.GRID_IMAGE_PX / 2))
    ui['teach_point_name'].value = '取货'
    ui['teach_yaw'].value = 90
    g.on_map_click(S(image_x=g.GRID_IMAGE_PX * .6, image_y=g.GRID_IMAGE_PX / 2))
    store = RouteStore(tmp_path / 'routes')
    draft = session.temporary_route('', True)
    assert draft['name'].startswith('地图巡航-')
    assert [(p['name'], p['x'], p['y'], p['wait_s']) for p in draft['points']] == [
        ('站点1', 6., 7., 1.), ('取货', 7., 7., 1.)]
    assert draft['points'][0]['yaw'] == pytest.approx(.6)
    assert draft['points'][1]['yaw'] == pytest.approx(1.5707963268)
    assert '>1</text>' in overlays[-1] and '>2</text>' in overlays[-1]
    assert not store.list() and g.STATE.pending_goal is None
    session.rename_point(0, '起点')
    saved = store.load(session.save(store, '验收巡航', identity, True), identity)
    assert saved['name'] == '验收巡航' and saved['source'] == 'map'
    assert saved['points'][0]['name'] == '起点'
    assert draft['points'][0]['name'] == '站点1'
    assert all('state' not in point for point in saved['points'])


def test_patrol_draft_runs_through_same_mission_without_saving(monkeypatch, tmp_path):
    from teach_routes import TeachingSession, RouteStore, map_identity

    g = _gui()
    pcd = tmp_path / 'map.pcd'
    pcd.write_bytes(b'map')
    session = TeachingSession()
    session.begin(map_identity(pcd), source='map')
    session.add_map_point(1., 2., 0.)
    session.add_map_point(2., 2., 0.)
    tasks = g.TASK_STATE.__class__()
    tasks.mode = '地图巡航路线'
    store = RouteStore(tmp_path / 'routes')
    state = g.AppState()
    observed = []

    async def confirm(_text):
        return True

    async def run(route, context, speed):
        observed.append((route['name'], context['index'], speed, [p['x'] for p in route['points']]))

    ui = Widgets(slow_speed=Field(.03), teach_name=Field('临时路线'), teach_return=Field(False))
    ui.keep_task = lambda _task: None
    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'STATE', state)
    monkeypatch.setattr(g, 'TASK_STATE', tasks)
    monkeypatch.setattr(g, 'TEACH_SESSION', session)
    monkeypatch.setattr(g, 'PROCS', S(running=lambda _module: False))
    monkeypatch.setattr(g, '_MAP_INTERACTION', {'mode': 'route_point'})
    monkeypatch.setattr(g, '_confirm', confirm)
    monkeypatch.setattr(g, '_run_route_mission', run)
    state.nav_speed_mps = .03

    async def scenario():
        await g.run_recorded_route()
        await tasks.task

    asyncio.run(scenario())
    assert observed == [('临时路线', 0, .03, [1., 2.])]
    assert session.active and not store.list()


def test_apply_map_path_waits_for_delayed_vendor_services_and_returns_true(monkeypatch, tmp_path):
    g = _gui()
    selected = tmp_path / 'delayed-vendor.pcd'
    selected.write_text('# pcd fixture\n')
    ready = {'value': False}
    services = []

    class Client:
        def service_is_ready(self):
            return ready['value']

    ui = Widgets(
        map_path=Field(str(selected)), slam_backend=Field(g.BACKEND_VENDOR),
        svc_result=Field(), nav_pcd=Field(), auto_reloc_on=Field(False),
    )
    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'PROCS', S(
        desk_mode='loc', running=lambda key: key == 'desk'))
    monkeypatch.setattr(g.WORKER, 'param_set_clients', {'loc': Client()})
    monkeypatch.setattr(g.WORKER, 'srv_clients', {'load_map': Client()})
    monkeypatch.setattr(g, 'notify_user', lambda *_a, **_kw: None)
    monkeypatch.setattr(g.subprocess, 'run', lambda *a, **kw: S(
        returncode=0, stdout='Set parameter successful', stderr=''))

    async def direct_call(fn, *args, **kwargs):
        return fn(*args, **kwargs)

    async def service(name):
        services.append(name)

    async def scenario():
        async def advertise_later():
            await asyncio.sleep(0.02)
            ready['value'] = True

        waiter = asyncio.create_task(advertise_later())
        result = await g.apply_map_path(wait_for_service_s=0.5)
        await waiter
        return result

    monkeypatch.setattr(g.asyncio, 'to_thread', direct_call)
    monkeypatch.setattr(g, 'srv_click', service)
    g.TASK_STATE.active = False
    with g.STATE.lock:
        g.STATE.ros_ready = True
        g.STATE.loc_node_up = False
    assert asyncio.run(scenario()) is True
    assert services == ['load_map', 'activate_localization']


def _vendor_lifecycle_fixture(monkeypatch, g, selected, map_ok):
    notices = []
    running = {'desk': False}
    procs = S(running=lambda key: running.get(key, False), slam_selection={'old': True})
    ui = Widgets(
        map_path=Field(str(selected)), slam_backend=Field(g.BACKEND_VENDOR),
        mg_enable=Field(False), mg_mode=Field(''),
    )

    async def desk_start():
        running['desk'] = True
        return True

    async def map_reload(**_kwargs):
        return map_ok

    monkeypatch.setattr(g, 'UI', ui)
    monkeypatch.setattr(g, 'PROCS', procs)
    monkeypatch.setattr(g, 'LIFECYCLE', None)
    monkeypatch.setattr(g, 'start_desk', desk_start)
    monkeypatch.setattr(g, 'apply_map_path', map_reload)
    monkeypatch.setattr(g, 'notify_user',
                        lambda message, **kwargs: notices.append((message, kwargs.get('type'))))
    with g.STATE.lock:
        g.STATE.mapping = {}
        g.STATE.loc = {}
        g.STATE.recv_t = {}
    return procs, notices


def test_vendor_lifecycle_start_has_one_positive_toast_and_keeps_selection(monkeypatch, tmp_path):
    g = _gui()
    selected = tmp_path / 'vendor-success.pcd'
    selected.write_text('# pcd fixture\n')
    procs, notices = _vendor_lifecycle_fixture(monkeypatch, g, selected, True)

    assert asyncio.run(g.lifecycle_start_slam('loc')) is True
    assert notices == [('定位已启动并加载地图', 'positive')]
    assert procs.slam_selection['engine_mode'] == 'loc'
    assert not any('启动失败' in message for message, _kind in notices)


def test_vendor_lifecycle_map_timeout_warns_without_rollback(monkeypatch, tmp_path):
    g = _gui()
    selected = tmp_path / 'vendor-timeout.pcd'
    selected.write_text('# pcd fixture\n')
    procs, notices = _vendor_lifecycle_fixture(monkeypatch, g, selected, False)

    assert asyncio.run(g.lifecycle_start_slam('loc')) is False
    assert notices == [
        ('定位进程已启动，但自动加载地图超时/失败，请点击切换/重载地图', 'warning')]
    assert procs.slam_selection['engine_mode'] == 'loc'
    assert not any('定位 启动失败' in message for message, _kind in notices)
