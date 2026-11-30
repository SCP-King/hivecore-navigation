"""Evaluate realtime/offline node wiring without spawning ROS processes."""
import importlib.util
from pathlib import Path
import pytest

pytest.importorskip('launch')


@pytest.mark.parametrize('margin_override', [None, '.04', '0.0', '.11', '-.01', 'nan'])
@pytest.mark.parametrize('mode,topic', [('offline', ''), ('realtime', '/cloud_map'), ('realtime', '')])
def test_realtime_accumulated_map_is_separate_from_live_scan_input(monkeypatch, tmp_path, mode, topic, margin_override):
    from launch import LaunchContext
    path = Path(__file__).resolve().parents[1]/'launch/live_scan.launch.py'
    spec = importlib.util.spec_from_file_location('test_live_launch', path)
    module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    share = tmp_path/'n01_live_navigation'
    (share/'config').mkdir(parents=True)
    (share/'config/navigation.yaml').write_text(
        (Path(__file__).resolve().parents[3]/'config/navigation.yaml').read_text())
    get_share = module.get_package_share_directory
    monkeypatch.setattr(module, 'get_package_share_directory',
                        lambda name: str(share) if name=='n01_live_navigation' else get_share(name))
    monkeypatch.setattr(module, '_guard_single_live_stack', lambda *_:None)
    monkeypatch.setattr(module, 'Node', lambda **kwargs:kwargs)
    context = LaunchContext()
    from launch.actions import DeclareLaunchArgument
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(dict(navigation_speed_mps='.03', pcd_path='/tmp/test.pcd',
        map_mode=mode, realtime_reference_topic=topic, pcd_map_frame_asserted='true',
        ground_z_map_m='-.8',ground_slope_x='0',ground_slope_y='0',body_height_m='.9',
        body_to_ground_m='.68',rviz_config='/tmp/test.rviz',start_localization_adapter='false',rviz='false'))
    if margin_override is not None:
        context.launch_configurations['environment_margin'] = margin_override
    if margin_override is not None and not 0 <= float(margin_override) <= .1:
        with pytest.raises(RuntimeError, match='invalid footprint model parameters'):
            module._nodes(context)
        return
    nodes = module._nodes(context)
    live_reference = mode=='realtime' and bool(topic)
    relay = [n for n in nodes if n['name']=='n01_realtime_reference']
    assert bool(relay) == live_reference
    if relay:
        assert relay[0]['parameters'][0]['input_topic']=='/cloud_map'
    planner = next(n for n in nodes if n['name']=='scan_planner_node')['parameters'][-1]
    monitor = next(n for n in nodes if n['name']=='n01_hive2_trajectory_monitor')['parameters'][-1]
    assert planner['grid_map.environment_margin'] == monitor['environment_margin'] == (float(margin_override) if margin_override is not None else .06)
    assert planner['grid_map.reference_updates_enabled'] == live_reference
    assert planner['grid_map.static_cloud_enabled'] == (mode=='offline' or live_reference)
    provider = next(n for n in nodes if n['name']=='n01_static_map')
    assert provider['condition'].evaluate(context) == (mode=='offline')
