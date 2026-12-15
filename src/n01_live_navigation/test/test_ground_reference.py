import math
import numpy as np
import pytest
from n01_live_navigation.core import compose_transform
from n01_live_navigation.ground_reference import project_footprint


def test_negative_map_ground_is_not_zero_or_nominal_body_offset():
    pose, relative = project_footprint((-3.4177, 1.80395, .00165), (0,0,0,1),
                                     (-.0014784564,-.0146615688,-.8739077899))
    assert pose[0][2] == pytest.approx(-.8953036065)
    assert relative[0][2] == pytest.approx(-.8969536065)


def test_squat_changes_body_to_floor_but_not_map_floor():
    for height in (.6, .775, .95):
        pose, relative = project_footprint((1,2,-.89+height),(0,0,0,1),(0,0,-.89))
        assert pose[0][2] == -.89
        assert relative[0][2] == pytest.approx(-height)


def test_projection_chain_preserves_tilted_body_and_levels_footprint():
    # Combined body roll/pitch/yaw, with nonzero world position and floor slope.
    q=np.array([.1,.15,.3,.9]);q/=np.linalg.norm(q)
    p=[2.,-1.,.2]
    ground, relative=project_footprint(p,q,(.01,-.02,-.8))
    reconstructed=compose_transform(p,q,*relative)
    np.testing.assert_allclose(reconstructed[0],ground[0],atol=1e-9)
    np.testing.assert_allclose(reconstructed[1],ground[1],atol=1e-9)
    assert ground[0][2] == pytest.approx(-.76)
    assert ground[1][:2] == [0,0]


@pytest.mark.parametrize('p,q,plane', [([0,0,float('nan')],[0,0,0,1],[0,0,0]),
                                      ([0,0,0],[0,0,0,0],[0,0,0]),
                                      ([0,0,0],[0,math.sqrt(.5),0,math.sqrt(.5)],[0,0,0])])
def test_invalid_or_undefined_geometry_is_rejected(p,q,plane):
    with pytest.raises(ValueError):project_footprint(p,q,plane)


def test_pose_refits_latched_map_before_publishing(monkeypatch):
    pytest.importorskip('rclpy')
    from types import SimpleNamespace
    from unittest.mock import Mock
    from n01_live_navigation import ground_reference_node as node

    ref = Mock(spec=node.GroundReferenceNode)
    ref.cfg = dict(map_frame='map', body_frame='base_link', footprint_frame='base_footprint',
                   max_pose_age_s=1., max_plane_age_s=8., fit_radius_m=6., fit_period_s=1.,
                   max_residual_m=.04, publish_tf=False)
    ref.get_clock.return_value.now.return_value.nanoseconds = 10**9
    ref.rsp_seen, ref.fixed_conflict = True, False
    ref.last_fit = ref.plane_time = 10.
    ref.reference_xy = np.zeros(2)
    ref.latched_map = node.PointCloud2()
    ref.cached_latched_key = None
    ref.pose_pub = Mock()
    ref.latched_map.header.frame_id = 'map'
    ref.ground_frames, ref.model = [], None
    ref.on_map = node.GroundReferenceNode.on_map.__get__(ref)
    monkeypatch.setattr(node, 'time', SimpleNamespace(monotonic=lambda: 10.6))
    monkeypatch.setattr(node, 'decode_pointcloud_xyz', Mock(return_value=np.zeros((10, 3))))
    fit = Mock(return_value=SimpleNamespace(a=0., b=0., c=-.8, residual=.01))
    monkeypatch.setattr(node, 'estimate_ground', fit)
    msg = node.Odometry()
    msg.header.frame_id, msg.child_frame_id = 'map', 'base_link'
    msg.header.stamp.sec = 1
    msg.pose.pose.orientation.w = 1.
    msg.pose.pose.position.x = 4.
    node.GroundReferenceNode.on_pose(ref, msg)
    assert fit.call_args.args[1] == (4., 0.)
    assert ref.reason == 'ground_projection_ready'
    assert ref.pose_pub.publish.call_args.args[0].pose.position.z == -.8
    msg.pose.pose.position.x = 8.
    node.GroundReferenceNode.on_pose(ref, msg)
    assert fit.call_count == ref.pose_pub.publish.call_count == 1
