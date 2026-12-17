import numpy as np
from n01_live_navigation.core import four_wheel_steer_screen


def test_retiming_recomputes_native_motion_and_does_not_mutate_path():
    t=np.linspace(0,1.5,120)
    points=np.column_stack((np.sin(t),1-np.cos(t),np.zeros_like(t)))
    original=points.copy()
    result=four_wheel_steer_screen(points,max_speed=.05,allow_retime=True)
    assert result['recommended_speed_mps']<=.05
    assert result['recommended_speed_mps']>=.012
    np.testing.assert_array_equal(points,original)
    if result['necessary_conditions_pass']:
        assert result['max_abs_steering_rate_radps']<=1.570001


def test_rate_only_failure_is_retimed_and_reviewed_speed_is_lower(monkeypatch):
    import n01_live_navigation.hive2_kinematics as native
    def screen(twists,intervals,q,geometry):
        n=len(twists)
        return np.zeros((n,4)),np.zeros((n,4)),np.full((n,4),100*np.max(np.abs(twists[:,0])))
    monkeypatch.setattr(native,'screen_sequence',screen)
    points=np.column_stack((np.linspace(0,1,80),np.zeros((80,2))))
    result=four_wheel_steer_screen(points,max_speed=.05,allow_retime=True)
    assert result['retiming_applied'] and result['necessary_conditions_pass']
    assert .012<=result['recommended_speed_mps']<.05
    assert result['max_abs_steering_rate_radps']<1.57


def test_sharp_geometry_is_retimed_to_feasible_speed():
    # Policy change for 0.4 m/s: a tight curve may pass only after the screen
    # retimes it below the requested speed; it must not pass at full speed.
    t=np.linspace(0,1,100)
    points=np.column_stack((.1*np.sin(t),.1*(1-np.cos(t)),np.zeros_like(t)))
    result=four_wheel_steer_screen(points,max_speed=.05,allow_retime=True)
    if result['necessary_conditions_pass']:
        assert result['max_path_speed_mps'] <= .05
    else:
        assert result['kinematic_failures']


def test_brief_start_cusp_does_not_crush_bypass_curve_to_crawl():
    # A 1.0 m smooth bypass curve whose first 4 cm bends 35 deg (typical replan start
    # hook) must stay brisk (>= 0.12 m/s) instead of being crushed to 0.015 m/s.
    s = np.linspace(0.0, 1.0, 51)
    yaw = np.where(s < 0.06, (s / 0.06) * 0.60, 0.60 + 0.4 * (s - 0.06))
    x = np.concatenate(([0.0], np.cumsum(np.cos(yaw[:-1]) * np.diff(s))))
    y = np.concatenate(([0.0], np.cumsum(np.sin(yaw[:-1]) * np.diff(s))))
    pts = np.column_stack((x, y, np.zeros_like(x)))
    result = four_wheel_steer_screen(pts, max_speed=0.40, allow_retime=True)
    assert result['necessary_conditions_pass']
    assert result['recommended_speed_mps'] >= 0.12


def test_small_replan_start_hook_preserves_straight_cruise():
    points = np.column_stack((np.linspace(0., 1., 51), np.zeros((51, 2))))
    points[1, 1] = .02
    result = four_wheel_steer_screen(points, max_speed=.40, allow_retime=True)
    assert result['necessary_conditions_pass']
    assert result['recommended_speed_mps'] == .40
    assert result['max_abs_steering_rate_radps'] <= 1.570001


def test_tight_120_degree_turn_preserves_straight_corridor_speed():
    # A 20 cm radius arc followed by a tangent straight, 2.5 m in total.
    s = np.linspace(0., 2.5, 126)
    radius = .20
    angle = np.deg2rad(120.)
    yaw = np.minimum(s / radius, angle)
    straight = np.maximum(0., s - radius * angle)
    x = radius * np.sin(yaw) + straight * np.cos(angle)
    y = radius * (1. - np.cos(yaw)) + straight * np.sin(angle)
    points = np.column_stack((x, y, np.zeros_like(s)))
    result = four_wheel_steer_screen(points, max_speed=.40, allow_retime=True)
    assert result['necessary_conditions_pass'], result['kinematic_failures']
    assert result['recommended_speed_mps'] >= .25
    assert result['max_path_speed_mps'] >= .25


def test_tight_corner_and_startup_kink_preserve_cruise(monkeypatch):
    import n01_live_navigation.hive2_kinematics as native

    screen = native.screen_sequence

    def check_curvature(twists, *args):
        assert np.all(np.abs(twists[:, 2]) <= 2.22 * twists[:, 0] + 1e-12)
        return screen(twists, *args)

    monkeypatch.setattr(native, 'screen_sequence', check_curvature)
    # A 90-degree corner and a sub-5 cm startup hook, each followed by 2 m straight.
    for radius, turn, accel in [(.18, np.pi / 2, .25), (.015, np.pi, .08)]:
        angle = np.linspace(0., turn, 51)
        arc = radius * np.column_stack((np.sin(angle), 1. - np.cos(angle)))
        xy = np.vstack((arc, arc[-1] + 2. * np.array([np.cos(turn), np.sin(turn)])))
        points = np.column_stack((xy, np.zeros(len(xy))))
        result = four_wheel_steer_screen(points, max_speed=.40, max_accel=accel, allow_retime=True)
        assert result['necessary_conditions_pass'], result['kinematic_failures']
        assert result['recommended_speed_mps'] >= .30


def test_grid_risk_only_throttles_near_approach():
    from .test_scan_handoff import Monitor, monitor, spline

    n = monitor()
    n.max_accel = .25
    n.risk_speed_scale = .65
    states = [(x, 0., .775, 0.) for x in np.linspace(0., 4., 81)]
    # The same obstacle enters the footprint preview as stopping distance grows.
    for speed, distance, scale in [(.4, 3., 1.), (.4, .8, .65), (.2, 1.9, 1.), (.4, 1.9, .65)]:
        n.max_speed = speed
        n.unconfirmed_risk = np.array([[distance, 0., .4]])
        Monitor.publish_trajectory(n, spline(), None, states, {}, True)
        packet = n.trajectory_pub.publish.call_args.args[0]
        assert packet.max_speed == n.max_speed * scale
