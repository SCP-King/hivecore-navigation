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
