"""Research simulation invariants. No ROS publishing or robot access."""
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src/n01_sim_harness"))
if any((ROOT/"build/n01_live_navigation/n01_live_navigation").glob("_hive2_native*.so")):
    sys.path.insert(0, str(ROOT/"build/n01_live_navigation"))
else:
    sys.path.append(str(ROOT/"src/n01_live_navigation"))

import run_moving_pairs as sim
import run_route_screen as screen
from run_asymmetry_screen import interactions
from n01_sim_harness.kinematics_4ws import FourWSKinematics


def test_trial_design():
    jobs=list(sim.trials())
    assert sum(p['group']=='paired' for p in jobs)==120
    assert len(jobs)==462
    extra=list(interactions())
    assert len(extra)==288
    assert len({(p['condition'],p['initial'],p['side'],p['taper']) for p in jobs+extra})==750


def test_signed_response_and_feedback():
    plants=[FourWSKinematics(steering_tau_s=.08,signed_fk=True) for _ in range(2)]
    for _ in range(40):
        for sign,plant in zip((1,-1),plants):
            plant.step(.4,sign*.45)
            assert max(abs(plant.steering_rates))<=1.570001
    assert plants[0].pose[2]>.1
    assert np.allclose(plants[0].pose,plants[1].pose*[1,-1,-1])
    assert np.linalg.norm(plants[0].drive_rates)>1


def test_geometry_matches_scalar_oracle(tmp_path):
    world=screen.make_world(dict(bypass_length_m=6.,exit_x_m=7.5),{},tmp_path)
    data=np.random.default_rng(40).uniform([0,0,-1.55,-3],[1,7.5,1.55,3],(100,4))
    gaps=sim.clearance(data,dict(scene='symmetric',exit=7.5,offset=0.))
    for (t,x,y,a),gap in zip(data,gaps):
        assert gap==pytest.approx(screen.metric_clearance(world,x,y,a,t)[1],abs=1e-8)


def test_clone_and_delay_queue(tmp_path):
    job=next(p for p in interactions() if p['delay']==.1)
    traces=[]
    for side in (1,-1):
        row=sim.run((tmp_path,job|dict(side=side)))
        with np.load(tmp_path/row['trace']) as raw:
            assert raw['fields'].tolist()==sim.FIELDS
            traces.append(raw['frames'])
    a,b=traces
    assert np.allclose(a[:50],b[:50],equal_nan=True)
    assert np.allclose(a[50:55,11:17],b[50:55,11:17])
    assert not np.allclose(a[55,11:13],b[55,11:13])
    assert np.allclose(a[50,1:4],0.)
    assert np.allclose(a[49,19:23],a[50,19:23]-a[50,23:27]*job['dt'])
