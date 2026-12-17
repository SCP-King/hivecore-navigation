"""Offline paired-intervention checks. Native tests use the built Hive2 adapter."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
sys.path.insert(0, str(ROOT/"src/n01_sim_harness"))
# Standalone pytest need not source ROS. Use the built adapter if present.
if any((ROOT/"build/n01_live_navigation/n01_live_navigation").glob("_hive2_native*.so")):
    sys.path.insert(0, str(ROOT/"build/n01_live_navigation"))
else:
    sys.path.append(str(ROOT/"src/n01_live_navigation"))
import run_route_screen as screen

CFG = json.loads(screen.CONFIG.read_text())
SCENES = {s["id"]: s for s in CFG["scenes"]}


@pytest.mark.parametrize("delta,expected", [
    (.08, "flip"), (.04, "tie"), (-.08, "reverse_flip")])
def test_ranking(delta, expected):
    rows = [dict(initial=a, side=b, elapsed_s=10-a*b*delta/2, status="pass")
            for a in (-1,0,1) for b in (-1,1)]
    result = screen.summarize(rows, .04)
    assert result["result"] == expected
    assert result["H1_s"] == [delta, delta]
    rows[0]["status"] = "margin"
    assert screen.summarize(rows, .04)["result"] == "ineligible"


def test_boundary_and_subcell_margin(tmp_path):
    world = screen.make_world(CFG, SCENES["S3"], tmp_path)
    half = world.footprint[:,1].max()
    assert screen.metric_clearance(world,3,1.5-half-.012,0,0)[1] == pytest.approx(.012)
    assert screen.metric_clearance(world,3,.3+half+.025,0,0)[1] == pytest.approx(.025)


def test_temporary_pallet(tmp_path):
    world = screen.make_world(CFG, SCENES["S4b"], tmp_path)
    gaps = [screen.metric_clearance(world,3,-1,0,t)[1] for t in [3,5,13]]
    assert gaps[0] == gaps[2] > .03
    assert gaps[1] == 0


def test_steering_sign_and_limit():
    q = np.array([.45,.45,-.45,-.45])
    def step(initial,model):
        return screen.step(initial,np.zeros(4),.4,.5,CFG["models"][model],.02)
    left = step(q,"nominal")
    right = step(-q,"nominal")
    assert left[2][2] > 0 > right[2][2]
    assert np.abs(right[1]).max() == pytest.approx(1.57)
    for initial in (q,-q):
        assert step(initial,"ideal")[2] == pytest.approx([.4,0,.5])


def test_symmetry_and_reset():
    g = screen.run_group((CFG,SCENES["S1"],"nominal",.02))
    assert all(row["status"]=="pass" for row in g["rows"])
    assert g["D_s"][0] == -g["D_s"][2]
    assert g["D_s"][1] == 0
    assert all(math.isfinite(row["wheel_rad"]) for row in g["rows"])


def test_extra_barrier_forces_right(tmp_path):
    world = screen.make_world(CFG, SCENES["S4a"], tmp_path)
    assert screen.metric_clearance(world,3,1,0,0)[1] == 0
    assert screen.metric_clearance(world,3,-1,0,0)[1] > .03
