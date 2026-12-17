import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest


def load(name):
    path = Path(__file__).resolve().parents[1] / "scripts" / (name + ".py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


recorder = load("record_research_telemetry")
analysis = load("calibrate_h1_4ws_steering")


def test_meta(tmp_path):
    meta = recorder.build_session_meta(tmp_path, "pilot", "trial", "E0", "abc",
                                       -12.5, "map.yaml", "test")
    assert json.loads(json.dumps(meta)) == dict(
        record_type="meta", schema="n01.research.decision_telemetry.v1",
        git_sha="", git_branch="",
        repo_root=str(tmp_path), experiment_id="pilot", run_tag="trial",
        condition="E0", pair_id="abc", initial_wheel_deg=-12.5,
        map_path="map.yaml", notes="test")


def frame(i):
    q = min(.4, max(0, i-5) * .02)
    return dict(monotonic_s=i/50, state="MOVING",
                pose=dict(measured_v=.1, travel_m=10+i/500),
                command=dict(prealign_taper_active=i < 10, v_before_scale=.4),
                wheels=dict(target_valid=True, q_meas=[q, -q, q, -q],
                            q_target=[.4, -.4, .4, -.4],
                            qd_meas=[1, -1, 1, -1] if 5 <= i < 25 else [0]*4),
                lattice=dict(evaluated=i < 4, best_left=dict(valid=True),
                             best_right=dict(valid=i != 2),
                             committed_side_before=0 if i == 0 else 1,
                             committed_side_after=-1 if i < 3 else 1,
                             committed_side_feasible=i == 1))


def write(root, key, side, frames):
    path = root / f"{key}_{side}.jsonl"
    meta = recorder.build_session_meta(root, "pilot", "run", side, str(key), None, "", "")
    with path.open("w") as stream:
        print(json.dumps(meta), file=stream)
        for f in frames:
            print(json.dumps(dict(record_type="frame", data=f)), file=stream)
    return path


def test_step(tmp_path):
    report = analysis.analyze([write(tmp_path, "1", "same_side", map(frame, range(30)))])
    cal = report["calibration"]
    assert cal["pooled"]["episodes"] == 4
    for wheel in ("fl", "fr", "rl", "rr", "pooled"):
        stats = cal[wheel]
        assert stats["median_t_dead_s"] == pytest.approx(.1)
        assert stats["omega_p90_rad_s"] == 1
        assert stats["median_settle_s"] == pytest.approx(.46)
        assert stats["median_ideal_s"] == pytest.approx(.4)
    assert cal["prealign"] == pytest.approx(dict(duration_s=.2, mean_measured_v_ratio=.25))


def test_audit(tmp_path):
    report = analysis.analyze([write(tmp_path, "1", "same_side", map(frame, range(26)))])
    for r in (report["runs"][0], report["aggregate"]):
        assert r["bilateral_decision_ticks"] == 3
        assert r["side_switches"] == 2
        assert r["optional_switches"] == r["necessary_switches"] == 1
        assert r["wheel_travel_rad"] == pytest.approx(1.6)
        assert r["travel_m"] == pytest.approx(.05)


def test_interrupted(tmp_path):
    frames = list(map(frame, range(8)))
    frames[-1]["wheels"]["target_valid"] = False
    report = analysis.analyze([write(tmp_path, "1", "same_side", frames)])
    assert report["calibration"]["pooled"]["unsettled"] == 4
    assert report["calibration"]["pooled"]["median_settle_s"] is None
    assert report["h1"]["ci95_s"] is None


def test_pairs_cli(tmp_path):
    for key, delta in enumerate([1, 2, 3, 10, None]):
        path = write(tmp_path, key, "same_side", [frame(0), dict(frame(500), state="ARRIVED")])
        if delta:
            state = "FAILED" if key == 3 else "ARRIVED"
            write(tmp_path, key, "opposite_side",
                  [frame(0), dict(frame(500+50*delta), state=state),
                   dict(frame(1200), state=state)])
    out = tmp_path / "report.json"
    md = tmp_path / "report.md"
    subprocess.run([sys.executable, analysis.__file__, "--input", path,
                    "--input-dir", tmp_path, "--json-out", out, "--md-out", md], check=True)
    report = json.loads(out.read_text())
    h = report["h1"]
    assert len(report["runs"]) == 9
    assert h["positive"] == h["n"] == 3
    assert sorted(p["delta_t_s"] for p in h["pairs"]) == [1, 2, 3]
    assert h["mean_s"] == h["median_s"] == 2
    assert h["ci95_s"] == pytest.approx([-.4841, 4.4841], abs=.0001)
    assert {e["pair_id"] for e in h["excluded"]} == {"3", "4"}
    assert "FAILED" in json.dumps(h["excluded"])
    assert "FAILED" in md.read_text() and "证据不足" in md.read_text()


def test_zero_velocity_fallback():
    frames = [frame(i) for i in range(30)]
    for sample in frames:
        sample["wheels"]["qd_meas"] = [0]*4
    rates = []
    events = list(analysis.episodes(frames, 1, "sim", rates))
    assert analysis.summarize(events, rates)["omega_p90_rad_s"] == pytest.approx(1.)
