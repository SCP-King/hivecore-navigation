import importlib.util
import csv
import json
import subprocess
from pathlib import Path

import pytest

script = Path(__file__).resolve().parents[1] / "scripts" / "analyze_run_csv_attribution.py"
spec = importlib.util.spec_from_file_location(script.stem, script)
a = importlib.util.module_from_spec(spec)
spec.loader.exec_module(a)


def row(state="MOVING", **fields):
    base = dict(state=state, enabled=True, paused=False, manual_override=False,
                latest_packet_valid=True, trajectory_id="1", reason="", physical_reason="",
                steering_scale=1, speed_limit_sources="", cmd_linear_x=0, cmd_angular_z=0,
                v_before_scale=.2)
    return {**base, **fields}


def write(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["monotonic_s", *row()])
        writer.writeheader()
        for i, data in enumerate(rows):
            writer.writerow(dict(monotonic_s=i / 10, **data))
    return path


@pytest.mark.parametrize("data, expected", [
    (row("WAITING_FOR_FEEDBACK"), a.FEEDBACK),
    (row(latest_packet_valid="0"), a.FEEDBACK),
    (row("VERIFYING_ARRIVAL", latest_packet_valid=False), a.NORMAL),
    (row("ARRIVED"), a.NORMAL),
    (row("FINAL_APPROACH"), a.NORMAL),
    (row("ROTATING", steering_scale=.99), a.NOMINAL),
    (row("ALIGN", steering_scale=.98), a.LIMITED),
    (row("ROTATING", steering_scale=1.0, speed_limit_sources="steering_scale"), a.NOMINAL),
    (row("ALIGN", reason="braking before alignment"), a.LIMITED),
    (row(steering_scale=.9), a.NORMAL),
    (row(steering_scale=.95, speed_limit_sources="steering_scale"), a.NORMAL),
    (row(steering_scale=.9, speed_limit_sources="steering_scale", v_before_scale=.02), a.NORMAL),
    (row("WAITING_FOR_REPLAN"), a.UNKNOWN),
    (row("WAITING_FOR_REPLAN", reason="reverse_complete_replan", latest_packet_valid=False), a.UNKNOWN),
    (row("UNKNOWN", latest_packet_valid=False), a.UNKNOWN),
    (row("REVERSING", manual_override=True), a.UNKNOWN),
    (row("WAITING_FOR_FEEDBACK", paused=True), a.UNKNOWN),
    (row("ALIGN", enabled=False), a.UNKNOWN),
    *[(row(state), a.SAFETY) for state in ("SAFETY_HOLD", "REVERSING", "REAR_LOOK_SCAN")],
    *[(row(reason=r), a.FEEDBACK) for r in a.STALE],
    *[(row("WAITING_FOR_REPLAN", physical_reason=r), a.SAFETY) for r in a.BLOCKS],
])
def test_classification(data, expected):
    assert a.classify(data) == expected


@pytest.mark.parametrize("field", ["reason", "physical_reason"])
def test_block_with_replan_suffix(field):
    reason = "rotation swept volume occupied; SCAN replan requested"
    assert a.classify(row("WAITING_FOR_REPLAN", **{field: reason})) == a.SAFETY


def test_parked_gap(tmp_path):
    path = tmp_path / "parked.csv"
    path.write_text("state,monotonic_s\nMOVING,0\nARRIVED,0.5\nARRIVED,600.5\n")
    run = a.analyze_run(path)
    assert run["total_s"] == 1.0
    assert run["telemetry_gap_s"] == 0.0


def test_blank_trajectory_id(tmp_path):
    rows = [row(trajectory_id=tid) for tid in ("1", "", "2")]
    run = a.analyze_run(write(tmp_path / "ids.csv", rows + [row("ARRIVED")]))
    assert run["trajectory_id_switches"] == 1


def test_clock_and_tail(tmp_path):
    assert a.interval(dict(monotonic_s=2), dict(monotonic_s=1)) == 0
    path = tmp_path / "clock.csv"
    path.write_text("state,enabled,paused,manual_override,monotonic_s,wall_time\n"
                    "MOVING,1,0,0,1,10\nARRIVED,1,0,0,3,11\nMOVING,1,0,0,,11.2\n"
                    "ARRIVED,1,0,0,4,11.3\nARRIVED,1,0,0,4.2,12\n")
    run = a.analyze_run(path)
    assert run["total_s"] == pytest.approx(1)
    assert run["active_s"] == pytest.approx(.8)
    assert run["telemetry_gap_s"] == 1.5
    assert run["bucket_shares"][a.NORMAL] == 1


def test_segments_and_commands(tmp_path):
    run = a.analyze_run(write(tmp_path / "events.csv", [
        row("ALIGN", steering_scale=.5), row("ROTATING", steering_scale=.5),
        row("ROTATING"), row("REVERSING", reason="a"), row("REVERSING", reason="b"),
        row("REVERSING", reason="b"), row("WAITING_FOR_REPLAN", reason="forward_corridor_blocked"),
        row("WAITING_FOR_FEEDBACK"), row("REVERSING"),
        row("FINAL_APPROACH", steering_scale=.5, speed_limit_sources="steering_scale",
            cmd_linear_x=-.05, trajectory_id="2"),
        row("ARRIVED", trajectory_id="3"),
    ]))
    assert all(run[k] for k in a.EVENTS.values())
    assert run["trajectory_id_switches"] == 1
    assert run["steering_throttle_cmd_loss_s"] == pytest.approx(.075)
    assert run["bucket_s"][a.WHEEL] == pytest.approx(.4)
    assert run["nominal_rotation_s"] == pytest.approx(.1)
    assert sum(run["bucket_shares"].values()) == pytest.approx(1)
    segments = run["segments"]
    assert [s["event"] for s in segments] == [
        a.LIMITED, "REVERSING", "WAITING_FOR_REPLAN", "WAITING_FOR_FEEDBACK", "REVERSING"]
    assert segments[0]["prev_state"] is None
    assert segments[1] == dict(event="REVERSING", start_rel_s=pytest.approx(.3),
                               duration_s=pytest.approx(.3), prev_state="ROTATING", top_reason="b")


@pytest.mark.parametrize("zeros, expected", [(0, 1), (30, 1), (31, 0)])
def test_flips(tmp_path, zeros, expected):
    rates = [.08, .08] + [.079] * zeros + [-.08, -.08, .2, -.2, -.2]
    rows = [row(cmd_angular_z=v, trajectory_id=i % 2) for i, v in enumerate(rates)]
    run = a.analyze_run(write(tmp_path / "yaw.csv", rows + [row("ARRIVED")]))
    assert run["yaw_rate_sign_flips"] == expected
    assert run["trajectory_id_switches"] == len(rates) - 1


def test_cli(tmp_path):
    write(tmp_path / "a.csv", [row("REVERSING"), row("ARRIVED")])
    write(tmp_path / "b.csv", [row(), row(), row()])
    write(tmp_path / "ignored.csv", [row()])
    output, md = tmp_path / "report.json", tmp_path / "report.md"
    result = subprocess.run([str(Path(a.__file__).resolve()), "--input-dir", str(tmp_path),
                             "--glob", "a.csv", "--glob", "[ab].csv",
                             "--json-out", str(output), "--md-out", str(md)],
                            capture_output=True, text=True, check=True)
    report = json.loads(output.read_text())
    assert report["arrived"]["count"] == 1
    assert report["all"]["terminal_counts"] == {"MOVING": 1, "ARRIVED": 1}
    assert report["all"]["event_counts"]["has_reversing"] == 1
    assert report["arrived"]["focus"][0]["file"] == "a.csv"
    stats = report["all"]["buckets"][a.SAFETY]
    assert stats["pooled_share"] == pytest.approx(1 / 3)
    assert stats["mean_share"] == stats["median_share"] == .5
    assert md.read_text() == result.stdout
    for term in ("旧路径", "q_meas[4]", "实测位移", "候选路径", "上界代理"):
        assert term in result.stdout
