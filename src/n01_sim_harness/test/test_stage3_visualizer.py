import json
from pathlib import Path
import re
import shutil
import subprocess

from PIL import Image
import pytest

from n01_sim_harness.map_builder import build_map
from n01_sim_harness.visualizer import load_replays, render_mp4, render_report

STAGE2_REPORT = Path("/home/demo/lyy/n01_runtime/sim_reports/stage2_contract_tc01_tc08_20261207_155838")
pytestmark = pytest.mark.filterwarnings("error:Glyph .* missing from")


def payload(path):
    html = path.read_text(encoding="utf-8")
    raw = re.search(r'<script id="replay-data" type="application/json">(.*?)</script>', html)
    assert raw
    assert "<script src=" not in html
    for control in ('id="case"', 'id="play"', 'id="timeline"', 'value="0.5"', 'value="4"'):
        assert control in html
    for label in (
        '<html lang="zh-CN">', '<title>N-01 仿真 2D 交互回放</title>',
        '<h1>N-01 仿真 2D 交互回放</h1>', '<label>用例 ', '<label>倍速 ',
        '>播放</button>', '"暂停"', '时间 ', '线速度 ', '角速度 ', '最小净空 ', '碰撞 ', '越界 ',
    ):
        assert label in html
    return json.loads(raw.group(1))


def assert_mp4(path):
    assert path.stat().st_size > 1000
    probe = subprocess.run([
        "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
        "stream=codec_name,pix_fmt", "-of", "json", str(path),
    ], check=True, capture_output=True, text=True)
    assert json.loads(probe.stdout)["streams"] == [{"codec_name": "h264", "pix_fmt": "yuv420p"}]


@pytest.fixture
def synthetic_report(tmp_path):
    spec = tmp_path / "spec.json"
    spec.write_text(json.dumps({
        "resolution_m": 0.05, "bounds_xy": [0, 0, 10, 10],
        "rooms": [[0.3, 0.3, 9.7, 9.7]], "racks": [[6, 6, 7, 7]],
        "ground_z_m": -0.9, "wall_height_m": 2,
    }))
    bundle = build_map(spec, tmp_path / "map")
    case = tmp_path / "synthetic"
    case.mkdir()
    (tmp_path / "report.json").write_text(json.dumps({
        "map_pgm": str(bundle.pgm.relative_to(tmp_path)), "map_meta": str(bundle.meta),
        "cases": [{"id": case.name, "result": "ARRIVED"}],
        "footprint_vertices_base_link_m": [[-0.4, -0.3], [0.4, -0.3], [0.4, 0.3], [-0.4, 0.3]],
    }))
    with (case / "world_state.jsonl").open("w") as trace:
        for step in range(11):
            trace.write(json.dumps({
                "elapsed_s": 5 + step / 10, "pose": [4 + step / 10, 5, 0.1 * step],
                "speed_mps": 0.2 + 0.02 * step, "yaw_rate_radps": 0.1,
                "min_clearance_m": min(1.8, 2.4 - 0.1 * step),
                "clearance_m": 2.4 - 0.1 * step,
                "dynamic_obstacles": [{"name": "test</script>", "kind": "agv",
                                       "pose": [6.2, 3 + step / 10, 1.57],
                                       "length_m": 0.9, "width_m": 0.5}],
            }) + "\n")
    return tmp_path


def test_synthetic_png_html_and_mp4(synthetic_report):
    output = render_report(synthetic_report, mp4=True)
    assert output == synthetic_report / "viz"
    with Image.open(output / "synthetic_summary.png") as png:
        assert png.size[0] > 2500
        assert png.info["dpi"][0] == pytest.approx(220, abs=0.1)
    cases = payload(output / "replay.html")
    assert len(cases) == 1
    case = cases[0]
    assert case["id"] == "synthetic"
    assert case["result"] == "ARRIVED"
    assert case["resultLabel"] == "已到达 (ARRIVED)"
    assert case["map"].startswith("data:image/png;base64,")
    assert case["samples"][0]["t"] == 0
    assert case["samples"][-1]["t"] == pytest.approx(1.0)
    assert case["samples"][-1]["clearance"] == pytest.approx(1.4)
    assert case["samples"][0]["obstacles"][0]["size"] == [0.9, 0.5]
    assert case["footprint"][0] == [-0.4, -0.3]
    assert not case["runningClearance"]
    assert_mp4(output / "synthetic_replay.mp4")


def test_render_stage2_report_with_legacy_fallback(tmp_path):
    assert STAGE2_REPORT.is_dir(), f"Missing Stage 2 integration fixture {STAGE2_REPORT}"
    output = render_report(STAGE2_REPORT, tmp_path / "viz")
    cases = {case["id"]: case for case in payload(output / "replay.html")}
    assert len(cases) == len(list(output.glob("*_summary.png"))) == 8
    assert len(cases["TC-06b"]["footprint"]) > 4
    assert cases["TC-06b"]["runningClearance"]
    blocker = next(obstacle for sample in cases["TC-06b"]["samples"] for obstacle in sample["obstacles"])
    assert blocker["size"] == [6.8, 0.8]
    # Exercise the real legacy trace through ffmpeg with an abbreviated frame rate.
    replay = next(item for item in load_replays(STAGE2_REPORT) if item.case_id == "TC-03")
    video = output / "TC-03_replay.mp4"
    render_mp4(replay, video, shutil.which("ffmpeg"), fps=4)
    assert_mp4(video)


def test_trace_without_samples_still_has_summary_and_replay(synthetic_report):
    (synthetic_report / "synthetic/world_state.jsonl").unlink()
    output = render_report(synthetic_report)
    assert (output / "synthetic_summary.png").is_file()
    assert payload(output / "replay.html")[0]["samples"] == []


def test_missing_explicit_map_is_not_replaced(synthetic_report):
    report_file = synthetic_report / "report.json"
    report = json.loads(report_file.read_text())
    report["map_meta"] = "missing.json"
    report_file.write_text(json.dumps(report))
    with pytest.raises(FileNotFoundError):
        list(load_replays(synthetic_report))
