"""Render offline simulation traces to PNG, a standalone replay, and optional MP4."""
from __future__ import annotations

import argparse
import base64
from dataclasses import dataclass
from io import BytesIO
import json
import math
from pathlib import Path
import shutil
import subprocess

import numpy as np
from PIL import Image, ImageDraw

from .map_world import DynamicObstacle, MapWorld

DEFAULT_PGM = Path("/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248.pgm")
DEFAULT_FOOTPRINT = Path("/home/demo/lyy/hivecore-navigation/config/n01_latest_footprint.json")
OBSTACLE_COLOR = "#aa4a21"


@dataclass
class CaseReplay:
    case_id: str
    result: str
    samples: list
    image: Image.Image
    extent: tuple
    footprint: list
    running_clearance: bool


def _read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _legacy_cases(scenario):
    # Offline replay also works without a ROS environment or a source checkout.
    if not isinstance(scenario, str) or Path(scenario).name != scenario:
        return {}
    for parent in Path(__file__).resolve().parents:
        for directory in (parent / "scenarios", parent / "share/n01_sim_harness/scenarios"):
            path = directory / f"{scenario}.json"
            if path.is_file():
                return {case["id"]: case for case in _read_json(path).get("cases", [])}
    return {}


def _load_samples(trace_path, specs):
    samples = []
    if not trace_path.is_file():
        return samples
    with trace_path.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.strip():
                continue
            raw = json.loads(line)
            obstacles = []
            for obstacle in raw.get("dynamic_obstacles", []):
                spec = dict(specs.get(obstacle["name"], {}), **obstacle)
                # Old traces store obstacle poses but omit their configured sizes.
                dimensions = DynamicObstacle.from_dict(dict(spec, x=0, y=0)).dimensions
                obstacles.append({
                    "name": obstacle["name"], "pose": obstacle["pose"], "size": dimensions,
                })
            samples.append({
                "t": raw["elapsed_s"], "pose": raw["pose"], "speed": raw.get("speed_mps", 0),
                "yaw_rate": raw.get("yaw_rate_radps", 0),
                "clearance": raw.get("clearance_m", raw.get("min_clearance_m")),
                "running_min": raw.get("min_clearance_m"), "instantaneous": "clearance_m" in raw,
                "obstacles": obstacles, "collisions": raw.get("collision_count", 0),
                "oob": raw.get("out_of_boundary_count", 0),
            })
    samples.sort(key=lambda sample: sample["t"])
    if samples:
        start = samples[0]["t"]
        for sample in samples:
            sample["t"] -= start
    return samples


def _crop(image, origin, resolution, samples, footprint):
    if not samples:
        return image.copy(), (origin[0], origin[0] + image.width * resolution,
                              origin[1], origin[1] + image.height * resolution)
    poses = np.asarray([sample["pose"][:2] for sample in samples]
                       + [obstacle["pose"][:2] for sample in samples for obstacle in sample["obstacles"]])
    radius = max(math.hypot(*point) for point in footprint)
    margin = max([1.6, radius + 1.0] + [
        math.hypot(*obstacle["size"]) / 2 + 0.5
        for sample in samples for obstacle in sample["obstacles"]
    ])
    pixels = (poses - origin) / resolution
    left, bottom = np.floor(pixels.min(axis=0) - margin / resolution).astype(int)
    right, top = np.ceil(pixels.max(axis=0) + margin / resolution).astype(int)
    # Extend beyond the raster with unknown cells if a trace left the map.
    crop = Image.new("L", (right - left, top - bottom), 205)
    x0, x1 = max(0, left), min(image.width, right)
    y0, y1 = max(0, bottom), min(image.height, top)
    if x0 < x1 and y0 < y1:
        crop.paste(image.crop((x0, image.height - y1, x1, image.height - y0)),
                   (x0 - left, top - y1))
    extent = (origin[0] + left * resolution, origin[0] + right * resolution,
              origin[1] + bottom * resolution, origin[1] + top * resolution)
    return crop, extent


def load_replays(report_dir):
    report_dir = Path(report_dir)
    report_path = report_dir / "report.json"
    if report_path.is_file():
        report = _read_json(report_path)
        cases = report["cases"]
    else:
        report = _read_json(report_dir / "endurance_report.json")
        cases = [leg for cycle in report["cycles"] for leg in cycle["legs"]]
    pgm = report_dir / report["map_pgm"] if report.get("map_pgm") else DEFAULT_PGM
    meta = report_dir / report["map_meta"] if report.get("map_meta") else pgm.with_suffix(".json")
    metadata = _read_json(meta)
    origin = np.asarray(metadata["origin"][:2])
    resolution = float(metadata["resolution_m"])
    with Image.open(pgm) as source:
        image = source.convert("L")
    footprint = report.get("footprint_vertices_base_link_m")
    if footprint is None:
        footprint = (MapWorld._load_footprint(DEFAULT_FOOTPRINT).tolist()
                     if DEFAULT_FOOTPRINT.is_file() else MapWorld.DEFAULT_FOOTPRINT.tolist())
    legacy = _legacy_cases(report.get("scenario"))
    for case in cases:
        case_id = case["id"]
        if not case_id or Path(case_id).name != case_id or case_id in (".", ".."):
            raise ValueError(f"invalid case ID: {case_id!r}")
        config = case.get("dynamic_obstacles", legacy.get(case_id, {}).get("dynamic_obstacles", []))
        specs = {item.get("name", ""): item for item in config}
        samples = _load_samples(report_dir / case_id / "world_state.jsonl", specs)
        crop, extent = _crop(image, origin, resolution, samples, footprint)
        yield CaseReplay(case_id, case.get("result", ""), samples, crop, extent, footprint,
                         bool(samples) and not any(sample["instantaneous"] for sample in samples))


def _polygon(pose, points):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def _box(length, width):
    return [(-length / 2, -width / 2), (length / 2, -width / 2),
            (length / 2, width / 2), (-length / 2, width / 2)]


def render_summary(replay, output):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.cm import ScalarMappable
    from matplotlib.collections import LineCollection
    from matplotlib.colors import Normalize
    from matplotlib.figure import Figure
    from matplotlib.patches import Polygon

    figure = Figure(figsize=(13.2, 6), layout="constrained")
    FigureCanvasAgg(figure)
    grid = figure.add_gridspec(3, 2, width_ratios=(1.22, 1))
    map_ax = figure.add_subplot(grid[:, 0])
    map_ax.imshow(replay.image, cmap="gray", vmin=0, vmax=255, extent=replay.extent,
                  origin="upper", interpolation="nearest")
    map_ax.set(xlabel="Map x (m)", ylabel="Map y (m)", title="Occupancy and trajectory")
    figure.suptitle(f"{replay.case_id} · {replay.result}".strip(" ·"), fontsize=14)
    samples = replay.samples
    if not samples:
        empty = figure.add_subplot(grid[:, 1])
        empty.axis("off")
        empty.text(0.5, 0.5, "No world-state samples recorded", ha="center", va="center")
        figure.savefig(output, dpi=220)
        return

    times = np.array([sample["t"] for sample in samples])
    xy = np.asarray([sample["pose"][:2] for sample in samples])
    speed = np.asarray([sample["speed"] for sample in samples])
    norm = Normalize(vmin=0, vmax=max(0.1, speed.max()))
    path = LineCollection(np.stack((xy[:-1], xy[1:]), axis=1), cmap="viridis", norm=norm,
                          linewidth=2.8, zorder=3)
    path.set_array((speed[1:] + speed[:-1]) / 2)
    map_ax.add_collection(path)
    map_ax.scatter(*xy[0], marker="o", s=26, c="#176e59", zorder=4, label="Start")
    map_ax.scatter(*xy[-1], marker="x", s=38, c="#15345c", zorder=4, label="Finish")
    figure.colorbar(ScalarMappable(norm=norm, cmap="viridis"), ax=map_ax, label="Speed (m/s)",
                    fraction=0.046, pad=0.025)
    obstacle_paths = {}
    for sample in samples:
        for obstacle in sample["obstacles"]:
            obstacle_paths.setdefault(obstacle["name"], []).append((*obstacle["pose"][:2], sample["t"]))
    for positions in obstacle_paths.values():
        coords = np.asarray(positions)
        # Break lines across intervals when an obstacle was inactive.
        parts = np.split(coords, np.flatnonzero(np.diff(coords[:, 2]) > 0.5) + 1)
        for part in parts:
            map_ax.plot(*part[:, :2].T, "--", color=OBSTACLE_COLOR, lw=1.4, zorder=2)
        map_ax.scatter(*coords[0, :2], color=OBSTACLE_COLOR, marker="s", s=14, zorder=2)
    if obstacle_paths:
        map_ax.plot([], [], "--s", color=OBSTACLE_COLOR, label="Obstacle trajectories")

    valid = [index for index, sample in enumerate(samples) if sample["clearance"] is not None]
    closest = min(valid, key=lambda index: samples[index]["clearance"]) if valid else None
    ghosts = set(np.searchsorted(times, np.linspace(0, times[-1], 5)))
    if closest is not None:
        ghosts.add(closest)
        clearance = samples[closest]["clearance"]
        map_ax.annotate(f"Min {clearance:.2f} m\n{times[closest]:.1f} s", xy[closest],
                        xytext=(10, 13), textcoords="offset points", fontsize=9, zorder=6,
                        arrowprops={"arrowstyle": "->", "color": "#8d311e"},
                        bbox={"boxstyle": "round,pad=0.3", "fc": "white", "ec": "#8d311e"})
    for index in sorted(ghosts):
        sample = samples[index]
        color = "#8d311e" if index == closest else "#155d87"
        map_ax.add_patch(Polygon(_polygon(sample["pose"], replay.footprint),
                                 facecolor="none", edgecolor=color, alpha=0.7, zorder=4))
    map_ax.legend(loc="best", fontsize=8)

    clearance_label = "Running min. (m)" if replay.running_clearance else "Clearance (m)"
    series = [(speed, "Speed (m/s)", "#176e59"),
              ([sample["yaw_rate"] for sample in samples], "Yaw rate (rad/s)", "#325a89"),
              ([sample["clearance"] for sample in samples], clearance_label, "#973d27")]
    shared = None
    for row, (values, label, color) in enumerate(series):
        axis = figure.add_subplot(grid[row, 1], sharex=shared)
        if shared is None:
            shared = axis
            axis.set_title("Motion and clearance")
        axis.plot(times, np.asarray(values, dtype=float), color=color, lw=1.45)
        axis.set(ylabel=label, xlim=(0, max(0.1, times[-1])))
        axis.grid(alpha=0.25)
        if closest is not None:
            axis.axvline(times[closest], ls=":", color="#8d311e")
        if row == 2:
            axis.set_xlabel("Elapsed time (s)")
        else:
            axis.tick_params(labelbottom=False)
    figure.savefig(output, dpi=220)


def _image_url(image):
    stream = BytesIO()
    image.save(stream, format="PNG")
    return "data:image/png;base64," + base64.b64encode(stream.getvalue()).decode("ascii")


def render_html(replays, output):
    payload = [{
        "id": replay.case_id, "result": replay.result, "samples": replay.samples,
        "map": _image_url(replay.image), "extent": replay.extent, "footprint": replay.footprint,
        "runningClearance": replay.running_clearance,
    } for replay in replays]
    # Escape HTML's script terminator even in arbitrary case or obstacle names.
    data = json.dumps(payload, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    output.write_text(HTML.replace("__REPLAY_DATA__", data), encoding="utf-8")


HTML = """<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>N-01 simulation replay</title>
<style>
  * { box-sizing: border-box; }
  body { margin: 0 auto; max-width: 1100px; padding: 24px; color: #192631; background: #f4f6f7;
         font: 16px system-ui, sans-serif; }
  h1 { margin: 0 0 16px; font-size: 1.6rem; }
  .controls { display: flex; flex-wrap: wrap; gap: 12px; align-items: center; margin-bottom: 12px; }
  select, button { font: inherit; padding: 5px 10px; }
  input { flex: 1; min-width: 140px; }
  canvas { display: block; width: 100%; height: auto; background: #dde3e7; border: 1px solid #a9b5bf; }
  #hud { margin-top: 12px; font-variant-numeric: tabular-nums; }
</style>
<h1>N-01 simulation replay</h1>
<div class="controls">
  <label>Case <select id="case"></select></label>
  <button id="play" type="button">Play</button>
  <input id="timeline" aria-label="Timeline" type="range" min="0" max="0" value="0" step="0.01">
  <label>Speed <select id="rate">
    <option value="0.5">0.5×</option><option value="1" selected>1×</option>
    <option value="2">2×</option><option value="4">4×</option>
  </select></label>
</div>
<canvas id="map" width="1056" height="620" aria-label="Robot and obstacle positions on the occupancy map"></canvas>
<div id="hud"></div>
<script id="replay-data" type="application/json">__REPLAY_DATA__</script>
<script>
"use strict";
const cases = JSON.parse(document.getElementById("replay-data").textContent);
const select = document.getElementById("case");
const button = document.getElementById("play");
const timeline = document.getElementById("timeline");
const rate = document.getElementById("rate");
const canvas = document.getElementById("map");
const hud = document.getElementById("hud");
const context = canvas.getContext("2d");
let active, background, time = 0, playing = false, lastTick;
for (const [index, item] of cases.entries()) {
  select.add(new Option(item.id + (item.result ? " · " + item.result : ""), index));
}

function setPlaying(value) {
  playing = value;
  button.textContent = value ? "Pause" : "Play";
  lastTick = undefined;
}
function chooseCase() {
  setPlaying(false);
  active = cases[Number(select.value)];
  time = 0;
  timeline.max = active?.samples.at(-1)?.t ?? 0;
  timeline.disabled = button.disabled = Number(timeline.max) === 0;
  if (active) {
    background = new Image();
    background.onload = draw;
    background.src = active.map;
  }
  draw();
}
function indexAt(samples, timestamp) {
  let lo = 0, hi = samples.length;
  while (lo + 1 < hi) {
    const mid = Math.floor((lo + hi) / 2);
    if (samples[mid].t <= timestamp) lo = mid;
    else hi = mid;
  }
  return lo;
}
function interpolate(a, b, f) {
  const delta = b[2] - a[2];
  return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f,
          a[2] + Math.atan2(Math.sin(delta), Math.cos(delta)) * f];
}
function draw() {
  timeline.value = time;
  context.clearRect(0, 0, canvas.width, canvas.height);
  if (!active) { hud.textContent = "No cases in this report"; return; }
  const [xmin, xmax, ymin, ymax] = active.extent;
  const scale = Math.min((canvas.width - 28) / (xmax - xmin), (canvas.height - 28) / (ymax - ymin));
  const width = (xmax - xmin) * scale, height = (ymax - ymin) * scale;
  const left = (canvas.width - width) / 2, top = (canvas.height - height) / 2;
  const project = (x, y) => [left + (x - xmin) * scale, top + (ymax - y) * scale];
  context.imageSmoothingEnabled = false;
  if (background.complete && background.naturalWidth) context.drawImage(background, left, top, width, height);
  if (!active.samples.length) { hud.textContent = "No world-state samples recorded"; return; }

  const index = indexAt(active.samples, time);
  const sample = active.samples[index], next = active.samples[index + 1] ?? sample;
  const fraction = next.t > sample.t ? (time - sample.t) / (next.t - sample.t) : 0;
  const pose = interpolate(sample.pose, next.pose, fraction);
  context.beginPath();
  context.moveTo(...project(...active.samples[0].pose));
  for (let i = 1; i <= index; i++) context.lineTo(...project(...active.samples[i].pose));
  context.lineTo(...project(...pose));
  context.lineWidth = 2;
  context.strokeStyle = "#177191";
  context.stroke();
  function polygon(pose, vertices, stroke, fill) {
    const c = Math.cos(pose[2]), s = Math.sin(pose[2]);
    context.beginPath();
    for (const [i, [x, y]] of vertices.entries()) {
      const point = project(pose[0] + c*x - s*y, pose[1] + s*x + c*y);
      if (i === 0) context.moveTo(...point); else context.lineTo(...point);
    }
    context.closePath();
    context.lineWidth = 2;
    context.strokeStyle = stroke;
    context.fillStyle = fill;
    context.fill();
    context.stroke();
  }
  for (const obstacle of sample.obstacles) {
    const [l, w] = obstacle.size.map(value => value / 2);
    const upcoming = next.obstacles.find(item => item.name === obstacle.name);
    const position = upcoming ? interpolate(obstacle.pose, upcoming.pose, fraction) : obstacle.pose;
    polygon(position, [[-l,-w],[l,-w],[l,w],[-l,w]], "#9d391b", "#df743b80");
  }
  polygon(pose, active.footprint, "#003f67", "#269edbb0");
  const minimum = sample.running_min ?? sample.clearance;
  const clearance = minimum == null ? "—" : minimum.toFixed(2) + " m";
  hud.textContent = `${time.toFixed(2)} s / ${Number(timeline.max).toFixed(2)} s · `
    + `Speed ${sample.speed.toFixed(2)} m/s · Yaw rate ${sample.yaw_rate.toFixed(2)} rad/s · `
    + `Min clearance ${clearance} · Collisions ${sample.collisions} · Outside-map ticks ${sample.oob}`;
}
function tick(now) {
  if (playing) {
    if (lastTick !== undefined) time += (now - lastTick) / 1000 * Number(rate.value);
    lastTick = now;
    if (time >= Number(timeline.max)) {
      time = Number(timeline.max);
      setPlaying(false);
    }
    draw();
  }
  requestAnimationFrame(tick);
}
select.addEventListener("change", chooseCase);
timeline.addEventListener("input", () => { time = Number(timeline.value); draw(); });
button.addEventListener("click", () => {
  if (!playing && time >= Number(timeline.max)) time = 0;
  setPlaying(!playing);
  draw();
});
chooseCase();
requestAnimationFrame(tick);
</script>
</html>
"""


def render_mp4(replay, output, ffmpeg, fps=15):
    if not replay.samples:
        return
    width, height = 960, 600
    xmin, xmax, ymin, ymax = replay.extent
    scale = min((width - 30) / (xmax - xmin), (height - 66) / (ymax - ymin))
    map_width = round((xmax - xmin) * scale)
    map_height = round((ymax - ymin) * scale)
    left, top = (width - map_width) // 2, (height - 38 - map_height) // 2
    background = Image.new("RGB", (width, height), "#e0e6eb")
    background.paste(replay.image.resize((map_width, map_height), Image.Resampling.NEAREST), (left, top))

    def project(point):
        x, y = point[:2]
        return left + (x - xmin) * scale, top + (ymax - y) * scale

    samples = replay.samples
    times = np.array([sample["t"] for sample in samples])
    indices = np.searchsorted(times, np.arange(math.ceil(times[-1] * fps) + 1) / fps,
                              side="right") - 1
    path = [project(sample["pose"]) for sample in samples]
    command = [ffmpeg, "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo",
               "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", str(fps), "-i", "pipe:0",
               "-an", "-c:v", "libx264", "-preset", "veryfast", "-pix_fmt", "yuv420p",
               "-threads", "2", "-movflags", "+faststart", str(output)]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        try:
            for index in indices:
                frame = background.copy()
                draw = ImageDraw.Draw(frame)
                sample = samples[index]
                draw.line(path[:index + 1], fill="#167191", width=2)
                for obstacle in sample["obstacles"]:
                    polygon = _polygon(obstacle["pose"], _box(*obstacle["size"]))
                    draw.polygon(list(map(project, polygon)), fill="#df743b", outline="#8b331a")
                footprint = _polygon(sample["pose"], replay.footprint)
                draw.polygon(list(map(project, footprint)), fill="#269edb", outline="#003f67")
                clearance = sample["running_min"]
                minimum = f"{clearance:.2f} m" if clearance is not None else "unavailable"
                draw.text((15, height - 24), f"{replay.case_id}  |  {sample['t']:.2f} s  |  "
                          f"Speed {sample['speed']:.2f} m/s  |  Yaw rate {sample['yaw_rate']:.2f} rad/s  |  "
                          f"Min clearance {minimum}", fill="#192631")
                encoder.stdin.write(frame.tobytes())
        except BrokenPipeError:
            pass
        finally:
            if encoder.stdin and not encoder.stdin.closed:
                encoder.stdin.close()
        if encoder.wait() or not output.exists() or output.stat().st_size < 256:
            raise RuntimeError(f"ffmpeg could not encode {output.name}")


def render_report(report_dir, output_dir=None, mp4=False):
    report_dir = Path(report_dir).resolve()
    output_dir = Path(output_dir).resolve() if output_dir else report_dir / "viz"
    ffmpeg = shutil.which("ffmpeg") if mp4 else None
    if mp4 and ffmpeg is None:
        raise RuntimeError("--mp4 requires ffmpeg on PATH")
    replays = list(load_replays(report_dir))
    output_dir.mkdir(parents=True, exist_ok=True)
    for replay in replays:
        render_summary(replay, output_dir / f"{replay.case_id}_summary.png")
        if ffmpeg:
            render_mp4(replay, output_dir / f"{replay.case_id}_replay.mp4", ffmpeg)
    render_html(replays, output_dir / "replay.html")
    return output_dir


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report_dir", type=Path)
    parser.add_argument("--output-dir", type=Path, help="Defaults to REPORT_DIR/viz")
    parser.add_argument("--mp4", action="store_true")
    args = parser.parse_args(argv)
    try:
        output = render_report(args.report_dir, args.output_dir, args.mp4)
    except (OSError, RuntimeError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    print(output / "replay.html")
    return 0
