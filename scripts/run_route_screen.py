#!/usr/bin/env python3
"""Offline H1/H2 interventions. No ROS node, chassis commands or planner scoring."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "src/n01_sim_harness"
sys.path.insert(0, str(SIM))
from n01_sim_harness.map_builder import build_map
from n01_sim_harness.map_world import DynamicObstacle, MapWorld
from n01_live_navigation.hive2_kinematics import Hive2Geometry, forward, inverse

GEOMETRY = Hive2Geometry()
CONFIG = SIM / "scenarios/research_route_screen.json"


def step(q, rates, v, w, model, dt):
    """Rate-limited servo, drive projection at actual steering, signed FK."""
    command = (v, 0., w)
    target, _ = inverse(command, q, rates, GEOMETRY)
    tau, limit = model["tau_s"], model["rate_radps"]
    delta = (target - q) * (-math.expm1(-dt/tau) if tau else 1.)
    if limit is not None:
        delta = np.clip(delta, -limit*dt, limit*dt)
    # Instantaneous control has no finite-duration steering transient.
    current = q + delta
    qdot = delta/dt if tau or limit is not None else np.zeros(4)
    sample = q + delta/2 if tau or limit is not None else current
    _, drive = inverse(command, sample, qdot, GEOMETRY)
    twist, residual = forward(sample, qdot, drive, GEOMETRY)
    return current, qdot, twist, residual


def make_world(cfg, scene, folder):
    width = scene.get("half_width_m", 2.)
    offset = scene.get("offset_m", 0.)
    x = cfg["bypass_length_m"]/2
    boxes = [] if scene.get("straight") else [[x-.2, offset-.3, x+.2, offset+.3]]
    bounds = [-1., -width, cfg["exit_x_m"]+1., width]
    spec = dict(bounds_xy=bounds, rooms=[bounds], resolution_m=.05,
                ground_z_m=0., wall_height_m=2., boxes=boxes+scene.get("extra_boxes", []))
    path = Path(folder)/"screen.json"
    path.write_text(json.dumps(spec))
    files = build_map(path, folder)
    world = MapWorld(files.pgm, files.meta, ROOT/"config/n01_latest_footprint.json",
                     [DynamicObstacle.from_dict(a) for a in scene.get("actors", [])])
    # Symmetric bounding rectangle of the captured footprint, before margin.
    hx, hy = np.abs(world.footprint).max(axis=0)
    world.footprint = np.array([[-hx,-hy],[hx,-hy],[hx,hy],[-hx,hy]])
    # Keep metric solids for sub-cell clearance (grid resolution exceeds the margin).
    for x0, y0, x1, y1 in spec["boxes"]:
        world.obstacles.append(DynamicObstacle("temp_pallet", (x0+x1)/2, (y0+y1)/2,
                                               length_m=x1-x0, width_m=y1-y0))
    return world


def metric_clearance(world, x, y, yaw, t):
    """For this rectangular room only. Include exterior edges and all solids."""
    polygon = world.footprint_polygon(x, y, yaw)
    upper = world.origin + np.array([world.width, world.height])*world.resolution
    boundary = min(float((polygon-world.origin).min()), float((upper-polygon).min()))
    gap = boundary
    for obstacle in world.obstacles:
        if obstacle.present(t):
            _, distance = world._dynamic_surface_distances([x,y], polygon, obstacle, t)
            gap = min(gap, distance)
    return boundary, gap


def command(cfg, x, y, yaw, amplitude):
    """Identical feedforward + lateral/heading feedback on each prescribed route."""
    freq = 2*math.pi/cfg["bypass_length_m"]
    phase = min(2*math.pi, max(0., x*freq))
    ref = amplitude*(1-math.cos(phase))/2
    slope = amplitude*freq*math.sin(phase)/2
    curvature = amplitude*freq**2*math.cos(phase)/2/(1+slope**2)**1.5 if phase < 2*math.pi else 0.
    v = cfg["speed_mps"]
    w = v*curvature + 2.*(math.atan(slope)-yaw) + 1.8*(ref-y)
    return v, min(.6, max(-.6, w))


def rollout(world, cfg, scene, model, start, side, dt):
    a = start * cfg["initial_rad"]
    q = np.array([a,a,-a,-a])
    rates = np.zeros(4)
    amp = side*cfg["amplitude_m"] + scene.get("offset_m", 0.)
    x = y = yaw = travel = wheel = peak = 0.
    clearance = math.inf
    outcome = "timeout"
    for i in range(round(cfg["timeout_s"]/dt)+1):
        t = i*dt
        boundary, gap = metric_clearance(world, x,y,yaw,t)
        clearance = min(clearance, gap)
        if gap <= 0 or gap < cfg["margin_m"]:
            outcome = "boundary" if boundary <= 0 else ("contact" if gap <= 0 else "margin")
            break
        if x >= cfg["exit_x_m"]:
            outcome = "pass" if abs(y) <= .1 and abs(yaw) <= math.radians(5) else "exit_error"
            break
        if t >= cfg["timeout_s"]:
            break
        v,w = command(cfg, x,y,yaw,amp)
        prev = q
        q,rates,(vx,vy,omega),residual = step(q,rates,v,w,model,dt)
        wheel += float(np.abs(q-prev).sum())
        peak = max(peak,float(residual))
        mid = yaw + omega*dt/2
        x += (vx*math.cos(mid)-vy*math.sin(mid))*dt
        y += (vx*math.sin(mid)+vy*math.cos(mid))*dt
        yaw += omega*dt
        travel += math.hypot(vx,vy)*dt
    return dict(initial=start, side=side, status=outcome, elapsed_s=round(t,6),
                min_clearance_m=clearance, distance_m=travel, wheel_rad=wheel,
                last_pose=[x,y,yaw], max_fk_residual=peak)


def summarize(rows, eps):
    times = {(r["initial"],r["side"]):r["elapsed_s"] for r in rows if r["status"]=="pass"}
    def diff(a,b):
        return round(times[a]-times[b],6) if a in times and b in times else None
    if any(r["side"]==0 for r in rows):
        return dict(result="control", mirror_s=diff((1,0),(-1,0)))
    left, zero, right = (diff((i,1),(i,-1)) for i in (1,0,-1))
    if left is None or right is None:
        verdict = "ineligible"
    elif left < -eps and right > eps:
        verdict = "flip"
    elif left > eps and right < -eps:
        verdict = "reverse_flip"
    elif min(abs(left),abs(right)) <= eps:
        verdict = "tie"
    else:
        verdict = "same_best"
    return dict(result=verdict, D_s=[left,zero,right],
                H1_s=[diff((-1,1),(1,1)),diff((1,-1),(-1,-1))])


def run_group(job):
    cfg,scene,name,dt = job
    with TemporaryDirectory() as folder:
        world = make_world(cfg, scene, folder)
        sides = [0] if scene.get("straight") else [1,-1]
        rows = [rollout(world,cfg,scene,cfg["models"][name],start,side,dt)
                for start in [1,0,-1] for side in sides]
    return dict(scene=scene["id"],model=name,dt_s=dt,rows=rows,
                **summarize(rows,cfg["tie_s"]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text())
    jobs = [(cfg,s,m,cfg["dt_s"]) for s in cfg["scenes"] for m in cfg["models"]]
    jobs += [(cfg,s,"nominal",cfg["dt_s"]/2) for s in cfg["scenes"]]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(run_group,jobs))
    args.out.mkdir(parents=True,exist_ok=True)
    data = dict(config=cfg,geometry=vars(GEOMETRY),results=results)
    (args.out/"sim_route_screen.json").write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+"\n")
    for g in results:
        print(g["scene"],g["model"],g["dt_s"],g["result"],g.get("D_s"),g.get("H1_s"))

if __name__ == "__main__":
    main()
