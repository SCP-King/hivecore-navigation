#!/usr/bin/env python3
"""Estimate steering dynamics and compare paired H1 runs."""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
from statistics import mean, median, stdev

WHEELS = ("fl", "fr", "rl", "rr")
METRICS = ("active_s", "travel_m", "wheel_travel_rad", "bilateral_decision_ticks",
           "side_switches", "optional_switches", "necessary_switches")


def load_run(path):
    with path.open(encoding="utf-8") as stream:
        meta = json.loads(next(stream, "{}"))
        if meta.get("record_type") != "meta":
            raise ValueError(f"{path}: missing metadata")
        frames = []
        for i, line in enumerate(stream, 2):
            row = json.loads(line)
            if row.get("record_type") != "frame":
                raise ValueError(f"{path}:{i}: expected frame")
            frame = row["data"]
            if frames and frame["monotonic_s"] < frames[-1]["monotonic_s"]:
                raise ValueError(f"{path}:{i}: clock moved backwards")
            frames.append(frame)
    return meta, frames


def episodes(frames, j, path, rates):
    previous = None
    current = None
    for f in frames:
        w = f["wheels"]
        t = f["monotonic_s"]
        if not w["target_valid"]:
            previous = None
            current = None
            continue
        q = w["q_meas"][j]
        rate = abs(w["qd_meas"][j])
        if rate == 0 and previous and t > previous[0]:
            rate = abs(q - previous[1]) / (t - previous[0])
        previous = (t, q)
        error = abs(w["q_target"][j] - q)
        if current is None:
            if error < .12:
                continue
            start = q
            current = dict(path=str(path), wheel=WHEELS[j], onset_s=t, delta_rad=error,
                           t_dead_s=None, settled=False)
            yield current
        elapsed = t - current["onset_s"]
        current["duration_s"] = elapsed
        if current["t_dead_s"] is None and (rate >= .05 or abs(q - start) >= .015):
            current["t_dead_s"] = elapsed
        if current["t_dead_s"] is not None and error >= .08 and rate > 0:
            rates.append(rate)
        if error <= .05:
            current["settled"] = True
            current = None


def summarize(events, rates):
    rates = sorted(rates)
    p90 = None
    if rates:
        index = .9 * (len(rates) - 1)
        low = int(index)
        p90 = rates[low] + (index - low) * (rates[math.ceil(index)] - rates[low])
    dead = [e["t_dead_s"] for e in events if e["t_dead_s"] is not None]
    settled = [e for e in events if e["settled"]]
    return dict(episodes=len(events), unsettled=len(events)-len(settled),
                omega_median_rad_s=median(rates) if rates else None,
                omega_p90_rad_s=p90, omega_max_rad_s=max(rates, default=None),
                median_t_dead_s=median(dead) if dead else None,
                median_settle_s=median(e["duration_s"] for e in settled) if settled else None,
                median_ideal_s=median(e["delta_rad"] / p90 for e in settled)
                if settled and p90 else None)


def audit(path, meta, frames):
    result = dict.fromkeys(METRICS, 0)
    result.update(path=str(path), meta=meta, terminal_state="EMPTY")
    if not frames:
        return result
    result["terminal_state"] = frames[-1]["state"]
    end = len(frames)-1
    while end and frames[end]["state"] == frames[end-1]["state"] == "ARRIVED":
        end -= 1
    result["active_s"] = frames[end]["monotonic_s"] - frames[0]["monotonic_s"]
    result["travel_m"] = frames[-1]["pose"]["travel_m"] - frames[0]["pose"]["travel_m"]
    previous = frames[0]["wheels"]["q_meas"]
    for frame in frames:
        q = frame["wheels"]["q_meas"]
        result["wheel_travel_rad"] += sum(abs(x-y) for x, y in zip(previous, q))
        previous = q
        lattice = frame["lattice"]
        if (lattice["evaluated"] and lattice["best_left"]["valid"]
                and lattice["best_right"]["valid"]):
            result["bilateral_decision_ticks"] += 1
        before, after = lattice["committed_side_before"], lattice["committed_side_after"]
        if before and after and before != after:
            result["side_switches"] += 1
            key = "optional_switches" if lattice["committed_side_feasible"] else "necessary_switches"
            result[key] += 1
    return result


# Two-sided 95% Student t critical values for df 1..30.
T95 = (None, 12.7062, 4.3027, 3.1824, 2.7764, 2.5706, 2.4469, 2.3646, 2.306,
       2.2622, 2.2281, 2.201, 2.1788, 2.1604, 2.1448, 2.1314, 2.1199, 2.1098,
       2.1009, 2.093, 2.086, 2.0796, 2.0739, 2.0687, 2.0639, 2.0595, 2.0555,
       2.0518, 2.0484, 2.0452, 2.0423)


def paired(runs, a, b):
    if a == b:
        raise ValueError("pair conditions must differ")
    groups = defaultdict(lambda: {a: [], b: []})
    excluded, pairs = [], []
    for run in runs:
        meta = run["meta"]
        key, condition = meta.get("pair_id"), meta.get("condition")
        if not key or condition not in (a, b):
            excluded.append(dict(path=run["path"], reason="缺少配对编号或条件不匹配",
                                 state=run["terminal_state"]))
        else:
            groups[key][condition].append(run)
    for key, group in groups.items():
        members = group[a] + group[b]
        if any(len(side) != 1 for side in group.values()) or any(
                r["terminal_state"] != "ARRIVED" for r in members):
            excluded.append(dict(pair_id=key, reason="缺失、重复或未到达",
                                 runs={c: [(r["path"], r["terminal_state"]) for r in side]
                                       for c, side in group.items()}))
            continue
        ta, tb = group[a][0]["active_s"], group[b][0]["active_s"]
        pairs.append(dict(pair_id=key, t_a_s=ta, t_b_s=tb, delta_t_s=tb-ta))
    d = [p["delta_t_s"] for p in pairs]
    n = len(d)
    ci = None
    verdict = "有效配对不足，无法判断 H1"
    if n >= 2:
        critical = T95[n-1] if n <= 31 else 1.96
        margin = critical * stdev(d) / math.sqrt(n)
        ci = [mean(d)-margin, mean(d)+margin]
        verdict = ("支持 H1，B 耗时更长" if ci[0] > 0 else
                   "结果与 H1 相反，B 耗时更短" if ci[1] < 0 else "区间包含零，证据不足")
    return dict(pair_a=a, pair_b=b, pairs=pairs, excluded=excluded, n=n,
                positive=sum(x > 0 for x in d), mean_s=mean(d) if d else None,
                median_s=median(d) if d else None, ci95_s=ci, verdict=verdict)


def analyze(paths, pair_a="same_side", pair_b="opposite_side"):
    runs, events = [], []
    rates = {wheel: [] for wheel in WHEELS}
    duration = weighted = weight = 0
    for path in paths:
        meta, frames = load_run(path)
        runs.append(audit(path, meta, frames))
        for j, wheel in enumerate(WHEELS):
            events.extend(episodes(frames, j, path, rates[wheel]))
        for f, next_f in zip(frames, frames[1:]):
            cmd = f["command"]
            if cmd["prealign_taper_active"]:
                dt = next_f["monotonic_s"] - f["monotonic_s"]
                duration += dt
                if cmd["v_before_scale"]:
                    weighted += dt * abs(f["pose"]["measured_v"] / cmd["v_before_scale"])
                    weight += dt
    calibration = {w: summarize([e for e in events if e["wheel"] == w], rates[w])
                   for w in WHEELS}
    calibration["pooled"] = summarize(events, [x for values in rates.values() for x in values])
    calibration["prealign"] = dict(duration_s=duration,
                                   mean_measured_v_ratio=weighted/weight if weight else None)
    for event in events:
        omega = calibration[event["wheel"]]["omega_p90_rad_s"]
        event["ideal_s"] = event["delta_rad"]/omega if omega else None
    totals = {k: sum(r[k] for r in runs) for k in METRICS}
    totals["terminal_states"] = Counter(r["terminal_state"] for r in runs)
    return dict(calibration=calibration, episodes=events, runs=runs, aggregate=totals,
                h1=paired(runs, pair_a, pair_b))


def markdown(report):
    h = report["h1"]
    def fmt(x):
        return "—" if x is None else f"{x:.4g}"

    ci = " 至 ".join(map(fmt, h["ci95_s"])) if h["ci95_s"] else "—"
    lines = ["# H1 四轮转向实验", "", f"**{h['verdict']}**", "",
             f"A 为 {h['pair_a']}，B 为 {h['pair_b']}。仅统计双方均 ARRIVED 的唯一配对。",
             f"Δt = B − A，{h['n']} 对中 {h['positive']} 对为正。"
             f"均值 {fmt(h['mean_s'])} s，中位数 {fmt(h['median_s'])} s，"
             f"均值的 95% 置信区间为 {ci} s。", "",
             "|配对|A (s)|B (s)|Δt (s)|", "|---|---:|---:|---:|"]
    for p in h["pairs"]:
        lines.append(f"|{p['pair_id']}|{fmt(p['t_a_s'])}|{fmt(p['t_b_s'])}|{fmt(p['delta_t_s'])}|")
    lines.extend(["", "## 未纳入配对的记录", ""])
    lines.extend("- " + json.dumps(e, ensure_ascii=False) for e in h["excluded"])
    if not h["excluded"]:
        lines.append("无")
    lines.extend(["", "## 转向标定", "", "角速度单位为 rad/s，时间单位为 s。仅已稳定事件计入稳定时间与理想时间中位数。",
                  "", "|轮位|事件|未稳定|Ω 中位数|Ω P90|Ω 最大值|延迟中位数|稳定中位数|理想中位数|",
                  "|---|---|---|---|---|---|---|---|---|"])
    for wheel in (*WHEELS, "pooled"):
        stats = report["calibration"][wheel]
        lines.append("|" + wheel + "|" + "|".join(map(fmt, stats.values())) + "|")
    taper = report["calibration"]["prealign"]
    lines.extend(["", f"预对齐减速共 {fmt(taper['duration_s'])} s，"
                  f"|实测速度 / 缩放前速度| 的时间加权均值为 {fmt(taper['mean_measured_v_ratio'])}，跳过零分母。",
                  "", "## 双侧决策与换侧", "",
                  "|文件|终态|活动时间 (s)|行程 (m)|转向总量 (rad)|双侧决策|换侧|可选|必要|",
                  "|---|---|---|---|---|---|---|---|---|"])
    for r in report["runs"] + [report["aggregate"]]:
        state = r.get("terminal_state", r.get("terminal_states"))
        lines.append(f"|{r.get('path', '合计')}|{state}|" + "|".join(fmt(r[k]) for k in METRICS) + "|")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, action="append", default=[])
    parser.add_argument("--input-dir", type=Path)
    parser.add_argument("--glob", default="*.jsonl")
    parser.add_argument("--pair-a", default="same_side")
    parser.add_argument("--pair-b", default="opposite_side")
    parser.add_argument("--json-out", type=Path)
    parser.add_argument("--md-out", type=Path)
    args = parser.parse_args()
    paths = args.input
    if args.input_dir:
        paths.extend(sorted(args.input_dir.glob(args.glob)))
    if not paths:
        parser.error("no input files")
    report = analyze(dict.fromkeys(p.resolve() for p in paths), args.pair_a, args.pair_b)
    if args.json_out:
        args.json_out.write_text(json.dumps(report, ensure_ascii=False, indent=2,
                                            allow_nan=False) + "\n", encoding="utf-8")
    if args.md_out:
        args.md_out.write_text(markdown(report), encoding="utf-8")
    else:
        print(markdown(report))


if __name__ == "__main__":
    main()
