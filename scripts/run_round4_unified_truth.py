#!/usr/bin/env python3
"""Run E0 in domain 216 and summarize finalized SQLite ROS bags."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sqlite3

import numpy as np
import pandas as pd

import run_research_stack as stack

OUTPUT = Path.home() / 'lyy/n01_runtime/research/round4_unified'
DOCS = stack.ROOT / 'docs/research'
WORLD = '/sim/world_state'
PLAN = '/n01/navigation/trajectory'
DECISION = '/n01/research/decision_telemetry'
ORDER = 'straight narrow chicane symmetric pop pop_repeat deadend seal_early cross oncoming'.split()


def matrix(slow=True):
    base = {case['id']: (case, boxes) for case, boxes in stack.cases()}
    if slow:
        base['pop_slow_steer'] = (dict(base['pop'][0], id='pop_slow_steer',
                                      omega_max=.80, steering_tau_s=.25), [])
    for key in ORDER + (['pop_slow_steer'] if slow else []):
        case, boxes = base[key]
        yield dict(case, footprint_mode='urdf_exact'), boxes


def messages(folder):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from contextlib import closing
    for path in sorted((folder/'bag').glob('*.db3'), key=lambda p: p.stat().st_mtime):
        with closing(sqlite3.connect(path.as_uri()+'?mode=ro', uri=True)) as db:
            types = {name: get_message(t) for name, t in db.execute('SELECT name,type FROM topics')
                     if name in (WORLD, PLAN, DECISION)}
            query = """SELECT timestamp,name,data FROM messages JOIN topics ON topics.id=topic_id
                       WHERE name IN (?,?,?) ORDER BY timestamp"""
            for ns, topic, data in db.execute(query, (WORLD, PLAN, DECISION)):
                msg = deserialize_message(data, types[topic])
                yield ns, topic, msg if topic == PLAN else json.loads(msg.data)


def analyze(folder):
    result = json.loads((folder/'result.json').read_text())
    row = {k: result.get(k) for k in ('id', 'result', 'min_clearance_m',
           'min_dynamic_clearance_m', 'goal_duration_s', 'result_reason', 'bag_rc')}
    row['failure_category'] = ('PASS' if result['passed'] else
                               'CHECK_FAILED' if result['result'] == result['expected_result']
                               else result['result'])
    row['failures'] = ' / '.join(result['failures'])
    worlds, packets, decisions = [], [], []
    for ns, topic, msg in messages(folder):
        if topic == WORLD:
            worlds.append((ns, msg))
        elif topic == PLAN and len(msg.footprint) >= 3:
            stamp = msg.obstacles.header.stamp
            packets.append((ns, max(abs(p.y) for p in msg.footprint),
                            stamp.sec * 10**9 + stamp.nanosec))
        elif topic == DECISION:
            decisions.append((ns, msg))
    exact = bool(worlds) and all(w.get('gt_footprint_mode') == 'urdf_exact'
                                 and w.get('gt_half_width_m') is not None for _, w in worlds)
    widths = [w['gt_half_width_m'] for _, w in worlds] if exact else []
    plans = [v for _, v, _ in packets]
    # Both envelopes should be invariant for this fixed leg stance. Bound all pairs.
    mismatch = (100 * max(abs(max(widths)-min(plans)), abs(max(plans)-min(widths)))
                if widths and plans else np.nan)
    sides = [d['lattice']['committed_side_after'] for _, d in decisions
             if d['lattice']['evaluated'] and d['lattice']['committed_side_after']]
    angles = [d['wheels']['q_meas'] for _, d in decisions]
    row.update(gt_footprint_mode='urdf_exact' if exact else 'unverified',
               gt_half_width_m=max(widths, default=np.nan),
               packet_half_width_m=max(plans, default=np.nan), footprint_mismatch_cm=mismatch,
               active_side_flips=int(np.sum(np.abs(np.diff(sides)) == 2)) if angles else np.nan,
               wheel_travel_rad=np.abs(np.diff(angles, axis=0)).sum() if len(angles)>1 else np.nan,
               cmd_v_at_min_clear=np.nan, snapshot_age_s=np.nan, trigger_to_min_s=np.nan,
               world_frames=len(worlds), decision_frames=len(angles), packet_frames=len(plans))
    samples = [(ns,w) for ns,w in worlds if w.get('clearance_m') is not None]
    if samples:
        ns, mark = min(samples, key=lambda pair: pair[1]['clearance_m'])
        row['sample_min_m'] = mark['clearance_m']
        row['cmd_v_at_min_clear'] = next((d['command']['v'] for t,d in reversed(decisions)
                                          if t <= ns), np.nan)
        stamp = next((s for t,_,s in reversed(packets) if t <= ns), 0)
        if 0 < stamp <= ns:
            row['snapshot_age_s'] = (ns-stamp)*1e-9
        triggers = result.get('obstacle_triggers_s', {})
        if triggers:
            row['trigger_to_min_s'] = mark['elapsed_s'] - min(triggers.values())
    return row


def figure(df, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Noto Sans CJK JP', 'axes.unicode_minus':False})
    fig, axes = plt.subplots(2, 2, figsize=(15, 10), layout='constrained')
    a,b,c,d = axes.flat
    y = np.arange(len(df))
    for ax in (a,b):
        ax.set_yticks(y, df.id)
        ax.invert_yaxis()
    a.scatter(df.gt_half_width_m*100, y, s=90, facecolors='none', edgecolors='#007f80', label='仿真')
    a.scatter(df.packet_half_width_m*100, y, marker='+', color='#da562e', label='规划包')
    a.axvline(34.25, ls=':', color='grey', label='旧 JSON')
    a.set(title='碰撞半宽（厘米）')
    a.legend(loc='upper center', ncol=3, bbox_to_anchor=(.5,0))
    colors = np.where(df.failure_category=='PASS', '#17867b', '#cb4d35')
    bars = b.barh(y, df.min_clearance_m, color=colors)
    b.bar_label(bars, labels=df.result, padding=4)
    b.set_xlim(0, max(.1, df.min_clearance_m.fillna(0).max())*1.55)
    b.set(title='最小净距（米）与结果 · 绿色通过，红色未通过')
    for key in ('pop','pop_repeat','deadend','seal_early','pop_slow_steer'):
        sub = df[df.id==key]
        if sub.empty:
            continue
        r = sub.iloc[0]
        line, = c.plot([], [], label=key)
        c.scatter(r.trigger_to_min_s, r.cmd_v_at_min_clear, color=line.get_color(),
                  marker='X' if r.result=='COLLISION' else 'o', s=95)
    c.legend(fontsize=9)
    c.set(title='突发障碍 · 叉号表示碰撞，圆点表示最近接近',
          xlabel='从触发到最小净距（秒）', ylabel='当时指令速度（米/秒）')
    d.barh(y, df.wheel_travel_rad, color=colors)
    d.set_yticks(y, df.id)
    d.invert_yaxis()
    d.set_xlabel('四轮累计转向行程（弧度）')
    top = d.twiny()
    top.scatter(df.active_side_flips, y, marker='D', color='#212946')
    top.set_xlabel('有效换侧次数（菱形）')
    for ax in axes.flat:
        ax.grid(axis='x', alpha=.18)
        ax.set_axisbelow(True)
    fig.suptitle('第四轮   |   E0 全栈压力测试', fontsize=18)
    fig.savefig(path, dpi=160)
    plt.close(fig)


def report(folder, keys, docs=DOCS):
    df = pd.DataFrame([analyze(folder/key) for key in keys])
    df['min_clearance_m'] = pd.to_numeric(df.min_clearance_m)
    docs.mkdir(parents=True, exist_ok=True)
    df.to_csv(docs/'round4_unified_truth.csv', index=False)
    gap = df.footprint_mismatch_cm
    aligned = (gap < .01).sum()
    worst = f'{gap.max():.4f} 厘米' if gap.notna().any() else '无数据'
    counts = '，'.join(f'{k} {v} 例' for k,v in df.failure_category.value_counts().items())
    lines = ['# 第四轮 E0 全栈压力测试', '', f'批次 `{folder.name}`，域 216，预热 4 秒。{counts}。',
             '', '## 碰撞口径', '',
             f'{aligned}/{len(df)} 例半宽差小于 0.01 厘米，可核验样本最大差为 {worst}。'
             '旧 JSON 与在线模型相差约 5.54 厘米。新口径按固定腿姿覆盖 ±45° 转向，缺包不计为对齐。',
             '', '## 逐场景证据', '',
             '|场景|结果|判定|最小净距 m|动态净距 m|指令 m/s|快照年龄 s|换侧|转向 rad|',
             '|---|---|---|---:|---:|---:|---:|---:|---:|']
    def fmt(x):
        return '—' if pd.isna(x) else f'{x:.3f}'
    for r in df.itertuples():
        values = [r.min_clearance_m, r.min_dynamic_clearance_m, r.cmd_v_at_min_clear,
                  r.snapshot_age_s, r.active_side_flips, r.wheel_travel_rad]
        lines.append(f'|{r.id}|{r.result}|{r.failure_category}|'+'|'.join(map(fmt, values))+'|')
    lines += ['', '## 导师讨论', '',
              '封路场景要求安全停驻 7 秒。对照 pop 与 pop_repeat 检查重复性，再与慢转向组比较。']
    if df.wheel_travel_rad.notna().any():
        peak = df.loc[df.wheel_travel_rad.idxmax()]
        lines.append(f'- 转向行程最大的是 {peak.id}，四轮合计 {peak.wheel_travel_rad:.2f} rad，'
                     f'有效换侧 {int(peak.active_side_flips)} 次。可回看换侧前后的转向指令。')
    for r in df.itertuples():
        if r.failure_category != 'PASS':
            lines.append(f'- **{r.id}** {r.failures or r.result_reason}。触发至最近点 '
                         f'{fmt(r.trigger_to_min_s)} 秒，指令 {fmt(r.cmd_v_at_min_clear)} 米/秒。')
        if r.result == 'COLLISION' and pd.notna(r.cmd_v_at_min_clear):
            lines.append(f'  - 碰撞附近指令速度 {r.cmd_v_at_min_clear:.3f} 米/秒，'
                         f'障碍快照年龄 {fmt(r.snapshot_age_s)} 秒。请核对障碍首次入图与制动时序。')
        if r.bag_rc or not r.decision_frames or pd.isna(r.footprint_mismatch_cm):
            lines.append(f'- **{r.id}** 记录或覆盖异常，请检查原始包。')
    lines += ['', '净距取仿真全程统计。速度取首个最小净距世界样本之前的最近指令，'
              '快照年龄按该样本录包时间与此前最近有效轨迹包内障碍物时间戳之差计算。缺测以 — 表示。'
              '换侧只统计格点评估帧中非零承诺侧的反转。', '',
              '![第四轮诊断](round4_unified_truth.png)']
    (docs/'ROUND4_UNIFIED_TRUTH_DIAGNOSIS.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    figure(df, docs/'round4_unified_truth.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--extra-slow', action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID='216', ROS_LOCALHOST_ONLY='1',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp', N01_RESEARCH_TELEMETRY='1')
    folder = OUTPUT / datetime.now().strftime('%Y%m%d_%H%M%S')
    print(folder, flush=True)
    runs = list(matrix(args.extra_slow))
    stack.main([str(folder), '--urdf', '--warmup-s', '4'], matrix=runs)
    report(folder, [case['id'] for case,_ in runs])


if __name__ == '__main__':
    main()
