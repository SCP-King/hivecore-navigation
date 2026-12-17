#!/usr/bin/env python3
"""Offline paired reachability experiment. Source ROS Humble and Hive2 motion first."""
import csv
import itertools
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'docs/research'
for package in ('n01_sim_harness', 'n01_live_navigation'):
    sys.path.insert(0, str(ROOT/'src'/package))
from n01_sim_harness.kinematics_4ws import FourWSKinematics, signed_step
from n01_sim_harness.map_world import MapWorld
from n01_live_navigation.hive2_kinematics import inverse

vertices = json.loads((ROOT/'config/n01_latest_footprint.json').read_text())['footprint_vertices_base_link_m']
L, W = np.abs(vertices).max(axis=0)
world = object.__new__(MapWorld)
world.footprint = np.array([[L,W], [-L,W], [-L,-W], [L,-W]])
BODY = world.footprint_polygon(0, 0, 0)
R = np.linalg.norm(BODY[0])
DT, MARGIN = .01, .03
DIST = (.85, 1.15, 1.45, 1.75, 2.10)
DELAYS = (0., .1, .2, .3)
RATES = (.8, 1.57)
ANGLES = {'left': .45, 'straight': 0., 'right': -.45}
MODELS = ('M0','M1','M2','fast','slow')
LABELS = ('ESCAPE_OK','MUST_BRAKE','UNAVOIDABLE')
BRANCHES = ('keep','switch','brake')


def scenes():
    for split, half in [('dev',1.3), ('held',1.075)]:
        held = split == 'held'
        for d in DIST:
            for kind, bias in [('center',0), ('left',1), ('right',-1), ('deadend',0),
                               ('double' if held else 'shrinking',1)]:
                # front x, length, centre y, half width, lateral velocity, travel time
                box = (d,.61 if held else .35,bias*(.32 if held else .26),.26 if held else .18,0,0)
                boxes = [box]
                if kind == 'deadend':
                    boxes = [(d,.35,0,half,0,0)]
                if kind == 'shrinking':
                    boxes = [(d,.4,.5,.24,-.105,6)]
                if kind == 'double':
                    boxes.append((d+.83,.58,.18,.22,0,0))
                yield split, half, d, kind, boxes


@lru_cache(maxsize=60000)
def drive(q, rates, v, curvature, limit, dt, taper):
    wheels, qdot = np.array(q), np.array(rates)
    if taper:
        target, _ = inverse((v,0.,v*curvature), wheels, qdot)
        error = max(abs(target-wheels))
        v *= max(.1/v, 1-.78*min(1,max(0,(error-.18)/.09)))
    new, rate, _, twist, _, _ = signed_step(wheels,qdot,v,v*curvature,0,limit,dt)
    return tuple(new), tuple(rate), twist


def path(angle, speed, delay, limit, side, lane=.67):
    plant = FourWSKinematics(initial_steering=[angle]*2+[-angle]*2)
    q, rates = tuple(plant.steering), tuple(plant.steering_rates)
    x, y, yaw = plant.pose
    t = 0.
    trace = [(t,x,y,yaw)]
    # Replay measured pre-event constant-curvature odometry until the command takes effect.
    while delay-t > 1e-10:
        dt = min(DT, delay-t)
        t += dt
        turn = speed*math.tan(angle)/.28*dt
        x += speed*dt*math.cos(yaw+turn/2)
        y += speed*dt*math.sin(yaw+turn/2)
        yaw += turn
        trace.append((t,x,y,yaw))
    v = speed
    while x < 4.2 and v > 1e-10:
        dt = DT
        if side:
            # Turn in, countersteer, then track the bypass lane.
            heading = max(-.84,min(.84,1.85*(side*lane-y)))
            k = max(-1.5,min(1.5,5*(heading-yaw)))
            k = round(k, 2)
            command = speed
        else:
            dt = min(dt,v/.35)
            command = v-.175*dt
            v -= .35*dt
            k = 0.
        q, rates, (vx,vy,w) = drive(q,rates,command,k,limit,dt,side and limit is not None)
        a = yaw+w*dt/2
        x += dt*(vx*math.cos(a)-vy*math.sin(a))
        y += dt*(vy*math.cos(a)+vx*math.sin(a))
        yaw += w*dt
        t += dt
        trace.append((t,x,y,yaw))
        if t > 30:
            raise RuntimeError('exit not reached')
    return np.array(trace)


def clearance(trace, half, boxes, brake=False):
    """Bound continuous clearance by midpoint rectangle distance minus relative travel."""
    t,x,y,a = ((trace[1:]+trace[:-1])*.5).T
    dt,dx,dy,da = np.abs(np.diff(trace,axis=0)).T
    travel = (np.hypot(dx,dy)+R*da)/2
    c,s = np.cos(a),np.sin(a)
    ex,ey = L*abs(c)+W*abs(s), W*abs(c)+L*abs(s)
    best = np.min(half-abs(y)-ey-travel)
    for front,length,cy,h,vy,end in boxes:
        # After stopping, include the remaining sweep of the moving box.
        if brake and end > trace[-1,0]:
            shift = vy*(end-trace[-1,0])
            best = min(best, clearance(np.repeat(trace[-1:],2,axis=0),half,
                       [(front,length,cy+vy*trace[-1,0]+shift/2,h+abs(shift)/2,0,0)]))
        b = length/2
        u,z = front+b-x, cy+vy*np.minimum(t,end)-y
        # SAT face gaps plus vertex-to-rectangle distances for diagonal separation.
        p,r = u*c+z*s, z*c-u*s
        gap = np.maximum.reduce([abs(u)-ex-b,abs(z)-ey-h,
                                 abs(p)-L-b*abs(c)-h*abs(s),
                                 abs(r)-W-b*abs(s)-h*abs(c)])
        bound = travel+abs(vy)*dt/2
        if np.any(gap <= 0):
            return 0.
        mask = gap-bound < best
        if not mask.any():
            continue
        m,n = c[mask],s[mask]
        def distance(i,j):
            return np.hypot(np.maximum(0,abs(u[mask]-m*i+n*j)-b),
                            np.maximum(0,abs(z[mask]-n*i-m*j)-h))
        distances = [distance(i,j) for i,j in BODY]
        for i,j in itertools.product((-b,b),(-h,h)):
            distances.append(np.hypot(np.maximum(0,abs(p[mask]+m*i+n*j)-L),
                                      np.maximum(0,abs(r[mask]-n*i+m*j)-W)))
        best = min(best, np.min(np.minimum.reduce(distances)-bound[mask]))
    # Refine ambiguous decisions to a sub-0.1 mm travel bound.
    uncertainty = travel.max()+max((abs(box[4]) for box in boxes),default=0)*dt.max()/2
    if best < MARGIN <= best+uncertainty and uncertainty > .0001:
        fine = np.empty((2*len(trace)-1,4))
        fine[::2] = trace
        fine[1::2] = (trace[:-1]+trace[1:])/2
        return clearance(fine,half,boxes,brake)
    return max(0.,best)


def classify(values):
    keep,switch,brake = (v >= MARGIN for v in values)
    outcome = ('brake_only' if brake else 'none','keep_only','switch_only','both')[keep+2*switch]
    return (LABELS[0] if keep or switch else LABELS[1+int(not brake)],
            outcome, BRANCHES[int(values[1]>values[0])] if keep or switch else 'none')


def run_group(params):
    wheel,speed = params
    angle = ANGLES[wheel]
    sign = -1 if angle < 0 else 1
    cases = list(scenes())

    @lru_cache(None)
    def evaluate(delay,rate):
        traces = {half: [path(angle,speed,delay,rate,i,lane) for i in (sign,-sign,0)]
                  for half,lane in [(1.3,.67),(1.075,.47)]}
        return [tuple(clearance(tr,half,boxes,i==2) for i,tr in enumerate(traces[half]))
                for _,half,_,_,boxes in cases]

    rows = []
    for delay,rate in itertools.product(DELAYS,RATES):
        predictions = [evaluate(0,None),evaluate(delay,None),evaluate(delay,rate),
                       evaluate(delay*.85,rate*1.15),evaluate(delay*1.15,rate*.85)]
        for idx,(split,_,d,kind,_) in enumerate(cases):
            row = dict(split=split,d_pop=d,obstacle_type=kind,delay=delay,omega_max=rate,
                       initial_wheel_state=wheel,v0=speed)
            # Matched M2 and oracle share a deterministic simulator and cached rollout.
            for name,values in zip(('gt',)+MODELS,[evaluate(delay,rate)]+predictions):
                vals = values[idx]
                label,outcome,pick = classify(vals)
                row[name],row[name+'_outcome'],row[name+'_pick'] = label,outcome,pick
                for branch,val in zip(BRANCHES,vals):
                    row[name+'_'+branch+'_m'] = val
            rows.append(row)
    return rows


def generate():
    with ProcessPoolExecutor(6) as pool:
        rows = sum(pool.map(run_group,itertools.product(ANGLES,(.25,.4))),[])
    with (OUT/'round3_reachability.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    return rows


def ratio(x,n):
    return 100*x/n if n else float('nan')


def metrics(rows, model):
    escape,stop,_ = LABELS
    positive = sum(r['gt']==escape for r in rows)
    negative = len(rows)-positive
    fg = sum(r['gt']!=escape and r[model]==escape for r in rows)
    fs = sum(r['gt']==escape and r[model]==stop for r in rows)
    tp = sum(r['gt']==r[model]==escape for r in rows)
    wrong = sum(r[model]==escape and r['gt']==escape and
                r['gt_outcome'] in ('keep_only','switch_only') and
                r[model+'_pick']+'_only' != r['gt_outcome'] for r in rows)
    return (ratio(fg,negative),ratio(fs,positive),ratio(wrong,positive),
            (ratio(tp,positive)+ratio(negative-fg,negative))/2,
            ratio(2*tp,positive+tp+fg))


def subset(rows, **kv):
    return [r for r in rows if all(r[k]==v for k,v in kv.items())]


def numbers(values):
    return '/'.join('—' if math.isnan(v) else f'{v+0.:.2f}' for v in values)


def groups(rows):
    yield '全部', rows
    for key in ('delay','omega_max','initial_wheel_state','obstacle_type'):
        for val in dict.fromkeys(r[key] for r in rows):
            yield f'{key}={val}', subset(rows,**{key:val})


def table(rows):
    lines = ['|分层|总数 E/B/U|'+'|'.join(MODELS)+'|','|---|---|'+'---|'*5]
    gains = ['|分层|M0→M1|M1→M2|M2→fast|M2→slow|','|---|---|---|---|---|']
    for key,group in groups(rows):
        count = '/'.join(str(sum(r['gt']==label for r in group)) for label in LABELS)
        scores = np.array([metrics(group,m) for m in MODELS])
        lines.append(f'|{key}|{len(group)} {count}|'+'|'.join(map(numbers,scores))+'|')
        gains.append(f'|{key}|'+'|'.join(numbers((scores[j]-scores[i])*[-1,-1,-1,1,1])
                                        for i,j in [(0,1),(1,2),(2,3),(2,4)])+'|')
    return '\n'.join(lines+['','<details><summary>各项增益（百分点，正值表示改善）</summary>','']+gains+['','</details>'])


def plot(rows):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                         'axes.spines.top':False,'axes.spines.right':False})
    fig,((a,b),(c,d)) = plt.subplots(2,2,figsize=(12,7.5),layout='constrained')
    colors = ['#187778','#e89938','#b13f51']
    names = ['M0','M1','M2','快估','慢估']
    x = np.arange(5)
    scores = np.array([metrics(rows,m) for m in MODELS])
    for i,label in enumerate(['误放行','误停车']):
        a.bar(x+(i-.5)*.35,scores[:,i],.35,label=label,color=colors[2-i])
    a.set(xticks=x,xticklabels=names,ylabel='条件错误率（%）',title='A   留出集决策错误')
    a.legend()
    for m,color in zip(MODELS[:2],colors):
        for rate,style in zip(RATES,['o-','s--']):
            b.plot(DELAYS,[metrics(subset(rows,delay=t,omega_max=rate),m)[0] for t in DELAYS],
                   style,color=color,label=f'{m}  {rate:.2f} rad/s',alpha=.85)
    b.set(xticks=DELAYS,xlabel='延迟（秒）',ylabel='误放行率（%）',title='B   延迟与舵速（M2 全为零）')
    b.legend(fontsize=9)
    cells = [[subset(rows,obstacle_type='left',initial_wheel_state=q,d_pop=v,
                     omega_max=.8,v0=.4,delay=.2)[0] for v in DIST] for q in ANGLES]
    from matplotlib.colors import ListedColormap
    z = np.array([[LABELS.index(r['gt']) for r in line] for line in cells])
    c.imshow(z,cmap=ListedColormap(colors),vmin=0,vmax=2,aspect='auto')
    for (i,j),k in np.ndenumerate(z):
        c.text(j,i,['绕行','制动','无解'][k],ha='center',va='center',color='white' if k!=1 else 'black')
    c.set(xticks=x,xticklabels=DIST,yticks=range(3),yticklabels=['左预转','直行','右预转'],
          xlabel='障碍近端距车心（米）',title='C   左偏障碍 · 0.4 m/s · 0.2 s · 0.8 rad/s')
    dead = subset(rows,obstacle_type='deadend')
    for i,(label,data) in enumerate([('选错侧',scores[:,2]),('封路误判可停',[
            ratio(sum(r[m]==LABELS[1] for r in dead if r['gt']==LABELS[2]),
                  sum(r['gt']==LABELS[2] for r in dead)) for m in MODELS])]):
        bars = d.bar(x+(i-.5)*.36,data,.36,color=colors[i],label=label)
        d.bar_label(bars,fmt='%g',fontsize=9)
    d.set(xticks=x,xticklabels=names,ylabel='条件错误率（%）',ylim=(0,118),title='D   方向选择与封路无解识别')
    d.legend()
    fig.savefig(OUT/'round3_reachability.png',dpi=190)
    plt.close(fig)


def report(rows):
    dev,held = [subset(rows,split=s) for s in ('dev','held')]
    plot(held)
    scores = [metrics(held,m) for m in MODELS]
    missed = [r for r in held if r['M1']==LABELS[0]!=r['gt']]
    den = sum(r['gt']!=LABELS[0] for r in held)
    text = f"""# 第三轮 · 突发障碍下的绕行与制动边界

留出集误放行率从 M0 的 {scores[0][0]:.2f}% 降至 M1 的 {scores[1][0]:.2f}%（{len(missed)}/{den}），匹配 M2 消除了这 {len(missed)} 次错误。轮态有局部增量，但总体改善仅 {scores[1][0]:.2f} 个百分点。快估误放行 {scores[3][0]:.2f}%，慢估误停 {scores[4][1]:.2f}%。M2 与真值共用同一动力学和缓存，满分是模型匹配上限，不能据此宣称实车收益。建议先独立标定舵速与时延，冻结策略后在未见整栈回放复测边界附近的误放行和无解漏判，再决定是否修改控制器。

![留出集结果](round3_reachability.png)

## 实验定义

- [逐状态记录](round3_reachability.csv) 每行克隆三支。两组各 5 种几何 × 5 距离 × 4 延迟 × 3 轮态 × 2 舵速 × 2 初速。开发走廊宽 2.6 m，含向右移动 0.63 m 的收缩口。2.15 m 窄廊试跑曾因贴墙全部失败，据此固定绕行中心线（开发 ±0.67 m，窄廊 ±0.47 m）。试跑后另定留出箱体 0.61 × 0.52 m、偏移 ±0.32 m，双箱第二近端后移 0.83 m、横向偏置 +0.18 m。最终箱体未参与调参，走廊宽度已见。两组均有居中、左右偏置和全封路。
- 近端距车心 {DIST} m。URDF 归档 n01_latest_footprint.json 的统一外接矩形半长宽 {L:.5f}/{W:.5f} m。10 ms 步内线性插值位姿，以中点矩形精确距离减车身平移、转动和箱体运动上界，CSV 净空为非负保守下界（接触记零），跨 30 mm 阈值时递归细分至误差上界 ≤0.1 mm。停车后检查障碍剩余扫掠。
- 前两轮 ±0.45 或 0 rad，后轮反向。旧运动按恒曲率 tan(前角)/0.28 回放至延迟结束，轮角保持，末步按余时切分。KEEP 顺预转（直行默认左），SWITCH 反向，限曲率 1.5/m 闭环转入旁道至车心 x≥4.2 m，车尾越过末箱。BRAKE 回正并按 0.35 m/s² 减速。三支均失败只代表本动作集无解。初速 0.25/0.40 m/s，未模拟侧滑、舵机加速度或整栈限速。
- M0 即时对准且零延迟，M1 加入同一段旧运动，均无降速。M2 用模拟器 signed_step、逐轮限速和第二轮预对准降速。fast/slow 分别将舵速乘 1.15/0.85、延迟乘 0.85/1.15。可绕时选净空较大侧，平局保持。障碍未来运动已知。

## 读表

E/B/U 为可绕、只能停、无解。各列依次为误放行（分母 B+U）、误停（仅预测 B，分母 E）、选错侧（预测绕行且所选侧失败、另一侧可行，分母 E）、平衡准确率、F1，单位 %。后二者以 E 为正类，B+U 为负类。破折号表示分母为零。图 D 封路误判可停以封路 U 为分母。

### 开发集

{table(dev)}

### 留出集

{table(held)}

复现时先加载 ROS Humble 与 Hive2 motion 1.0.0 的 setup.bash 和 local_setup.bash，再运行 `python3 scripts/run_round3_reachability.py`。
"""
    (OUT/'ROUND3_REACHABILITY_RESULTS.md').write_text(text)


if __name__ == '__main__':
    report(generate())
