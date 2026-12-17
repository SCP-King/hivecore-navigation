"""Paired, prescribed-route simulation. No ROS or adaptive route selection."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import deque
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from run_route_screen import ROOT, command, summarize, GEOMETRY, inverse
from n01_sim_harness.kinematics_4ws import signed_step

BODY = json.loads((ROOT/'config/n01_latest_footprint.json').read_text())
HX, HY = np.abs(BODY['footprint_vertices_base_link_m']).max(axis=0)
FIELDS = ('t x y yaw meas_x meas_y meas_yaw side ref_y v w applied_v applied_w vx vy omega '
          'residual gap scale').split() + [
    f'{a}_{wheel}' for a in ('q','qd','drive','target') for wheel in ('fl','fr','rl','rr')]


def conditions():
    # A 2 x 2 split within seed, one physically reachable prefix per seed.
    for scene in ('symmetric','narrow','s_curve'):
        for seed in range(10):
            rng = np.random.default_rng(seed)
            yield dict(scene=scene, seed=seed, speed=rng.uniform(.37,.43),
                       tau=rng.uniform(.06,.11), noise=.002, group='paired',
                       starts=[1 if seed%2 else -1])
    for scene in ('symmetric','narrow','s_curve','closed','cross_time','cross_position',
                  'block_time','block_position','alternating','straight'):
        yield dict(scene=scene,group='mirror')
    for field, values in dict(offset=[-.2,-.05,.05,.2], tau=[.02,.35], speed=[.25,.55],
                              delay=[.1,.3], rate=[.8], dt=[.01], switches=[1,2,4],
                              noise=[.015], bias=[.05]).items():
        for value in values:
            yield dict(scene='symmetric', group=field, **{field:value})
    yield dict(scene='symmetric',group='ideal',tau=0,rate=None)
    yield dict(scene='symmetric',group='stationary',stationary=True)


def trials():
    for num, case in enumerate(conditions()):
        p = dict(speed=.4, tau=.08, rate=1.57, seed=0, dt=.02, offset=0., delay=0.,
                 switches=0,noise=0.,bias=0.,stationary=False,starts=[1,0,-1]) | case
        for taper in (False,True):
            for start in p['starts']:
                for side in ([0] if p['scene']=='straight' else [1,-1]):
                    yield p | dict(initial=start,side=side,taper=taper,condition=num)


def clearance(data,p):
    """Sampled exact rectangle distances for aligned boxes and round pedestrians."""
    t,x,y,a = data[:,:4].T
    c,s = np.cos(a),np.sin(a)
    rx,ry = HX*abs(c)+HY*abs(s), HY*abs(c)+HX*abs(s)
    scene = p['scene']
    gap = np.minimum(np.minimum(x+1, p['exit']+1-x)-rx,
                     (1.5 if scene=='narrow' else 2.)-abs(y)-ry)

    def box(bx,by,bh,bw,active=True):
        dx,dy = bx-x,by-y
        u,v = c*dx+s*dy, -s*dx+c*dy
        overlap = ((abs(dx)<=rx+bh)&(abs(dy)<=ry+bw)&
                   (abs(u)<=HX+bh*abs(c)+bw*abs(s))&(abs(v)<=HY+bw*abs(c)+bh*abs(s)))
        dist = np.full_like(x,np.inf)
        for i,j in ((1,1),(-1,1),(1,-1),(-1,-1)):
            dist = np.minimum(dist,np.hypot(np.maximum(0,abs(dx-i*HX*c+j*HY*s)-bh),
                                            np.maximum(0,abs(dy-i*HX*s-j*HY*c)-bw)))
            dist = np.minimum(dist,np.hypot(np.maximum(0,abs(u+i*bh*c+j*bw*s)-HX),
                                            np.maximum(0,abs(v-i*bh*s+j*bw*c)-HY)))
        np.minimum(gap,np.where(active,np.where(overlap,0,dist),np.inf),out=gap)
    if scene!='straight':
        box(3,p['offset'],.2,.3)
    if scene=='s_curve':
        box(9,0,.2,.3)
    if scene=='closed':
        box(3,1.15,.2,.85)
    if scene.startswith(('block','cross')):
        k = np.flatnonzero(x>=.8)
        trigger = 2. if scene.endswith('time') else (t[k[0]] if k.size else np.inf)
        if scene.startswith('block'):
            box(3,-1,.3,.35,(t>=trigger)&(t<trigger+10))
        elif np.isfinite(trigger):
            dx,dy = 3-x,-2+.5*(t-trigger)-y
            ped = np.hypot(np.maximum(0,abs(c*dx+s*dy)-HX),np.maximum(0,abs(-s*dx+c*dy)-HY))-.25
            gap = np.minimum(gap,np.where((t>=trigger)&(t<trigger+8),ped,np.inf))
    if scene=='alternating':
        box(3,1,.3,.35,(t>=4)&(t<7.5))
        box(3,-1,.3,.35,(t>=7.5)&(t<11))
    return gap


def run(job):
    folder,p = job
    scene,dt,v0 = p['scene'],p['dt'],p['speed']
    p = p | {'exit':13.5 if scene=='s_curve' else 7.5}
    cfg = dict(speed_mps=v0,bypass_length_m=6.)
    initial,side = p['initial'],p['side']
    rng = np.random.default_rng(p['seed'])
    frames = []
    q,qd = np.zeros(4),np.zeros(4)
    x=y=a=0.
    prefix = (v0, initial*.45)
    if p['stationary']:
        prefix = (0.,0.)
        q = initial*np.array([.45,.45,-.45,-.45])
    queue = deque([prefix]*round(p['delay']/dt))
    n = round(1/dt)
    for k in range(-n,round(65/dt)+1):
        t = k*dt
        sign = side
        if k==0:
            x=y=a=0.
        mx,my,ma=x,y,a
        ref=0.
        scale=1.
        if k<0:
            v,w=prefix
            sign=0
        else:
            noise = rng.standard_normal(3)*p['noise']
            mx,my,ma=x+noise[0],y+noise[1]+p['bias'],a+noise[2]
            if min(p['switches'],round(t/dt)//round(.3/dt))%2:
                sign=-sign
            phase_x=mx
            if scene=='s_curve' and mx>=6:
                sign=-sign
                phase_x-=6
            amp=sign+p['offset']
            ref=amp*(1-math.cos(math.pi*min(6,max(0,phase_x))/3))/2
            v,w=command(cfg,phase_x,my,ma,amp)
            if p['taper']:
                desired,_=inverse((v,0.,w),q,qd,GEOMETRY)
                error=max(abs(desired-q))
                scale=max(.1/v,1-.78*min(1,max(0,(error-.18)/.09)))
                v,w=v*scale,w*scale
        queue.append((v,w))
        av,aw=queue.popleft()
        if k<0 and p['stationary']:
            drive=twist=np.zeros(4)
            vx=vy=omega=res=0.
            target=q
        else:
            q,qd,drive,(vx,vy,omega),res,target=signed_step(q,qd,av,aw,p['tau'],p['rate'],dt)
        frames.append([t,x,y,a,mx,my,ma,sign,ref,v,w,av,aw,vx,vy,omega,res,np.nan,scale,
                       *q,*qd,*drive,*target])
        if k>=0 and x>=p['exit']:
            break
        mid=a+omega*dt/2
        x+=(vx*math.cos(mid)-vy*math.sin(mid))*dt
        y+=(vx*math.sin(mid)+vy*math.cos(mid))*dt
        a+=omega*dt
    arr=np.asarray(frames)
    data=arr[n:]
    data[:,17]=clearance(data,p)
    bad=np.flatnonzero(data[:,17]<.03)
    if bad.size:
        data=data[:bad[0]+1]
        status='contact' if data[-1,17]<=0 else 'margin'
    elif data[-1,1]<p['exit']:
        status='timeout'
    else:
        status='pass' if abs(data[-1,2])<=.10 and abs(data[-1,3])<=math.radians(5) else 'exit_error'
    name=f"{p['condition']:03}_{int(p['taper'])}_{initial}_{side}.npz"
    np.savez_compressed(folder/name,frames=arr[:n+len(data)],fields=FIELDS,params=json.dumps(p))
    return p | dict(trace=name,status=status,elapsed_s=round(data[-1,0],5),
                    min_clearance_m=min(data[:,17]),peak_residual=max(data[:,16]),
                    lateral_error=max(abs(data[:,2]-data[:,8])),exit_y=data[-1,2],
                    exit_yaw_deg=math.degrees(data[-1,3]),taper_s=dt*sum(data[:-1,18]<1),
                    steering_travel=dt*np.sum(abs(data[:-1,23:27])))


def main(suite=trials):
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    parser.add_argument('--workers',type=int,default=2)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    jobs=list(suite())
    print(len(jobs),'trials',flush=True)
    with ProcessPoolExecutor(args.workers) as pool, (args.out/'trials.csv').open('x') as f:
        for i,r in enumerate(pool.map(run,((args.out,p) for p in jobs))):
            if not i:
                writer=csv.DictWriter(f,fieldnames=r)
                writer.writeheader()
            writer.writerow(r)
            if i%40==39:
                f.flush()
                print(i+1,flush=True)


if __name__=='__main__':
    main()
