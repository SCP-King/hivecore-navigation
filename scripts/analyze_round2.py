"""Read only finalized simulation bags. Report coverage, collisions and paired effects."""
import argparse
import json
import re
import sqlite3
from pathlib import Path

import numpy as np
import pandas as pd
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from run_route_screen import DynamicObstacle, MapWorld, ROOT, summarize

DECISION='/n01/research/decision_telemetry'
WORLD='/sim/world_state'
BODY='/n01/robot_footprint'
PLAN='/n01/navigation/trajectory'


def roi(msg, width):
    if not msg.width:
        return 0
    offsets={f.name:f.offset for f in msg.fields}
    pts=[np.ndarray((msg.height,msg.width),'<f4',msg.data,offsets[k],
                    strides=(msg.row_step,msg.point_step)) for k in 'xy']
    valid=(abs(pts[0]-2.8)<.335)&(abs(pts[1])<width/2+.06)
    if 'z' in offsets:
        z=np.ndarray((msg.height,msg.width),'<f4',msg.data,offsets['z'],
                     strides=(msg.row_step,msg.point_step))
        valid &= (z>-.87)&(z<.35)
    return int(valid.sum())


def analyze(path, out):
    r=json.loads(path.read_text())
    key=r['id']
    folder=path.parent
    case=json.loads((folder/'case.json').read_text())
    name=folder.parent.name+'_'+key
    log=(folder/key/'controller.log').read_text()
    ms=re.search('stage=goal_to_first_executable .*?p50_ms=([0-9.]+)',log)
    record=dict(batch=folder.parent.name, **{k:r.get(k) for k in [
        'id','result','result_reason','goal_duration_s','final_pos_err_m','final_yaw_err_deg',
        'astar_p50_ms','astar_max_ms','execution_state','collision_count','min_clearance_m',
        'min_dynamic_clearance_m','out_of_boundary_count','bag_rc','world_samples','passed']},
        first_ms=float(ms[1]) if ms else None,
        strict=r['result']=='ARRIVED' and r['final_pos_err_m']<=.1 and abs(r['final_yaw_err_deg'])<=5
        and not r['collision_count'] and not r['out_of_boundary_count'])
    db=sqlite3.connect(next((folder/'bag').glob('*.db3')).resolve().as_uri()+'?mode=ro',uri=True)
    counts=pd.read_sql_query('select name,type,count(messages.id) n,min(timestamp) t0,max(timestamp) t1 from topics left join messages on topics.id=topic_id group by topics.id',db)
    counts['run']=name
    planner=(folder/key/'real_stack.log').read_text(errors='replace')
    record['blocked_footprint']='urdf_footprint_missing_or_stale' in planner
    record['local_rejected']=planner.count('Local path rejected by the shared controller collision model')
    record['first_astar_ms']=next(iter(r['astar_samples_ms']),None)
    record['urdf']=case.get('use_urdf_footprint',False)
    record['warmup_s']=case.get('research_warmup_s',0)
    record['actor_triggered']=bool(r['obstacle_triggers_s'])
    record['stopped_groups']=not r['leftover_process_groups']
    starts=counts.set_index('name')['t0'].to_dict()
    for label,topic in [('body',BODY),('packet',PLAN),('spline','/planning/bspline')]:
        record[label+'_after_goal_ms']=(starts.get(topic,np.nan)-starts.get('/move_base_simple/goal',np.nan))*1e-6
    types={k:get_message(t) for k,t in zip(counts.name,counts.type) if k in (
           WORLD,DECISION,PLAN,BODY,'/cloud','/grid_map/occupancy','/grid_map/planning_grid','/grid_map/live_grid')}
    actor=next((a for a in case['dynamic_obstacles'] if a['name']=='pallet'),None)
    width=actor['width_m'] if actor else .65
    events=[]
    world=[]
    decisions=[]
    hull=None
    polygons={'packet':[], 'body':[]}
    query='select timestamp,name,data from messages join topics on topics.id=topic_id where name in ('+','.join('?'*len(types))+') order by timestamp'
    for ns,topic,buf in db.execute(query,list(types)):
        m=deserialize_message(buf,types[topic])
        if topic==WORLD:
            w=json.loads(m.data)
            world.append(dict(ns=ns,t=w['elapsed_s'],x=w['pose'][0],y=w['pose'][1],yaw=w['pose'][2],
                              v=w['speed_mps'],truth=w['clearance_m'],collision=w['collision_count']))
        elif topic==DECISION:
            d=json.loads(m.data)
            d['ns']=ns
            decisions.append(d)
        elif topic==BODY:
            if m.header.frame_id=='base_link' and len(m.polygon.points)>2:
                polygons['body'].append((ns,np.array([[p.x,p.y] for p in m.polygon.points])))
        elif topic==PLAN:
            if len(m.footprint)>2:
                hull=np.array([[p.x,p.y] for p in m.footprint])
                polygons["packet"].append((ns,hull))
                record.update(half_width=max(abs(hull[:,1])),margin=m.environment_margin)
            if actor:
                events.append((ns,'snapshot',roi(m.obstacles,width)))
        elif actor:
            if hasattr(m,'info'):
                i=m.info
                a=np.frombuffer(m.data,dtype=np.int8).reshape(i.height,i.width)
                x=i.origin.position.x+(np.arange(i.width)+.5)*i.resolution
                y=i.origin.position.y+(np.arange(i.height)+.5)*i.resolution
                n=int((a[abs(y)<width/2+.06][:,abs(x-2.8)<.335]>=50).sum())
            else:
                n=roi(m,width)
            events.append((ns,topic.split('/')[-1],n))
    db.close()
    if decisions:
        d=pd.json_normalize(decisions)
        d.to_csv(out/(name+'.csv.gz'),index=False)
        side=d['lattice.committed_side_after']
        active=d['lattice.evaluated']
        valid=side[active & (side!=0)]
        both=active & d['lattice.best_left.valid'] & d['lattice.best_right.valid']
        record.update(frames=len(d),both_frames=int(both.sum()),evaluated_frames=int(active.sum()),
                      active_sides_flips=int((valid.diff().abs()==2).sum()),
                      tapered_frames=int(d['command.prealign_taper_active'].sum()),
                      paused_frames=int(d.paused.sum()))
    if world:
        w=pd.DataFrame(world)
        record.update(recorded_world=len(w),bag_contact=int(w.collision.max()))
        if actor and hull is not None:
            # Counterfactual footprint only. Use stationary box coordinates once triggered.
            obstacle=DynamicObstacle.from_dict({k:v for k,v in actor.items() if k!='trigger_robot_x_min'})
            model=MapWorld(folder/'map'/('research_'+key+'.pgm'),folder/'map'/('research_'+key+'.json'),
                           ROOT/'config/n01_latest_footprint.json')
            w["truth_poly"]=[model._dynamic_surface_distances([x,y],model.footprint_polygon(x,y,a),
                                                          obstacle,0.)[1] for x,y,a in zip(w.x,w.y,w.yaw)]
            for source,values in polygons.items():
                gaps,ages=[],[]
                for ns,x,y,a in zip(w.ns,w.x,w.y,w.yaw):
                    before=[v for v in values if v[0]<=ns]
                    if not before:
                        gaps.append(np.nan)
                        ages.append(np.nan)
                        continue
                    stamp,model.footprint=before[-1]
                    gaps.append(model._dynamic_surface_distances([x,y],model.footprint_polygon(x,y,a),
                                                                 obstacle,0.)[1])
                    ages.append((ns-stamp)*1e-9)
                w[source+'_gap']=gaps
                w[source+'_age']=ages
            ev=pd.DataFrame(events,columns=['ns','source','count'])
            ev.to_csv(out/(name+'_evidence.csv'),index=False)
            onset=r['obstacle_triggers_s'].get('pallet',np.inf)
            w=w[w.t>=onset].copy()
            if len(w):
                record['peak_abs_y']=abs(w.y).max()
                turning=w[abs(w.yaw)>.03]
                if not turning.empty:
                    record['turn_x']=turning.iloc[0].x
                    record['turn_after_s']=turning.iloc[0].t-onset
                idx=w[w.collision>0].index
                end=idx[0] if len(idx) else w.truth_poly.idxmin()
                mark=w.loc[end]
                record.update(trigger_to_min_s=mark.t-onset,proof_gap=mark.truth_poly,plan_gap=mark.packet_gap,
                              body_gap=mark.body_gap,body_age=mark.body_age,packet_age=mark.packet_age)
                for source,values in polygons.items():
                    before=[v for v in values if v[0]<=mark.ns]
                    if before:
                        hull=before[-1][1]
                        np.savetxt(out/(name+'_'+source+'.csv'),hull,delimiter=',')
                        record[source+'_half_width']=max(abs(hull[:,1]))
                for src,rows in ev.groupby('source'):
                    after=rows[(rows.ns>=w.ns.min())&(rows['count']>0)]
                    if len(after):
                        record[src+'_first_s']=(after.ns.min()-w.ns.min())*1e-9
                    before=rows[(rows.ns<=mark.ns)&(rows.ns>=w.ns.min())]
                    if len(before):
                        record[src+'_last_n']=before['count'].iloc[-1]
                        hits=before[before['count']>0]
                        if len(hits):
                            record[src+'_age_s']=(mark.ns-hits.ns.max())*1e-9
                if decisions:
                    last=d[d.ns<=mark.ns].tail(1)
                    if len(last):
                        for col in ['command.v','state','lattice.selected.min_clear_m','lattice.evaluated']:
                            record[col]=last.iloc[0].get(col)
        w.to_csv(out/(name+'_world.csv'),index=False)
    return record, counts


def pairs(folder):
    df=pd.concat([pd.read_csv(f) for f in folder.glob('*/trials.csv')],ignore_index=True)
    groups=[]
    for (scene,taper),sub in df[df.group=='paired'].groupby(['scene','taper']):
        a=sub[sub.status=='pass'].copy()
        a['match']=a.side==a.initial
        times=a.pivot(index='seed',columns='match',values='elapsed_s')
        delta=(times[False]-times[True]).dropna().to_numpy()
        b=np.random.default_rng(216).choice(delta,(10000,len(delta))).mean(1)
        groups.append(dict(scene=scene,taper=taper,n=len(delta),mean_ms=round(delta.mean()*1000,4),
                           low_ms=round(np.percentile(b,2.5)*1000,4),high_ms=round(np.percentile(b,97.5)*1000,4)))
    pd.DataFrame(groups).to_csv(folder/'paired.csv',index=False)
    summary=[]
    for (idx,taper),sub in df[df.group!='paired'].groupby(['condition','taper']):
        info=sub.iloc[0].to_dict()
        result=summarize(sub.to_dict('records'),.04)
        summary.append({k:info[k] for k in ['condition','group','scene','offset','delay','rate','tau','speed',
                                          'switches','dt','taper']}|result)
    pd.DataFrame(summary).to_csv(folder/'ranking.csv',index=False)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    args=parser.parse_args()
    out=args.folder/'derived'
    out.mkdir(exist_ok=True)
    records,counts=zip(*(analyze(f,out) for f in sorted(args.folder.glob('*/*/result.json'))))
    pd.DataFrame(records).to_csv(args.folder/'stack.csv',index=False)
    pd.concat(counts).to_csv(args.folder/'coverage.csv',index=False)
    pairs(args.folder)


if __name__=='__main__':
    main()
