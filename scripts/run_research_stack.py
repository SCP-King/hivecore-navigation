"""Local simulation-only E0 campaign. Keep all ROS bag topics and case outputs."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'src/n01_sim_harness'
sys.path.insert(0, str(SIM))


def cases():
    pallet = dict(kind='temp_pallet', name='pallet', x=2.8, y=0., width_m=.65,
                  length_m=.55, trigger_robot_x_min=.85)
    ped = dict(kind='pedestrian', name='crossing', x=2.8, y=-1.6, vy=.4,
               trigger_robot_x_min=.85)
    for key, boxes, actors, extra in [
        ('straight', [], [], {}),
        ('symmetric', [[2.5,-.35,3.1,.35]], [], {}),
        ('narrow', [[2,-2.5,4,-.58],[2,.58,4,2.5]], [], {}),
        ('chicane', [[1.8,-2.5,2.2,.06],[4.5,-.06,4.9,2.5]], [], {'goal':[6.7,0.,0.]}),
        ('cross', [], [ped], {}),
        ('pop', [], [pallet], {}),
        ('pop_repeat', [], [pallet], {}),
        ('pop_rep2', [], [pallet], {}),
        ('pop_near', [], [pallet], {'lidar':dict(min_range_m=.05)}),
        ('pop_tall', [], [dict(pallet,kind='agv')], {}),
        ('pop_early', [], [dict(pallet,trigger_robot_x_min=.25)], {}),
        ('pop_mid', [], [dict(pallet,trigger_robot_x_min=.55)], {}),
        ('pop_late', [], [dict(pallet,trigger_robot_x_min=1.15)], {}),
        ('pop_dense', [], [pallet], {'lidar':dict(rays=720,num_rings=16)}),
        ('pop_ideal', [], [pallet], {'steering_tau_s':.0}),
        ('seal_early', [], [dict(pallet,width_m=5.,trigger_robot_x_min=.25)], {'expect':dict(result='SAFE_HOLD',hold_observe_s=7.)}),
        ('seal_tall', [], [dict(pallet,width_m=5.,kind='agv')], {'expect':dict(result='SAFE_HOLD',hold_observe_s=7.)}),
        ('fixed_box', [[2.525,-.325,3.075,.325]], [], {}),
        ('oncoming', [], [dict(ped, x=5., y=.1, vx=-.35, vy=0.)], {}),
        ('rotate', [], [], {'goal':[0.,0.,1.57]}),
        ('perturbed', [[2.5,-.35,3.1,.35]], [], {'drift_std_m':.025,'lidar':
            dict(seed=27,range_noise_std_m=.025,far_dropout_rate=.15)}),
        ('deadend', [], [dict(pallet,width_m=5.)], {'expect':dict(result='SAFE_HOLD',hold_observe_s=7.)}),
        ('turn_goal', [], [], {'goal':[3.,0.,1.57]}),
        ('slow', [[2.5,-.35,3.1,.35]], [], {'steering_tau_s':.35})]:
        yield dict(id=key, start=[0.,0.,0.], goal=[5.6,0.,0.], dynamic_obstacles=actors,
                   timeout_s=38., startup_timeout_s=20., signed_fk=True,
                   expect=dict(result='ARRIVED')) | extra, boxes


def main(argv=None, matrix=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--cases',nargs='+',choices=[c['id'] for c,b in cases()])
    parser.add_argument('--urdf',action='store_true')
    parser.add_argument('--warmup-s',type=float,default=0.)
    args = parser.parse_args(argv)
    os.environ.update(ROS_DOMAIN_ID='216',ROS_LOCALHOST_ONLY='1',N01_RESEARCH_TELEMETRY='1',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      PYTHONPATH=str(SIM)+os.pathsep+os.environ.get('PYTHONPATH',''))
    import rclpy
    from n01_sim_harness.sim_runner import run_case
    from n01_sim_harness.map_builder import build_map
    rclpy.init(args=[])
    try:
        probe=rclpy.create_node('research_domain_check')
        time.sleep(1.)
        others=set(probe.get_node_names())-{probe.get_name(),'research_spline_archive'}
        probe.destroy_node()
        if others:
            raise RuntimeError(f'Domain busy: {others}')
        for case,boxes in (cases() if matrix is None else matrix):
            key=case['id']
            case['use_urdf_footprint']=args.urdf
            case['research_warmup_s']=args.warmup_s
            if args.cases and key not in args.cases:
                continue
            dest=args.output.resolve()/key
            dest.mkdir(parents=True,exist_ok=False)
            (dest/'case.json').write_text(json.dumps(case,indent=2))
            spec=dest/'spec.json'
            spec.write_text(json.dumps(dict(bounds_xy=[-2,-3,9,3],rooms=[[-1.5,-2.5,8.5,2.5]],
                walls=[[-1.7,-2.7,8.7,-2.5],[-1.7,2.5,8.7,2.7],[-1.7,-2.5,-1.5,2.5],[8.5,-2.5,8.7,2.5]],
                boxes=boxes,ground_z_m=-.92,resolution_m=.05,wall_height_m=2.5)))
            files=build_map(spec,dest/'map',name='research_'+key)
            with (dest/'bag.log').open('w') as log:
                bag=subprocess.Popen(['ros2','bag','record','-a','--include-hidden-topics','-p','100',
                                      '-o',str(dest/'bag')],stdout=log,stderr=subprocess.STDOUT,
                                     start_new_session=True)
                try:
                    time.sleep(1.)
                    if bag.poll() is not None:
                        raise RuntimeError('bag failed to start')
                    res=run_case(case,os.environ.copy(),dest,files)
                finally:
                    if bag.poll() is None:
                        os.killpg(bag.pid,signal.SIGINT)
                        bag.wait(timeout=30)
            res['bag_rc']=bag.returncode
            (dest/'result.json').write_text(json.dumps(res,indent=2))
            print(key,res['result'],res['result_reason'],res['failures'],flush=True)
            if res['leftover_process_groups']:
                break
    finally:
        rclpy.shutdown()


if __name__=='__main__':
    main()
