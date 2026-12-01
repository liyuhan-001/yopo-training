#!/usr/bin/env python3
"""Run ONE terminal experiment; own planner/logger/bag processes and preserve failures."""
import argparse,hashlib,json,os,re,signal,subprocess,sys,tarfile,time
from datetime import datetime
from pathlib import Path
from install import verify

def stop(process):
    if process is None:return None
    if process.poll() is None:
        try:os.killpg(process.pid,signal.SIGINT)
        except ProcessLookupError:return process.wait()
        try:process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            try:os.killpg(process.pid,signal.SIGTERM)
            except ProcessLookupError:return process.wait()
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:os.killpg(process.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                process.wait()
    return process.returncode

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--repeat',type=int,choices=(1,2,3),default=1)
    p.add_argument('--tag',default='')
    p.add_argument('--brake-test', action='store_true',
                   help='Simulation diagnostic: inject an abort during the inbound straight')
    a=p.parse_args()
    if a.tag and not re.fullmatch('[A-Za-z0-9_-]+',a.tag):p.error('tag must use letters/numbers/_/-')
    if os.name!='posix':raise SystemExit('Run this launcher on Ubuntu with ROS, not Windows.')
    root=a.root.expanduser().resolve();bundle=Path(__file__).resolve().parent
    verify(root,bundle,installed=True)
    code=root/'YOPO';runs=root/'stage13_diagnostic_experiment/runs'
    run_id='S13D_R_w4_v4_r1_z2_trial%02d'%a.repeat+('_'+a.tag if a.tag else '')
    if a.brake_test:
        run_id += '_brakecheck'
    folder=runs/run_id
    if folder.exists():raise SystemExit('Result exists; keep it and use a new --tag.')
    weight=code/'saved/YOPO_1/epoch50.pth'
    if not weight.is_file() or hashlib.sha256(weight.read_bytes()).hexdigest()!='09ec31094ed83e09702efc1facf18076564ebbe1afc164960c41036e16ba229f':
        raise SystemExit('Model differs from checked baseline YOPO_1/epoch50.pth.')
    import rospy,rosgraph,roslib.packages
    rospy.init_node('terminal_supervisor',anonymous=True,disable_signals=True)
    pubs=dict(rosgraph.Master(rospy.get_name()).getSystemState()[0])
    from std_msgs.msg import String
    if pubs.get('/so3_control/pos_cmd') != ['/s10v2_guard']:
        raise SystemExit('Start terminal 1 with run_sim.py; expected sole controller-command publisher s10v2_guard.')
    initial_guard = json.loads(rospy.wait_for_message('/s10v2/guard', String, timeout=3).data)
    if initial_guard['phase'] != 'IDLE':
        raise SystemExit('Restart simulation and guard for a new flight.')
    abort_pub = rospy.Publisher('/s10v2/abort', String, queue_size=1, latch=True)
    if pubs.get('/s10v2/reference') or pubs.get('/terminal/status'):
        raise SystemExit('An old planner is running. Stop it and restart the simulator first.')
    if not pubs.get('/sim/odom') or not pubs.get('/depth_image') or not pubs.get('/so3_cmd'):
        raise SystemExit('Start simulator/controller and verified stage-7 sensor first.')
    record_nodes=roslib.packages.find_node('rosbag','record') or []
    if len(record_nodes)!=1:raise SystemExit('Expected exactly one rosbag record executable: '+str(record_nodes))
    runs.mkdir(parents=True,exist_ok=True)
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    session=root/'stage13_diagnostic_experiment/sessions'/(run_id+'_'+stamp)
    session.mkdir(parents=True,exist_ok=False)
    record=session/'flight.bag'
    handles=[];planner=logger=bag=None
    summary=dict(run_id=run_id,abnormal_reason=None,bag_finalized=False,
                 start_wall_time=time.time(),events=[],variant='S13D_right_diag_v1')
    summary['brake_test_requested'] = a.brake_test
    odom_sample = [None]
    if a.brake_test:
        from nav_msgs.msg import Odometry
        def save_odom(msg):
            odom_sample[0] = msg
        rospy.Subscriber('/sim/odom', Odometry, save_odom, queue_size=1)
    def event(name,**extra):summary['events'].append(dict(event=name,wall_time=time.time(),**extra))
    def start(name,args):
        handle=(session/(name+'.log')).open('w',encoding='utf-8');handles.append(handle)
        child=subprocess.Popen(args,cwd=str(code),stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
        event(name+'_started',pid=child.pid);return child
    try:
        rospy.set_param('/stage6/planner_ready',False)
        # Own the real recorder process. The Python rosbag CLI can exit after
        # forwarding SIGINT before its child has finished flushing the bag.
        bag=start('rosbag',[record_nodes[0],'-O',str(record),
             '/sim/odom','/sim/imu','/so3_control/pos_cmd','/so3_cmd','/move_base_simple/goal',
             '/yopo/inference_ms','/terminal/status','/height/status','/stage7/buildings','/s10v2/reference','/s10v2/guard','/s10v2/abort','/rosout','__name:=terminal_experiment_bag'])
        deadline=time.monotonic()+15
        while not Path(str(record)+'.active').exists():
            if bag.poll() is not None:raise RuntimeError('rosbag_start_failed; see rosbag.log')
            if time.monotonic()>deadline:raise RuntimeError('rosbag_start_timeout')
            time.sleep(.1)
        planner=start('planner',[sys.executable,str(code/'test_yopo_s13_diagnostic.py'),'--trial=1','--epoch=50','--speed','4','--goal-radius','1'])
        print('Loading planner. Wait; do not open another planner or rosbag terminal.',flush=True)
        deadline=time.monotonic()+90
        while not rospy.get_param('/stage6/planner_ready',False):
            if planner.poll() is not None:raise RuntimeError('planner_start_failed; see planner.log')
            if bag.poll() is not None:raise RuntimeError('rosbag_exited_before_goal')
            if time.monotonic()>deadline:raise RuntimeError('planner_ready_timeout')
            time.sleep(.2)
        if Path(rospy.get_param('/stage6/planner_file','')).resolve()!=code/'test_yopo_s13_diagnostic.py':
            raise RuntimeError('wrong_planner_ready')
        logger=start('logger',[sys.executable,str(code/'s13_diagnostic_logger.py'),'--root',str(root),'--out-dir',str(runs),
              '--run-id',run_id,'--speed','4','--goal-radius','1','--body-radius','.35','--post-seconds','10','--timeout','120'])
        print('ONE FLIGHT STARTING. Planner, logger and bag are managed automatically.',flush=True)
        deadline=time.monotonic()+180;last_mode=None;next_update=0
        while logger.poll() is None:
            msg = odom_sample[0]
            if a.brake_test and msg is not None and 'injected_speed_mps' not in summary:
                pos,vel = msg.pose.pose.position,msg.twist.twist.linear
                speed = (vel.x**2+vel.y**2+vel.z**2)**.5
                if (msg.header.frame_id=='world' and 0<=rospy.Time.now().to_sec()-msg.header.stamp.to_sec()<.25
                        and 3<=pos.x<=12 and abs(pos.y)<1.5 and speed>=.8):
                    summary['injected_speed_mps'] = speed
                    abort_pub.publish(String(data='injected_brake_test'))
                    event('injected_brake_test', speed_mps=speed)
            if planner.poll() is not None:raise RuntimeError('planner_exited_during_recording')
            if bag.poll() is not None:raise RuntimeError('rosbag_exited_during_recording')
            if time.monotonic()>deadline:raise RuntimeError('experiment_wall_timeout')
            if time.monotonic()>next_update:
                mode=rospy.get_param('/terminal/mode','waiting')
                if mode!=last_mode:print('MODE:',mode,flush=True);last_mode=mode
                next_update=time.monotonic()+.5
            time.sleep(.1)
        summary['logger_returncode']=logger.returncode
        event('logger_exited',returncode=logger.returncode)
        run_meta=folder/'run.json'
        if not run_meta.is_file() or json.loads(run_meta.read_text())['status']!='finished':
            raise RuntimeError('logger_did_not_finalize; see logger.log')
        summary['finish_reason']=json.loads(run_meta.read_text())['finish_reason']
        print('Logger finished:',summary['finish_reason'],'; closing rosbag automatically.',flush=True)
    except KeyboardInterrupt:
        summary['abnormal_reason']='user_interrupted_supervisor'
        print('Interrupted. Saving available evidence...',flush=True)
    except Exception as exc:
        summary['abnormal_reason']=str(exc)
        print('Experiment stopped:',exc,flush=True)
    finally:
        if summary['abnormal_reason'] or (logger is not None and summary.get('finish_reason') not in ('post_entry_window_complete','fault_stop_confirmed')):
            abort_pub.publish(String(data=summary['abnormal_reason'] or 'recorder_finished_early'))
            deadline = time.monotonic()+12
            while time.monotonic()<deadline and not rospy.is_shutdown():
                try:
                    guard = json.loads(rospy.wait_for_message('/s10v2/guard', String, timeout=.5).data)
                except rospy.ROSException:
                    continue
                summary['guard_cleanup'] = guard
                if guard['phase']=='IDLE' or (guard['phase']=='HOLD' and guard['stopped']):
                    break
                time.sleep(.08)
        if logger is not None and logger.poll() is None:
            stop(logger);event('logger_stopped')
        if logger is not None:summary['logger_returncode']=logger.returncode
        # Finalize the bag while the planner is still alive, then stop planner.
        summary['bag_returncode']=stop(bag);event('bag_closed')
        summary['planner_returncode']=stop(planner);event('planner_stopped')
        for handle in handles:handle.close()
        summary['bag_finalized']=bool(bag is not None and summary['bag_returncode']==0
            and record.is_file() and record.stat().st_size>4096 and not Path(str(record)+'.active').exists())
        if record.exists():summary['bag_sha256']=hashlib.sha256(record.read_bytes()).hexdigest()
        summary['end_wall_time']=time.time()
        (session/'supervisor.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    if folder.is_dir():
        (folder/'supervisor.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
        try:
            subprocess.run([sys.executable,str(code/'analyze_s13_diagnostic.py'),str(folder)],check=True)
        except subprocess.CalledProcessError:
            print('Analysis did not complete; raw evidence will still be packaged.',flush=True)
    export=root/'stage13_diagnostic_experiment'/(run_id+'_results_'+stamp+'.tar.gz')
    with tarfile.open(export,'w:gz') as tf:
        if folder.is_dir():tf.add(folder,arcname='runs/'+run_id)
        tf.add(session,arcname='session')
        tf.add(bundle/'manifest.json',arcname='package_manifest.json')
    print('\nRESULT PACKAGE:',export,flush=True)
    print('Bag is included. Stop the sensor, simulator and RViz terminals now.',flush=True)
    if summary['abnormal_reason'] or not summary['bag_finalized']:raise SystemExit(2)
    metrics = folder/'metrics.json'
    if metrics.is_file():
        result = json.loads(metrics.read_text(encoding='utf-8'))
        print('TASK SUCCESS:', result.get('task_success',False), flush=True)
        print('DIAGNOSTIC COVERAGE:', result.get('diagnostic_coverage_valid',False), flush=True)
        if a.brake_test:
            print('BRAKE TEST CONFIRMED:', bool(result.get('brake_test_confirmed')), flush=True)
        print('Keep and send this result package even if TASK SUCCESS is False.', flush=True)

if __name__=='__main__':main()
