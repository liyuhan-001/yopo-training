#!/usr/bin/env python3
"""Record a fixed-building run with obstacle clearance and swept-sphere contacts."""
import argparse
import csv
import hashlib
import json
import math
import re
import shutil
import threading
import time
from pathlib import Path

FIELDS = ['stamp', 'elapsed_s', 'x', 'y', 'z', 'vx', 'vy', 'vz',
          'speed_mps', 'goal_error_m', 'entered', 'after_entry_s']


def sha256(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


from stage6_logger import RunData as BaseRunData
from rightcorner_geometry import GeometryTracker, GEOMETRY_FIELDS, load_scene, scene_hash

FIELDS += GEOMETRY_FIELDS


class RunData(BaseRunData):
    def __init__(self, goal, radius, post, timeout, scene, body_radius):
        super().__init__(goal, radius, post, timeout)
        self.geometry = GeometryTracker(scene, body_radius)

    def add(self, stamp, pos, vel):
        row = super().add(stamp, pos, vel)
        if row is None:
            return None
        was_contact = self.geometry.first_contact is not None
        row.update(self.geometry.add(stamp, pos))
        if self.geometry.first_contact and not was_contact:
            print('STAGE7 GEOMETRIC CONTACT: ' + str(self.geometry.first_contact), flush=True)
        if row['outside_domain']:
            self.reason = 'left_evaluation_domain'
        return row


def main():
    import rospy
    from rightcorner_height_policy import HEIGHT_SETTINGS
    from rightcorner_speed4_policy import SETTINGS
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from quadrotor_msgs.msg import PositionCommand, SO3Command
    from std_msgs.msg import String

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--body-radius', type=float, default=0.35)
    p.add_argument('--run-id', required=True)
    p.add_argument('--speed', type=float, required=True)
    p.add_argument('--goal-radius', type=float, required=True)
    p.add_argument('--goal', type=float, nargs=3, default=[20, -25, 2])
    p.add_argument('--post-seconds', type=float, default=10)
    p.add_argument('--timeout', type=float, default=120)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--out-dir', type=Path, required=True)
    a = p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_-]+', a.run_id):
        p.error('run-id must contain only letters, numbers, _ and -')
    if not all(math.isfinite(x) and x > 0 for x in
               [a.speed, a.goal_radius, a.post_seconds, a.timeout]):
        p.error('speed, radius and durations must be finite and positive')
    if not all(math.isfinite(x) for x in a.goal) or a.goal[2] != 2:
        p.error('This checked planner fixes target height at 2 m')
    root = a.root.expanduser().resolve()
    code_dir = Path(__file__).resolve().parent
    if code_dir not in (root, root / 'YOPO') or not (code_dir / 'test_yopo_ros.py').is_file():
        raise SystemExit('Logger must be installed next to test_yopo_ros.py in the project root or its YOPO subfolder')
    scene = load_scene(code_dir / 'rightcorner_scene.json')
    if list(a.goal) != scene['goal']:
        p.error('This package evaluates the fixed scene goal only')
    if not math.isfinite(a.body_radius) or not 0 < a.body_radius <= 1.5:
        p.error('Invalid body radius')
    out = a.out_dir.expanduser().resolve() / a.run_id
    out.mkdir(parents=True, exist_ok=False)
    snap = out / 'snapshot'
    snap.mkdir()
    bundle_name = 'stage12_rightcorner_ready'
    manifest = json.loads((root / bundle_name / 'manifest.json').read_text(encoding='utf-8'))
    relative_paths = sorted(set(manifest['dependencies']) | set(manifest['install'])
                            | {bundle_name + '/' + n for n in ('run_baseline.py','run_adaptive.py','run_trial.py','run_sim.py','run_sensor.py')} | set(manifest['simulator_payload']))
    files = {}
    for rel in relative_paths:
        src = root / rel
        if src.is_file():
            dst = snap / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, dst)
            files[rel] = sha256(src)
        else:
            files[rel] = 'missing'
    meta = vars(a).copy()
    meta.update(root=str(root), code_dir=str(code_dir), out_dir=str(out), files_sha256=files,
                collision_status='pending_geometric_evaluation', scene_sha256=scene_hash(scene),
                body_model_note=scene['body_model_note'],
                time_definition='odometry stamps; t0 is last fresh odometry before goal publish',
                status='preparing', scene=scene['scene_id'])
    shutil.copyfile(code_dir/'rightcorner_scene.json', out/'scene.json')
    def save_meta():
        (out / 'run.json').write_text(json.dumps(meta, indent=2), encoding='utf-8')
    save_meta()
    rospy.init_node('rightcorner_logger', anonymous=False)
    def scene_alive():
        # Fetch the heartbeat BEFORE sampling local time: the RPC may see a
        # heartbeat published after the request started. Reverse order can
        # produce a tiny negative age and falsely terminate a healthy run.
        heartbeat = float(rospy.get_param('/stage7/sensor_heartbeat', 0))
        session = rospy.get_param('/stage7/sensor_session', {})
        ready = rospy.get_param('/stage7/sensor_ready', False)
        loaded_hash = rospy.get_param('/stage7/loaded_scene_sha256', '')
        age = time.time() - heartbeat
        checks = dict(sensor_ready=bool(ready), heartbeat_fresh=0 <= age < 3,
                      scene_hash_matches=session.get('scene_sha256') == scene_hash(scene),
                      loaded_hash_matches=loaded_hash == scene_hash(scene),
                      session_matches=session.get('id') == meta.get('sensor_session', {}).get('id'))
        meta['last_scene_check'] = dict(heartbeat_age_s=age, heartbeat=heartbeat,
                                       session_id=session.get('id'), checks=checks)
        healthy = all(checks.values())
        if not healthy:
            rospy.logwarn('STAGE7 SCENE CHECK FAILED: %s', json.dumps(meta['last_scene_check']))
        return healthy
    meta['sensor_session'] = rospy.get_param('/stage7/sensor_session', {})
    if meta['sensor_session'].get('body_radius_m') != a.body_radius:
        raise SystemExit('Body radius differs between sensor visualization and logger')
    if not scene_alive():
        raise SystemExit('No verified live stage-7 sensor. Start run_sensor.py and wait for MAP VERIFIED.')
    meta['scene_session_verified'] = True

    if not rospy.get_param('/stage6/planner_ready', False):
        raise SystemExit('Planner is not ready; no goal published. Start experiment planner first.')
    for key, expected in [('target_speed', a.speed), ('goal_radius', a.goal_radius)]:
        actual = float(rospy.get_param('/stage6/' + key, float('nan')))
        if not math.isfinite(actual) or abs(actual-expected) > 1e-9:
            raise SystemExit('Planner/logger mismatch for ' + key + '; no goal published')
    planner_file = Path(rospy.get_param('/stage6/planner_file', '')).resolve()
    if planner_file != (code_dir / 'test_yopo_rightcorner_speed4.py').resolve():
        raise SystemExit('Running planner is from a different root; no goal published')
    if rospy.get_param('/stage6/goal_received', True):
        raise SystemExit('Planner already received a goal. Restart simulation and planner for each run.')
    weight = Path(rospy.get_param('/stage6/weight_file'))
    meta['weight_file'] = str(weight)
    meta['weight_sha256'] = sha256(weight)
    meta['plan_from_reference'] = rospy.get_param('/stage6/plan_from_reference')
    meta['use_sim_time'] = rospy.get_param('/use_sim_time', False)
    if rospy.get_param('/terminal/version', '') != SETTINGS['version']:
        raise SystemExit('Wrong terminal planner version')
    meta['terminal_settings'] = rospy.get_param('/terminal/settings')
    if meta['terminal_settings'] != SETTINGS or a.speed != 4 or a.goal_radius != 1:
        raise SystemExit('Tightcorner experiment settings mismatch; no goal published')
    if rospy.get_param('/height/version','') != HEIGHT_SETTINGS['version']:
        raise SystemExit('Wrong height planner version')
    meta['height_settings'] = rospy.get_param('/height/settings',{})
    if meta['height_settings'] != HEIGHT_SETTINGS:
        raise SystemExit('Height settings mismatch')
    meta['guidance'] = 'rounded_centerline_internal_targets_with_checked_candidate_fallback'
    meta['variant'] = 'S12A_guided_la10_v4'

    save_meta()

    lock = threading.RLock()
    state = {'latest': None, 'odom_wall': None, 'depth_wall': None,
             'active': False, 'done': False, 'frame': None,
             'cmd_wall': None, 'so3_wall': None, 'mode_wall': None, 'mode': None,
             'started_wall': None, 'command_samples': 0, 'so3_samples': 0, 'modes_seen': [],
             'height_accepted': 0, 'height_rejected': 0, 'height_wall': None}
    run = RunData(a.goal, a.goal_radius, a.post_seconds, a.timeout, scene, a.body_radius)
    stream = (out / 'odom.csv').open('x', newline='', encoding='utf-8')
    writer = csv.DictWriter(stream, fieldnames=FIELDS)
    writer.writeheader()
    last_flush = [time.monotonic()]
    height_stream = (out/'height.jsonl').open('x',encoding='utf-8')

    def control_health():
        now = time.monotonic()
        ages = {key:None if state[key] is None else now-state[key]
                for key in ('cmd_wall', 'so3_wall', 'mode_wall')}
        healthy = all(age is not None and age < .5 for age in ages.values())
        return healthy, ages

    def finalize(reason):
        if state['done']:
            return
        healthy, ages = control_health()
        if reason in ('post_entry_window_complete', 'no_entry_timeout') and not healthy:
            reason = 'control_stream_missing'
        meta['control_health_at_finish'] = dict(healthy=healthy, ages_s=ages,
              command_samples=state['command_samples'], so3_samples=state['so3_samples'],
              modes_seen=state['modes_seen'], mode=state['mode'])
        meta['terminal_plan'] = rospy.get_param('/terminal/plan', {})
        meta['height_evidence'] = dict(accepted=state['height_accepted'], rejected=state['height_rejected'])
        height_stream.flush()
        height_stream.close()
        state['done'], state['active'] = True, False
        stream.flush()
        stream.close()
        meta.update(status='finished', finish_reason=reason, samples=len(run.rows),
                    first_entry_elapsed_s=None if run.entry_t is None else run.entry_t-run.start_t,
                    goal_region_entered=run.entry_t is not None,
                    observed_duration_s=run.rows[-1]['elapsed_s'] if run.rows else 0,
                    frame_id=state['frame'])
        meta.update(run.geometry.summary())
        save_meta()
        rospy.loginfo('STAGE7 SAVED: %s (%s)', out, reason)

    abort_pub = rospy.Publisher('/s10v2/abort', String, queue_size=1, latch=True)
    state.update(failure=None, guard=None, failure_started=None)
    def finish(reason):
        if state['done']:
            return
        if not state['active']:
            finalize(reason)
        elif reason == 'post_entry_window_complete' and state['failure'] is None and state['mode'] == 'HOLD' and state['guard'] and state['guard']['phase']=='PASS':
            finalize(reason)
        elif state['failure'] is None:
            state['failure'] = reason
            state['failure_started'] = time.monotonic()
            meta['original_failure'] = reason
            abort_pub.publish(String(data=reason))

    def on_guard(msg):
        with lock:
            data = json.loads(msg.data)
            state['guard'] = data
            if state['active'] and data.get('reason'):
                finish(data['reason'])
                meta['guard_at_finish'] = data
                if data['phase']=='HOLD' and data['stopped']:
                    finalize('fault_stop_confirmed')

    def on_odom(msg):
        pos = (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z)
        vel = (msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z)
        sample = (msg.header.stamp.to_sec(), pos, vel)
        with lock:
            if state['active'] and msg.header.frame_id != state['frame']:
                finish('odometry_frame_changed')
                return
            state['latest'], state['odom_wall'] = sample, time.monotonic()
            state['frame'] = msg.header.frame_id
            if not state['active']:
                return
            row = run.add(*sample)
            if row:
                writer.writerow(row)
            if time.monotonic()-last_flush[0] >= 1:
                stream.flush()
                last_flush[0] = time.monotonic()
            if run.reason:
                finish(run.reason)

    def on_depth(_msg):
        state['depth_wall'] = time.monotonic()

    def on_command(_msg):
        with lock:
            state['cmd_wall'] = time.monotonic()
            if state['active']: state['command_samples'] += 1

    def on_so3(_msg):
        with lock:
            state['so3_wall'] = time.monotonic()
            if state['active']: state['so3_samples'] += 1

    def on_mode(msg):
        with lock:
            data = json.loads(msg.data)
            state['mode_wall'] = time.monotonic()
            state['mode'] = data['mode']
            if data['mode'] not in state['modes_seen']: state['modes_seen'].append(data['mode'])
            if state['active'] and data['mode'] == 'FAULT':
                meta['terminal_fault'] = data
                finish('terminal_fault')

    def on_height(msg):
        with lock:
            if not state['active']:
                return
            data = json.loads(msg.data)
            state['height_wall'] = time.monotonic()
            if data.get('status') == 'accepted' and data.get('geometry_checked'):
                state['height_accepted'] += 1
            else:
                state['height_rejected'] += 1
            height_stream.write(json.dumps(data,allow_nan=False)+'\n')

    def shutdown():
        with lock:
            finalize('manual_stop' if state['active'] else 'stopped_before_goal')

    rospy.on_shutdown(shutdown)
    rospy.Subscriber('/s10v2/guard', String, on_guard, queue_size=10)
    rospy.Subscriber('/so3_control/pos_cmd', PositionCommand, on_command, queue_size=100)
    rospy.Subscriber('/so3_cmd', SO3Command, on_so3, queue_size=100)
    rospy.Subscriber('/terminal/status', String, on_mode, queue_size=100)
    rospy.Subscriber('/height/status', String, on_height, queue_size=100)
    rospy.Subscriber('/sim/odom', Odometry, on_odom, queue_size=100)
    rospy.Subscriber('/depth_image', Image, on_depth, queue_size=1)
    goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1, latch=False)
    deadline = time.monotonic() + 30
    while not rospy.is_shutdown():
        now = time.monotonic()
        with lock:
            ready = (state['latest'] is not None and state['odom_wall'] is not None
                     and now-state['odom_wall'] < .2
                     and state['depth_wall'] is not None and now-state['depth_wall'] < 1
                     and state['guard'] is not None and state['guard']['phase']=='IDLE'
                     and abort_pub.get_num_connections() >= 1 and state['mode'] == 'CRUISE'
                     and goal_pub.get_num_connections() >= 2)
        if ready:
            break
        if now > deadline:
            with lock:
                finish('preflight_topics_timeout')
            return
        time.sleep(.05)
    if rospy.is_shutdown():
        return
    with lock:
        stamp, pos, vel = state['latest']
        if (state['frame'] != scene['frame'] or not scene_alive() or math.dist(pos, scene['start']) > .5 or math.sqrt(sum(v*v for v in vel)) > .3
                or math.dist(pos, a.goal) <= a.goal_radius):
            finish('start_state_invalid_reset_simulator')
            return
        row = run.add(stamp, pos, vel)
        if row is None:
            finish(run.reason)
            return
        writer.writerow(row)
        state['active'] = True
        state['started_wall'] = time.monotonic()
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = state['frame'] or 'world'
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = a.goal
        goal.pose.orientation.w = 1.0
        meta.update(status='recording', goal_publish_ros_time=goal.header.stamp.to_sec(),
                    start_odom_stamp=stamp, start_position=list(pos), start_velocity=list(vel))
        save_meta()
        goal_pub.publish(goal)
        rospy.loginfo('STAGE7 START: goal=%s, speed=%.2f, radius=%.2f; recording after entry for %.1fs',
                      a.goal, a.speed, a.goal_radius, a.post_seconds)
    while not rospy.is_shutdown():
        with lock:
            if state['done']:
                break
            if state['failure'] is not None:
                if time.monotonic()-state['failure_started'] > 12:
                    finalize('fault_stop_unconfirmed')
            else:
                if time.monotonic()-state['started_wall'] > 1.0 and not control_health()[0]:
                    finish('control_stream_missing')
                if (time.monotonic()-state['started_wall'] > 1.0 and state['mode'] == 'CRUISE'
                        and (state['height_wall'] is None or time.monotonic()-state['height_wall'] > .5)):
                    finish('height_diagnostics_missing')
                if not scene_alive():
                    finish('scene_session_lost')
                if state['depth_wall'] is None or time.monotonic()-state['depth_wall'] > 3:
                    finish('depth_missing_over_3_wall_seconds')
                if time.monotonic()-state['odom_wall'] > 3:
                    finish('odometry_missing_over_3_wall_seconds')
        time.sleep(.05)


if __name__ == '__main__':
    main()
