#!/usr/bin/env python3
"""Start the S10 simulator and keep its independent command watchdog alive until Ctrl+C."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

BUNDLE = Path(__file__).resolve().parent
sys.path.insert(0, str(BUNDLE/'YOPO'))
import numpy as np
from rightcorner_geometry import load_scene
from rightcorner_speed4_guidance import Brake, Passage
from install import verify


class Guard:
    def __init__(self, scene):
        import rospy
        from quadrotor_msgs.msg import PositionCommand
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String
        self.ros = rospy
        self.command_type = PositionCommand
        self.string_type = String
        self.lock = threading.RLock()
        self.scene = scene
        self.p = self.v = None
        self.stamp = self.last_odom = self.last_ref = None
        self.armed = self.brake = self.reason = None
        self.was_held = False
        self.yaw = 0.
        self.still_since = self.still_stamp = None
        self.confirmed = False
        self.passage = Passage()
        self.last_status = -1.
        self.out = rospy.Publisher('/so3_control/pos_cmd', PositionCommand, queue_size=1)
        self.status = rospy.Publisher('/s10v2/guard', String, queue_size=10, latch=True)
        rospy.Subscriber('/sim/odom', Odometry, self.odom, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('/s10v2/reference', PositionCommand, self.reference, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('/s10v2/abort', String, lambda m:self.stop(m.data), queue_size=2)
        rospy.Subscriber('/terminal/status', String, self.mode, queue_size=10)
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.goal, queue_size=1)

    def goal(self, msg):
        with self.lock:
            if self.armed is None:
                self.armed = time.monotonic()

    def mode(self, msg):
        status = json.loads(msg.data)
        with self.lock:
            if status['mode'] == 'FAULT':
                self.stop(status.get('detail') or 'planner_fault')
            if status['mode'] == 'HOLD':
                self.was_held = True

    def stop(self, reason):
        with self.lock:
            if self.armed is None or self.reason is not None:
                return
            self.reason = reason
            self.last_status = -1.
            self.ros.logwarn('S10 GUARD: %s', reason)

    def odom(self, msg):
        with self.lock:
            p = np.array([getattr(msg.pose.pose.position,k) for k in 'xyz'])
            v = np.array([getattr(msg.twist.twist.linear,k) for k in 'xyz'])
            stamp = msg.header.stamp.to_sec()
            age = self.ros.Time.now().to_sec()-stamp
            if (msg.header.frame_id != 'world' or not 0 <= age < .25
                    or not np.isfinite([p,v]).all() or (self.stamp is not None and stamp <= self.stamp)):
                self.stop('invalid_odometry')
                self.confirmed = False
                self.still_since = None
                return
            self.p,self.v,self.stamp,self.last_odom = p,v,stamp,time.monotonic()
            if self.armed is not None and self.reason is None:
                issue = self.passage.observe(p,self.scene)
                if issue:
                    self.stop(issue)
            if self.brake is None:
                return
            still = (time.monotonic()-self.brake_start >= self.brake.duration
                     and np.linalg.norm(v) <= .3 and np.linalg.norm(p-self.brake.anchor) <= .30)
            if not still or self.still_stamp is None or stamp-self.still_stamp > .05:
                self.still_since = None
            if still and self.still_since is None:
                self.still_since = stamp
            self.still_stamp = stamp
            self.confirmed = self.still_since is not None and stamp-self.still_since >= 1.

    def reference(self, msg):
        with self.lock:
            if self.reason is not None or self.armed is None:
                return
            values = [getattr(vec,k) for vec in (msg.position,msg.velocity,msg.acceleration) for k in 'xyz']
            if (not np.isfinite(values+[msg.yaw,msg.yaw_dot]).all()
                    or not 0 <= self.ros.Time.now().to_sec()-msg.header.stamp.to_sec() < .25):
                self.stop('invalid_reference')
                return
            self.last_ref = time.monotonic()
            self.yaw = msg.yaw
            self.out.publish(msg)

    def tick(self):
        now = time.monotonic()
        with self.lock:
            if self.armed is not None:
                if self.last_odom is None or now-self.last_odom > .25:
                    self.stop('odometry_timeout')
                    self.confirmed = False
                    self.still_since = None
                elif self.last_ref is None and now-self.armed > .8:
                    self.stop('first_reference_timeout')
                elif self.last_ref is not None and now-self.last_ref > .25:
                    self.stop('hold_after_planner_exit' if self.was_held else 'reference_timeout')
            if self.reason and self.p is not None:
                if self.brake is None:
                    velocity = self.v if now-self.last_odom < .25 else np.zeros(3)
                    self.brake = Brake(self.p,velocity,self.scene)
                    self.brake_start = now
                p,v,a = self.brake.sample(now-self.brake_start)
                msg = self.command_type()
                msg.header.stamp = self.ros.Time.now()
                msg.header.frame_id = 'world'
                msg.trajectory_flag = msg.TRAJECTORY_STATUS_EMPTY
                for vec,values in ((msg.position,p),(msg.velocity,v),(msg.acceleration,a)):
                    vec.x,vec.y,vec.z = map(float,values)
                msg.yaw = self.yaw
                self.out.publish(msg)
            if now-self.last_status >= .1:
                phase = 'IDLE' if self.armed is None else 'PASS'
                if self.reason:
                    phase = ('NO_POSE' if self.brake is None else
                             'BRAKE' if now-self.brake_start < self.brake.duration else 'HOLD')
                data = dict(phase=phase, reason=self.reason, stopped=self.confirmed,
                            anchor=None if self.brake is None else self.brake.anchor.tolist(),
                            profile=None if self.brake is None else self.brake.profile)
                self.status.publish(self.string_type(data=json.dumps(data)))
                self.last_status = now


def main():
    import rosgraph
    import rospy
    parser = argparse.ArgumentParser()
    parser.add_argument('--root',required=True,type=Path)
    args = parser.parse_args()
    verify(args.root.resolve(),BUNDLE,installed=True)
    if rosgraph.is_master_online():
        pubs = dict(rosgraph.Master('/s10v2_check').getSystemState()[0])
        if pubs.get('/sim/odom') or pubs.get('/so3_control/pos_cmd'):
            raise SystemExit('Stop the previous simulator, watchdog and planner before restarting.')
    proc = subprocess.Popen(['roslaunch','so3_quadrotor_simulator','simulator_attitude_control.launch'],
                            start_new_session=True)
    try:
        end = time.monotonic()+30
        while not rosgraph.is_master_online():
            if proc.poll() is not None or time.monotonic() > end:
                raise RuntimeError('Simulator/master did not start')
            time.sleep(.1)
        rospy.init_node('s10v2_guard',disable_signals=True)
        guard = Guard(load_scene(BUNDLE/'scene.json'))
        print('S12 RIGHT GUARD READY',flush=True)
        while proc.poll() is None and not rospy.is_shutdown():
            guard.tick()
            time.sleep(.015)
    except KeyboardInterrupt:
        pass
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)

if __name__=='__main__':
    main()

