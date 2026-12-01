#!/usr/bin/env python3
"""Launch the checked compiled sensor and publish a live, verified scene session."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

BUNDLE = Path(__file__).resolve().parent
sys.path.insert(0, str(BUNDLE/'YOPO'))
from stage7_geometry import load_scene, scene_hash
from install import digest


def main():
    import rospy
    import roslib.packages
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', required=True, type=Path)
    p.add_argument('--cpu', action='store_true')
    p.add_argument('--body-radius', type=float, default=.35,
                   help='Assumed sphere radius; must match run_trial.py')
    a = p.parse_args()
    root = a.root.expanduser().resolve()
    scene = load_scene(BUNDLE/'scene.json')
    import math
    if not math.isfinite(a.body_radius) or not 0 < a.body_radius <= 1.5:
        p.error('Invalid body radius')
    signature = scene_hash(scene)
    manifest = json.loads((BUNDLE/'manifest.json').read_text())
    candidates = [d for d in (root, root/'YOPO') if (d/'test_yopo_ros.py').is_file()]
    if len(candidates) != 1:
        raise SystemExit('Ambiguous planner root')
    for rel in manifest['install']:
        path = candidates[0]/rel[5:] if rel.startswith('YOPO/') else root/rel
        if not path.is_file() or digest(path) != manifest['payload'][rel]:
            raise SystemExit('Installed stage-7 file changed: '+rel)
    exe_name = 'sensor_simulator' if a.cpu else 'sensor_simulator_cuda'
    nodes = roslib.packages.find_node('sensor_simulator', exe_name) or []
    if len(nodes) != 1:
        raise SystemExit('Expected one compiled sensor executable; check source Simulator/devel/setup.bash: '+str(nodes))
    executable = Path(nodes[0]).resolve()
    if root/'Simulator' not in executable.parents:
        raise SystemExit('ROS resolved a sensor binary outside this project: '+str(executable))
    rospy.init_node('stage7_sensor_session', anonymous=True, disable_signals=True)
    if time.time()-float(rospy.get_param('/stage7/sensor_heartbeat', 0)) < 5:
        raise SystemExit('Another stage-7 sensor session is alive; stop it first.')
    # Also reject a manually launched legacy sensor (otherwise /depth_image may mix maps).
    import rosgraph
    publishers = dict(rosgraph.Master(rospy.get_name()).getSystemState()[0])
    if publishers.get('/depth_image'):
        raise SystemExit('Existing /depth_image publisher(s); stop all old sensors first: '+str(publishers['/depth_image']))
    rospy.set_param('/stage7/sensor_ready', False)
    rospy.set_param('/stage7/loaded_scene_sha256', '')
    session = dict(id=str(uuid.uuid4()), scene_sha256=signature,
                   body_radius_m=a.body_radius,
                   binary=str(executable), binary_sha256=hashlib.sha256(executable.read_bytes()).hexdigest())
    from visualization_msgs.msg import Marker, MarkerArray
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Point
    marker_pub = rospy.Publisher('/stage7/buildings', MarkerArray, queue_size=1, latch=True)
    vehicle_pub = rospy.Publisher('/stage7/vehicle', Marker, queue_size=1)
    track_pub = rospy.Publisher('/stage7/actual_path', Marker, queue_size=1)
    markers = MarkerArray()
    for index, box in enumerate(scene['buildings']):
        m = Marker()
        m.header.frame_id = scene['frame']; m.ns = 'buildings'; m.id = index
        m.type = Marker.CUBE; m.action = Marker.ADD; m.pose.orientation.w = 1
        m.pose.position.x, m.pose.position.y, m.pose.position.z = [(x+y)/2 for x,y in zip(box['min'],box['max'])]
        m.scale.x, m.scale.y, m.scale.z = [y-x for x,y in zip(box['min'],box['max'])]
        m.color.r, m.color.g, m.color.b, m.color.a = .25,.45,.65,.8
        markers.markers.append(m)
    for index, (label, point) in enumerate([('start',scene['start']),('goal',scene['goal'])], start=10):
        m = Marker(); m.header.frame_id = scene['frame']; m.ns = label; m.id = index
        m.type = Marker.SPHERE; m.action = Marker.ADD; m.pose.orientation.w = 1
        m.pose.position.x, m.pose.position.y, m.pose.position.z = point
        m.scale.x = m.scale.y = m.scale.z = .4
        m.color.r, m.color.g, m.color.b, m.color.a = (0,1,0,1) if label=='start' else (1,.3,0,1)
        markers.markers.append(m)
    track = Marker(); track.header.frame_id = scene['frame']; track.ns='actual_path'; track.id=0
    track.type=Marker.LINE_STRIP; track.action=Marker.ADD; track.pose.orientation.w=1
    track.scale.x=.06; track.color.r=1; track.color.g=.8; track.color.a=1
    visual_counter=[0]
    def on_odom(msg):
        if msg.header.frame_id != scene['frame']:
            return
        visual_counter[0] += 1
        if visual_counter[0] % 10:
            return
        m=Marker(); m.header=msg.header; m.ns='assumed_body_sphere'; m.id=0
        m.type=Marker.SPHERE; m.action=Marker.ADD; m.pose=msg.pose.pose
        m.scale.x=m.scale.y=m.scale.z=2*a.body_radius
        m.color.r=1; m.color.g=.7; m.color.a=.8
        vehicle_pub.publish(m)
        track.header.stamp=msg.header.stamp
        q=Point(); q.x=msg.pose.pose.position.x; q.y=msg.pose.pose.position.y; q.z=msg.pose.pose.position.z
        track.points.append(q)
        if len(track.points)>20000: track.points=track.points[-20000:]
        track_pub.publish(track)
    rospy.Subscriber('/sim/odom', Odometry, on_odom, queue_size=1)
    child = subprocess.Popen([str(executable)], cwd=str(root/'Simulator'), start_new_session=True)
    def interrupt(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    deadline = time.monotonic()+45
    try:
        while child.poll() is None and not rospy.is_shutdown():
            loaded = rospy.get_param('/stage7/loaded_scene_sha256', '')
            if loaded == signature:
                if not rospy.get_param('/stage7/sensor_ready', False):
                    rospy.set_param('/stage7/sensor_session', session)
                    rospy.set_param('/stage7/sensor_ready', True)
                    marker_pub.publish(markers)
                    print('STAGE7 MAP VERIFIED:', scene['scene_id'], flush=True)
                rospy.set_param('/stage7/sensor_heartbeat', time.time())
            elif time.monotonic() > deadline:
                raise RuntimeError('No matching compiled map marker. Rebuild Simulator; do not start a flight.')
            time.sleep(.2)
        if child.poll() not in (None, 0):
            raise RuntimeError('Sensor exited with code '+str(child.returncode))
    except KeyboardInterrupt:
        pass
    finally:
        try:
            rospy.set_param('/stage7/sensor_ready', False)
            rospy.set_param('/stage7/sensor_heartbeat', 0.)
        except Exception:
            pass
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()


if __name__ == '__main__':
    main()
