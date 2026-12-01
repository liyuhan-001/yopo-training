import rospy
import json
from pathlib import Path as FilePath
from std_msgs.msg import String
from narrow_policy import make_plan, eligible, SETTINGS
from narrow_height_policy import project_height, AxisCurve, verify_xy_solvers, HEIGHT_SETTINGS
from narrow_geometry import load_scene
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA,Float32
from threading import RLock
from sensor_msgs.msg import Image

import cv2
import os
import time
import torch
import numpy as np
import argparse
from scipy.spatial.transform import Rotation as R

from config.config import cfg
from control_msg import PositionCommand
from policy.yopo_network import YopoNetwork
from policy.poly_solver import *
from policy.state_transform import *

try:
    from torch2trt import TRTModule
except ImportError:
    print("tensorrt not found.")


class YopoNet:
    def __init__(self, config, weight):
        self.config = config
        rospy.init_node('yopo_net', anonymous=False)
        # Stage 6: parameters are set before primitive/state-transform construction.
        self.goal_radius = float(config['goal_radius'])
        self.goal_received = False
        cfg['velocity'] = float(config['speed'])
        rospy.set_param('/stage6/planner_ready', False)
        rospy.set_param('/stage6/goal_received', False)
        # load params
        cfg["train"] = False
        self.height = cfg['image_height']
        self.width = cfg['image_width']
        self.min_dis, self.max_dis = 0.04, 20.0
        self.goal = np.array(self.config['goal'])
        self.plan_from_reference = self.config['plan_from_reference']
        self.use_trt = self.config['use_tensorrt']
        self.verbose = self.config['verbose']
        self.visualize = self.config['visualize']
        self.Rotation_bc = R.from_euler('ZYX', [0, self.config['pitch_angle_deg'], 0], degrees=True).as_matrix()
        self.device = "cuda" if torch.cuda.is_available() else "cpu"

        # variables
        self.odom = Odometry()
        self.odom_init = False
        self.last_yaw = 0.0
        self.ctrl_dt = 0.02
        self.ctrl_time = None
        self.desire_init = False
        self.arrive = False
        self.desire_pos = None
        self.desire_vel = None
        self.desire_acc = None
        self.optimal_poly_x = None
        self.optimal_poly_y = None
        self.optimal_poly_z = None
        self.lock = RLock()
        self.last_control_msg = None
        self.state_transform = StateTransform()
        self.lattice_primitive = LatticePrimitive.get_instance()
        self.traj_time = self.lattice_primitive.segment_time

        # eval
        self.time_forward = 0.0
        self.time_process = 0.0
        self.time_prepare = 0.0
        self.time_interpolation = 0.0
        self.time_visualize = 0.0
        self.count = 0
        self.depth_fps = 30  # used only as processing time tolerance for printing logs

        # Load Network
        if self.use_trt:
            self.policy = TRTModule()
            self.policy.load_state_dict(torch.load(weight))
        else:
            state_dict = torch.load(weight, weights_only=True)
            self.policy = YopoNetwork()
            self.policy.load_state_dict(state_dict)
            self.policy = self.policy.to(self.device)
            self.policy.eval()
        self.warm_up()
        self.terminal_plan = None
        self.terminal_mode = 'CRUISE'
        self.terminal_start = None
        self.terminal_yaw = 0.0
        self.terminal_try = -100.0
        self.terminal_status_time = -100.0
        self.terminal_scene = load_scene(FilePath(__file__).parent/'narrow_scene.json')
        self.height_pub = rospy.Publisher('/height/status', String, queue_size=100)
        self.height_reference_stamp = None
        rospy.set_param('/height/version', HEIGHT_SETTINGS['version'])
        rospy.set_param('/height/settings', HEIGHT_SETTINGS)
        self.terminal_pub = rospy.Publisher('/terminal/status', String, queue_size=10, latch=True)
        rospy.set_param('/terminal/version', SETTINGS['version'])
        rospy.set_param('/terminal/settings', SETTINGS)
        rospy.set_param('/terminal/plan', {})
        rospy.set_param('/terminal/mode', 'CRUISE')

        # ros publisher
        self.lattice_traj_pub = rospy.Publisher("/yopo_net/lattice_trajs_visual", MarkerArray, queue_size=1)
        self.best_traj_pub = rospy.Publisher("/yopo_net/best_traj_visual", Path, queue_size=1)
        self.all_trajs_pub = rospy.Publisher("/yopo_net/trajs_visual", MarkerArray, queue_size=1)
        self.ctrl_pub = rospy.Publisher(self.config["ctrl_topic"], PositionCommand, queue_size=1)
        self.inference_time_pub = rospy.Publisher("/yopo/inference_ms",Float32,queue_size=10)
        # ros subscriber
        self.odom_sub = rospy.Subscriber(self.config['odom_topic'], Odometry, self.callback_odometry, queue_size=1, tcp_nodelay=True)
        self.depth_sub = rospy.Subscriber(self.config['depth_topic'], Image, self.callback_depth, queue_size=1, tcp_nodelay=True)
        self.goal_sub = rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.callback_set_goal, queue_size=1)
        # ros timer
        rospy.sleep(1.0)  # wait connection...
        self.timer_ctrl = rospy.Timer(rospy.Duration(self.ctrl_dt), self.control_pub)
        rospy.set_param('/stage6/target_speed', float(cfg['velocity']))
        rospy.set_param('/stage6/goal_radius', self.goal_radius)
        rospy.set_param('/stage6/planner_file', os.path.abspath(__file__))
        rospy.set_param('/stage6/weight_file', os.path.abspath(weight))
        rospy.set_param('/stage6/plan_from_reference', bool(self.plan_from_reference))
        self.emit_terminal_status(force=True)
        rospy.set_param('/stage6/planner_ready', True)
        print("STAGE6 READY: speed=%.3f m/s, radius=%.3f m; waiting for goal" %
              (float(cfg['velocity']), self.goal_radius), flush=True)
        print("YOPO Net Node Ready!")
        rospy.spin()

    def callback_set_goal(self, data):
        self.goal = np.asarray([data.pose.position.x, data.pose.position.y, 2])
        self.arrive = False
        self.goal_received = True
        rospy.set_param("/stage6/goal_received", True)
        print(f"New Goal: ({data.pose.position.x:.1f}, {data.pose.position.y:.1f})")

    # the first frame
    def callback_odometry(self, data):
        self.odom = data
        if not self.desire_init:
            self.desire_pos = np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
            self.desire_vel = np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
            self.desire_acc = np.array((0.0, 0.0, 0.0))
            ypr = R.from_quat([self.odom.pose.pose.orientation.x, self.odom.pose.pose.orientation.y,
                               self.odom.pose.pose.orientation.z, self.odom.pose.pose.orientation.w]).as_euler('ZYX', degrees=False)
            self.last_yaw = ypr[0]
        self.odom_init = True

        pos = np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
        if self.goal_received and np.linalg.norm(pos - self.goal) < self.goal_radius and not self.arrive:
            print("Arrive!")
            self.arrive = True

    def process_odom(self):
        # Rwb -> Rwc -> Rcw
        Rotation_wb = R.from_quat([self.odom.pose.pose.orientation.x, self.odom.pose.pose.orientation.y,
                                   self.odom.pose.pose.orientation.z, self.odom.pose.pose.orientation.w]).as_matrix()
        self.Rotation_wc = np.dot(Rotation_wb, self.Rotation_bc)
        Rotation_cw = self.Rotation_wc.T

        # vel and acc
        vel_w = self.desire_vel if self.plan_from_reference else np.array([self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z])
        vel_c = np.dot(Rotation_cw, vel_w)
        acc_w = self.desire_acc
        acc_c = np.dot(Rotation_cw, acc_w)

        # goal_dir
        goal_w = self.goal - self.desire_pos
        goal_c = np.dot(Rotation_cw, goal_w)

        obs = np.concatenate((vel_c, acc_c, goal_c), axis=0).astype(np.float32)
        return self.state_transform.normalize_obs_cpu(obs[None, :])

    @torch.inference_mode()
    def callback_depth(self, data):
        if self.terminal_plan is not None or self.terminal_mode == 'FAULT':
            return
        if not self.odom_init or not self.goal_received: return

        # 1. Depth Image Process (Be careful with the depth units in your application)
        time0 = time.time()
        if data.encoding == "32FC1":    # Simulator, meter
            depth = np.frombuffer(data.data, dtype=np.float32).reshape(data.height, data.width)
        elif data.encoding == "16UC1":  # RealSense, millimeter
            depth = np.frombuffer(data.data, dtype=np.uint16).reshape(data.height, data.width).astype(np.float32) / 1000.0
        else:
            raise ValueError(f"Unsupported depth encoding: {data.encoding}. Expected '32FC1' or '16UC1'.")

        if depth.shape[0] != self.height or depth.shape[1] != self.width:
            depth = cv2.resize(depth, (self.width, self.height), interpolation=cv2.INTER_NEAREST)
        depth = np.minimum(depth, self.max_dis) / self.max_dis

        # interpolated the nan value (experiment shows that treating nan directly as 0 produces similar results)
        nan_mask = np.isnan(depth) | (depth < self.min_dis / self.max_dis)
        interpolated_image = cv2.inpaint(np.uint8(depth * 255), np.uint8(nan_mask), 1, cv2.INPAINT_NS)
        interpolated_image = interpolated_image.astype(np.float32) / 255.0
        depth = interpolated_image.reshape([1, 1, self.height, self.width])
        # cv2.imshow("1", depth[0][0])
        # cv2.waitKey(1)

        # 2. YOPO Network Inference
        # input prepare
        time1 = time.time()
        depth_input = torch.from_numpy(depth).to(self.device, non_blocking=True)  # (non_blocking: copying speed 3x)
        obs_norm = self.process_odom()
        obs_input = self.state_transform.prepare_input_cpu(obs_norm)
        obs_input = torch.from_numpy(obs_input).to(self.device, non_blocking=True)
        # torch.cuda.synchronize()

        time2 = time.time()

        # 等待输入数据传输完成，避免把之前排队的 GPU 工作算进推理时间
        if self.device == "cuda":
            torch.cuda.synchronize()

        inference_start = time.perf_counter()
        endstate_pred, score_pred = self.policy(depth_input, obs_input)

        # CUDA 运算是异步的；同步后计时才包含完整的 GPU 前向计算
        if self.device == "cuda":
            torch.cuda.synchronize()

        inference_ms = (time.perf_counter() - inference_start) * 1000.0
        self.inference_time_pub.publish(Float32(data=inference_ms))

        # 转回 CPU，供后续 NumPy 后处理使用
        endstate_pred = endstate_pred.cpu().numpy()
        score_pred = score_pred.cpu().numpy()
        time3 = time.time()

        # 3. Post-Processing
        # Replacing PyTorch operation on CUDA with NumPy operation on CPU (speed increased by 10x)
        endstate, score = self.process_output(endstate_pred, score_pred, return_all_preds=self.visualize)
        # Vectorization: transform the prediction(P V A in body frame) to the world frame with the attitude (without the position)
        endstate_c = endstate.reshape(-1, 3, 3).transpose(0, 2, 1)  # [N, 9] -> [N, 3, 3] -> [px vx ax, py vy ay, pz vz az]
        endstate_w = np.matmul(self.Rotation_wc, endstate_c)

        action_id = np.argmin(score) if self.visualize else 0
        with self.lock:  # Python3.8: threads are scheduled using time slices, add the lock to ensure safety
            start_pos = self.desire_pos if self.plan_from_reference else np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
            start_vel = self.desire_vel if self.plan_from_reference else np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
            # An inference callback may finish after the timer has handed off.
            if self.terminal_plan is not None or self.terminal_mode == 'FAULT':
                return
            height_result = self.prepare_height_reference(start_pos, start_vel, endstate_w[action_id], int(action_id), float(np.ravel(score)[action_id]))
            if height_result is None:
                return
            height_curve, checked_coefficients = height_result
            self.optimal_poly_x = Poly5Solver(start_pos[0], start_vel[0], self.desire_acc[0], endstate_w[action_id, 0, 0] + start_pos[0],
                                              endstate_w[action_id, 0, 1], endstate_w[action_id, 0, 2], self.traj_time)
            self.optimal_poly_y = Poly5Solver(start_pos[1], start_vel[1], self.desire_acc[1], endstate_w[action_id, 1, 0] + start_pos[1],
                                              endstate_w[action_id, 1, 1], endstate_w[action_id, 1, 2], self.traj_time)
            try:
                verify_xy_solvers(self.optimal_poly_x, self.optimal_poly_y, checked_coefficients, self.traj_time)
            except ValueError as exc:
                self.height_fault(str(exc))
                return
            self.optimal_poly_z = height_curve
            self.height_reference_stamp = rospy.Time.now().to_sec()
            self.ctrl_time = 0.0
        time4 = time.time()
        self.visualize_trajectory(score_pred, endstate_w)
        time5 = time.time()

        self.print_time(time0, time1, time2, time3, time4, time5)

    def cruise_control_pub(self, _timer):
        if not self.goal_received:
            return
        if self.ctrl_time is None or self.ctrl_time > self.traj_time:
            return
        # Terminal arrival/hold is handled by control_pub; do not freeze a moving command.

        with self.lock:  # Python3.8: threads are scheduled using time slices, add the lock to ensure safety and publish frequency
            self.ctrl_time += self.ctrl_dt
            control_msg = PositionCommand()
            control_msg.header.stamp = rospy.Time.now()
            control_msg.trajectory_flag = control_msg.TRAJECTORY_STATUS_READY
            control_msg.position.x = self.optimal_poly_x.get_position(self.ctrl_time)
            control_msg.position.y = self.optimal_poly_y.get_position(self.ctrl_time)
            control_msg.position.z = self.optimal_poly_z.get_position(self.ctrl_time)
            control_msg.velocity.x = self.optimal_poly_x.get_velocity(self.ctrl_time)
            control_msg.velocity.y = self.optimal_poly_y.get_velocity(self.ctrl_time)
            control_msg.velocity.z = self.optimal_poly_z.get_velocity(self.ctrl_time)
            control_msg.acceleration.x = self.optimal_poly_x.get_acceleration(self.ctrl_time)
            control_msg.acceleration.y = self.optimal_poly_y.get_acceleration(self.ctrl_time)
            control_msg.acceleration.z = self.optimal_poly_z.get_acceleration(self.ctrl_time)
            self.desire_pos = np.array([control_msg.position.x, control_msg.position.y, control_msg.position.z])
            self.desire_vel = np.array([control_msg.velocity.x, control_msg.velocity.y, control_msg.velocity.z])
            self.desire_acc = np.array([control_msg.acceleration.x, control_msg.acceleration.y, control_msg.acceleration.z])
            goal_dir = self.goal - self.desire_pos
            yaw, yaw_dot = calculate_yaw(self.desire_vel, goal_dir, self.last_yaw, self.ctrl_dt)
            self.last_yaw = yaw
            control_msg.yaw = yaw
            control_msg.yaw_dot = yaw_dot
            self.desire_init = True
            self.last_control_msg = control_msg
            self.ctrl_pub.publish(control_msg)

    def height_fault(self, detail):
        self.terminal_mode = 'FAULT'
        self.height_pub.publish(String(data=json.dumps(dict(stamp=rospy.Time.now().to_sec(), status='rejected', detail=detail))))
        self.emit_terminal_status(force=True, detail=detail)

    def prepare_height_reference(self, start_pos, start_vel, selected_endstate, action_id, score):
        if not np.isfinite(score):
            self.height_fault('nonfinite_network_score')
            return None
        projection_start = time.perf_counter()
        try:
            c, info = project_height(start_pos, start_vel, self.desire_acc.copy(), selected_endstate,
                                     self.traj_time, self.terminal_scene)
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.height_fault(str(exc))
            return None
        info.update(stamp=rospy.Time.now().to_sec(), status='accepted', action_id=action_id,
                    projection_ms=(time.perf_counter()-projection_start)*1000,
                    network_score=score, start_position=start_pos.tolist(), start_velocity=start_vel.tolist(),
                    selected_endstate_relative=selected_endstate.tolist(),
                    start_acceleration=self.desire_acc.tolist(), projected_coefficients=c.tolist())
        self.height_pub.publish(String(data=json.dumps(info)))
        return AxisCurve(c[:,2]), c

    def emit_terminal_status(self, force=False, detail=''):
        now = time.monotonic()
        if not force and now-self.terminal_status_time < .2:
            return
        self.terminal_status_time = now
        self.terminal_pub.publish(String(data=json.dumps(dict(mode=self.terminal_mode,
                                  stamp=rospy.Time.now().to_sec(), detail=detail))))
        if force:
            rospy.set_param('/terminal/mode', self.terminal_mode)
            rospy.loginfo('TERMINAL MODE: %s %s', self.terminal_mode, detail)

    def control_pub(self, timer):
        # Serialize handoff with the inference callback. The cruise publisher
        # also uses this re-entrant lock, so nested acquisition is intentional.
        with self.lock:
            return self.control_pub_locked(timer)

    def control_pub_locked(self, timer):
        if not self.goal_received or not self.odom_init:
            self.emit_terminal_status()
            return
        odom = self.odom
        now = rospy.Time.now().to_sec()
        age = now-odom.header.stamp.to_sec()
        if not 0 <= age < .25:
            self.terminal_mode = 'FAULT'
            self.emit_terminal_status(force=True, detail='odometry_not_fresh')
            return
        p = np.array([odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z])
        v = np.array([odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z])
        if not np.all(np.isfinite(np.concatenate([p, v, self.desire_acc]))):
            self.height_fault('nonfinite_actual_state')
            return
        if self.terminal_plan is None and np.linalg.norm(v) > SETTINGS['max_cruise_actual_speed_mps']:
            self.height_fault('actual_cruise_speed_exceeds_diagnostic_limit')
            return
        if self.terminal_plan is None and p[0] >= self.goal[0]:
            self.height_fault('missed_terminal_handoff')
            return
        if abs(p[2]-HEIGHT_SETTINGS['target_m']) > HEIGHT_SETTINGS['tolerance_m']:
            self.height_fault('actual_height_outside_band')
            return
        if (self.terminal_plan is None and self.height_reference_stamp is not None
                and now-self.height_reference_stamp > HEIGHT_SETTINGS['max_cruise_reference_age_s']):
            self.height_fault('height_reference_stale')
            return
        if self.terminal_mode == 'FAULT':
            self.emit_terminal_status()
            return
        if self.terminal_plan is None and eligible(p, v, self.goal):
            self.terminal_try = now
            planning_started = time.perf_counter()
            try:
                candidate = make_plan(p, v, self.desire_acc.copy(), self.goal, self.terminal_scene)
            except (ValueError, np.linalg.LinAlgError) as exc:
                self.height_fault(str(exc))
                return
            planning_ms = (time.perf_counter()-planning_started)*1000
            if rospy.Time.now().to_sec()-odom.header.stamp.to_sec() >= .25:
                self.height_fault('terminal_planning_state_stale')
                return
            if candidate is not None:
                self.terminal_plan = candidate
                self.terminal_start = odom.header.stamp.to_sec()
                self.terminal_yaw = self.last_yaw
                self.terminal_mode = 'TERMINAL'
                rospy.set_param('/terminal/plan', dict(start_ros_time=self.terminal_start,
                                start_position=p.tolist(), start_velocity=v.tolist(),
                                start_acceleration=self.desire_acc.tolist(), planning_ms=planning_ms,
                                duration_s=candidate.duration, coefficients=candidate.c.tolist(),
                                reference_bounds=candidate.bounds))
                self.emit_terminal_status(force=True, detail='checked_quintic_reference')
            else:
                self.terminal_mode = 'FAULT'
                self.emit_terminal_status(force=True, detail='no_feasible_terminal_reference')
                return
        if self.terminal_plan is None:
            self.emit_terminal_status()
            self.cruise_control_pub(timer)
            return
        elapsed = rospy.Time.now().to_sec()-self.terminal_start
        pos, vel, acc = self.terminal_plan.sample(elapsed)
        if np.linalg.norm(p-pos) > SETTINGS['extra_clearance_m']:
            self.terminal_mode = 'FAULT'
            self.emit_terminal_status(force=True, detail='tracking_error_exceeds_clearance_allowance')
            return
        if elapsed >= self.terminal_plan.duration and self.terminal_mode != 'HOLD':
            self.terminal_mode = 'HOLD'
            self.emit_terminal_status(force=True, detail='zero_velocity_zero_acceleration_goal_reference')
        msg = PositionCommand()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'world'
        # Existing NetworkControl dispatches non-READY commands to position feedback.
        msg.trajectory_flag = msg.TRAJECTORY_STATUS_EMPTY
        msg.position.x, msg.position.y, msg.position.z = map(float, pos)
        msg.velocity.x, msg.velocity.y, msg.velocity.z = map(float, vel)
        msg.acceleration.x, msg.acceleration.y, msg.acceleration.z = map(float, acc)
        msg.yaw = self.terminal_yaw
        msg.yaw_dot = 0.0
        self.ctrl_pub.publish(msg)
        self.last_control_msg = msg
        self.emit_terminal_status()

    def process_output(self, endstate_pred, score_pred, return_all_preds=False):
        endstate_pred = endstate_pred.reshape(9, self.lattice_primitive.traj_num).T
        score_pred = score_pred.reshape(self.lattice_primitive.traj_num)

        if not return_all_preds:
            action_id = np.argmin(score_pred)
            lattice_id = self.lattice_primitive.traj_num - 1 - action_id
            endstate = self.state_transform.pred_to_endstate_cpu(endstate_pred[action_id, :][np.newaxis, :], lattice_id)
            score = score_pred[action_id]
        else:
            score = score_pred
            endstate = self.state_transform.pred_to_endstate_cpu(endstate_pred, np.arange(self.lattice_primitive.traj_num-1, -1, -1))

        return endstate, score

    def visualize_trajectory(self, pred_score, pred_endstate):
        dt = self.traj_time / 20.0
        start_pos = self.desire_pos if self.plan_from_reference else np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
        start_vel = self.desire_vel if self.plan_from_reference else np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
        # best predicted trajectory
        if self.best_traj_pub.get_num_connections() > 0:
            t_values = np.arange(0, self.traj_time, dt)
            points_array = np.stack((
                self.optimal_poly_x.get_position(t_values),
                self.optimal_poly_y.get_position(t_values),
                self.optimal_poly_z.get_position(t_values)
            ), axis=-1)
            path = Path()
            path.header.stamp = rospy.Time.now()
            path.header.frame_id = 'world'
            for p in points_array:
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(p[0]), float(p[1]), float(p[2])
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.best_traj_pub.publish(path)
        # lattice primitive
        if self.visualize and self.lattice_traj_pub.get_num_connections() > 0:
            lattice_endstate = self.state_transform.lattice_pos_np
            lattice_endstate = np.dot(lattice_endstate, self.Rotation_wc.T)
            zero_state = np.zeros_like(lattice_endstate)
            lattice_poly_x = Polys5Solver(start_pos[0], start_vel[0], self.desire_acc[0],
                                          lattice_endstate[:, 0] + start_pos[0], zero_state[:, 0], zero_state[:, 0], self.traj_time)
            lattice_poly_y = Polys5Solver(start_pos[1], start_vel[1], self.desire_acc[1],
                                          lattice_endstate[:, 1] + start_pos[1], zero_state[:, 1], zero_state[:, 1], self.traj_time)
            lattice_poly_z = Polys5Solver(start_pos[2], start_vel[2], self.desire_acc[2],
                                          lattice_endstate[:, 2] + start_pos[2], zero_state[:, 2], zero_state[:, 2], self.traj_time)
            t_values = np.arange(0, self.traj_time, dt)
            pts = np.stack((
                lattice_poly_x.get_position(t_values),
                lattice_poly_y.get_position(t_values),
                lattice_poly_z.get_position(t_values)
            ), axis=-1).reshape(-1, t_values.size, 3)
            colors = [ColorRGBA(0.4, 0.4, 0.4, 0.5)] * pts.shape[0]
            self.lattice_traj_pub.publish(self._line_markers(pts, 'lattice', colors, 0.1))
        # all predicted trajectories
        if self.visualize and self.all_trajs_pub.get_num_connections() > 0:
            all_poly_x = Polys5Solver(start_pos[0], start_vel[0], self.desire_acc[0],
                                      pred_endstate[:, 0, 0] + start_pos[0], pred_endstate[:, 0, 1], pred_endstate[:, 0, 2], self.traj_time)
            all_poly_y = Polys5Solver(start_pos[1], start_vel[1], self.desire_acc[1],
                                      pred_endstate[:, 1, 0] + start_pos[1], pred_endstate[:, 1, 1], pred_endstate[:, 1, 2], self.traj_time)
            all_poly_z = Polys5Solver(start_pos[2], start_vel[2], self.desire_acc[2],
                                      pred_endstate[:, 2, 0] + start_pos[2], pred_endstate[:, 2, 1], pred_endstate[:, 2, 2], self.traj_time)
            t_values = np.arange(0, self.traj_time, dt)
            pts = np.stack((
                all_poly_x.get_position(t_values),
                all_poly_y.get_position(t_values),
                all_poly_z.get_position(t_values)
            ), axis=-1).reshape(-1, t_values.size, 3)
            s = np.asarray(pred_score, dtype=float).reshape(-1)
            sn = (s - s.min()) / (s.max() - s.min()) if s.max() - s.min() > 1e-6 else np.full_like(s, 0.5)
            colors = [ColorRGBA(float(x), 1.0 - float(x), 0.0, 0.5) for x in sn]  # low score (best) → green
            self.all_trajs_pub.publish(self._line_markers(pts, 'trajs', colors, 0.1))

    def _line_markers(self, pts, ns, colors, width):
        now = rospy.Time.now()
        msgs = MarkerArray()
        for i, line_pts in enumerate(pts):
            m = Marker()
            m.header.frame_id = 'world'
            m.header.stamp = now
            m.ns = ns
            m.id = i
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = width
            m.color = colors[i]
            m.points = [Point(float(p[0]), float(p[1]), float(p[2])) for p in line_pts]
            msgs.markers.append(m)
        return msgs

    def print_time(self, time0, time1, time2, time3, time4, time5):
        """
        Performance reference: PyTorch model should take < 5 ms; TensorRT model should take < 1 ms

        Notes:
        - Running program and enabling RViz under WSL greatly increase processing time, and Ubuntu does not have these issues
        - Even with queue_size=1, it may cause message accumulation and lag when processing time exceeds the image frequency
        """
        self.time_interpolation = self.time_interpolation + (time1 - time0)
        self.time_prepare = self.time_prepare + (time2 - time1)
        self.time_forward = self.time_forward + (time3 - time2)
        self.time_process = self.time_process + (time4 - time3)
        self.time_visualize = self.time_visualize + (time5 - time4)
        self.count = self.count + 1

        total_time = (time5 - time0) * 1000
        tolerance = 1000.0 / self.depth_fps
        if total_time > tolerance:
            rospy.logwarn(f"Warn: Processing time {(time5 - time0) * 1000:.2f} ms exceeds {tolerance:.2f} ms, may cause message lag!")
            print(f"\033[34mCurrent Time Consuming:\033[0m "
                  f"depth-interpolation: \033[32m{1000 * (time1 - time0):.2f} ms\033[0m; "
                  f"data-prepare: \033[32m{1000 * (time2 - time1):.2f} ms\033[0m; "
                  f"network-inference: \033[32m{1000 * (time3 - time2):.2f} ms\033[0m; "
                  f"post-process: \033[32m{1000 * (time4 - time3):.2f} ms\033[0m; "
                  f"visualize-trajectory: \033[32m{1000 * (time5 - time4):.2f} ms\033[0m")
        if self.verbose or (total_time > tolerance):
            print(f"\033[34mAverage Time Consuming:\033[0m "
                  f"depth-interpolation: \033[32m{1000 * self.time_interpolation / self.count:.2f} ms\033[0m; "
                  f"data-prepare: \033[32m{1000 * self.time_prepare / self.count:.2f} ms\033[0m; "
                  f"network-inference: \033[32m{1000 * self.time_forward / self.count:.2f} ms\033[0m; "
                  f"post-process: \033[32m{1000 * self.time_process / self.count:.2f} ms\033[0m; "
                  f"visualize-trajectory: \033[32m{1000 * self.time_visualize / self.count:.2f} ms\033[0m")

    def warm_up(self):
        depth = torch.zeros((1, 1, self.height, self.width), dtype=torch.float32, device=self.device)
        obs = torch.zeros((1, 9), dtype=torch.float32, device=self.device)
        obs = self.state_transform.prepare_input(obs)
        endstate_pred, score_pred = self.policy(depth, obs)
        _ = self.state_transform.pred_to_endstate(endstate_pred)


def parser():
    parser = argparse.ArgumentParser()
    parser.add_argument("--use_tensorrt", type=int, default=0, help="use tensorrt or not")
    parser.add_argument("--trial", type=int, default=1, help="trial number")
    parser.add_argument("--epoch", type=int, default=50, help="epoch number")
    parser.add_argument('--speed', type=float, default=2.0)
    parser.add_argument('--goal-radius', type=float, default=1.0)
    return parser


if __name__ == "__main__":
    args = parser().parse_args()
    if args.speed != 2 or args.goal_radius != 1 or args.trial != 1 or args.epoch != 50 or args.use_tensorrt:
        raise ValueError('Narrow v1 is limited to speed=2, goal-radius=1, YOPO_1/epoch50, PyTorch')
    if not (0 < args.speed <= 6):
        raise ValueError('This first-stage experiment accepts 0 < speed <= 6 m/s')
    if not (0 < args.goal_radius <= 5):
        raise ValueError('Use 0 < goal-radius <= 5 m')
    base_dir = os.path.dirname(os.path.abspath(__file__))
    weight = "yopo_trt.pth" if args.use_tensorrt else base_dir + "/saved/YOPO_{}/epoch{}.pth".format(args.trial, args.epoch)
    print("load weight from:", weight)

    settings = {'speed': args.speed, 'goal_radius': args.goal_radius,
                'use_tensorrt': args.use_tensorrt,
                'goal': [30, 0, 2],      # 目标点位置
                'pitch_angle_deg': -0,   # 相机俯仰角(仰为负)
                'odom_topic': '/sim/odom',                   # 里程计话题
                'depth_topic': '/depth_image',               # 深度图话题
                'ctrl_topic': '/so3_control/pos_cmd',        # 控制器话题
                'plan_from_reference': False,   # 从参考状态规划？位置控制器: True, 神经网络直接控制: False
                'verbose': False,               # 打印耗时？
                'visualize': True               # 可视化所有轨迹？(实飞改为False节省计算)
                }
    YopoNet(settings, weight)
