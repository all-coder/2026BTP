#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import math
import time
import argparse
import numpy as np

import rclpy
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration as RosDuration
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

from my_doosanscripts.Forward_Kinematics import FK
from my_doosanscripts.paths import linear, circular, helical
from my_doosanscripts.trajectories import transformation, generate_joint_trajectory, compute_derivatives

ACTION_SERVER = "/dsr01/dsr_moveit_controller/follow_joint_trajectory"

# Path parameters (relative to current TCP)
TARGET = np.array([0., 0., 0.5])
RADIUS = 0.2
HEIGHT = 0.1
REV = 1.0

# Mapping of Joints[1..6] in Correct Order
def extract_ordered_joints(msg: JointState):
    for pattern in ([f"joint_{i}" for i in range(1, 7)], [f"J{i}" for i in range(1, 7)]):
        if all(name in msg.name for name in pattern):
            idx = [msg.name.index(name) for name in pattern]
            return np.array([msg.position[i] for i in idx], dtype=np.float64), pattern
    if len(msg.position) >= 6:
        return np.array(msg.position[:6], dtype=np.float64), [f"joint_{i}" for i in range(1, 7)]
    return None, None

def publish_cartesian_path(node, publisher, P, frame_id="base_link"):
    path = Path()
    path.header.frame_id = frame_id
    path.header.stamp = node.get_clock().now().to_msg()
    path.poses = []

    for p in P:
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = float(p[0])
        pose.pose.position.y = float(p[1])
        pose.pose.position.z = float(p[2])
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    publisher.publish(path)

def main(args=None):
    p = argparse.ArgumentParser(description="Action Client Cartesian Trajectory")
    p.add_argument("--path", choices=["line", "circle", "helix"], default="circle")
    p.add_argument("--target", type=float, nargs=3, metavar=("X", "Y", "Z"))
    p.add_argument("--vel", type=float, default=None, help="Given Cartesian TCP velocity (m/s)")
    p.add_argument("--acc", type=float, default=None, help="Given Cartesian TCP acceleration (m/s^2)")
    p.add_argument("--duration", type=float, default=10.0, help="Total motion time (s)")
    p.add_argument("--dt", type=float, default=0.05, help="Time step (s)")
    p.add_argument("--max-jump", type=float, default=15.0, help="Max joint change per sample (deg)")
    p.add_argument("--theta5-min", type=float, default=8.0, help="Wrist singularity guard (deg)")
    p.add_argument("--start-delay", type=float, default=2.0)
    p.add_argument("--dry-run", action="store_true")
    parsed, ros_args = p.parse_known_args(sys.argv[1:] if args is None else args)

    rclpy.init(args=ros_args)
    node = rclpy.create_node('cartesian_action_client', namespace="dsr01")
    log = node.get_logger()

    current_joints = None
    joint_names_detected = [f"joint_{i}" for i in range(1, 7)]

    def joint_callback(msg: JointState):
        nonlocal current_joints, joint_names_detected
        q, names = extract_ordered_joints(msg)
        if q is not None:
            current_joints = q
            joint_names_detected = [f"joint_{i}" for i in range(1, 7)]

    # FIX 1: Added queue size '10' (required 4th argument)
    node.create_subscription(
        JointState, f'/dsr01/joint_states', joint_callback, 10
    )
    
    path_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL
    )
    path_pub = node.create_publisher(Path, '/planned_cartesian_path', path_qos)

    # Spin loop so the callback actually receives the message
    log.info("Waiting for joint state...")
    for _ in range(50):
        rclpy.spin_once(node, timeout_sec=0.1)
        if current_joints is not None:
            break

    if current_joints is None:
        log.error("Did not receive joint state. Is dsr_bringup2 running?")
        node.destroy_node(); rclpy.shutdown(); return
    
    # Anchor the path to the current TCP pose
    q_curr = current_joints
    T_start = FK(q_curr)[0]
    tcp = T_start[:3, 3]
    R_const = T_start[:3, :3]

   # Calculating total path length L (in m)
    if parsed.path == "line":
        target = np.array(parsed.target, dtype=float) if parsed.target is not None else TARGET
        L = float(np.linalg.norm(target - tcp))
    elif parsed.path == "circle":
        L = float(2.0 * np.pi * RADIUS * REV)
    else:  # helix
        L = float(np.hypot(2.0 * np.pi * RADIUS * REV, HEIGHT))

    # Overriding duration T to match your speed/acc limits
    T_motion = parsed.duration
    if parsed.vel is not None and parsed.vel > 0:
        T_motion = max(T_motion if parsed.acc else 0.0, 1.875 * L / parsed.vel)
    if parsed.acc is not None and parsed.acc > 0:
        T_motion = max(T_motion if parsed.vel else 0.0, math.sqrt(5.7735 * L / parsed.acc)) 

    if parsed.path == "line":
        log.info(f"Start TCP: {tcp.round(3).tolist()} m | Target: {target.round(3).tolist()} m")
        t_array, P = linear(tcp, target, T_motion, parsed.dt)
    elif parsed.path == "circle":
        center = tcp - np.array([RADIUS, 0.0, 0.0])
        log.info(f"Start TCP: {tcp.round(3).tolist()} m | Center: {center.round(3).tolist()} m")
        t_array, P = circular(RADIUS, center, REV, T_motion, parsed.dt)
    else:
        center = tcp - np.array([RADIUS, 0.0, 0.0])
        log.info(f"Start TCP: {tcp.round(3).tolist()} m | Center: {center.round(3).tolist()} m")
        t_array, P = helical(RADIUS, HEIGHT, center, REV, T_motion, parsed.dt)
   
    T_list = transformation(P, R_const)
    
    # Joint-space pipeline: IK + guards + derivatives
    qs, err = generate_joint_trajectory(T_list, q_curr, parsed.theta5_min, parsed.max_jump)
    if err:
        log.error(f"Planning failed: {err}")
        node.destroy_node(); rclpy.shutdown(); return
        
    publish_cartesian_path(node, path_pub, P)
    
    for _ in range(3):
        rclpy.spin_once(node, timeout_sec=0.1)
        
    if parsed.dry_run:
        log.info(f"Dry run complete. {len(qs)} waypoints planned, no motion commanded.")
        node.destroy_node(); rclpy.shutdown(); return

    qd, qdd = compute_derivatives(qs, t_array)

    # Making it possible to move:
    msg = JointTrajectory()
    msg.joint_names = joint_names_detected

    for i in range(len(t_array)):
        pt = JointTrajectoryPoint()
        pt.positions = qs[i].tolist()
        pt.velocities = qd[i].tolist()
        pt.accelerations = qdd[i].tolist()

        sec = int(math.floor(t_array[i]))
        nanosec = round((t_array[i] - sec) * 1e9)
        pt.time_from_start = RosDuration(sec=sec, nanosec=nanosec)
        msg.points.append(pt)

    log.warn(f"Executing {parsed.path} trajectory in {parsed.start_delay:.1f} s "
             f"({len(msg.points)} pts, dt={parsed.dt} s)...")

    time.sleep(parsed.start_delay)

    client = ActionClient(node, FollowJointTrajectory, ACTION_SERVER)
    if not client.wait_for_server(timeout_sec=5.0):
        log.error(f"Action server {ACTION_SERVER} not found!")
        node.destroy_node(); rclpy.shutdown(); return

    goal_msg = FollowJointTrajectory.Goal()
    goal_msg.trajectory = msg

    send_goal_future = client.send_goal_async(goal_msg)
    rclpy.spin_until_future_complete(node, send_goal_future)

    goal_handle = send_goal_future.result()
    if not goal_handle.accepted:
        log.error("Trajectory rejected by the controller.")
        node.destroy_node(); rclpy.shutdown(); return

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)

    log.info("Motion execution complete.")
    node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()