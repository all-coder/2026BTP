#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Doosan M1013: same excitation waypoints as excitation_traj.py, but logs from
# /dsr01m1013/joint_states (sensor_msgs/JointState, ~200Hz) instead of
# /dsr01m1013/state (~100Hz), for denser data going into the full 72-parameter
# identification (identify_dynamics.py).
#
# IMPORTANT: joint_states' `effort` field is NOT guaranteed to be real
# measured torque in Gazebo -- depends on which gazebo_ros_control hardware
# interface the robot's transmissions use. This script prints a runtime
# sanity check (effort std-dev per joint) at the end; if any joint's effort
# is ~0 std-dev the whole run (never varies), that joint's effort is almost
# certainly not real torque and /dsr01m1013/state should be used instead.
#
# Units written to CSV match the existing pipeline: q in DEGREES, qdot in
# DEG/S, tau in N*m (joint_states gives rad / rad_s -- converted here).
#
# Run:  rosrun dsr_example_py excitation_traj_200hz.py
# Output: ~/catkin_ws/id_data_200hz.csv

import rospy
import os, sys, threading, csv
sys.dont_write_bytecode = True
import numpy as np
from sensor_msgs.msg import JointState

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

LOG_FILE = os.path.expanduser("~/catkin_ws/id_data_200hz.csv")
EXPECTED_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

_lock = threading.Lock()
log_rows = []
name_order = None   # resolved once from the first message
name_mismatch_warned = False

def resolve_order(names):
    """Map incoming joint_states name list onto joint1..joint6 order.
    Falls back to raw message order (with a warning) if names don't match
    the expected pattern."""
    global name_mismatch_warned
    idx = []
    try:
        for want in EXPECTED_NAMES:
            idx.append(names.index(want))
        return idx
    except ValueError:
        if not name_mismatch_warned:
            print("[WARN] joint_states names %s don't match expected %s" % (list(names), EXPECTED_NAMES))
            print("[WARN] falling back to raw message order -- verify this is joint1..joint6!")
            name_mismatch_warned = True
        return list(range(6))

def msgJointState_cb(msg):
    global name_order
    t = rospy.get_time()
    if name_order is None:
        name_order = resolve_order(list(msg.name))
    pos = [msg.position[i] for i in name_order]          # rad
    vel = [msg.velocity[i] for i in name_order] if msg.velocity else [0.0]*6   # rad/s
    eff = [msg.effort[i] for i in name_order] if msg.effort else [0.0]*6       # N*m (unverified)
    q_deg  = [np.degrees(x) for x in pos]
    qd_deg = [np.degrees(x) for x in vel]
    with _lock:
        log_rows.append([t] + q_deg + qd_deg + list(eff))

def thread_subscriber():
    rospy.Subscriber('/'+ROBOT_ID + ROBOT_MODEL + '/joint_states', JointState, msgJointState_cb)
    rospy.spin()

def save_csv():
    with _lock:
        rows = list(log_rows)
    header = (["t"] +
             ["q%d" % i for i in range(1, 7)] +
             ["qd%d" % i for i in range(1, 7)] +
             ["tau%d" % i for i in range(1, 7)])
    with open(LOG_FILE, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    print("\nSaved %d samples to %s" % (len(rows), LOG_FILE))

    if len(rows) > 10:
        arr = np.array(rows)
        tau = arr[:, 13:19]
        std = tau.std(axis=0)
        print("\nEffort-field sanity check (std-dev of tau per joint across the whole run):")
        for j in range(6):
            flag = "  <-- SUSPICIOUS: never varies, probably NOT real torque" if std[j] < 1e-6 else ""
            print("  joint%d: std=%.6f N*m%s" % (j + 1, std[j], flag))
        if np.any(std < 1e-6):
            print("\n[WARN] At least one joint's effort never changed. Do not trust this CSV for")
            print("[WARN] identification on that joint -- re-collect using /dsr01m1013/state instead.")

def shutdown():
    save_csv()
    print("[SHUTDOWN] Stopping robot safely...")
    try:
        pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    except Exception:
        pass
    return 0

# Same excitation waypoints as excitation_traj.py (kept identical so this is
# a direct higher-rate replacement of the same training trajectory).
WAYPOINTS = [
    [0,   0,   0,   0,   0,   0],
    [20,  0,   0,   0,   0,   0],
    [20,  30, -20,  0,   0,   0],
    [-20, 30, -40,  30,  0,   0],
    [-20,-20,  20,  30, -30,  0],
    [30, -20,  20, -30,  30,  40],
    [30,  20, -20, -30, -30, -40],
    [0,   40, -30,  40,  40,  0],
    [0,  -40,  30, -40, -40,  0],
    [0,   0,   0,   0,   0,   0],
]

SPEED_PROFILES = [
    (20, 20),
    (40, 40),
    (60, 60),
]

if __name__ == "__main__":
    rospy.init_node('dsr_excitation_traj_200hz')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/'+ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    print("Excitation trajectory starting, logging /joint_states (~200Hz).")
    print("Waypoints: %d" % len(WAYPOINTS))

    for i, wp in enumerate(WAYPOINTS):
        vel, acc = SPEED_PROFILES[i % len(SPEED_PROFILES)]
        print("Waypoint %d/%d  q=%s  vel=%d acc=%d" % (i + 1, len(WAYPOINTS), wp, vel, acc))
        movej(posj(*wp), vel=vel, acc=acc)
        mwait()
        rospy.sleep(0.3)

    print("\nExcitation trajectory complete.")
    save_csv()
    print("Done. Now run: python3 identify_dynamics.py ~/catkin_ws/id_data_200hz.csv")

    movej(posj(0, 0, 0, 0, 0, 0), vel=30, acc=30)
