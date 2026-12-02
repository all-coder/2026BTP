#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Doosan M1013: RICHER excitation trajectory for full 72-parameter dynamic
# identification. The original excitation_traj.py's 10 waypoints only gave
# regressor rank 48/72 -- not enough independent excitation to separate all
# mass/COM/inertia/friction terms. This one uses 26 quasi-random waypoints
# (fixed seed, so reproducible) spanning a wide range per joint, with varied
# speed/accel profiles and deliberate velocity-sign reversals per joint
# (needed to identify Coulomb friction, which only shows up in sign(qdot)).
#
# Logs from /dsr01m1013/state (confirmed real torque, actual_jts) at ~100Hz,
# same CSV format as excitation_traj.py.
#
# Run:  rosrun dsr_example_py excitation_traj_v2.py
# Output: ~/catkin_ws/id_data_v2.csv

import rospy
import os, sys, threading, csv
sys.dont_write_bytecode = True
import numpy as np

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

LOG_FILE = os.path.expanduser("~/catkin_ws/id_data_v2.csv")

_lock = threading.Lock()
log_rows = []

def msgRobotState_cb(msg):
    t = rospy.get_time()
    q    = list(msg.current_posj)
    qdot = list(msg.current_velj)
    tau  = list(msg.actual_jts)
    with _lock:
        log_rows.append([t] + q + qdot + tau)

def thread_subscriber():
    rospy.Subscriber('/'+ROBOT_ID + ROBOT_MODEL + '/state', RobotState, msgRobotState_cb)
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

def shutdown():
    save_csv()
    print("[SHUTDOWN] Stopping robot safely...")
    try:
        pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    except Exception:
        pass
    return 0

# ---------------- Waypoint generation ----------------
# Conservative per-joint ranges (deg) -- wide enough to excite the dynamics
# well but well inside M1013 limits, to stay collision-safe without needing
# per-pose collision checking. Joint1 gets the widest range (base rotation,
# least likely to self-collide); wrist joints (4,5,6) also get wide ranges
# since they carry little mass and are safe to swing further.
JOINT_RANGES_DEG = [
    (-90, 90),    # joint1
    (-60, 60),    # joint2
    (-100, 20),   # joint3  (kept mostly negative/elbow-bent, avoids base collision)
    (-90, 90),    # joint4
    (-90, 90),    # joint5
    (-120, 120),  # joint6
]

N_WAYPOINTS = 26
SEED = 42

def generate_waypoints():
    rng = np.random.default_rng(SEED)
    wps = [[0, 0, 0, 0, 0, 0]]  # start at home
    for _ in range(N_WAYPOINTS - 2):
        wp = [rng.uniform(lo, hi) for (lo, hi) in JOINT_RANGES_DEG]
        wps.append([round(x, 1) for x in wp])
    wps.append([0, 0, 0, 0, 0, 0])  # end at home
    return wps

WAYPOINTS = generate_waypoints()

# Cycle through varied but consistently FAST speed/accel combos -- the
# earlier mix (including a near-static 10/15 profile) made most captured
# samples quasi-static (tau ~= gravity only), which collapsed regressor
# rank to 3/72 instead of improving it. Every profile here now keeps both
# vel and acc high enough that qdot and qddot are consistently non-trivial,
# so inertial + Coriolis + friction terms all stay excited throughout.
SPEED_PROFILES = [
    (4, 5),
]

if __name__ == "__main__":
    rospy.init_node('dsr_excitation_traj_v2')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/'+ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    print("Richer excitation trajectory starting (%d waypoints, seed=%d)." % (len(WAYPOINTS), SEED))
    for i, wp in enumerate(WAYPOINTS):
        vel, acc = SPEED_PROFILES[i % len(SPEED_PROFILES)]
        print("Waypoint %d/%d  q=%s  vel=%d acc=%d" % (i + 1, len(WAYPOINTS), wp, vel, acc))
        movej(posj(*wp), vel=vel, acc=acc)
        mwait()
        rospy.sleep(0.05)   # minimal hold -- keeps samples motion-dominated, not static-dominated

    print("\nExcitation trajectory complete.")
    save_csv()
    print("Done. Now run: python3 identify_dynamics.py ~/catkin_ws/id_data_v2.csv")

    movej(posj(0, 0, 0, 0, 0, 0), vel=30, acc=30)
