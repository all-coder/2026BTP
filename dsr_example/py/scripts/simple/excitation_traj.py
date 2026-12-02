#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Doosan M1013: excitation trajectory for dynamic parameter identification.
# Runs the robot through several varied poses at varied speeds while logging
# q, qdot, tau (joint torque sensor) to a CSV, fully automatically.
#
# Run:  rosrun dsr_example_py excitation_traj.py
#
# Output: ~/catkin_ws/id_data.csv  (appended to, or overwritten if you delete it first)

import rospy
import os, sys, threading, csv, time
sys.dont_write_bytecode = True
import numpy as np

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

LOG_FILE = os.path.expanduser("~/catkin_ws/id_data.csv")

# ---------------- Logging (runs in background the whole time) ----------------
_lock = threading.Lock()
log_rows = []

def msgRobotState_cb(msg):
    t = rospy.get_time()
    q    = list(msg.current_posj)   # deg
    qdot = list(msg.current_velj)   # deg/s
    tau  = list(msg.actual_jts)     # measured joint torque (real sensor)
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

# ---------------- Excitation waypoints ----------------
# Joint limits for M1013 (deg): J1,J4,J6: +-360  J2: +-95  J3: +-135  J5: +-135
# These poses are chosen to move every joint through a decent range, at a mix
# of speeds, repeated with a couple of different vel/acc settings so velocity
# and acceleration (not just position) are well excited.
WAYPOINTS = [
    [0,    0,   0,   0,   0,   0],
    [30,  20,  30,  20,  20,  30],
    [-30, 40, -40, -30,  40, -30],
    [45, -20,  60,  50, -40,  60],
    [-45, 10, -60, -50,  40, -60],
    [20,  30, -30,  10,  30,  20],
    [-20,-20,  40, -20, -30, -20],
    [60,   0,  20, -40,  20,  40],
    [-60,  5, -20,  40, -20, -40],
    [0,    0,   0,   0,   0,   0],
]

# (vel_deg_s, acc_deg_s2) pairs cycled across waypoints so motion speed varies too
SPEED_PROFILES = [
    (20, 20),
    (40, 40),
    (60, 60),
    (30, 60),
]

def shutdown_handler(signum=None, frame=None):
    pass

if __name__ == "__main__":
    rospy.init_node('dsr_excitation_traj')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/'+ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    print("Excitation trajectory starting. Logging is active in the background.")
    print("Waypoints: %d" % len(WAYPOINTS))

    for i, wp in enumerate(WAYPOINTS):
        vel, acc = SPEED_PROFILES[i % len(SPEED_PROFILES)]
        print("Waypoint %d/%d  q=%s  vel=%d acc=%d" % (i + 1, len(WAYPOINTS), wp, vel, acc))
        q_target = posj(*wp)
        movej(q_target, vel=vel, acc=acc)
        mwait()
        rospy.sleep(0.3)   # brief settle so rest-to-rest segments are also captured

    print("\nExcitation trajectory complete.")
    save_csv()
    print("Done. You can now run identify_dynamics.py on the logged CSV.")

    # Go home at the end
    movej(posj(0, 0, 0, 0, 0, 0), vel=30, acc=30)
