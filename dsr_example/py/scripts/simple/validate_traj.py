#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Doosan M1013: VALIDATION trajectory -- deliberately different waypoints from
# excitation_traj.py, so this data was never used to fit the model and gives
# an honest test of whether the identified system generalizes.
#
# Run:  rosrun dsr_example_py validate_traj.py
# Output: ~/catkin_ws/validation_data.csv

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

LOG_FILE = os.path.expanduser("~/catkin_ws/validation_data.csv")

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

# Deliberately DIFFERENT poses from excitation_traj.py's WAYPOINTS, so this is
# a genuine held-out test rather than re-measuring the training trajectory.
WAYPOINTS = [
    [0,    0,   0,   0,   0,   0],
    [15,  25, -20,  35, -15,  45],
    [-35, -15,  35, -25,  25, -35],
    [50,  15, -45,  15, -35,  25],
    [-50, -5,  25, -45,  15, -55],
    [10,  35,  15, -15,  35,  10],
    [-25,-25, -35,  25, -20, -15],
    [0,    0,   0,   0,   0,   0],
]

SPEED_PROFILES = [
    (25, 25),
    (45, 45),
    (35, 50),
]

if __name__ == "__main__":
    rospy.init_node('dsr_validation_traj')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/'+ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    print("Validation trajectory starting (held-out poses, not used for fitting).")
    print("Waypoints: %d" % len(WAYPOINTS))

    for i, wp in enumerate(WAYPOINTS):
        vel, acc = SPEED_PROFILES[i % len(SPEED_PROFILES)]
        print("Waypoint %d/%d  q=%s  vel=%d acc=%d" % (i + 1, len(WAYPOINTS), wp, vel, acc))
        movej(posj(*wp), vel=vel, acc=acc)
        mwait()
        rospy.sleep(0.3)

    print("\nValidation trajectory complete.")
    save_csv()
    print("Done. Now run: python3 validate_model.py")

    movej(posj(0, 0, 0, 0, 0, 0), vel=30, acc=30)
