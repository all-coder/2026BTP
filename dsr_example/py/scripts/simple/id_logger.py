#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Logs q, qdot, tau from /dsr01m1013/state for dynamic parameter identification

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

LOG_FILE = os.path.expanduser("~/catkin_ws/id_data.csv")
_lock = threading.Lock()
log_rows = []

def msgRobotState_cb(msg):
    t = rospy.get_time()
    q    = list(msg.current_posj)   # deg
    qdot = list(msg.current_velj)   # deg/s (confirm units once connected)
    tau  = list(msg.actual_jts)     # measured joint torque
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
    print("Saved %d samples to %s" % (len(rows), LOG_FILE))

def shutdown():
    save_csv()
    print("\n[SHUTDOWN] Stopping robot safely...")
    pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    return 0

if __name__ == "__main__":
    rospy.init_node('dsr_id_logger')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/'+ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    print("Logging started. Move the robot now (teach pendant jog, or run a trajectory script).")
    print("Press Ctrl+C to stop and save.")
    rospy.spin()
