#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Doosan M1013: does movesj keep moving through its waypoints?
# Runs one movesj through a waypoint list while logging
#   current_posj / current_velj (measured), target_posj / target_velj (controller plan), actual_jts
# then prints how the speed behaves (stops in the middle? peak speed/acc per joint?).
#
# Run:  python3 movesj_profile_test.py _vel:=30 _acc:=30 _out:=/home/shiv/movesj_log.csv
# Options: _vel _acc _time _out

import rospy
import os, sys, threading
sys.dont_write_bytecode = True
import numpy as np

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

import csv
import time as _t

# waypoints (deg), first one is the start pose; all within +-90 deg
WAYPOINTS = [
    [0, 0, 0, 0, 0, 0],
    [10, -10, 20, -30, 10, 20],
    [25, 0, 10, -50, 20, 40],
    [50, 30, 50, 40, 50, 50],
    [30, 10, 30, -20, 10, 60],
    [20, 20, 40, 20, 0, 90],
    [0, 0, 0, 0, 0, 0],
]


class Rec(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.on = False
        self.last_t = None
        self.rows = []
        self.vel = None
        self.state = ""
        self.posj = None

    def cb(self, msg):
        t = msg.sync_time
        with self.lock:
            self.vel = list(msg.current_velj)
            self.state = msg.robot_state_str
            self.posj = list(msg.current_posj)
            # topic = 100 Hz, data = ~10 Hz: keep only samples with a new controller timestamp
            if self.on and (self.last_t is None or t > self.last_t + 1e-6):
                self.rows.append([t] + list(msg.current_posj) + list(msg.current_velj) +
                                 list(msg.target_posj) + list(msg.target_velj) + list(msg.actual_jts))
                self.last_t = t


rec = Rec()


def thread_subscriber():
    rospy.Subscriber('/' + ROBOT_ID + ROBOT_MODEL + '/state', RobotState, rec.cb, queue_size=1)
    rospy.spin()


def shutdown():
    print("\n[SHUTDOWN] Stopping robot safely...")
    pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    return 0


def wait_motion(start_timeout=5.0, end_timeout=180.0, tol=0.05, dwell=1.0):
    """Wait until the robot has moved and is still again. Returns (started, ended)."""
    t0 = _t.time()
    started = False
    while _t.time() - t0 < start_timeout and not rospy.is_shutdown():
        with rec.lock:
            v = rec.vel
        if v is not None and max(abs(x) for x in v) > 0.5:
            started = True
            break
        _t.sleep(0.05)
    t0 = _t.time()
    still_since = None
    while _t.time() - t0 < end_timeout and not rospy.is_shutdown():
        with rec.lock:
            v = rec.vel
        if v is not None and max(abs(x) for x in v) < tol:
            if still_since is None:
                still_since = _t.time()
            if _t.time() - still_since >= dwell:
                return started, True
        else:
            still_since = None
        _t.sleep(0.1)
    return started, False


def analyse(rows):
    a = np.array(rows, dtype=float)
    # drop the idle samples before the robot starts and after it stops (they are not part of the motion)
    moving = np.where(np.linalg.norm(a[:, 7:13], axis=1) > 0.05)[0]
    if len(moving) > 10:
        a = a[moving[0]:moving[-1] + 1]
    t = a[:, 0] - a[0, 0]
    qd = a[:, 7:13]            # measured velocity  [deg/s]
    tqd = a[:, 19:25]          # controller-planned velocity [deg/s]
    spd = np.linalg.norm(qd, axis=1)
    tspd = np.linalg.norm(tqd, axis=1)
    dt = np.diff(t)
    ok = dt > 1e-6
    acc = np.zeros_like(qd)
    acc[1:][ok] = np.diff(qd, axis=0)[ok] / dt[ok][:, None]
    print("\n---- movesj profile (%d samples, %.1f s) ----" % (len(t), t[-1]))
    print("peak |velocity| per joint [deg/s]    :", np.round(np.abs(qd).max(axis=0), 1))
    print("peak |acceleration| per joint [deg/s2]:", np.round(np.abs(acc).max(axis=0), 1))
    # speed dips in the middle (ignore first/last 10% of the run)
    lo, hi = int(0.1 * len(t)), int(0.9 * len(t))
    mid = spd[lo:hi]
    thr = 0.1 * spd.max()
    dips = int(np.sum((mid[1:-1] < thr) & (mid[1:-1] <= mid[:-2]) & (mid[1:-1] <= mid[2:])))
    print("slowest speed in the middle 80%%: %.2f deg/s  (peak %.1f deg/s)" % (mid.min(), spd.max()))
    print("speed dips below 10%% of peak in the middle: %d" % dips)
    print("planned (target) speed, same test      : min %.2f deg/s" % tspd[lo:hi].min())
    print("If dips > 0 the controller slows to (almost) zero near waypoints -> use ServoJStream instead.")


if __name__ == "__main__":
    rospy.init_node('movesj_profile_test')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/' + ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    VEL = float(rospy.get_param("~vel", 30.0))
    ACC = float(rospy.get_param("~acc", 30.0))
    TIME = float(rospy.get_param("~time", 0.0))
    OUT = rospy.get_param("~out", os.path.expanduser("~/movesj_log.csv"))

    # go to the first waypoint with a normal movej, then spline through the rest
    movej(posj(*WAYPOINTS[0]), vel=20, acc=20)
    mwait()
    qlist = [posj(*w) for w in WAYPOINTS[1:]]

    print("movesj through %d waypoints, vel=%.0f acc=%.0f time=%.1f" % (len(qlist), VEL, ACC, TIME))
    with rec.lock:
        print("robot state before movesj:", rec.state, " q =", np.round(rec.posj, 1) if rec.posj else None)
        rec.rows = []
        rec.last_t = None
        rec.on = True
    t_call = _t.time()
    if TIME > 0:
        ret = movesj(qlist, vel=VEL, acc=ACC, time=TIME)
    else:
        ret = movesj(qlist, vel=VEL, acc=ACC)
    print("movesj returned %r after %.1f s" % (ret, _t.time() - t_call))
    mwait()
    started, ended = wait_motion()
    print("motion started: %s   motion ended: %s   total %.1f s" % (started, ended, _t.time() - t_call))
    _t.sleep(0.5)
    with rec.lock:
        rec.on = False
        rows = list(rec.rows)
        print("robot state after movesj:", rec.state, " q =", np.round(rec.posj, 1) if rec.posj else None)
    if not started and len(rows) < 20:
        print("[WARN] the robot did not move during movesj (check /dsr01m1013/error and the robot state above)")

    header = (["t"] + ["q%d" % i for i in range(1, 7)] + ["qd%d" % i for i in range(1, 7)] +
              ["tq%d" % i for i in range(1, 7)] + ["tqd%d" % i for i in range(1, 7)] +
              ["tau%d" % i for i in range(1, 7)])
    with open(OUT, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    print("saved %d samples to %s" % (len(rows), OUT))
    if len(rows) > 20:
        analyse(rows)
