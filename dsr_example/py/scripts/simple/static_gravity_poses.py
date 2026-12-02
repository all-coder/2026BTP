#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Doosan M1013: visit static joint poses with movej, wait until still,
# average actual_jts, save to CSV  (stage 1: gravity parameters)
#
# Run (emulator):  python3 static_gravity_poses.py _vel:=10 _acc:=10 _out:=/home/shiv/static_log.csv
# Real robot:      add  _bidir:=1  (approach every pose from the + and - side)
# Options (ROS private params): _vel _acc _n_samples _settle _out _bidir _via_home _offset _poses
# Default: movej pose -> hold & read -> movej next pose (direct). _via_home:=1 goes home between poses.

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
from geometry_msgs.msg import WrenchStamped

import csv
import time as _t

# q1 = 0 everywhere: static torques do not depend on q1 (its axis is vertical)
# order matters: the first 3 poses already give full rank (10) of the gravity regressor
POSES = [
    [0,   0, -90,   0,   0,  0],
    [-90,  0,   90, 0, -90,  0],
    [0,   0,   0, -90,   0,  0],
    [0, -90,  90,  90, -90, 90],
    [0,   0, -90,  90,  90, 90],
    [0,  90, -90, -90,  90, 90],
    [0,   0,  90,  90,  90, 90],
    [-90,  -90,   90, -90, -90, 90],
    [0,   0,  90,   0,   0,  0],
    [0,  90, -90, -90,   0, 90],
    [0,   0,  90,  90, -90, 90],
    [0,   0,  90,   0,   0, 90],
    [0,   0, -90, -90, -90, 90],
    [90,  0,   90,   0,   0,  0],
]
HOME = [0, 0, 0, 0, 0, 0]
JOINT_LIM = 150.0   # deg, URDF limit


# ---------------- State buffer ----------------
class StateBuf(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.latest_velj = None
        self.collect = False
        self.last_t = None
        self.samples = []
        self.ft_tau = [0.0] * 6
        self.got_ft = [False] * 6

    def ft_cb(self, idx):
        def _cb(msg):
            with self.lock:
                self.ft_tau[idx] = msg.wrench.torque.z
                self.got_ft[idx] = True
        return _cb

    def cb(self, msg):
        t = msg.sync_time
        with self.lock:
            self.latest_velj = list(msg.current_velj)
            if self.collect and all(self.got_ft) and (self.last_t is None or t > self.last_t + 1e-6):
                self.samples.append(list(msg.current_posj) + list(self.ft_tau))
                self.last_t = t


buf = StateBuf()


def thread_subscriber():
    rospy.Subscriber('/' + ROBOT_ID + ROBOT_MODEL + '/state', RobotState, buf.cb, queue_size=1)
    for i in range(6):
        rospy.Subscriber('/ft_joint%d' % (i + 1), WrenchStamped, buf.ft_cb(i), queue_size=1)
    rospy.spin()


def shutdown():
    print("\n[SHUTDOWN] Stopping robot safely...")
    pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    return 0


# ---------------- Helpers ----------------
def move_to(q, vel, acc):
    movej(posj(*q), vel=vel, acc=acc)
    mwait()


def wait_still(tol=0.05, dwell=1.0, timeout=40.0):
    """True when max |current_velj| < tol deg/s for `dwell` seconds (wall time)."""
    t0 = _t.time()
    still_since = None
    while _t.time() - t0 < timeout and not rospy.is_shutdown():
        with buf.lock:
            v = buf.latest_velj
        if v is not None and max(abs(x) for x in v) < tol:
            if still_since is None:
                still_since = _t.time()
            if _t.time() - still_since >= dwell:
                return True
        else:
            still_since = None
        _t.sleep(0.1)
    return False


def measure(n_samples, timeout=60.0):
    with buf.lock:
        buf.samples = []
        buf.last_t = None
        buf.collect = True
    t0 = _t.time()
    while _t.time() - t0 < timeout and not rospy.is_shutdown():
        with buf.lock:
            n = len(buf.samples)
        if n >= n_samples:
            break
        _t.sleep(0.1)
    with buf.lock:
        buf.collect = False
        arr = np.array(buf.samples, dtype=float)
    return arr


def clamp(q):
    return [max(-JOINT_LIM, min(JOINT_LIM, v)) if i > 0 else v for i, v in enumerate(q)]


# ---------------- Main ----------------
if __name__ == "__main__":
    rospy.init_node('static_gravity_poses')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/' + ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    while not rospy.is_shutdown():
        with buf.lock:
            if all(buf.got_ft):
                break
        _t.sleep(0.1)
    print("[OK] Connected to Gazebo /ft_joint1..6 sensors.")

    VEL       = float(rospy.get_param("~vel", 10.0))      # deg/s
    ACC       = float(rospy.get_param("~acc", 10.0))      # deg/s^2
    N_SAMPLES = int(rospy.get_param("~n_samples", 50))    # new samples per pose (~5 s at 10 Hz)
    SETTLE    = float(rospy.get_param("~settle", 1.0))    # s, extra wait after the arm is still
    OUT       = rospy.get_param("~out", os.path.expanduser("~/static_log.csv"))
    BIDIR     = int(rospy.get_param("~bidir", 0))
    VIA_HOME  = int(rospy.get_param("~via_home", 0))   # 0: direct pose-to-pose, 1: via home between poses
    OFFSET    = float(rospy.get_param("~offset", 8.0))    # deg, pre-pose offset for bidir
    POSES_STR = str(rospy.get_param("~poses", ""))            # optional override, e.g. "0,35,-25,20,50,10;0,-40,60,-30,70,25"
    if POSES_STR:
        POSES = [[float(v) for v in p.split(",")] for p in POSES_STR.split(";")]
        assert all(len(p) == 6 for p in POSES), "each pose needs 6 joint angles"

    print("\n========== M1013 static gravity pose logger ==========")
    print("poses=%d  vel=%.1f  acc=%.1f  n_samples=%d  settle=%.1f  bidir=%d  via_home=%d" %
          (len(POSES), VEL, ACC, N_SAMPLES, SETTLE, BIDIR, VIA_HOME))
    print("log ->", OUT)

    header = (["pose", "dir", "n"] +
              ["q%d" % i for i in range(1, 7)] +
              ["tau%d" % i for i in range(1, 7)] +
              ["tau_std%d" % i for i in range(1, 7)])

    with open(OUT, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)

        move_to(HOME, VEL, ACC)                    # always start from the home pose

        for idx, q in enumerate(POSES):
            dirs = [+1, -1] if BIDIR else [0]
            for d in dirs:
                if rospy.is_shutdown():
                    break
                if VIA_HOME:
                    move_to(HOME, VEL, ACC)
                if d != 0:
                    pre = list(q)
                    for k in range(1, 6):
                        pre[k] += d * OFFSET
                    move_to(clamp(pre), VEL, ACC)
                move_to(q, VEL, ACC)

                still = wait_still()
                _t.sleep(SETTLE)                    # extra settle for the torque signal
                arr = measure(N_SAMPLES)
                if arr.shape[0] < 5:
                    print("[WARN] pose %d dir %+d: only %d samples, skipped" % (idx, d, arr.shape[0]))
                    continue
                if not still:
                    print("[WARN] pose %d dir %+d: robot did not settle" % (idx, d))

                mean = arr.mean(axis=0)
                std = arr.std(axis=0, ddof=1)
                w.writerow([idx, d, arr.shape[0]] + list(mean[:6]) + list(mean[6:]) + list(std[6:]))
                f.flush()
                print("pose %2d dir %+d  n=%d  q=%s" % (idx, d, arr.shape[0],
                      np.array2string(mean[:6], precision=2, suppress_small=True)))
                print("                     tau=%s" %
                      np.array2string(mean[6:], precision=3, suppress_small=True))

    move_to(HOME, VEL, ACC)
    print("\nDone. Log saved to", OUT)
