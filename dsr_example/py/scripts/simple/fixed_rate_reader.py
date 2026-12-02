#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Real-time joint-angle / pose / velocity / acceleration reader at a fixed
# rate, decoupled from driver publish rate (same subscriber+timer pattern
# you already had working).

import rospy
import os, sys, csv, threading, time as _time
sys.dont_write_bytecode = True
import numpy as np
from math import radians, degrees, cos, sin, atan2, sqrt, pi

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

FIXED_RATE_HZ = 100.0
DURATION_SEC  = 30.0     # set to 0 to run forever
CSV_PATH      = os.path.expanduser(f"~/robot_log_{int(_time.time())}.csv")

D1, D3V, D4V, D5V, A2V = 152.5, 34.5, 559.0, 121.0, 620.0


def fk_dh(q_deg):
    q = np.radians(q_deg)
    theta = [q[0], q[1] - pi / 2, q[2] + pi / 2, q[3], q[4], q[5]]
    d = [D1, 0, D3V, D4V, 0, D5V]
    a = [0, 0, A2V, 0, 0, 0]
    alpha = [0, -pi / 2, 0, pi / 2, -pi / 2, pi / 2]
    T = np.eye(4)
    for i in range(6):
        ct, st = cos(theta[i]), sin(theta[i])
        ca, sa = cos(alpha[i]), sin(alpha[i])
        A = np.array([[ct,      -st,      0,   a[i]],
                      [ca * st,  ca * ct, -sa, -d[i] * sa],
                      [sa * st,  sa * ct,  ca,  d[i] * ca],
                      [0,        0,        0,   1]])
        T = T @ A
    return T


def T_to_posx(T):
    R = T[:3, :3]
    B = atan2(sqrt(R[0, 2] ** 2 + R[1, 2] ** 2), R[2, 2])
    if abs(sin(B)) > 1e-6:
        A = atan2(R[1, 2], R[0, 2])
        C = atan2(R[2, 1], -R[2, 0])
    else:
        A = 0.0
        C = atan2(R[1, 0], R[0, 0]) if R[2, 2] > 0 else atan2(R[0, 1], -R[0, 0])
    return [T[0, 3], T[1, 3], T[2, 3], degrees(A), degrees(B), degrees(C)]


def T_to_posx_alt(T):
    x, y, z, A, B, C = T_to_posx(T)
    if abs(sin(radians(B))) < 1e-6:
        return [x, y, z, A, -B, C]
    return [x, y, z,
            A + 180.0 if A < 0 else A - 180.0,
            -B,
            C + 180.0 if C < 0 else C - 180.0]


latest_state = {"q": None}
_lock = threading.Lock()


def msgRobotState_cb(msg):
    with _lock:
        latest_state["q"] = np.array(msg.current_posj, dtype=float)


def thread_subscriber():
    rospy.Subscriber('/' + ROBOT_ID + ROBOT_MODEL + '/state', RobotState, msgRobotState_cb)
    rospy.spin()


_dt = 1.0 / FIXED_RATE_HZ
_state = {
    'idx': 0,
    't0': None,
    'prev_q': None, 'prev_qd': None,
    'prev_pos': None, 'prev_abc': None,
    'prev_pos_vel': None, 'prev_abc_vel': None,
    'csv_writer': None, 'csv_file': None,
}


def timer_cb(event):
    with _lock:
        q = latest_state["q"]
    if q is None:
        return

    t = rospy.get_time()
    if _state['t0'] is None:
        _state['t0'] = t
    t_rel = t - _state['t0']

    if DURATION_SEC > 0 and t_rel > DURATION_SEC:
        rospy.loginfo(f"Reached duration={DURATION_SEC}s -- shutting down.")
        rospy.signal_shutdown("duration reached")
        return

    T = fk_dh(q)
    posx = np.array(T_to_posx_alt(T), dtype=float)
    pos, abc = posx[:3], posx[3:]

    prev_q = _state['prev_q']
    if prev_q is not None:
        qd = (q - prev_q) / _dt
        pos_vel = (pos - _state['prev_pos']) / _dt
        abc_vel = (abc - _state['prev_abc']) / _dt
    else:
        qd = np.zeros(6)
        pos_vel = np.zeros(3)
        abc_vel = np.zeros(3)

    prev_qd = _state['prev_qd']
    if prev_qd is not None:
        qdd = (qd - prev_qd) / _dt
    else:
        qdd = np.zeros(6)

    prev_pos_vel = _state['prev_pos_vel']
    if prev_pos_vel is not None:
        pos_acc = (pos_vel - prev_pos_vel) / _dt
        abc_acc = (abc_vel - _state['prev_abc_vel']) / _dt
    else:
        pos_acc = np.zeros(3)
        abc_acc = np.zeros(3)

    _state['prev_q'], _state['prev_qd'] = q.copy(), qd.copy()
    _state['prev_pos'], _state['prev_abc'] = pos.copy(), abc.copy()
    _state['prev_pos_vel'], _state['prev_abc_vel'] = pos_vel.copy(), abc_vel.copy()

    idx = _state['idx']
    if _state['csv_writer']:
        _state['csv_writer'].writerow(
            [idx, t] + list(q) + list(qd) + list(qdd) +
            list(pos) + list(abc) + list(pos_vel) + list(abc_vel) +
            list(pos_acc) + list(abc_acc)
        )

    np.set_printoptions(precision=3, suppress=True, linewidth=140)
    print(f"\n[idx={idx}  t={t_rel:.3f}s]")
    print(f"  q    (deg)     : {q}")
    print(f"  qd   (deg/s)   : {qd}")
    print(f"  qdd  (deg/s2)  : {qdd}")
    print(f"  pos  (mm)      : x={pos[0]:.2f} y={pos[1]:.2f} z={pos[2]:.2f}")
    print(f"  ABC  (deg,ZYZ) : A={abc[0]:.2f} B={abc[1]:.2f} C={abc[2]:.2f}")
    print(f"  posV (mm/s)    : {pos_vel}")
    print(f"  ABCV (deg/s)   : {abc_vel}")
    print(f"  posA (mm/s2)   : {pos_acc}")
    print(f"  ABCA (deg/s2)  : {abc_acc}")

    _state['idx'] += 1


def shutdown():
    print("\n[SHUTDOWN] Stopping robot safely...")
    if _state['csv_file']:
        _state['csv_file'].close()
    pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    return 0


if __name__ == "__main__":
    rospy.init_node('dsr_fixed_rate_reader')
    rospy.on_shutdown(shutdown)

    csv_file = open(CSV_PATH, 'w', newline='')
    csv_writer = csv.writer(csv_file)
    csv_writer.writerow(
        ['idx', 't'] +
        [f'q{i+1}_deg' for i in range(6)] +
        [f'qd{i+1}_degs' for i in range(6)] +
        [f'qdd{i+1}_degs2' for i in range(6)] +
        ['x_mm', 'y_mm', 'z_mm', 'A_deg', 'B_deg', 'C_deg'] +
        ['xd_mms', 'yd_mms', 'zd_mms', 'Ad_degs', 'Bd_degs', 'Cd_degs'] +
        ['xdd_mms2', 'ydd_mms2', 'zdd_mms2', 'Add_degs2', 'Bdd_degs2', 'Cdd_degs2']
    )
    _state['csv_writer'], _state['csv_file'] = csv_writer, csv_file
    rospy.loginfo(f"Logging to {CSV_PATH}")

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/' + ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    rospy.Timer(rospy.Duration(_dt), timer_cb)

    rospy.spin()
