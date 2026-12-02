#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Doosan M1013: target -> analytic IK (up to 8 solutions) -> least-squares pick -> movej
# Run: rosrun dsr_example_py IK_test.py [mode]   (mode 1, 2 or 3)

import rospy
import os, sys, threading
sys.dont_write_bytecode = True
import numpy as np
from math import radians, degrees, cos, sin, atan2, asin, sqrt, pi

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

# ---------------- Robot parameters (mm) ----------------
D1, D3V, D4V, D5V, A2V = 152.5, 34.5, 559.0, 121.0, 620.0
JOINT_LIMITS = np.array([[-360, 360], [-360, 360], [-160, 160],
                         [-360, 360], [-360, 360], [-360, 360]], dtype=float)  # deg
WEIGHTS = np.array([1.0, 1.0, 1.0, 0.5, 0.5, 0.3])   # LSQ weights

# ---------------- State / shutdown ----------------
def msgRobotState_cb(msg):
    msgRobotState_cb.count += 1
    if msgRobotState_cb.count % 100 == 0:
        rospy.loginfo(f"Robot State: {msg.robot_state_str}")
msgRobotState_cb.count = 0

def thread_subscriber():
    rospy.Subscriber('/'+ROBOT_ID + ROBOT_MODEL + '/state', RobotState, msgRobotState_cb)
    rospy.spin()

def shutdown():
    print("\n[SHUTDOWN] Stopping robot safely...")
    pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    return 0

# ---------------- ZYZ helpers ----------------
def euler_to_rotation(A_deg, B_deg, C_deg):
    A, B, C = radians(A_deg), radians(B_deg), radians(C_deg)
    Rz_A = np.array([[cos(A), -sin(A), 0], [sin(A), cos(A), 0], [0, 0, 1]])
    Ry_B = np.array([[cos(B), 0, sin(B)], [0, 1, 0], [-sin(B), 0, cos(B)]])
    Rz_C = np.array([[cos(C), -sin(C), 0], [sin(C), cos(C), 0], [0, 0, 1]])
    return Rz_A @ Ry_B @ Rz_C

def posx_to_T(posx):
    """[x y z A B C] (mm, deg) -> 4x4 T"""
    x, y, z, A, B, C = [float(v) for v in posx]
    T = np.eye(4)
    T[:3, :3] = euler_to_rotation(A, B, C)
    T[:3, 3] = [x, y, z]
    return T

def T_to_posx(T):
    """4x4 T -> [x y z A B C] (mm, deg), intrinsic ZYZ, B >= 0"""
    R = T[:3, :3]
    B = atan2(sqrt(R[0, 2]**2 + R[1, 2]**2), R[2, 2])
    if abs(sin(B)) > 1e-6:
        A = atan2(R[1, 2], R[0, 2])
        C = atan2(R[2, 1], -R[2, 0])
    else:                       # gimbal: B = 0 or 180 (A fixed to 0)
        A = 0.0
        C = atan2(R[1, 0], R[0, 0]) if R[2, 2] > 0 else atan2(R[0, 1], -R[0, 0])
    return [T[0, 3], T[1, 3], T[2, 3], degrees(A), degrees(B), degrees(C)]

def T_to_posx_alt(T):
    """Same rotation, alternate ZYZ branch (B <= 0), as the controller reports"""
    x, y, z, A, B, C = T_to_posx(T)
    if abs(sin(radians(B))) < 1e-6:      # gimbal: Ry(180) == Ry(-180), just flip B
        return [x, y, z, A, -B, C]
    return [x, y, z,
            A + 180.0 if A < 0 else A - 180.0,
            -B,
            C + 180.0 if C < 0 else C - 180.0]

# ---------------- DH forward kinematics ----------------
def fk_dh(q_deg):
    q = np.radians(q_deg)
    theta = [q[0], q[1] - pi/2, q[2] + pi/2, q[3], q[4], q[5]]
    d     = [D1, 0, D3V, D4V, 0, D5V]
    a     = [0, 0, A2V, 0, 0, 0]
    alpha = [0, -pi/2, 0, pi/2, -pi/2, pi/2]
    T = np.eye(4)
    for i in range(6):
        ct, st = cos(theta[i]), sin(theta[i])
        ca, sa = cos(alpha[i]), sin(alpha[i])
        A = np.array([[ct,      -st,      0,   a[i]],
                      [ca*st,    ca*ct,  -sa, -d[i]*sa],
                      [sa*st,    sa*ct,   ca,  d[i]*ca],
                      [0,        0,       0,   1]])
        T = T @ A
    return T

# ---------------- Analytic IK (port of robot_IK.m) ----------------
def ik_all(T):
    px, py, pz = T[:3, 3]
    R = T[:3, :3]
    r11, r12, r13 = R[0]; r21, r22, r23 = R[1]; r31, r32, r33 = R[2]

    tx = px - D5V*r13
    ty = py - D5V*r23
    tz_s = pz - D5V*r33 - D1

    rhs = tx**2 + ty**2 + tz_s**2 - D3V**2 - D4V**2 - A2V**2
    sin3 = rhs / (2*D4V*A2V)
    if abs(sin3) > 1 + 1e-6:
        return []
    sin3 = max(-1.0, min(1.0, sin3))

    sols = []
    for t3_branch in (0, 1):
        t3 = asin(sin3) if t3_branch == 0 else pi - asin(sin3)
        c3, s3 = cos(t3), sin(t3)

        inner = tx**2 + ty**2 - D3V**2
        if inner < -1e-6:
            continue
        inner = max(0.0, inner)
        g1_signs = (+1,) if inner < 1e-10 else (+1, -1)

        for gs in g1_signs:
            g1v, g3v = gs*sqrt(inner), tz_s
            f1v, f2v = A2V + D4V*s3, D4V*c3
            f_sq = f1v**2 + f2v**2
            c2 = (f1v*g1v + f2v*g3v) / f_sq
            s2 = (f2v*g1v - f1v*g3v) / f_sq
            if abs(c2**2 + s2**2 - 1) > 0.02:
                continue
            n = sqrt(c2**2 + s2**2); c2 /= n; s2 /= n
            t2 = atan2(s2, c2)

            t1 = atan2(ty, tx) - atan2(D3V, g1v)
            c1, s1 = cos(t1), sin(t1)
            c23, s23 = cos(t2 + t3), sin(t2 + t3)

            R36_13 =  c1*c23*r13 + s1*c23*r23 - s23*r33
            R36_23 = -c1*s23*r13 - s1*s23*r23 - c23*r33
            R36_33 = -s1*r13 + c1*r23
            R36_11 =  c1*c23*r11 + s1*c23*r21 - s23*r31
            R36_21 = -c1*s23*r11 - s1*s23*r21 - c23*r31
            R36_22 = -c1*s23*r12 - s1*s23*r22 - c23*r32
            R36_12 =  c1*c23*r12 + s1*c23*r22 - s23*r32

            c5 = max(-1.0, min(1.0, -R36_23))
            s5_mag = sqrt(max(0.0, 1 - c5**2))

            for s5_sign in (+1, -1):
                s5 = s5_sign*s5_mag
                t5 = atan2(s5, c5)
                if abs(s5) > 1e-6:
                    t4 = atan2(R36_33/s5, R36_13/s5)
                    t6 = atan2(-R36_22/s5, R36_21/s5)
                else:
                    t4 = 0.0
                    t6 = atan2(-R36_12, R36_11) if c5 > 0 else atan2(R36_12, -R36_11)

                sols.append(np.degrees([t1, t2 + pi/2, t3 - pi/2, t4, t5, t6]))
    return sols

# ---------------- Least-squares selection ----------------
def wrap_pm180(a):
    return (a + 180.0) % 360.0 - 180.0

def pose_error(T_a, T_b):
    return np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]), np.linalg.norm(T_a[:3, :3] - T_b[:3, :3])

def select_best(T_target, q_cur, pos_tol=1.0, rot_tol=1e-3):
    q_cur = np.asarray(q_cur, dtype=float)
    candidates = []
    for q in ik_all(T_target):
        q = wrap_pm180(q)
        ep, er = pose_error(fk_dh(q), T_target)      # reject wrong branches
        if ep > pos_tol or er > rot_tol:
            continue
        q_best = q.copy()
        for k in range(6):                            # +-360 equivalents inside limits
            opts = [q[k] + s for s in (-360, 0, 360)
                    if JOINT_LIMITS[k, 0] <= q[k] + s <= JOINT_LIMITS[k, 1]]
            if not opts:
                q_best = None
                break
            q_best[k] = min(opts, key=lambda v: abs(v - q_cur[k]))
        if q_best is None:
            continue
        cost = float(np.sum(WEIGHTS * (q_best - q_cur)**2))
        candidates.append((cost, q_best, ep, er))
    candidates.sort(key=lambda c: c[0])
    return candidates

# ---------------- Main ----------------
if __name__ == "__main__":
    rospy.init_node('dsr_ik_lsq_move')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/'+ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    np.set_printoptions(precision=3, suppress=True, linewidth=140)

    # 1 = joint angles, 2 = 4x4 T matrix, 3 = pose [x y z A B C]
    args = rospy.myargv(argv=sys.argv)
    INPUT_MODE = 2

    rot_tol = 1e-3
    if INPUT_MODE == 1:
        T_target = fk_dh(np.array([-4.16, 20, 50, 40, -30, 60]))

    elif INPUT_MODE == 2:
        T_target = np.array([[0.226, -0.719,  0.658,  817.48 ],
                             [0.928, -0.047, -0.370,  -63.858],
                             [0.297,  0.694,  0.656, 1005.689],
                             [0.0,    0.0,    0.0,      1.0  ]])
        U, _, Vt = np.linalg.svd(T_target[:3, :3])   # clean up rounded rotation
        R_fix = U @ Vt
        if np.linalg.det(R_fix) < 0:
            U[:, -1] *= -1
            R_fix = U @ Vt
        T_target[:3, :3] = R_fix
        rot_tol = 1e-2

    elif INPUT_MODE == 3:
        T_target = posx_to_T([400, 500, 800.0, 0.0, 180.0, 0.0])

    else:
        raise ValueError("INPUT_MODE must be 1, 2 or 3")

    print("Input mode =", INPUT_MODE)

    q_cur = np.array(list(get_current_posj()), dtype=float)
    print("Current q =", q_cur)

    cands = select_best(T_target, q_cur, rot_tol=rot_tol)
    print("\nValid IK solutions: %d" % len(cands))
    for i, (cost, q, ep, er) in enumerate(cands):
        print("%d  q = %s  cost = %10.2f  pos_err = %.4f mm  rot_err = %.2e" % (i, q, cost, ep, er))

    if not cands:
        print("No valid IK solution (out of workspace or joint limits).")
    else:
        q_sel = cands[0][1]
        print("\nBest q =", q_sel)
        movej(posj(*q_sel), vel=8, acc=6)
        mwait()
        rospy.sleep(0.5)

        T_dh = fk_dh(q_sel)
        pose_rob = get_current_posx(DR_BASE)[0]
        T_rob = posx_to_T(pose_rob)

        print("Reached T (robot) =\n", T_rob)
        print("Target  T         =\n", T_target)

        print("Robot pose  [x y z A B C] =", np.array(pose_rob, dtype=float))
        print("Target pose [x y z A B C] =", np.array(T_to_posx_alt(T_target)))

        print("\nrobot vs target pos err (mm) =", np.linalg.norm(T_rob[:3, 3] - T_target[:3, 3]))
        print("robot vs target rot err      =", np.linalg.norm(T_rob[:3, :3] - T_target[:3, :3]))
        print("robot vs DH     pos err (mm) =", np.linalg.norm(T_rob[:3, 3] - T_dh[:3, 3]))
