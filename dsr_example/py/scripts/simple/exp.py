#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ##
# @brief    Forward kinematics + homogeneous transform display for Doosan robot

import rospy
import os, sys, threading
sys.dont_write_bytecode = True
import numpy as np
from math import radians, cos, sin

# ---------------- Import Doosan Robot Python interface ----------------
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

# ---------------- Callback for state monitoring (optional) ----------------
def msgRobotState_cb(msg):
    msgRobotState_cb.count += 1
    if msgRobotState_cb.count % 100 == 0:
        rospy.loginfo(f"Robot State: {msg.robot_state_str}")
msgRobotState_cb.count = 0

def thread_subscriber():
    rospy.Subscriber('/'+ROBOT_ID + ROBOT_MODEL + '/state', RobotState, msgRobotState_cb)
    rospy.spin()

# ---------------- Shutdown routine ----------------
def shutdown():
    print("\n[SHUTDOWN] Stopping robot safely...")
    pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    return 0

# ---------------- Helper: Euler angles -> rotation matrix ----------------
def euler_to_rotation(A_deg, B_deg, C_deg):
    """
    Doosan task-space orientation: intrinsic Rz-Ry-Rz (ZYZ) Euler angles.
    R = Rz(A) @ Ry(B) @ Rz(C). Inputs in degrees.
    """
    A, B, C = radians(A_deg), radians(B_deg), radians(C_deg)

    Rz_A = np.array([[cos(A), -sin(A), 0],
                     [sin(A),  cos(A), 0],
                     [0,       0,      1]])
    Ry_B = np.array([[ cos(B), 0, sin(B)],
                     [ 0,      1, 0],
                     [-sin(B), 0, cos(B)]])
    Rz_C = np.array([[cos(C), -sin(C), 0],
                     [sin(C),  cos(C), 0],
                     [0,       0,      1]])

    return Rz_A @ Ry_B @ Rz_C

# ---------------- Helper: posx -> 4x4 homogeneous transform ----------------
def posx_to_T(posx):
    x, y, z, A, B, C = [float(v) for v in posx]
    T = np.eye(4)
    T[:3, :3] = euler_to_rotation(A, B, C)
    T[:3, 3] = [x, y, z]          # mm
    return T

# ---------------- Main ----------------
if __name__ == "__main__":
    rospy.init_node('dsr_forward_kinematics_test')
    rospy.on_shutdown(shutdown)

    # Start subscriber thread
    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/'+ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    print("\n========== Doosan Forward Kinematics + Transform Test ==========\n")

    np.set_printoptions(precision=4, suppress=True, linewidth=120)

    # ---- Set your pose here ----
    q_test = posj(0, 0, 0, 0, 0, 0)
    movej(q_test, vel=30, acc=30)

    # Controller FK (joint angles -> task pose in base frame)
    pose = fkin(q_test, DR_BASE)
    # Or actual current pose after the move:
    # pose = get_current_posx(DR_BASE)[0]

    T = posx_to_T(pose)

    print("fkin posx [x y z A B C] =", np.array(pose, dtype=float))
    print("\nFinal transformation matrix T_0n =")
    print(T)

    print("\nR =\n", T[:3, :3])
    print("p (mm) =", T[:3, 3])
    print("det(R) =", np.linalg.det(T[:3, :3]))   # should be 1
