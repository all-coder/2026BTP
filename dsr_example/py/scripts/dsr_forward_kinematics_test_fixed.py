#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ##
# @brief    Forward kinematics + homogeneous transform display for Doosan robot
# @author   Modified (ZYZ Euler convention fix)
#
# FIX vs original version:
#   Doosan Robotics defines task-space orientation (rx, ry, rz) using the
#   INTRINSIC Rz-Ry-Rz Euler convention (confirmed via official manual:
#   "Doosan Robotics uses Rz-Ry-Rz" - rotate A deg about Z, then B deg
#   about the NEW Y axis, then C deg about the resulting NEW Z axis).
#
#   The original euler_to_rotation() built R = Rz(rz) @ Ry(ry) @ Rx(rx),
#   i.e. an XYZ-style convention. That gives the WRONG rotation matrix
#   whenever ry or rz are non-zero, even though position (x,y,z) from
#   fkin() is completely correct and unaffected by this bug.
#
#   Corrected formula: R = Rz(rx_doosan_A) @ Ry(ry_doosan_B) @ Rz(rz_doosan_C)
#   NOTE: Doosan's task_pose returns (x,y,z,rx,ry,rz) where rx=A, ry=B, rz=C
#   in their Rz-Ry-Rz convention (the names rx/ry/rz are just their labels
#   for A/B/C, NOT literal rotations about x/y/z axes).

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


# ---------------- Helper: Doosan ZYZ Euler angles (A,B,C) -> rotation matrix ----------------
def euler_to_rotation(A_deg, B_deg, C_deg):
    """
    Doosan task-space orientation uses INTRINSIC Rz-Ry-Rz Euler angles
    (A, B, C), per the official Doosan manual:
      "Doosan Robotics uses Rz-Ry-Rz... Rz: Rotate by A degrees from the
       Z-axis. Ry: Rotate by B degrees from the new Y-axis. Rz: Rotate by
       C degrees from the new Z-axis."

    Intrinsic rotations compose as a pre-multiplied chain in the SAME
    order they're applied:  R = Rz(A) @ Ry(B) @ Rz(C)

    Parameters are in degrees (matches Doosan's task_pose rx,ry,rz fields,
    which are labeled rx/ry/rz but represent the A/B/C ZYZ angles, NOT
    literal rotations about the x/y/z axes).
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

    R = Rz_A @ Ry_B @ Rz_C
    return R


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

    print("\n========== Doosan Forward Kinematics + Transform Test (ZYZ-corrected) ==========\n")

    # Define joint-space poses (random angles for DH verification)
    q0 = posj(0, 0, 0, 0, 0, 0)             # Home / zero position
    q1 = posj(25, -40, 30, 10, 45, -20)     # Random pose 1
    q2 = posj(-60, 35, -25, 50, -40, 15)    # Random pose 2
    q3 = posj(90, -30, 60, -45, 20, 10)     # Random pose 3
    q4 = posj(-90, 45, -60, 30, -20, 60)    # Random pose 4
    q5 = posj(15, 75, -90, 45, 10, -30)     # Random pose 5
    q6 = posj(-45, -60, 20, 70, -55, 25)    # Random pose 6
    q7 = posj(120, -80, 45, 60, -35, 90)    # Random pose 7

    qlist = [q0, q1, q2, q3, q4, q5, q6, q7]

    # Compute forward kinematics and transformations
    for i, q in enumerate(qlist):
        task_pose = fkin(q)   # [x, y, z, A, B, C]  (Doosan ZYZ Euler, labeled rx,ry,rz)
        x, y, z, A, B, C = task_pose

        # Compute rotation matrix using CORRECT Doosan ZYZ convention
        R = euler_to_rotation(A, B, C)

        # Form homogeneous transformation matrix
        T = np.eye(4)
        T[0:3, 0:3] = R
        T[0:3, 3] = [x, y, z]

        print(f"Joint Pose q{i}: {q}")
        print(f"Task-space Pose (x, y, z, A, B, C) [Doosan ZYZ]: {task_pose}")
        print("\nRotation Matrix R (ZYZ-correct):")
        print(R)
        print("\nHomogeneous Transformation Matrix T = [R | P]:")
        print(T)
        print("--------------------------------------------------\n")

    print("Forward kinematics + homogeneous transformation computation completed.")
    print("You can close this node or press Ctrl+C to exit.\n")
