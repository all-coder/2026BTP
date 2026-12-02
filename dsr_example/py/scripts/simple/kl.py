#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Doosan M1013: movejx to a task pose, then print final T

import rospy
import os, sys, threading
sys.dont_write_bytecode = True
import numpy as np
from math import radians, cos, sin

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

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

# ---------------- Main ----------------
# ---------------- Main ----------------
if __name__ == "__main__":
    rospy.init_node('dsr_forward_kinematics_test')
    rospy.on_shutdown(shutdown)

    t1 = threading.Thread(target=thread_subscriber)
    t1.daemon = True
    t1.start()

    pub_stop = rospy.Publisher('/'+ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.sleep(1.0)

    print("\n========== Doosan Forward Kinematics + Transform Test ==========\n")

    np.set_printoptions(precision=4, suppress=True, linewidth=120)

    # ---- Move to target pose ----
    #x1 = posx(400, 500, 800.0, 0.0, 180.0, 0.0)
    #movejx(x1, vel=3, acc=6, sol=0)

    # ---- Read BEFORE going home ----
    pose_rob = get_current_posx(DR_BASE)[0]
    q_rob = list(get_current_posj())
    T_final = posx_to_T(pose_rob)

    # ---- Copy-paste blocks for IK_test.py ----
    print("\n# ===== MODE 1: joint angles (deg) =====")
    print("T_target = fk_dh(np.array([%s]))" % ", ".join("%.6f" % v for v in q_rob))

    print("\n# ===== MODE 2: 4x4 T matrix =====")
    print("T_target = np.array([")
    for r in range(4):
        print("    [%s]%s" % (", ".join("%.6f" % T_final[r, c] for c in range(4)),
                              "," if r < 3 else ""))
    print("])")

    print("\n# ===== MODE 3: pose [x y z A B C] =====")
    print("T_target = posx_to_T([%s])" % ", ".join("%.6f" % float(v) for v in pose_rob))

    print("\nJoint angles (deg) =", np.array(q_rob, dtype=float))

    # ---- Now go home ----
    p1 = posj(0, 0, 0, 0, 0, 0)
    movej(p1, vel=3, acc=3)
