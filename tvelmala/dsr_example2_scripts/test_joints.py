#!/usr/bin/env python3
import dsr_msgs2.srv as _srv
if not hasattr(_srv, "SetSingularityHandlingForce"):
    _srv.SetSingularityHandlingForce = _srv.SetSingularHandlingForce

import numpy as np
import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m1013"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

q_list = [[0, 0, 0, 0, 0, 0],
          [90, 0, 0, 0, 0, 0],
          [0, 90, 0, 0, 0, 0],
          [0, 0, 90, 0, 0, 0],
          [0, 0, 0, 90, 0, 0],
          [0, 0, 0, 0, 90, 0],
          [0, 0, 0, 0, 0, 90]]


def rot_z(deg):
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0],
                      [s,  c, 0],
                      [0,  0, 1]])


def rot_y(deg):
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[ c, 0, s],
                      [ 0, 1, 0],
                      [-s, 0, c]])


def rot_zyz(rz1, ry, rz2):
    return rot_z(rz1) @ rot_y(ry) @ rot_z(rz2)


def homogeneous_transform(pos):
    x, y, z, rz1, ry, rz2 = pos
    R = rot_zyz(rz1, ry, rz2)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('test_joints_loop', namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    from DSR_ROBOT2 import fkin, posj, DR_BASE

    np.set_printoptions(precision=4, suppress=True)

    for i, q_angles in enumerate(q_list):
        jpos = posj(q_angles)
        result = fkin(jpos, ref=DR_BASE)  # [x, y, z, rz1, ry, rz2]

        T = homogeneous_transform(result)

        print(f"Iteration {i}")
        print(f"Joint angles (deg): {q_angles}")
        print(f"Position [x, y, z, rz1, ry, rz2]: "
              f"{[f'{v:.4f}' for v in result]}")
        print("Homogeneous transformation matrix:")
        print(T)
        print()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()