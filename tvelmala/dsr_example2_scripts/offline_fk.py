#!/usr/bin/env python3
import sys
import xml.etree.ElementTree as ET
import numpy as np

q_list = [[0, 0, 0, 0, 0, 0],
          [90, 0, 0, 0, 0, 0],
          [0, 90, 0, 0, 0, 0],
          [0, 0, 90, 0, 0, 0],
          [0, 0, 0, 90, 0, 0],
          [0, 0, 0, 0, 90, 0],
          [0, 0, 0, 0, 0, 90]]


def rpy_to_matrix(r, p, y):
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def axis_angle_matrix(axis, angle_rad):
    axis = np.array(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        return np.eye(3)
    axis = axis / norm
    x, y, z = axis
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    C = 1 - c
    return np.array([
        [x*x*C + c,    x*y*C - z*s, x*z*C + y*s],
        [y*x*C + z*s,  y*y*C + c,   y*z*C - x*s],
        [z*x*C - y*s,  z*y*C + x*s, z*z*C + c]
    ])


def parse_str(s, default):
    if s is None:
        return default
    return [float(v) for v in s.split()]


def parse_urdf_chain(urdf_path):
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    joints = {}
    parent_of = {}
    for j in root.findall('joint'):
        name = j.get('name')
        jtype = j.get('type')
        parent = j.find('parent').get('link')
        child = j.find('child').get('link')
        origin_el = j.find('origin')
        xyz = parse_str(origin_el.get('xyz') if origin_el is not None else None, [0, 0, 0])
        rpy = parse_str(origin_el.get('rpy') if origin_el is not None else None, [0, 0, 0])
        axis_el = j.find('axis')
        axis = parse_str(axis_el.get('xyz') if axis_el is not None else None, [0, 0, 1])
        joints[child] = {
            'name': name, 'type': jtype, 'parent': parent,
            'xyz': xyz, 'rpy': rpy, 'axis': axis
        }
        parent_of[child] = parent

    all_children = set(joints.keys())
    all_parents = set(parent_of.values())
    root_link = next(iter(all_parents - all_children), None)

    child_of = {}
    for child, info in joints.items():
        child_of.setdefault(info['parent'], []).append(child)

    def walk(link, path):
        children = child_of.get(link, [])
        if not children:
            return path
        best = path
        for c in children:
            candidate = walk(c, path + [joints[c]])
            if len(candidate) > len(best):
                best = candidate
        return best

    full_chain = walk(root_link, [])
    revolute_chain = [j for j in full_chain if j['type'] == 'revolute']
    return revolute_chain


def fk(chain, joint_angles_deg):
    T = np.eye(4)
    for joint, angle_deg in zip(chain, joint_angles_deg):
        R_origin = rpy_to_matrix(*joint['rpy'])
        T_origin = np.eye(4)
        T_origin[:3, :3] = R_origin
        T_origin[:3, 3] = joint['xyz']

        R_joint = axis_angle_matrix(joint['axis'], np.deg2rad(angle_deg))
        T_joint = np.eye(4)
        T_joint[:3, :3] = R_joint

        T = T @ T_origin @ T_joint
    return T


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 offline_fk.py /path/to/m1013.urdf")
        sys.exit(1)

    urdf_path = sys.argv[1]
    chain = parse_urdf_chain(urdf_path)

    print(f"Found {len(chain)} revolute joints in chain:")
    for j in chain:
        print(f"  {j['name']}  (origin xyz={j['xyz']}, axis={j['axis']})")
    print()

    np.set_printoptions(precision=4, suppress=True)

    for i, q_angles in enumerate(q_list):
        if len(q_angles) != len(chain):
            print(f"WARNING: q_list has {len(q_angles)} values but chain has "
                  f"{len(chain)} revolute joints -- check URDF chain detection.")
        T = fk(chain, q_angles)
        pos = T[:3, 3]

        print(f"Iteration {i}")
        print(f"Joint angles (deg): {q_angles}")
        print(f"End-effector position [x, y, z]: {pos}")
        print("Homogeneous transformation matrix:")
        print(T)
        print()


if __name__ == "__main__":
    main()
