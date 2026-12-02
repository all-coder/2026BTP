#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Straight-line move with orientation:  movel [x, y, z, A, B, C] max_vel acc
# Uses movel_plan.py (trapezoidal profile) + analytic IK from IK_test.py.
#
# Pose convention = Doosan posx: x y z in mm, A B C in deg (ZYZ Euler).
# vel / acc: mm/s and mm/s^2 for translation, the same numbers are used as
# deg/s and deg/s^2 for rotation. The slower of the two decides the duration.
#
# Put movel_plan.py, movel_ik.py and IK_test.py in the SAME folder.
#
# Interactive:   python3 movel_ik.py
#                > pos                                   (print current posx)
#                > plan  [400, 500, 800, 0, 180, 0] 100 50   (dry run)
#                > movel [400, 500, 800, 0, 180, 0] 100 50
#                > movel [400, 500, 800] 100 50          (position only, keep orientation)
#                > quit
# One-shot:      python3 movel_ik.py 400 500 800 0 180 0 100 50
# From Python:   from movel_ik import movel_ik
#                movel_ik([400, 500, 800, 0, 180, 0], 100, 50)

import re
import sys
sys.dont_write_bytecode = True
import numpy as np
import rospy

from IK_test import *          # fk_dh, select_best, posx_to_T, posj, movej, movesj, mwait, ...
from movel_plan import movel_plan

MAX_JUMP_DEG = 20.0            # abort if joints jump more than this between waypoints
WP_PERIOD    = 0.10            # seconds between joint waypoints


# ---------------- rotation interpolation (SLERP via axis-angle) ----------------
def _rot_angle_axis(R):
    """Rotation matrix -> (angle rad in [0, pi], unit axis)."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    ang = np.arccos(c)
    if ang < 1e-9:
        return 0.0, np.array([0.0, 0.0, 1.0])
    if abs(ang - np.pi) < 1e-6:                      # 180 deg: axis from R + I
        M = (R + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(M)))
        v = M[:, k] / np.sqrt(M[k, k])
        return ang, v / np.linalg.norm(v)
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(ang))
    return ang, ax / np.linalg.norm(ax)


def _axis_angle_R(ax, ang):
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * (K @ K)


# ---------------- planning ----------------
def _scalar_profile(dist, vel, acc):
    """Trapezoidal s(t) over a scalar distance, reusing movel_plan."""
    seg = movel_plan([dist, 0.0, 0.0], vel, acc, [0.0, 0.0, 0.0])
    return seg['tvec'], seg['pos'][:, 0], seg['t_total']


def plan_joint_path(target, vel, acc, q_cur):
    """target = [x,y,z] (hold orientation) or [x,y,z,A,B,C]. Returns (info, joint path). Nothing moves."""
    T_cur = fk_dh(q_cur)
    x0, R0 = T_cur[:3, 3], T_cur[:3, :3]

    target = [float(v) for v in target]
    if len(target) == 3:
        x1, R1 = np.array(target), R0
    elif len(target) == 6:
        T1 = posx_to_T(target)
        x1, R1 = T1[:3, 3], T1[:3, :3]
    else:
        raise ValueError("target must be [x,y,z] or [x,y,z,A,B,C]")

    d_lin = float(np.linalg.norm(x1 - x0))
    ang, ax_loc = _rot_angle_axis(R0.T @ R1)         # relative rotation in the start frame
    d_rot = float(np.degrees(ang))

    if d_lin < 1e-6 and d_rot < 1e-4:
        raise ValueError("target equals current pose, nothing to move")

    # Each part gets its own trapezoid; the slower one is the master timeline.
    prof_lin = _scalar_profile(d_lin, vel, acc) if d_lin >= 1e-6 else None
    prof_rot = _scalar_profile(d_rot, vel, acc) if d_rot >= 1e-4 else None
    if prof_lin and prof_rot:
        tvec, s, t_total = prof_lin if prof_lin[2] >= prof_rot[2] else prof_rot
        d_master = d_lin if prof_lin[2] >= prof_rot[2] else d_rot
    else:
        tvec, s, t_total = prof_lin or prof_rot
        d_master = d_lin if prof_lin else d_rot
    frac_all = np.clip(s / d_master, 0.0, 1.0)

    n_wp = max(3, int(t_total / WP_PERIOD) + 1)
    idx = np.linspace(0, len(tvec) - 1, n_wp).astype(int)

    q_prev = np.asarray(q_cur, dtype=float)
    path = []
    for n, k in enumerate(idx[1:], start=1):         # skip first sample (= current pose)
        f = frac_all[k]
        T = np.eye(4)
        T[:3, 3] = x0 + f * (x1 - x0)
        T[:3, :3] = R0 @ _axis_angle_R(ax_loc, f * ang)

        cands = select_best(T, q_prev)               # sorted by weighted distance to q_prev
        if not cands:
            raise RuntimeError("No IK solution at waypoint %d/%d (workspace or joint limit)" % (n, len(idx) - 1))
        q = cands[0][1]

        jump = np.max(np.abs(q - q_prev))
        if jump > MAX_JUMP_DEG:
            raise RuntimeError("Joint jump %.1f deg at waypoint %d (near singularity / branch flip)" % (jump, n))
        path.append(q)
        q_prev = q

    info = {'d_lin': d_lin, 'd_rot': d_rot, 't_total': t_total}
    return info, path


def _execute(path, t_total):
    if 'movesj' in globals():
        movesj([posj(*q) for q in path], time=t_total)
    else:                                            # fallback: blended movej chain
        dt = t_total / len(path)
        for q in path[:-1]:
            movej(posj(*q), time=dt, radius=20)
        movej(posj(*path[-1]), time=dt)
    mwait()


def movel_ik(target, vel, acc, dry_run=False):
    q_cur = np.array(list(get_current_posj()), dtype=float)
    info, path = plan_joint_path(target, vel, acc, q_cur)   # raises before moving if unsafe
    print("movel: dist = %.1f mm, rot = %.1f deg, t_total = %.2f s, %d waypoints"
          % (info['d_lin'], info['d_rot'], info['t_total'], len(path)))
    if dry_run:
        print("dry run OK, final q =", np.round(path[-1], 2))
        return
    _execute(path, info['t_total'])
    print("done. final posx =", np.round(np.array(get_current_posx(DR_BASE)[0], dtype=float), 2))


# ---------------- command parsing ----------------
def parse_cmd(line):
    """'movel [x,y,z,A,B,C] vel acc' -> (cmd, target(3 or 6), vel, acc)"""
    m = re.search(r'[A-Za-z_]+', line)
    if m is None:
        raise ValueError("could not read a command word in: %r" % line)
    cmd = m.group(0).lower()
    nums = [float(v) for v in re.findall(r'[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?', line)]
    if len(nums) == 5:
        return cmd, nums[0:3], nums[3], nums[4]
    if len(nums) == 8:
        return cmd, nums[0:6], nums[6], nums[7]
    raise ValueError("use: movel [x, y, z, A, B, C] vel acc   (or [x, y, z] vel acc)")


if __name__ == "__main__":
    rospy.init_node('movel_ik_node')
    pub_stop = rospy.Publisher('/' + ROBOT_ID + ROBOT_MODEL + '/stop', RobotStop, queue_size=10)
    rospy.on_shutdown(lambda: pub_stop.publish(stop_mode=STOP_TYPE_QUICK))
    rospy.sleep(1.0)

    argv = rospy.myargv(argv=sys.argv)[1:]
    if argv:                                         # one-shot
        a = [float(v) for v in argv]
        if len(a) == 5:
            movel_ik(a[0:3], a[3], a[4])
        elif len(a) == 8:
            movel_ik(a[0:6], a[6], a[7])
        else:
            print("usage: movel_ik.py x y z [A B C] vel acc")
            sys.exit(1)
        sys.exit(0)

    print("Commands:  movel [x,y,z,A,B,C] vel acc  |  plan [x,y,z,A,B,C] vel acc  |  pos  |  quit")
    while not rospy.is_shutdown():
        try:
            line = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        line = line.lstrip("> \t").strip()           # ignore '>' if pasted from examples
        if not line:
            continue
        low = line.lower()
        if low in ("q", "quit", "exit"):
            break
        if low == "pos":
            print("posx =", np.round(np.array(get_current_posx(DR_BASE)[0], dtype=float), 3))
            continue
        try:
            cmd, target, vel, acc = parse_cmd(line)
            if cmd in ("movel", "movl"):
                movel_ik(target, vel, acc)
            elif cmd == "plan":
                movel_ik(target, vel, acc, dry_run=True)
            else:
                print("unknown command:", cmd)
        except Exception as e:
            print("ERROR:", e)
