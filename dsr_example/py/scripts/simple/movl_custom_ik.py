#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# movl(pos, max_vel, acc): straight-line Cartesian move (position AND
# orientation interpolated together) using YOUR OWN IK (ik_all/posx_to_T
# from IK_test.py), not the robot controller's.
#
# No servoj/servol exists in this DSR_ROBOT.py build -- confirmed by grep.
# Instead this uses movesj(pos_list, vel, acc, time, mod): a single call
# that hands the controller a LIST of posj joint waypoints and lets it
# execute them as one smooth spline. We generate that list by solving IK
# at each point of a trapezoidal-profile straight-line path (position in
# mm + orientation in deg, interpolated together), then pass the planned
# total duration as `time` so the controller's pacing matches the planned
# profile instead of re-deriving its own from vel/acc.
#
# ASSUMPTIONS ABOUT IK_test.py (paste the real def lines if these are wrong):
#   - posx_to_T(posx)  : posx = [x,y,z,rx,ry,rz] (mm, deg) -> 4x4 T
#   - ik_all(T)        : -> list of joint-angle solutions, each 6 values in DEGREES
#
# Usage (as a function, from another script):
#   from movl_custom_ik import movl
#   movl([300.0, 100.0, 50.0, 180.0, 0.0, 90.0], max_vel=80, acc=50)
#
# Or run directly:
#   rosrun dsr_example_py movl_custom_ik.py 300 100 50 180 0 90 80 50

import rospy
import os, sys
sys.dont_write_bytecode = True
import numpy as np

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *

# --- Your own IK pipeline (same folder as this script) ---
from IK_test import posx_to_T, ik_all   # ADJUST if these names/args differ

DT = 0.02   # waypoint spacing used only to build a dense-enough pos_list (50 samples/s
            # worth of IK solves); the controller's own interpolation handles the rest.


def movel_plan_6d(pos_target, vel, acc, pos_current, dt=DT):
    """Trapezoidal-profile straight-line plan over the FULL 6D pose
    [x,y,z,rx,ry,rz]: position (mm) and orientation (deg) are both linearly
    interpolated using the same time-scaled path fraction s(t)/total_dist."""
    p0 = np.asarray(pos_current, dtype=float)
    p1 = np.asarray(pos_target, dtype=float)

    xyz0, xyz1 = p0[0:3], p1[0:3]
    diff_vec = xyz1 - xyz0
    total_dist = np.linalg.norm(diff_vec)
    if total_dist < 1e-9:
        raise ValueError("movel_plan_6d: start == target position, nothing to move")
    unit_vec = diff_vec / total_dist

    t_acc = vel / acc
    d_acc = 0.5 * acc * t_acc ** 2
    if 2 * d_acc > total_dist:
        t_acc = np.sqrt(total_dist / acc)
        peak_vel = acc * t_acc
        d_const, t_const = 0.0, 0.0
    else:
        peak_vel = vel
        d_const = total_dist - 2 * d_acc
        t_const = d_const / vel
    t_total = 2 * t_acc + t_const

    tvec = np.arange(0.0, t_total + dt, dt)
    if tvec[-1] > t_total:
        tvec[-1] = t_total
    N = len(tvec)

    pose = np.zeros((N, 6))
    for i, ti in enumerate(tvec):
        if ti <= t_acc:
            s = 0.5 * acc * ti ** 2
        elif ti <= t_acc + t_const:
            s = d_acc + peak_vel * (ti - t_acc)
        else:
            dtd = ti - (t_acc + t_const)
            s = d_acc + d_const + peak_vel * dtd - 0.5 * acc * dtd ** 2
        s = np.clip(s, 0.0, total_dist)
        frac = s / total_dist
        pose[i, 0:3] = xyz0 + unit_vec * s
        pose[i, 3:6] = p0[3:6] + frac * (p1[3:6] - p0[3:6])

    return dict(tvec=tvec, pose=pose, t_total=t_total, dist=total_dist, peak_vel=peak_vel)


def closest_solution(sols, q_ref_deg):
    """Pick the IK solution closest (joint-space L2 distance, degrees) to
    q_ref_deg, for continuity between consecutive waypoints."""
    q_ref = np.asarray(q_ref_deg, dtype=float)
    best, best_d = None, None
    for sol in sols:
        q = np.asarray(sol, dtype=float)
        d = np.linalg.norm(q - q_ref)
        if best_d is None or d < best_d:
            best, best_d = q, d
    return best


def movl(pos, max_vel, acc, dt=DT):
    """pos = [x,y,z,rx,ry,rz] (mm, deg) -- same calling convention as movej(posj).
    Builds the full joint-waypoint list via your own IK, then executes it as
    one movesj() spline, paced by the planned total duration."""
    current_posx, _sol = get_current_posx()
    current_q = list(get_current_posj())

    plan = movel_plan_6d(pos, vel=max_vel, acc=acc, pos_current=list(current_posx), dt=dt)
    print("movl: dist=%.2fmm  t_total=%.3fs  peak_vel=%.2fmm/s  samples=%d" %
         (plan['dist'], plan['t_total'], plan['peak_vel'], len(plan['tvec'])))

    pos_list = []
    q_prev = current_q
    n_failed = 0
    for i in range(len(plan['tvec'])):
        pose_i = plan['pose'][i]
        T_i = posx_to_T(list(pose_i))
        sols = ik_all(T_i)
        if not sols:
            n_failed += 1
            q_i = q_prev   # hold previous joint set if IK fails at this sample
        else:
            q_i = closest_solution(sols, q_prev)
        pos_list.append(posj(*list(q_i)))
        q_prev = q_i

    if n_failed:
        print("[WARN] IK failed at %d/%d samples -- those waypoints repeat the prior joint set." %
             (n_failed, len(plan['tvec'])))

    # Safety check: a tiny Cartesian step can still correspond to a huge
    # joint-angle jump if closest_solution() lets the IK branch flip near a
    # singularity. Sending that discontinuity to movesj can crash the
    # real-time controller (observed). Abort instead of sending it.
    MAX_JOINT_STEP_DEG = 15.0
    q_arr = [np.array(p.data if hasattr(p, "data") else list(p)) for p in pos_list]
    for i in range(1, len(q_arr)):
        step = np.max(np.abs(q_arr[i] - q_arr[i - 1]))
        if step > MAX_JOINT_STEP_DEG:
            raise RuntimeError(
                "Aborting: joint step of %.1f deg between waypoints %d and %d exceeds safety "
                "limit (%.1f deg) -- likely an IK branch flip near a singularity. "
                "Not sending this trajectory to movesj." % (step, i - 1, i, MAX_JOINT_STEP_DEG))

    # movesj's underlying ROS service field for waypoint count is a signed
    # byte (max 127) -- cap well under that, downsampling evenly (always
    # keeping the first and last point) so the path shape is preserved.
    MAX_WAYPOINTS = 120
    if len(pos_list) > MAX_WAYPOINTS:
        idx = np.linspace(0, len(pos_list) - 1, MAX_WAYPOINTS).round().astype(int)
        idx = sorted(set(idx.tolist()))
        if idx[-1] != len(pos_list) - 1:
            idx.append(len(pos_list) - 1)
        pos_list = [pos_list[i] for i in idx]
        print("Downsampled waypoints to %d (movesj's waypoint-count field is a signed byte, max 127)." %
             len(pos_list))

    print("Executing movesj() spline through %d joint waypoints, time=%.3fs ..." %
         (len(pos_list), plan['t_total']))
    ret = movesj(pos_list, time=float(plan['t_total']), mod=DR_MV_MOD_ABS)
    print("movesj returned: %s" % ret)

    final_posx, _ = get_current_posx()
    print("Final posx: %s" % np.round(final_posx, 2))
    print("Target was: %s" % np.round(pos, 2))
    return ret


if __name__ == "__main__":
    rospy.init_node('dsr_movl_custom_ik')
    rospy.sleep(0.5)
    args = [float(a) for a in sys.argv[1:]]
    if len(args) < 8:
        print("Usage: movl_custom_ik.py x y z rx ry rz max_vel acc")
        sys.exit(1)
    pos = args[0:6]
    max_vel, acc = args[6], args[7]
    movl(pos, max_vel, acc)
