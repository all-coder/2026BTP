#!/usr/bin/env python3
"""Move the Doosan M1013 in a straight line (ROS 1 Noetic) using Pieper IK.

Put this file, inverse_kinematics/ and trajectory_planning/ in the same folder, then:

    python3 m1013_cartesian_line_ros1.py --delta 0.0 0.0 -0.10 --dry-run
    python3 m1013_cartesian_line_ros1.py --delta 0.0 0.0 -0.10
    python3 m1013_cartesian_line_ros1.py --end 0.5 0.1 0.6 --duration 6

How it works
  1. read the current joints, run forward kinematics -> start pose
  2. keep the start orientation fixed, interpolate the tool position on the
     straight segment start -> end with a time law (lspb or cubic_bspline)
  3. solve Pieper IK at every sample, always picking the branch nearest to the
     previous sample so the arm cannot flip elbow/wrist mid-line
  4. check the result (still on the line, limits, no branch jumps)
  5. stream it to the robot (servoj_stream topic or FollowJointTrajectory)

Only rospy and dsr_msgs are needed, and only at execution time, so the
planning part can be run offline with --start-q.
"""

import argparse
import math
import sys

import numpy as np

from inverse_kinematics.pieper_ik import solve as pieper_solve
from trajectory_planning import cubic_bspline, lspb

# identified mdh constants in metres (keep in sync with m1013_inverse_kinematics.py)
D1, D2, A3, D4, D6 = (
    0.152652083304,
    0.0348267766744,
    0.619944661287,
    0.558932046951,
    0.121001746285,
)

# [alpha_i, a_i, theta_offset_i, d_i] from m1013_mdh.py
DH_TABLE = [
    (0.0,          0.0, 0.0,          D1),
    (-math.pi / 2, 0.0, -math.pi / 2, D2),
    (0.0,          A3,  math.pi / 2,  0.0),
    (math.pi / 2,  0.0, 0.0,          D4),
    (-math.pi / 2, 0.0, 0.0,          0.0),
    (math.pi / 2,  0.0, 0.0,          D6),
]

# Limits used for validation. Edit if your robot is configured differently.
# Positions: tightest of the ROS 1 MoveIt config (joint3 = 145 deg) and the
# limits noted in your ROS 2 files (joint3 = 135 deg). The ROS 1 URDF is much
# looser (joint2 = +/-360 deg) so it is NOT used here.
POSITION_LIMITS = np.radians([360.0, 95.0, 135.0, 360.0, 135.0, 360.0])
# velocities: moveit_config_m1013/config/joint_limits.yaml (deg/s)
VELOCITY_LIMITS = np.radians([120.0, 120.0, 150.0, 225.0, 225.0, 225.0])
# a single-step jump bigger than this means the IK switched branch
MAX_STEP = math.pi / 4

JOINT_NAMES = [f"joint{i}" for i in range(1, 7)]  # ROS 1 driver naming


# ----------------------------------------------------------------------------
# kinematics (numpy, no sympy, no ROS)
# ----------------------------------------------------------------------------
def _link(alpha, a, theta, d):
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return np.array([
        [ct,      -st,      0.0, a],
        [st * ca, ct * ca, -sa, -sa * d],
        [st * sa, ct * sa,  ca,  ca * d],
        [0.0,     0.0,      0.0, 1.0],
    ])


def forward_kinematics(q):
    T = np.eye(4)
    for (alpha, a, offset, d), angle in zip(DH_TABLE, q):
        T = T @ _link(alpha, a, angle + offset, d)
    return T


def orientation_error(Ra, Rb):
    value = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return math.acos(float(np.clip(value, -1.0, 1.0)))


def nearest_equivalent(q, reference):
    return np.array([
        a + 2.0 * math.pi * round((r - a) / (2.0 * math.pi))
        for a, r in zip(q, reference)
    ])


def solve_pose(target, reference):
    q, _, ok = pieper_solve(target, reference, D1, D2, A3, D4, D6)
    if not ok:
        raise RuntimeError("pieper ik found no solution (target out of reach?)")
    return nearest_equivalent(q, reference)


# ----------------------------------------------------------------------------
# straight-line planning (ROS-free)
# ----------------------------------------------------------------------------
def plan_straight_line(q_start, p_end, duration, dt, planner="lspb"):
    """Return dict t, q, qd, qdd (joint space) for a straight tool-tip line."""
    q_start = np.asarray(q_start, dtype=float)
    T0 = forward_kinematics(q_start)
    p0, R0 = T0[:3, 3], T0[:3, :3]
    p1 = np.asarray(p_end, dtype=float)

    if np.linalg.norm(p1 - p0) < 1e-6:
        raise ValueError("start and end are the same point")

    # one scalar time law s(t): 0 -> 1, so every axis shares it and the path
    # in space is exactly the straight segment
    planner_plan = {"lspb": lspb.plan, "cubic_bspline": cubic_bspline.plan}[planner]
    law = planner_plan([0.0], [1.0], duration, dt)
    t = np.asarray(law["t"], dtype=float)
    s = np.asarray(law["q"], dtype=float)[:, 0]
    s[0], s[-1] = 0.0, 1.0

    q = np.empty((len(t), 6))
    reference = q_start
    for i, si in enumerate(s):
        pose = np.eye(4)
        pose[:3, :3] = R0                      # orientation held constant
        pose[:3, 3] = p0 + si * (p1 - p0)
        try:
            reference = solve_pose(pose, reference)   # nearest branch to previous
        except RuntimeError as error:
            raise RuntimeError(f"sample {i}/{len(t) - 1} "
                               f"(s={si:.3f}): {error}") from error
        q[i] = reference

    edge = 2 if len(t) > 2 else 1
    qd = np.gradient(q, t, axis=0, edge_order=edge)
    qdd = np.gradient(qd, t, axis=0, edge_order=edge)
    qd[[0, -1]] = 0.0                          # rest-to-rest

    return {"t": t, "q": q, "qd": qd, "qdd": qdd, "p0": p0, "p1": p1, "R": R0}


def validate(traj, verbose=True):
    """Raise RuntimeError if the plan is unsafe or not actually straight."""
    q, qd, p0, p1, R = traj["q"], traj["qd"], traj["p0"], traj["p1"], traj["R"]

    # 1) FK of every IK sample must lie on the line with the same orientation
    direction = (p1 - p0) / np.linalg.norm(p1 - p0)
    line_err = rot_err = 0.0
    for sample in q:
        T = forward_kinematics(sample)
        offset = T[:3, 3] - p0
        line_err = max(line_err, np.linalg.norm(offset - direction * (offset @ direction)))
        rot_err = max(rot_err, orientation_error(R, T[:3, :3]))
    if line_err > 1e-6 or rot_err > 1e-6:
        raise RuntimeError(f"path is not straight: deviation {line_err:.3g} m, "
                           f"orientation error {rot_err:.3g} rad")

    # 2) no IK branch flips
    steps = np.abs(np.diff(q, axis=0))
    if np.any(steps > MAX_STEP):
        i, j = np.argwhere(steps > MAX_STEP)[0]
        raise RuntimeError(f"IK branch jump at sample {i + 1} on joint{j + 1} "
                           f"({math.degrees(steps[i, j]):.1f} deg in one step); "
                           "the line passes near a singularity or leaves the "
                           "starting configuration")

    # 3) joint position and velocity limits
    over = np.argwhere(np.abs(q) > POSITION_LIMITS)
    if len(over):
        i, j = over[0]
        raise RuntimeError(f"joint{j + 1} reaches {math.degrees(q[i, j]):.1f} deg, "
                           f"limit {math.degrees(POSITION_LIMITS[j]):.0f} deg")
    over = np.argwhere(np.abs(qd) > VELOCITY_LIMITS)
    if len(over):
        i, j = over[0]
        raise RuntimeError(f"joint{j + 1} needs {math.degrees(abs(qd[i, j])):.0f} deg/s, "
                           f"limit {math.degrees(VELOCITY_LIMITS[j]):.0f} deg/s; "
                           "increase --duration")

    if verbose:
        print(f"  samples           : {len(q)}")
        print(f"  max line deviation: {line_err:.2e} m")
        print(f"  max orient. error : {rot_err:.2e} rad")
        print(f"  peak joint speed  : "
              + " ".join(f"{100 * v:3.0f}%" for v in np.max(np.abs(qd), axis=0) / VELOCITY_LIMITS)
              + "  of limit (j1..j6)")
        print(f"  closest to pos lim: {math.degrees(np.min(POSITION_LIMITS - np.max(np.abs(q), axis=0))):.1f} deg")


# ----------------------------------------------------------------------------
# ROS 1 side (imports are local so the planner works without ROS)
# ----------------------------------------------------------------------------
def read_joints(namespace, timeout=5.0):
    import rospy
    from sensor_msgs.msg import JointState

    msg = rospy.wait_for_message(f"/{namespace}/joint_states", JointState, timeout=timeout)
    by_name = dict(zip(msg.name, msg.position))
    return np.array([by_name[name] for name in JOINT_NAMES], dtype=float)


def execute_servoj(namespace, traj, dt):
    """Stream one ServoJStream message per sample at 1/dt Hz."""
    import rospy
    from dsr_msgs.msg import ServoJStream

    pub = rospy.Publisher(f"/{namespace}/servoj_stream", ServoJStream, queue_size=20)
    deadline = rospy.Time.now() + rospy.Duration(5.0)
    while pub.get_num_connections() == 0 and rospy.Time.now() < deadline:
        rospy.sleep(0.05)
    if pub.get_num_connections() == 0:
        raise RuntimeError(f"nobody subscribed to /{namespace}/servoj_stream")

    rate = rospy.Rate(1.0 / dt)
    try:
        for q, qd, qdd in zip(traj["q"], traj["qd"], traj["qdd"]):
            if rospy.is_shutdown():
                raise KeyboardInterrupt
            msg = ServoJStream()
            msg.pos = np.degrees(q).tolist()             # driver works in degrees
            msg.vel = np.abs(np.degrees(qd)).tolist()    # same convention as your ROS 2 interface
            msg.acc = np.abs(np.degrees(qdd)).tolist()
            msg.time = dt
            pub.publish(msg)
            rate.sleep()
    except KeyboardInterrupt:
        stop_robot(namespace)
        raise


def execute_action(namespace, traj):
    """Send the whole path as a FollowJointTrajectory goal."""
    import actionlib
    import rospy
    from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
    from trajectory_msgs.msg import JointTrajectoryPoint

    name = f"/{namespace}/dsr_joint_trajectory_controller/follow_joint_trajectory"
    client = actionlib.SimpleActionClient(name, FollowJointTrajectoryAction)
    if not client.wait_for_server(rospy.Duration(5.0)):
        raise RuntimeError(f"action server {name} not available")

    goal = FollowJointTrajectoryGoal()
    goal.trajectory.joint_names = JOINT_NAMES
    for t, q, qd in zip(traj["t"], traj["q"], traj["qd"]):
        point = JointTrajectoryPoint()
        point.positions = q.tolist()
        point.velocities = qd.tolist()
        point.time_from_start = rospy.Duration.from_sec(float(t))
        goal.trajectory.points.append(point)

    client.send_goal(goal)
    try:
        client.wait_for_result()
    except KeyboardInterrupt:
        client.cancel_all_goals()
        stop_robot(namespace)
        raise
    result = client.get_result()
    if result is None or getattr(result, "error_code", 0) != 0:
        raise RuntimeError(f"trajectory failed: {result}")


def stop_robot(namespace):
    import rospy
    from dsr_msgs.srv import MoveStop

    try:
        service = rospy.ServiceProxy(f"/{namespace}/motion/move_stop", MoveStop)
        service(1)  # 1 = quick stop (stop category 2)
        print("robot stop requested")
    except Exception as error:  # pylint: disable=broad-except
        print(f"could not stop robot: {error}")


# ----------------------------------------------------------------------------
def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--end", nargs=3, type=float, metavar=("X", "Y", "Z"),
                        help="absolute end position in metres (robot base frame)")
    target.add_argument("--delta", nargs=3, type=float, metavar=("DX", "DY", "DZ"),
                        help="move by this offset in metres from the current position")
    parser.add_argument("--duration", type=float, default=5.0, help="seconds")
    parser.add_argument("--dt", type=float, default=None,
                        help="sample period (default 0.02 s servoj, 0.1 s action)")
    parser.add_argument("--planner", choices=("lspb", "cubic_bspline"), default="lspb")
    parser.add_argument("--exec", dest="mode", choices=("servoj", "action"), default="servoj")
    parser.add_argument("--namespace", default="dsr01m1013",
                        help="ROS namespace = <ns><model> from your launch file")
    parser.add_argument("--start-q", nargs=6, type=float, metavar="DEG",
                        help="plan from these joint angles (deg) instead of /joint_states")
    parser.add_argument("--dry-run", action="store_true", help="plan and verify only")
    parser.add_argument("--yes", action="store_true", help="skip the confirmation prompt")
    args = parser.parse_args(argv)

    dt = args.dt if args.dt is not None else (0.02 if args.mode == "servoj" else 0.1)
    if not (math.isfinite(args.duration) and args.duration > 0 and 0 < dt < args.duration):
        parser.error("need 0 < dt < duration")

    need_ros = not (args.dry_run and args.start_q is not None)
    if need_ros:
        import rospy
        rospy.init_node("m1013_cartesian_line", anonymous=True, disable_signals=False)

    try:
        q_start = (np.radians(args.start_q) if args.start_q is not None
                   else read_joints(args.namespace))
        p_now = forward_kinematics(q_start)[:3, 3]
        p_end = np.array(args.end) if args.end is not None else p_now + np.array(args.delta)

        print(f"start (m): {np.round(p_now, 4).tolist()}")
        print(f"end   (m): {np.round(p_end, 4).tolist()}   "
              f"length {np.linalg.norm(p_end - p_now):.3f} m, {args.duration:g} s")

        traj = plan_straight_line(q_start, p_end, args.duration, dt, args.planner)
        print("plan check:")
        validate(traj)

        if args.dry_run:
            print("dry run: nothing sent")
            return 0
        if not args.yes and input("move the robot? [y/N] ").strip().lower() != "y":
            print("cancelled")
            return 0

        if args.mode == "servoj":
            execute_servoj(args.namespace, traj, dt)
        else:
            execute_action(args.namespace, traj)

        if need_ros:
            rospy.sleep(0.5)  # let the last samples finish before reading back
            err = np.linalg.norm(forward_kinematics(read_joints(args.namespace))[:3, 3] - p_end)
            print(f"done, final position error {err * 1000:.2f} mm")
        return 0

    except KeyboardInterrupt:
        print("interrupted")
        return 130
    except Exception as error:  # pylint: disable=broad-except
        print(f"error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
