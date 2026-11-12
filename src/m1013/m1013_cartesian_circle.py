#!/usr/bin/env python3

import argparse
import importlib

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from m1013.m1013_cartesian_line import (
    check_pose,
    confirm_configuration,
    load_motion,
    validate_motion,
)
from trajectory_validation.sources import limit_sources


# construct a right-handed plane basis in the identified mdh base frame
def plane_axes(plane, normal=None, plane_x=None):
    defaults = {
        "xy": ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        "xz": ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0]),
        "yz": ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    }
    default_normal, default_x = defaults[plane]
    n = np.asarray(default_normal if normal is None else normal, dtype=float)

    if n.shape != (3,) or not np.all(np.isfinite(n)) or not np.any(n):
        raise ValueError("plane normal must contain three finite values and be nonzero")

    # scale before normalization to avoid overflow and underflow
    n = n / np.max(np.abs(n))
    n /= np.linalg.norm(n)
    if plane_x is None:
        plane_x = default_x if normal is None else np.eye(3)[np.argmin(np.abs(n))]
    u = np.asarray(plane_x, dtype=float)

    if u.shape != (3,) or not np.all(np.isfinite(u)) or not np.any(u):
        raise ValueError("--plane-x must contain three finite values and be nonzero")

    u = u / np.max(np.abs(u))
    u /= np.linalg.norm(u)
    u = u - np.dot(u, n) * n
    length = np.linalg.norm(u)
    if length < 1e-10:
        raise ValueError("--plane-x must not be parallel or nearly parallel to the normal")
    u /= length
    v = np.cross(n, u)
    v /= np.linalg.norm(v)
    u = np.cross(v, n)
    u /= np.linalg.norm(u)
    return n, u, v


# evaluate circle positions at the requested progress values
def circle_positions(s, center, radius, u, v, start_angle, sweep):
    s = np.asarray(s, dtype=float)
    angle0 = np.radians(start_angle % 360.0)
    angles = angle0 + np.radians(sweep) * s
    if abs(sweep) == 360.0:
        angles = np.where(s == 1.0, angle0, angles)
    positions = np.asarray(center, dtype=float) + radius * (
        np.cos(angles)[:, None] * u + np.sin(angles)[:, None] * v
    )
    if not np.all(np.isfinite(positions)):
        raise ValueError("circle coordinates overflow; reduce --center or --radius")
    return positions


# evaluate the circle while holding the flange rotation fixed in the base frame
def circle_poses(progress, center, radius, u, v, start_angle, sweep, rotation):
    s = np.asarray(progress["q"], dtype=float)
    if s.ndim != 2 or s.shape[1] != 1 or len(s) < 2:
        raise ValueError("circle needs at least two scalar progress samples")
    s = s[:, 0]
    if (
        not np.all(np.isfinite(s))
        or s[0] != 0.0 or s[-1] != 1.0
        or np.any(s < 0.0) or np.any(s > 1.0)
        or np.any(np.diff(s) < 0.0)
    ):
        raise ValueError("circle progress must increase from zero to one within [0, 1]")

    angles = np.radians(start_angle % 360.0) + np.radians(sweep) * s
    if np.any(np.abs(np.diff(angles)) >= np.pi / 2.0):
        raise ValueError("circle angular steps must be smaller than 90 degrees; increase --points")
    positions = circle_positions(s, center, radius, u, v, start_angle, sweep)

    poses = np.repeat(np.eye(4)[None, :, :], len(s), axis=0)
    poses[:, :3, :3] = rotation
    poses[:, :3, 3] = positions
    return poses


# retain existing checks and also enforce the independently sourced model limits
def validate_circle_motion(motion, node, trajectory, reference, limits):
    trajectory = validate_motion(motion, node, trajectory, reference)
    for key, lower, upper, source in limits:
        values = trajectory[key]
        violations = np.argwhere((values < lower) | (values > upper))
        if len(violations):
            sample, joint = violations[0]
            raise ValueError(
                f"sample {sample}, joint_{joint + 1}: {key} {values[sample, joint]:.6g} "
                f"outside [{lower[joint]:.6g}, {upper[joint]:.6g}] from {source}"
            )
    motion.trajectory_message(node, trajectory)
    return trajectory


def main(args=None):
    # require an explicit planning or execution choice
    parser = argparse.ArgumentParser(
        description="fixed-orientation 3d flange circle in the mdh base frame"
    )
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--plan", action="store_true",
        help="plan and validate using measured joints without motion",
    )
    mode.add_argument(
        "--execute", action="store_true",
        help="execute positioning and circular motion on the connected robot",
    )
    parser.add_argument(
        "--center", nargs=3, type=float, required=True,
        metavar=("X", "Y", "Z"), help="circle center in metres",
    )
    parser.add_argument("--radius", type=float, required=True, help="positive radius in metres")
    plane = parser.add_mutually_exclusive_group()
    plane.add_argument("--plane", choices=("xy", "xz", "yz"), default="xy")
    plane.add_argument(
        "--normal", nargs=3, type=float, metavar=("NX", "NY", "NZ"),
        help="arbitrary plane normal in the base frame",
    )
    parser.add_argument(
        "--plane-x", nargs=3, type=float, metavar=("UX", "UY", "UZ"),
        help="zero-angle direction projected into the plane",
    )
    parser.add_argument("--start-angle", type=float, default=0.0, help="starting angle in degrees")
    parser.add_argument(
        "--sweep", type=float, default=360.0,
        help="positive sweep magnitude in degrees, at most 360",
    )
    parser.add_argument(
        "--direction", choices=("cw", "ccw"), default="ccw",
        help="viewed from the positive normal toward the center",
    )
    parser.add_argument(
        "--pose", nargs=3, type=float, metavar=("ROLL", "PITCH", "YAW"),
        help="fixed base-frame rpy in degrees; default: measured initial orientation",
    )
    parser.add_argument("--planner", choices=("lspb", "cubic_bspline", "quintic"), default="quintic",
                        help="legacy selector retained; cartesian trajectories use joint splines with quintic timing")
    parser.add_argument("--duration", type=float, default=30.0, help="arc duration in seconds")
    parser.add_argument(
        "--dt", type=float, default=0.02,
        help="sampling interval in seconds, with the exact endpoint appended",
    )
    parser.add_argument(
        "--positioning-duration", type=float, default=10.0,
        help="separate joint-space approach duration in seconds",
    )
    parser.add_argument("--points", type=int, default=63, help="intermediate cartesian ik waypoints, excluding endpoints")
    parser.add_argument(
        "--controller-name", default="/dsr_controller2",
        help="Doosan controller used by the existing stop fallback",
    )
    parser.add_argument(
        "--trajectory-action",
        help="FJT endpoint; default: /dsr_moveit_controller/follow_joint_trajectory",
    )
    parsed, ros_args = parser.parse_known_args(args)

    # reject invalid geometry and timing before creating the ros interface
    if not np.all(np.isfinite(parsed.center)):
        parser.error("--center must contain finite coordinates")
    if not np.isfinite(parsed.radius) or parsed.radius <= 0.0:
        parser.error("--radius must be positive and finite")
    if not np.isfinite(parsed.start_angle):
        parser.error("--start-angle must be finite")
    if not np.isfinite(parsed.sweep) or not 0.0 < parsed.sweep <= 360.0:
        parser.error("--sweep must be finite and in (0, 360]")
    if not np.isfinite(parsed.duration) or parsed.duration <= 0.0:
        parser.error("--duration must be positive and finite")
    if not np.isfinite(parsed.dt) or parsed.dt <= 0.0:
        parser.error("--dt must be positive and finite")
    if not np.isfinite(parsed.positioning_duration) or parsed.positioning_duration <= 0.0:
        parser.error("--positioning-duration must be positive and finite")
    if parsed.pose is not None and not np.all(np.isfinite(parsed.pose)):
        parser.error("--pose must contain finite angles")
    if parsed.points < 0:
        parser.error("--points must be nonnegative")
    try:
        normal, u, v = plane_axes(parsed.plane, parsed.normal, parsed.plane_x)
    except ValueError as error:
        parser.error(str(error))

    node = None
    try:
        # reuse the loader that suppresses the mdh model's import-time file write
        motion = load_motion()
        kinematics = importlib.import_module("m1013.m1013_inverse_kinematics")
        limits, _ = limit_sources(motion)
        rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
        node = motion.M1013JointInterface(parsed.controller_name)
        node.destroy_publisher(node.command_publisher)
        current_q = np.asarray(
            node.validate_joint_angles(node.get_joint_angles(timeout=2.0)), dtype=float
        )
        initial_pose = kinematics.forward_kinematics(current_q)
        rotation = (
            initial_pose[:3, :3] if parsed.pose is None
            else kinematics.rpy_to_rotation(parsed.pose)
        )

        # plan the entire arc before any positioning command can be issued
        progress = {"q": np.linspace(0.0, 1.0, parsed.points + 2)[:, None]}
        sweep = parsed.sweep if parsed.direction == "ccw" else -parsed.sweep
        poses = circle_poses(
            progress, parsed.center, parsed.radius, u, v,
            parsed.start_angle, sweep, rotation,
        )
        start_target = poses[0]
        start_q = motion.solve_pose(start_target, current_q, lock_branch=False)
        node.validate_joint_angles(start_q)
        check_pose(kinematics, start_q, start_target)
        at_start = (
            np.max(np.abs(start_q - current_q)) <= 1e-6
            and np.linalg.norm(initial_pose[:3, 3] - start_target[:3, 3]) <= 1e-6
            and kinematics.orientation_error(initial_pose[:3, :3], rotation) <= 1e-6
        )
        if at_start:
            start_q = current_q.copy()
        # retain circle geometry as an independent reference between ik waypoints
        def intended(s):
            pose = np.eye(4)
            pose[:3, :3] = rotation
            pose[:3, 3] = circle_positions(
                [s], parsed.center, parsed.radius, u, v, parsed.start_angle, sweep,
            )[0]
            return pose

        trajectory = motion.cartesian_waypoints(start_q, poses, parsed.duration, parsed.dt,
                                               node, intended, closed=parsed.sweep == 360.0)
        trajectory = validate_circle_motion(motion, node, trajectory, start_q, limits)

        # validate the independent joint-space approach before either phase moves
        positioning = None
        if not at_start:
            positioning = motion.interpolate_joints(
                node, [current_q, start_q], parsed.positioning_duration,
                min(parsed.dt, 0.02, parsed.positioning_duration / 2.0),
            )
            positioning = validate_circle_motion(motion, node, positioning, current_q, limits)

        print("planner: degree-five joint interpolation with quintic timing")
        print("compulsory waypoints:", parsed.points + 2)
        print("center (m):", parsed.center, "radius (m):", parsed.radius)
        print("plane normal:", normal.tolist())
        print("zero-angle axis:", u.tolist(), "positive-angle axis:", v.tolist())
        print("start (m):", poses[0, :3, 3].tolist())
        print("end (m):", poses[-1, :3, 3].tolist())
        print("signed sweep (deg):", sweep, "samples:", len(trajectory["t"]))
        print("arc duration (s):", trajectory["t"][-1])
        print("fixed rpy (deg):", np.degrees(kinematics.rotation_to_rpy(rotation)).tolist())
        if positioning is not None:
            print("joint-space positioning duration (s):", positioning["t"][-1])
            print("positioning preserves the requested orientation at its endpoint only")
        if parsed.plan:
            print("planning complete: no motion commanded; start configuration is hypothetical")
            return 0

        # retain measured-state confirmation and the existing action cancellation
        action = parsed.trajectory_action or motion.DEFAULT_TRAJECTORY_ACTION
        if positioning is not None:
            confirm_configuration(
                kinematics, node, current_q, initial_pose,
                "robot configuration changed before positioning",
            )
            motion.execute_trajectory(node, positioning, action)
        confirm_configuration(
            kinematics, node, start_q, start_target,
            "robot did not reach the circular starting configuration",
        )
        motion.execute_trajectory(node, trajectory, action)
        confirm_configuration(
            kinematics, node, trajectory["q"][-1], poses[-1],
            "robot did not reach the circular final configuration",
        )
        print("motion complete: controller success and measured endpoint confirmed")
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().error("circular motion interrupted")
        return 130
    except Exception as error:
        if node is not None:
            node.get_logger().error(str(error))
        else:
            print(error)
        return 1
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
