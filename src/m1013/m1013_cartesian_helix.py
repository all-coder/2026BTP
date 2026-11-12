#!/usr/bin/env python3
"""Plan a fixed-orientation Cartesian helix in the identified MDH base frame.

Reference: Lynch and Park, Modern Robotics, materials/MR.pdf, sections
3.3.2.2, 3.3.3, 9.1, 9.2, and 9.3. A point rotating about a screw axis
traces a circle while axial translation adds H*s*n. Its signed screw pitch
is H/(sigma*2*pi*N), and its rise per revolution is H/N. Tool orientation
is held separately at R0; this path is not rigid-body ScrewTrajectory motion.
"""

import argparse
import importlib
import importlib.util
import io
import sys

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from utils.config import CONFIG


# use the existing model loader convention without rewriting its documentation
def load_motion():
    module_name = "m1013.m1013_mdh"
    if module_name not in sys.modules:
        spec = importlib.util.find_spec(module_name)
        model = importlib.util.module_from_spec(spec)
        model.open = lambda *args, **kwargs: io.StringIO()
        sys.modules[module_name] = model
        try:
            spec.loader.exec_module(model)
        except BaseException:
            del sys.modules[module_name]
            raise
        finally:
            del model.open
        sys.modules["m1013"].m1013_mdh = model
    return importlib.import_module("m1013.m1013_trajectory")


# preserve the circle's right-handed plane and custom radial-axis conventions
def plane_axes(plane, normal=None, plane_x=None):
    defaults = {
        "xy": ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        "xz": ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0]),
        "yz": ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    }
    default_normal, default_x = defaults[plane]
    n = np.asarray(default_normal if normal is None else normal, dtype=float)
    if not np.all(np.isfinite(n)) or not np.any(n):
        raise ValueError("--normal must contain finite values and be nonzero")
    n = n / np.max(np.abs(n))
    n /= np.linalg.norm(n)
    if plane_x is None:
        plane_x = default_x if normal is None else np.eye(3)[np.argmin(np.abs(n))]
    u = np.asarray(plane_x, dtype=float)
    if not np.all(np.isfinite(u)) or not np.any(u):
        raise ValueError("--plane-x must contain finite values and be nonzero")
    u = u / np.max(np.abs(u))
    u /= np.linalg.norm(u)
    u -= np.dot(u, n) * n
    length = np.linalg.norm(u)
    if length < 1e-10:
        raise ValueError("--plane-x must not be parallel or nearly parallel to the normal")
    u /= length
    v = np.cross(n, u)
    v /= np.linalg.norm(v)
    u = np.cross(v, n)
    u /= np.linalg.norm(u)
    return n, u, v


# rotate a radial point about the axis and add the independent signed axial travel
def helix_positions(s, center, radius, height, n, u, v, angle0, sweep):
    s = np.asarray(s, dtype=float)
    angles = angle0 + sweep * s
    return center + radius * (
        np.cos(angles)[:, None] * u + np.sin(angles)[:, None] * v
    ) + height * s[:, None] * n


def main(args=None):
    parser = argparse.ArgumentParser(
        description="fixed-orientation 3d flange helix in the mdh base frame"
    )
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--plan", action="store_true",
        help="plan and validate using measured joints without motion",
    )
    mode.add_argument(
        "--execute", action="store_true",
        help="execute positioning and helical motion on the connected robot",
    )
    parser.add_argument(
        "--center", nargs=3, type=float, metavar=("X", "Y", "Z"),
        help="axis reference in metres; default: measured initial flange position",
    )
    parser.add_argument("--radius", type=float, required=True, metavar="R",
                        help="positive radius in metres")
    parser.add_argument("--height", type=float, required=True, metavar="H",
                        help="total signed displacement along the helix axis in metres")
    parser.add_argument("--turns", type=float, required=True, metavar="N",
                        help="positive number of revolutions, including fractional turns")
    plane = parser.add_mutually_exclusive_group()
    plane.add_argument("--plane", choices=("xy", "xz", "yz"), default="xy")
    plane.add_argument(
        "--normal", nargs=3, type=float, metavar=("NX", "NY", "NZ"),
        help="custom helix-axis direction in the base frame",
    )
    parser.add_argument(
        "--plane-x", nargs=3, type=float, metavar=("UX", "UY", "UZ"),
        help="zero-angle radial direction projected into the plane",
    )
    parser.add_argument("--start-angle", type=float, default=0.0, metavar="ANGLE",
                        help="initial angle in degrees; default: %(default)s")
    parser.add_argument(
        "--direction", choices=("cw", "ccw"), default="ccw",
        help="viewed from the positive axis toward the center; default: %(default)s",
    )
    parser.add_argument(
        "--pose", nargs=3, type=float, metavar=("ROLL", "PITCH", "YAW"),
        help="fixed base-frame rpy in degrees; default: measured initial orientation",
    )
    parser.add_argument(
        "--points", type=int, default=127,
        help="intermediate cartesian ik waypoints per phase, excluding endpoints; default: %(default)s",
    )
    parser.add_argument(
        "--planner", choices=("lspb", "cubic_bspline", "quintic"), default="quintic",
        help="compatibility selector; both phases use degree-five joint splines with quintic timing",
    )
    parser.add_argument("--duration", type=float, default=30.0, metavar="SECONDS",
                        help="helix duration in seconds; default: %(default)s")
    parser.add_argument("--dt", type=float, default=0.02, metavar="SECONDS",
                        help="sampling interval in seconds; default: %(default)s")
    parser.add_argument(
        "--positioning-duration", type=float, default=10.0, metavar="SECONDS",
        help="cartesian positioning duration in seconds; default: %(default)s",
    )
    parser.add_argument(
        "--controller-name", default=CONFIG["ros"]["controller_name"], metavar="NAME",
        help="Doosan controller used by the existing stop fallback; default: %(default)s",
    )
    parser.add_argument(
        "--trajectory-action", metavar="ACTION",
        help="FJT endpoint; default: /dsr_moveit_controller/follow_joint_trajectory",
    )
    parsed, ros_args = parser.parse_known_args(args)

    for name in ("radius", "turns", "duration", "dt", "positioning_duration"):
        value = getattr(parsed, name)
        if not np.isfinite(value) or value <= 0.0:
            parser.error(f"--{name.replace('_', '-')} must be positive and finite")
    for name in ("height", "start_angle", "center", "pose"):
        value = getattr(parsed, name)
        if value is not None and not np.all(np.isfinite(value)):
            parser.error(f"--{name.replace('_', '-')} must contain finite values")
    if parsed.points < 0:
        parser.error("--points must be nonnegative")
    try:
        normal, u, v = plane_axes(parsed.plane, parsed.normal, parsed.plane_x)
    except ValueError as error:
        parser.error(str(error))

    node = None
    try:
        motion = load_motion()
        kinematics = importlib.import_module("m1013.m1013_inverse_kinematics")
        rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
        node = motion.M1013JointInterface(parsed.controller_name)
        node.destroy_publisher(node.command_publisher)
        logger = node.get_logger()
        current_q = np.asarray(
            node.validate_joint_angles(node.get_joint_angles(timeout=2.0)), dtype=float
        )
        initial_pose = kinematics.forward_kinematics(current_q)
        center = (
            initial_pose[:3, 3].copy() if parsed.center is None
            else np.asarray(parsed.center, dtype=float)
        )
        rotation = (
            initial_pose[:3, :3].copy() if parsed.pose is None
            else kinematics.rpy_to_rotation(parsed.pose)
        )
        logger.info(f"current measured joints (rad): {current_q.tolist()}")
        logger.info(f"current end-effector position (m): {initial_pose[:3, 3].tolist()}")
        orientation_source = "measured initial" if parsed.pose is None else "requested"
        logger.info(
            f"fixed orientation ({orientation_source}, rpy deg): "
            f"{np.degrees(kinematics.rotation_to_rpy(rotation)).tolist()}"
        )
        plane_name = parsed.plane if parsed.normal is None else "custom normal"
        logger.info(f"helix center (m): {center.tolist()}; plane: {plane_name}")
        logger.info(
            f"radius {parsed.radius:.6g} m; height {parsed.height:.6g} m; "
            f"turns {parsed.turns:.6g}; direction {parsed.direction}; "
            f"start angle {parsed.start_angle:.6g} deg"
        )
        logger.info(f"helix axis n: {normal.tolist()}")
        logger.info(f"radial basis u: {u.tolist()}; v: {v.tolist()}")

        # keep geometric screw rotation independent of the fixed tool orientation
        sigma = 1.0 if parsed.direction == "ccw" else -1.0
        angle0 = np.radians(parsed.start_angle)
        sweep = sigma * 2.0 * np.pi * parsed.turns
        s = np.linspace(0.0, 1.0, parsed.points + 2)
        positions = helix_positions(
            s, center, parsed.radius, parsed.height, normal, u, v, angle0, sweep
        )
        poses = np.repeat(np.eye(4)[None, :, :], len(s), axis=0)
        poses[:, :3, :3] = rotation
        poses[:, :3, 3] = positions
        logger.info(f"helix starting position (m): {positions[0].tolist()}")
        logger.info(f"helix ending position (m): {positions[-1].tolist()}")
        logger.info(
            f"rise per revolution: {parsed.height / parsed.turns:.6g} m/rev; "
            f"signed screw pitch: {parsed.height / sweep:.6g} m/rad"
        )
        logger.info(f"helix waypoint generation completed: {len(poses)} Cartesian IK waypoints")

        # retain the same geometric reference independently of the joint spline
        def intended(progress):
            pose = np.eye(4)
            pose[:3, :3] = rotation
            pose[:3, 3] = helix_positions(
                [progress], center, parsed.radius, parsed.height,
                normal, u, v, angle0, sweep,
            )[0]
            return pose

        start_target = poses[0]
        start_q = current_q.copy()
        at_start = (
            np.linalg.norm(initial_pose[:3, 3] - start_target[:3, 3]) <= 1e-6
            and kinematics.orientation_error(initial_pose[:3, :3], rotation) <= 1e-6
        )
        positioning = None
        logger.info(f"positioning planning started: {len(s)} Cartesian waypoints")
        if not at_start:
            # the shared line planner retains its unused compatibility planner argument
            positioning = motion.cartesian_path(
                None, current_q, start_target, parsed.positioning_duration,
                min(parsed.dt, 0.02, parsed.positioning_duration / 2.0),
                points=parsed.points, node=node, phase="positioning", lock_branch=False,
            )
            start_q = positioning["q"][-1].copy()
        else:
            logger.info("positioning segment omitted: measured pose already matches the helix start")
        logger.info(f"final positioning joints (rad): {start_q.tolist()}")
        logger.info("positioning planning completed")

        # use an open joint spline even when height is zero or turns is an integer
        logger.info("helical trajectory planning started")
        trajectory = motion.cartesian_waypoints(
            start_q, poses, parsed.duration, parsed.dt, node, intended,
            closed=False, phase="helical", lock_branch=False,
        )
        if positioning is not None:
            motion.trajectory_message(node, positioning)
        motion.trajectory_message(node, trajectory)
        logger.info("planning and configured joint-limit validation completed for both phases")
        print("planner: degree-five joint interpolation with quintic timing")
        print(f"--planner {parsed.planner}: retained compatibility selector")
        print("helix samples:", len(trajectory["t"]), "duration (s):", trajectory["t"][-1])
        if positioning is not None:
            print("positioning samples:", len(positioning["t"]),
                  "duration (s):", positioning["t"][-1])
        if parsed.plan:
            print("planning complete: no motion commanded; positioning endpoint is a planned configuration")
            return 0

        action = parsed.trajectory_action or motion.DEFAULT_TRAJECTORY_ACTION
        logger.info(f"trajectory action: {action}")
        if positioning is not None:
            motion.confirm_configuration(
                node, current_q, initial_pose,
                "robot configuration changed before positioning",
            )
            logger.info("positioning execution started")
            motion.execute_trajectory(node, positioning, action)
            logger.info("positioning execution completed: controller success")
        logger.info("confirming measured helix starting configuration")
        motion.confirm_configuration(
            node, start_q, start_target,
            "robot did not reach the helical starting configuration",
        )
        logger.info("measured positioning endpoint confirmed")
        logger.info("helical execution started")
        motion.execute_trajectory(node, trajectory, action)
        logger.info("helical execution completed: controller success")
        motion.confirm_configuration(
            node, trajectory["q"][-1], poses[-1],
            "robot did not reach the helical final configuration",
        )
        logger.info("motion complete: final measured joint configuration and pose confirmed")
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().error("helical motion interrupted")
        return 130
    except Exception as error:
        if node is not None:
            node.get_logger().error(str(error))
        else:
            print(error, file=sys.stderr)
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
