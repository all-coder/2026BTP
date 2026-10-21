#!/usr/bin/env python3

import argparse
import importlib
import importlib.util
import io
import sys

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions


# reuse the mdh model without rewriting its generated documentation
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


# verify the existing ik solution or a measured end-effector pose
def check_pose(
    kinematics, q, target, position_tolerance=1e-6, rotation_tolerance=1e-6
):
    actual = kinematics.forward_kinematics(q)
    position_error = np.linalg.norm(
        kinematics.task_difference(target[:3, 3], actual[:3, 3])
    )
    rotation_error = kinematics.orientation_error(
        target[:3, :3], actual[:3, :3]
    )

    if not (
        position_error <= position_tolerance
        and rotation_error <= rotation_tolerance
    ):
        raise RuntimeError(
            f"pose mismatch: position error {position_error:.6g} m, "
            f"orientation error {rotation_error:.6g} rad"
        )


# reuse all configured limits and reject excessive joint steps
def validate_motion(motion, node, trajectory, reference):
    trajectory = motion.validate_trajectory(node, trajectory)

    if np.max(np.abs(trajectory["q"][0] - reference)) > 1e-3:
        raise RuntimeError("trajectory starts on a different ik branch")

    velocity_limits = np.minimum(motion.MOVEIT_VELOCITY_LIMITS, 3.2)
    intervals = np.diff(trajectory["t"])[:, None]
    step_limits = np.minimum(velocity_limits * intervals, np.pi / 2.0)
    steps = np.abs(np.diff(trajectory["q"], axis=0))

    if np.any(steps > step_limits + 1e-9):
        raise RuntimeError(
            "joint step exceeds the velocity bound or pi/2 continuity threshold; "
            "increase duration or reduce dt"
        )

    return trajectory


# read a new joint sample and verify the intended configuration
def confirm_configuration(kinematics, node, reference, target, error_message):
    node.latest_joint_angles = None
    measured_q = np.asarray(node.get_joint_angles(timeout=2.0), dtype=float)

    if np.max(np.abs(measured_q - reference)) > 1e-3:
        raise RuntimeError(error_message)

    check_pose(kinematics, measured_q, target, 1e-3, 1e-3)


def main(args=None):
    # parse command line arguments
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--planner", choices=("lspb", "cubic_bspline"), default="lspb"
    )
    parser.add_argument(
        "--start",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="optional starting position in metres",
    )
    parser.add_argument(
        "--end",
        nargs=3,
        type=float,
        required=True,
        metavar=("X", "Y", "Z"),
        help="ending position in metres",
    )
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--dt", type=float, default=0.02)
    parsed, ros_args = parser.parse_known_args(args)

    if not np.isfinite(parsed.duration) or parsed.duration <= 0.0:
        parser.error("--duration must be positive and finite")
    if not np.isfinite(parsed.dt) or not 0.0 < parsed.dt < parsed.duration:
        parser.error("--dt must be positive, finite, and smaller than --duration")
    if not np.all(np.isfinite(parsed.end)) or (
        parsed.start is not None and not np.all(np.isfinite(parsed.start))
    ):
        parser.error("cartesian coordinates must be finite")

    node = None

    try:
        # load existing kinematics and controller functionality
        motion = load_motion()
        kinematics = importlib.import_module("m1013.m1013_inverse_kinematics")
        plan = motion.load_planner(parsed.planner)
        rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
        node = motion.M1013JointInterface()
        node.destroy_publisher(node.command_publisher)

        # read current end-effector pose
        current_q = np.asarray(
            node.validate_joint_angles(node.get_joint_angles(timeout=2.0)),
            dtype=float,
        )
        initial_q = current_q.copy()
        initial_pose = kinematics.forward_kinematics(current_q)
        start_q = current_q.copy()
        start_target = initial_pose.copy()

        # determine starting point while retaining the initial orientation
        if parsed.start is not None:
            start_target = motion.target_pose(initial_q, parsed.start, None)
            start_q = motion.solve_pose(start_target, current_q)
            check_pose(kinematics, start_q, start_target)
            at_start = (
                np.linalg.norm(
                    kinematics.task_difference(parsed.start, initial_pose[:3, 3])
                ) <= 1e-3
                and np.max(np.abs(current_q - start_q)) <= 1e-3
            )

            # move robot to requested starting point using a separate joint move
            if not at_start:
                positioning = plan(current_q, start_q, 5.0, min(parsed.dt, 0.02))
                positioning = validate_motion(motion, node, positioning, current_q)
                print("positioning at start: 5 s joint-space motion")
                print("positioning preserves orientation at its endpoints only")
                motion.execute_trajectory(node, positioning)

                # require fresh measured confirmation after successful positioning
                confirm_configuration(
                    kinematics, node, start_q, start_target,
                    "robot did not reach the starting joint configuration",
                )
                print("starting configuration confirmed")

        # generate straight-line samples using the existing common time law
        start_pose = kinematics.forward_kinematics(start_q)
        target = motion.target_pose(initial_q, parsed.end, None)
        cartesian = plan(start_pose[:3, 3], parsed.end, parsed.duration, parsed.dt)
        trajectory = motion.cartesian_path(
            plan, start_q, target, parsed.duration, parsed.dt
        )

        # verify every ik sample against the planned xyz and fixed orientation
        if not np.array_equal(trajectory["t"], cartesian["t"]):
            raise RuntimeError("cartesian and joint timestamps differ")
        expected_pose = target.copy()
        for index, q in enumerate(trajectory["q"]):
            expected_pose[:3, 3] = cartesian["q"][index]
            try:
                check_pose(kinematics, q, expected_pose)
            except RuntimeError as error:
                raise RuntimeError(f"cartesian sample {index}: {error}") from error

        # apply known rest boundary velocities from craig equation (7.2)
        print("applying zero endpoint joint velocities for the rest-to-rest path")
        trajectory["qd"][[0, -1]] = 0.0
        trajectory = validate_motion(motion, node, trajectory, start_q)

        # confirm the robot has not moved while preparing the cartesian trajectory
        confirm_configuration(
            kinematics, node, start_q, start_target,
            "robot configuration changed before straight-line execution",
        )

        # execute trajectory through doosan controller and await its terminal result
        print("planner:", parsed.planner)
        print("start (m):", start_pose[:3, 3].tolist())
        print("end (m):", parsed.end)
        print("samples:", len(trajectory["t"]))
        print("straight-line duration (s):", trajectory["t"][-1])
        motion.execute_trajectory(node, trajectory)

        # confirm the measured endpoint after the controller reports success
        confirm_configuration(
            kinematics, node, trajectory["q"][-1], target,
            "robot did not reach the final joint configuration",
        )
        print("motion complete: controller success and measured endpoint confirmed")

    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().error("cartesian motion interrupted")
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
