#!/usr/bin/env python3

import argparse
import importlib
import importlib.util
import io
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker

from trajectory_validation.sources import limit_sources
from utils.config import CONFIG
from utils.joint_controller import JointController


# load the shared motion utilities without rewriting the mdh documentation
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


# save only the custom Cartesian samples; positioning is controller-generated
def save_graphs(trajectory):
    from pathlib import Path

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = trajectory["t"]
    jerk = np.gradient(trajectory["qdd"], t, axis=0, edge_order=2)
    root = Path(__file__).resolve().parents[2] / "output"
    root.mkdir(exist_ok=True)
    while True:
        directory = root / time.strftime("%Y-%m-%d_%H-%M-%S")
        try:
            directory.mkdir()
            break
        except FileExistsError:
            # Wait for a free local timestamp without overwriting an earlier run.
            time.sleep(0.05)

    colors = ("red", "blue", "green", "orange", "purple", "brown")
    for filename, values, label, units in (
        ("joint_position.png", trajectory["q"], "Position", "rad"),
        ("joint_velocity.png", trajectory["qd"], "Velocity", "rad/s"),
        ("joint_acceleration.png", trajectory["qdd"], "Acceleration", "rad/s²"),
        ("joint_jerk.png", jerk, "Jerk", "rad/s³"),
    ):
        fig, ax = plt.subplots(figsize=(10, 6))
        try:
            for joint, color in enumerate(colors):
                ax.plot(t, values[:, joint], color=color, label=f"Joint {joint + 1}")
            ax.set_title(f"Cartesian trajectory: joint {label.lower()}")
            ax.set_xlabel("Time (s)")
            ax.set_ylabel(f"{label} ({units})")
            ax.legend(ncol=3)
            ax.grid(True, alpha=0.3)
            fig.tight_layout()
            fig.savefig(directory / filename, dpi=160)
        finally:
            plt.close(fig)
    print(f"trajectory graphs saved to: {directory}")


# print planned samples and interval diagnostics without changing trajectory data
def log_trajectory_diagnostics(trajectory):
    t = trajectory["t"]
    q = trajectory["q"]
    qd = trajectory["qd"]
    qdd = trajectory["qdd"]
    intervals = np.diff(t)
    joint_steps = np.degrees(np.diff(q, axis=0))
    jerk = np.degrees(np.diff(qdd, axis=0) / intervals[:, None])

    print("\n========== PLANNED TRAJECTORY DIAGNOSTICS ==========")
    print("Joint order: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]")
    print("Sample indices are zero-based; estimated jerk uses the previous interval.")
    print("Estimated jerk = (qdd[i] - qdd[i-1]) / (t[i] - t[i-1]).")
    for index in range(max(0, len(t) - 20), len(t)):
        print(f"\nSample {index} | time: {t[index]:.9f} s")
        print("  Positions (deg):", np.degrees(q[index]).tolist())
        print("  Velocities (deg/s):", np.degrees(qd[index]).tolist())
        print("  Accelerations (deg/s²):", np.degrees(qdd[index]).tolist())
        if index == 0:
            print("  Estimated jerk / position difference / time difference: N/A (no previous sample)")
        else:
            print("  Estimated jerk (deg/s³):", jerk[index - 1].tolist())
            print("  Position difference from previous (deg):", joint_steps[index - 1].tolist())
            print("  Time difference from previous (s):", intervals[index - 1])

    print(f"\nEND-OF-TRAJECTORY SUMMARY (tail: {min(20, len(intervals))} intervals)")
    print("  Maximum absolute joint-position step, entire trajectory (deg):",
          np.max(np.abs(joint_steps)))
    print("  Maximum absolute joint-position step, final 20 intervals (deg):",
          np.max(np.abs(joint_steps[-20:])))
    print("  Final two samples, q[-1] - q[-2] (deg):", joint_steps[-1].tolist())
    print("  Final velocities (deg/s):", np.degrees(qd[-1]).tolist())
    print("  Final accelerations (deg/s²):", np.degrees(qdd[-1]).tolist())
    print("  Final generated q - final IK waypoint (deg):",
          np.degrees(q[-1] - trajectory["joint_waypoints"][-1]).tolist())
    print("  Maximum absolute estimated jerk, final 20 intervals (deg/s³):",
          np.max(np.abs(jerk[-20:])))
    print("====================================================\n", flush=True)


# verify an ik solution or a measured end-effector pose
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


# read a fresh joint sample and retain the existing settling and pose checks
def confirm_configuration(kinematics, node, reference, target, error_message):
    node.latest_joint_angles = None
    measured_q = np.asarray(node.get_joint_angles(timeout=2.0), dtype=float)
    joint_error = measured_q - reference

    print("\n========== JOINT ERROR DEBUG ==========")
    print("TARGET JOINTS (deg):",
          np.round(np.degrees(reference), 3))
    print("ACTUAL JOINTS (deg):",
          np.round(np.degrees(measured_q), 3))
    print("JOINT ERRORS (deg):",
          np.round(np.degrees(joint_error), 3))
    print("MAX ERROR (deg):",
          np.degrees(np.max(np.abs(joint_error))))
    print("=======================================\n", flush=True)

    if np.max(np.abs(joint_error)) > 5e-3:
        print("Waiting 2 seconds for the robot to settle...", flush=True)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        node.latest_joint_angles = None
        measured_q = np.asarray(
            node.get_joint_angles(timeout=2.0), dtype=float
        )
        joint_error = measured_q - reference

        print("\n========== AFTER SETTLING ==========")
        print("TARGET JOINTS (deg):",
              np.round(np.degrees(reference), 3))
        print("ACTUAL JOINTS (deg):",
              np.round(np.degrees(measured_q), 3))
        print("JOINT ERRORS (deg):",
              np.round(np.degrees(joint_error), 3))
        print("MAX ERROR (deg):",
              np.degrees(np.max(np.abs(joint_error))))
        print("====================================\n", flush=True)

        if np.max(np.abs(joint_error)) > 5e-3:
            raise RuntimeError(error_message)

    check_pose(kinematics, measured_q, target, 3e-3, 1e-3)


# solve each waypoint with the shared ik and the previous accepted reference
def solve_waypoints(motion, kinematics, node, current_q, poses, closed=False):
    reference = np.asarray(current_q, dtype=float)
    node.validate_joint_angles(reference)
    check_pose(kinematics, reference, poses[0])
    joints = [reference.copy()]
    for index, pose in enumerate(poses[1:], start=1):
        try:
            solution = motion.solve_pose(pose, reference, lock_branch=False)
            node.validate_joint_angles(solution)
            check_pose(kinematics, solution, pose)
        except RuntimeError as error:
            raise RuntimeError(f"cartesian waypoint {index}: {error}") from error
        reference = solution
        joints.append(reference)

    joints = np.asarray(joints, dtype=float)
    if closed:
        if np.max(np.abs(joints[-1] - joints[0])) > 1e-6:
            raise ValueError("full circle does not close on the starting joint configuration")
        joints[-1] = joints[0]
        check_pose(kinematics, joints[-1], poses[-1])
    return joints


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


# retain existing checks and enforce the shared configured limits
def validate_circle_motion(motion, node, trajectory, reference, limits):
    trajectory = motion.validate_trajectory(node, trajectory)
    if np.max(np.abs(trajectory["q"][0] - reference)) > 1e-3:
        raise RuntimeError("trajectory starts on a different ik branch")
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
        "--graph", action="store_true",
        help="save four Cartesian joint graphs under output/<local timestamp>",
    )
    parser.add_argument(
        "--center", nargs=3, type=float,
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
        help="separate joint positioning duration in seconds",
    )
    parser.add_argument("--points", type=int, default=63, help="intermediate cartesian ik waypoints, excluding endpoints")
    parser.add_argument(
        "--controller-name", default=CONFIG["ros"]["controller_name"],
        help="Doosan controller used by the existing stop fallback",
    )
    parser.add_argument(
        "--trajectory-action",
        help="FJT endpoint; default: /dsr_moveit_controller/follow_joint_trajectory",
    )
    parsed, ros_args = parser.parse_known_args(args)

    # reject invalid geometry and timing before creating the ros interface
    if parsed.center is not None and not np.all(np.isfinite(parsed.center)):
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
    trace_timer = None
    try:
        # load the shared model, limits, and measured joint interface
        motion = load_motion()
        kinematics = importlib.import_module("m1013.m1013_inverse_kinematics")
        limits, _ = limit_sources(motion)
        rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
        node = motion.M1013JointInterface(parsed.controller_name)
        node.destroy_publisher(node.command_publisher)
        if not parsed.plan:
            node.publisher = node.create_publisher(
                JointTrajectory, "/dsr_moveit_controller/joint_trajectory", 10
            )
            trace_publisher = node.create_publisher(
                Marker, "/ee_trace",
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
            tf_buffer = Buffer(node=node)
            tf_listener = TransformListener(tf_buffer, node, spin_thread=False)
        current_q = np.asarray(
            node.validate_joint_angles(node.get_joint_angles(timeout=2.0)), dtype=float
        )
        initial_pose = kinematics.forward_kinematics(current_q)
        if parsed.center is None:
            parsed.center = initial_pose[:3, 3].tolist()
        rotation = (
            initial_pose[:3, :3] if parsed.pose is None
            else kinematics.rpy_to_rotation(parsed.pose)
        )

        # generate the circle geometry before planning either motion
        progress = {"q": np.linspace(0.0, 1.0, parsed.points + 2)[:, None]}
        sweep = parsed.sweep if parsed.direction == "ccw" else -parsed.sweep
        poses = circle_poses(
            progress, parsed.center, parsed.radius, u, v,
            parsed.start_angle, sweep, rotation,
        )
        start_target = poses[0]
        at_start = (
            np.linalg.norm(initial_pose[:3, 3] - start_target[:3, 3]) <= 1e-6
            and kinematics.orientation_error(initial_pose[:3, :3], rotation) <= 1e-6
        )
        start_q = current_q.copy()

        # solve only the starting joint target; the joint controller interpolates
        if not at_start:
            start_q = motion.solve_pose(start_target, current_q, lock_branch=False)
            node.validate_joint_angles(start_q)
            check_pose(kinematics, start_q, start_target)

        # retain circle geometry as an independent reference between ik waypoints
        def intended(s):
            pose = np.eye(4)
            pose[:3, :3] = rotation
            pose[:3, 3] = circle_positions(
                [s], parsed.center, parsed.radius, u, v, parsed.start_angle, sweep,
            )[0]
            return pose

        # use the positioning endpoint for sequential circle ik and joint closure
        closed = parsed.sweep == 360.0
        joints = solve_waypoints(motion, kinematics, node, start_q, poses, closed=closed)
        trajectory = motion.interpolate_joints(
            node, joints, parsed.duration, parsed.dt, intended=intended, closed=closed
        )
        trajectory["waypoint_poses"] = poses
        # trajectory["ik_branch_locked"] = True
        trajectory = validate_circle_motion(motion, node, trajectory, start_q, limits)
        log_trajectory_diagnostics(trajectory)
        if parsed.graph:
            save_graphs(trajectory)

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
        if not at_start:
            print("joint positioning duration (s):", parsed.positioning_duration)
        if parsed.plan:
            print("planning complete: no motion commanded; start configuration is hypothetical")
            return 0

        # retain measured-state confirmation and the existing action cancellation
        action = parsed.trajectory_action or motion.DEFAULT_TRAJECTORY_ACTION
        if not at_start:
            confirm_configuration(
                kinematics, node, current_q, initial_pose,
                "robot configuration changed before positioning",
            )
            JointController.move_robot(node, start_q, parsed.positioning_duration)
            JointController.wait_for_motion(node, parsed.positioning_duration + 0.5)
        confirm_configuration(
            kinematics, node, start_q, start_target,
            "robot did not reach the circular starting configuration",
        )

        # configure the red line marker
        trace = Marker()
        trace.header.frame_id = CONFIG["frames"]["base"]
        trace.ns = "ee_trace"
        trace.id = 0
        trace.type = Marker.LINE_STRIP
        trace.pose.orientation.w = 1.0
        trace.scale.x = 0.005
        trace.color.r = 1.0
        trace.color.g = 0.0
        trace.color.b = 0.0
        trace.color.a = 1.0
        trace.lifetime = Duration().to_msg()
        last_trace_stamp = None
        minimum_trace_stamp = 0
        trace_break = False
        # Conservative speed bound from the existing link lengths and joint limits.
        trace_speed_limit = sum(
            abs(CONFIG["mdh"]["parameters"][name])
            for name in ("d2", "a3", "d4", "d6")
        ) * np.sum(np.minimum(
            motion.MOVEIT_VELOCITY_LIMITS, CONFIG["ros2_control"]["velocity"]
        ))

        # record fresh measured positions without blocking motion callbacks
        def record_trace():
            nonlocal last_trace_stamp, trace_break
            try:
                transform = tf_buffer.lookup_transform(
                    CONFIG["frames"]["base"], CONFIG["frames"]["end_effector"], Time()
                )
                stamp = Time.from_msg(transform.header.stamp).nanoseconds
                age = node.get_clock().now().nanoseconds - stamp
                if not 0 <= age <= 500_000_000 or (
                    last_trace_stamp is not None and stamp < last_trace_stamp
                ):
                    trace_break = True
                    return False
                if stamp < minimum_trace_stamp or stamp == last_trace_stamp:
                    return False
                position = transform.transform.translation
                if not np.all(np.isfinite([position.x, position.y, position.z])):
                    trace_break = True
                    return False
                point = Point(x=position.x, y=position.y, z=position.z)
                if trace.points:
                    interval = (stamp - last_trace_stamp) * 1e-9
                    previous = trace.points[-1]
                    distance = np.linalg.norm([
                        point.x - previous.x, point.y - previous.y, point.z - previous.z
                    ])
                    if trace_break or interval > 0.5 or distance > trace_speed_limit * interval:
                        # Keep earlier measured strips, but never bridge a feedback gap.
                        trace.id += 1
                        trace.points = []
                trace_break = False
                last_trace_stamp = stamp
                if not trace.points or trace.points[-1] != point:
                    trace.points.append(point)
                    trace.header.stamp = transform.header.stamp
                    trace_publisher.publish(trace)
                return True
            except TransformException:
                trace_break = True
                return False
            except Exception as error:
                trace_break = True
                node.get_logger().warning(
                    f"end-effector trace unavailable: {error}", throttle_duration_sec=5.0
                )
                return False

        # allow a short callback window for measured endpoint feedback
        def capture_trace_position():
            nonlocal minimum_trace_stamp
            minimum_trace_stamp = node.get_clock().now().nanoseconds
            deadline = time.monotonic() + 0.2
            while rclpy.ok():
                if record_trace() or time.monotonic() >= deadline:
                    break
                rclpy.spin_once(node, timeout_sec=0.02)

        # clear the previous trace after initial positioning has finished
        trace.action = Marker.DELETEALL
        try:
            trace_publisher.publish(trace)
            trace_publisher.wait_for_all_acked(Duration(seconds=0.2))
        except Exception as error:
            node.get_logger().warning(f"could not clear end-effector trace: {error}")
        trace.action = Marker.ADD
        trace.points = []
        last_trace_stamp = None
        capture_trace_position()
        trace_timer = node.create_timer(0.02, record_trace)

        motion.execute_trajectory(node, trajectory, action)
        confirm_configuration(
            kinematics, node, trajectory["q"][-1], poses[-1],
            "robot did not reach the circular final configuration",
        )

        # capture the final measured position and retain the completed marker
        trace_timer.cancel()
        capture_trace_position()
        try:
            trace_publisher.publish(trace)
            trace_publisher.wait_for_all_acked(Duration(seconds=0.2))
        except Exception as error:
            node.get_logger().warning(f"could not finish end-effector trace: {error}")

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
                if trace_timer is not None:
                    trace_timer.cancel()
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
