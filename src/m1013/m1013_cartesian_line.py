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

from utils.config import CONFIG
from utils.joint_controller import JointController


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


# reuse all configured limits and verify the initial ik branch
def validate_motion(motion, node, trajectory, reference):
    trajectory = motion.validate_trajectory(node, trajectory)

    if np.max(np.abs(trajectory["q"][0] - reference)) > 1e-3:
        raise RuntimeError("trajectory starts on a different ik branch")

    return trajectory


# read a new joint sample and verify the intended configuration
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

    # If the error exceeds tolerance, allow 2 seconds for settling
    if np.max(np.abs(joint_error)) > 5e-3:

        print("Waiting 2 seconds for the robot to settle...", flush=True)

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        # Read fresh joint angles after waiting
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

        # Fail if the error is still above 5e-3 radians
        if np.max(np.abs(joint_error)) > 5e-3:
            raise RuntimeError(error_message)

    # Verify Cartesian position and orientation
    check_pose(kinematics, measured_q, target, 3e-3, 1e-3)


# generate analysis inputs with existing planners and pieper without any motion calls
def analyze_plan(analysis, run, parsed, motion, kinematics, node, current_q, plan):
    analysis.configure_run(run, motion, kinematics, node, current_q, check_pose)
    initial_pose = kinematics.forward_kinematics(current_q)
    start_q = current_q.copy()
    start_target = initial_pose.copy()
    if parsed.start is not None:
        try:
            start_target = motion.target_pose(current_q, parsed.start, None)
            start_q = motion.solve_pose(start_target, current_q, lock_branch=False)
        except Exception as error:
            analysis.record_failure(run, "positioning", f"requested starting configuration unavailable: {error}")
            analysis.record_failure(run, "cartesian", "required planned starting configuration unavailable")
            return analysis.finish_run(run)
        run["emit"](f"planned starting q (rad): {start_q.tolist()}; calculated Pieper solution, not measured arrival")
        run["metadata"].append(f"Planned starting q (rad): {start_q.tolist()}; calculated Pieper solution, not measured arrival.")
        at_start = (
            np.linalg.norm(kinematics.task_difference(parsed.start, initial_pose[:3, 3])) <= 1e-3
            and np.max(np.abs(current_q - start_q)) <= 1e-3
        )
        if not at_start:
            description = (
                "Positioning: single joint target on /dsr_moveit_controller/joint_trajectory, "
                "duration 5 s; interpolation belongs to the controller. "
                "No positioning trajectory calculated, motion commanded, or arrival assumed."
            )
            run["emit"](description)
            run["metadata"].append(description)
        else:
            start_q = current_q.copy()
            start_target = initial_pose.copy()
            run["emit"]("positioning omitted by the existing at-start tolerance; no positioning command or arrival check")
    else:
        run["emit"](f"planned starting q (rad): {start_q.tolist()}; same as measured initial configuration")
    try:
        target = motion.target_pose(current_q, parsed.end, None)
        trajectory = motion.cartesian_path(plan, start_q, target, parsed.duration, parsed.dt,
                                          points=parsed.points, node=node)
        log_trajectory_diagnostics(trajectory)
        if parsed.graph:
            save_graphs(trajectory)
        intended = trajectory["intended"]
        analysis.analyze_segment(
            run, "cartesian", trajectory, intended, start_q,
            "Calculated Cartesian line with fixed intended orientation from the measured initial pose. A separately planned starting configuration is hypothetical; no measured arrival is assumed.",
            orientation=target[:3, :3],
            requested_start=start_target if parsed.start is not None else None,
        )
    except Exception as error:
        analysis.record_failure(run, "cartesian", error)
    return analysis.finish_run(run)


def main(args=None):
    # parse command line arguments
    parser = argparse.ArgumentParser()
    parser.add_argument("--plan", action="store_true", help="analyze trajectories and save diagnostics without commanding motion")
    parser.add_argument(
        "--graph", action="store_true",
        help="save four Cartesian joint graphs under output/<local timestamp>",
    )
    parser.add_argument(
        "--planner", choices=("lspb", "cubic_bspline", "quintic"), default="quintic",
        help="legacy selector retained; cartesian trajectories use joint splines with quintic timing",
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
    parser.add_argument("--points", type=int, default=15, help="intermediate cartesian ik waypoints, excluding endpoints")
    parsed, ros_args = parser.parse_known_args(args)

    if not np.isfinite(parsed.duration) or parsed.duration <= 0.0:
        parser.error("--duration must be positive and finite")
    if not np.isfinite(parsed.dt) or parsed.dt <= 0.0:
        parser.error("--dt must be positive and finite")
    if not np.all(np.isfinite(parsed.end)) or (
        parsed.start is not None and not np.all(np.isfinite(parsed.start))
    ):
        parser.error("cartesian coordinates must be finite")
    if parsed.points < 0:
        parser.error("--points must be nonnegative")

    node = None
    trace_timer = None
    analysis = None
    analysis_run = None

    try:
        if parsed.plan:
            from trajectory_validation import analysis

            analysis_run = analysis.begin_run(argparse.Namespace(**vars(parsed), policy={}))
        # load existing kinematics and controller functionality
        motion = load_motion()
        kinematics = importlib.import_module("m1013.m1013_inverse_kinematics")
        plan = motion.load_planner(parsed.planner)
        rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
        node = motion.M1013JointInterface()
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

        # receive measured transforms through the existing callback loop
        tf_buffer = Buffer(node=node)
        tf_listener = TransformListener(tf_buffer, node, spin_thread=False)

        # read current end-effector pose
        current_q = np.asarray(
            node.validate_joint_angles(node.get_joint_angles(timeout=2.0)),
            dtype=float,
        )
        if parsed.plan:
            return analyze_plan(analysis, analysis_run, parsed, motion, kinematics, node, current_q, plan)
        initial_q = current_q.copy()
        initial_pose = kinematics.forward_kinematics(current_q)
        start_q = current_q.copy()
        start_target = initial_pose.copy()

        # determine starting point while retaining the initial orientation
        if parsed.start is not None:
            start_target = motion.target_pose(initial_q, parsed.start, None)
            start_q = motion.solve_pose(start_target, current_q, lock_branch=False)
            check_pose(kinematics, start_q, start_target)
            at_start = (
                np.linalg.norm(
                    kinematics.task_difference(parsed.start, initial_pose[:3, 3])
                ) <= 1e-3
                and np.max(np.abs(current_q - start_q)) <= 1e-3
            )

            if at_start:
                start_q = current_q.copy()
                start_target = initial_pose.copy()

        # validate the cartesian phase before sending a positioning command
        start_pose = kinematics.forward_kinematics(start_q)
        target = motion.target_pose(initial_q, parsed.end, None)
        trajectory = motion.cartesian_path(
            plan, start_q, target, parsed.duration, parsed.dt,
            points=parsed.points, node=node,
        )
        trajectory = validate_motion(motion, node, trajectory, start_q)
        log_trajectory_diagnostics(trajectory)
        if parsed.graph:
            save_graphs(trajectory)

        # retain separate positioning and fresh measured arrival confirmation
        if parsed.start is not None and not at_start:
            confirm_configuration(kinematics, node, initial_q, initial_pose,
                                  "robot configuration changed before positioning")
            JointController.move_robot(node, start_q, 5.0)
            JointController.wait_for_motion(node, 5.5)
            confirm_configuration(kinematics, node, start_q, start_target,
                                  "robot did not reach the starting joint configuration")

        # confirm the robot has not moved while preparing the cartesian trajectory
        confirm_configuration(
            kinematics, node, start_q, start_target,
            "robot configuration changed before straight-line execution",
        )

        # execute trajectory through doosan controller and await its terminal result
        print("planner: degree-five joint interpolation with quintic timing")
        print("compulsory waypoints:", parsed.points + 2)
        print("start (m):", start_pose[:3, 3].tolist())
        print("end (m):", parsed.end)
        print("samples:", len(trajectory["t"]))
        print("straight-line duration (s):", trajectory["t"][-1])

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

        motion.execute_trajectory(node, trajectory)

        # Keep recording through the existing measured endpoint/settling check.
        confirm_configuration(
            kinematics, node, trajectory["q"][-1], target,
            "robot did not reach the final joint configuration",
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
        if analysis_run is not None:
            analysis.record_failure(analysis_run, "interrupted", "analysis interrupted; no motion commanded")
            analysis.finish_run(analysis_run)
        if node is not None:
            node.get_logger().error("cartesian motion interrupted")
        return 130

    except Exception as error:
        if analysis_run is not None:
            analysis.record_failure(analysis_run, "state_or_analysis", error)
            return analysis.finish_run(analysis_run)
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
