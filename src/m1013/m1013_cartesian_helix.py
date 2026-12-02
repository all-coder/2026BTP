#!/usr/bin/env python3
"""Plan a fixed-orientation Cartesian helix in the identified MDH base frame.

Reference: Lynch and Park, Modern Robotics, materials/MR.pdf, sections
3.3.2.2, 3.3.3, 9.1, 9.2, and 9.3. A point rotating about a screw axis
traces a circle while axial translation adds H*s*n. Its signed screw pitch
is H/(sigma*2*pi*N), and its rise per revolution is H/N. Tool orientation
is held separately at R0; this path is not rigid-body ScrewTrajectory motion.
"""

import argparse
import csv
import importlib
import importlib.util
import io
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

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


class TrajectoryVerification:
    """Optional files and recorder lifecycle, independent of recorder imports."""

    def __init__(self, trajectory):
        root = Path(__file__).resolve().parents[2] / "output" / "trajectory_verification"
        root.mkdir(parents=True, exist_ok=True)
        name = datetime.now().strftime("%b%d_%H%M").lower()
        suffix = 0
        while True:
            self.directory = root / (name if suffix == 0 else f"{name}_{suffix}")
            try:
                self.directory.mkdir()
                break
            except FileExistsError:
                suffix += 1
        self.process = None
        try:
            with (self.directory / "execution_events.csv").open("x", newline="", encoding="utf-8") as stream:
                csv.writer(stream).writerow([
                    "event", "wall_timestamp", "wall_time_ns", "monotonic_ns", "goal_id",
                    "controller_status", "controller_result", "detail",
                ])
            self.event("experiment_created")
        except Exception as error:
            self.warning(f"execution events unavailable: {error}")
        columns = ["sample_number", "trajectory_time_s"]
        for quantity in ("position_rad", "velocity_rad_s", "acceleration_rad_s2"):
            columns += [f"{joint}_{quantity}" for joint in CONFIG["joint_names"]]
        try:
            with (self.directory / "trajectory_planned.csv").open(
                "w", newline="", encoding="utf-8"
            ) as stream:
                writer = csv.writer(stream)
                writer.writerow(columns)
                for index, sample_time in enumerate(trajectory["t"]):
                    writer.writerow([
                        index, sample_time, *trajectory["q"][index],
                        *trajectory["qd"][index], *trajectory["qdd"][index],
                    ])
        except Exception as error:
            self.warning(f"planned CSV unavailable: {error}")
        print(f"Trajectory verification folder: {self.directory}", flush=True)

    @staticmethod
    def warning(error):
        print(f"Warning: trajectory verification: {error}", file=sys.stderr, flush=True)

    def event(self, name, goal_id="", controller_status="", controller_result="", detail=""):
        try:
            reception_ns = time.monotonic_ns()
            wall_ns = time.time_ns()
            row = io.StringIO()
            csv.writer(row).writerow([
                name, datetime.fromtimestamp(wall_ns / 1e9).astimezone().isoformat(),
                wall_ns, reception_ns, goal_id, controller_status, controller_result, detail,
            ])
            # one append write per row also permits recorder-side events in this file
            descriptor = os.open(self.directory / "execution_events.csv", os.O_WRONLY | os.O_APPEND)
            try:
                os.write(descriptor, row.getvalue().encode("utf-8"))
            finally:
                os.close(descriptor)
        except Exception as error:
            self.warning(f"could not record {name}: {error}")

    def start(self, action, topic):
        self.event("recorder_start_requested", detail=f"joint states: {topic}; action: {action}")
        self.process = subprocess.Popen([
            sys.executable, str(Path(__file__).resolve().with_name("m1013_ros_throughput.py")),
            "--verification-directory", str(self.directory),
            "--trajectory-action", action, "--topic", topic,
        ], start_new_session=True)
        # readiness means matched publishers, not proof of fresh measurements
        deadline = time.monotonic() + 3.0
        while self.process.poll() is None and time.monotonic() < deadline:
            if (self.directory / ".recorder_ready").exists():
                self.event("recorder_ready_observed")
                return
            time.sleep(0.02)
        detail = "readiness deadline expired" if self.process.poll() is None else "recorder exited during startup"
        self.event("recorder_unavailable", detail=detail)
        self.warning(f"{detail}; continuing motion")

    def stop(self):
        if self.process is None:
            return
        self.event("recorder_stop_requested")
        try:
            (self.directory / ".recorder_stop").touch()
            self.process.wait(timeout=3.0)
        except (OSError, subprocess.TimeoutExpired) as error:
            self.warning(f"recorder shutdown: {error}")
            self.process.terminate()
            try:
                self.process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=0.5)
        self.event("recorder_exited", detail=f"exit code: {self.process.returncode}")
        if self.process.returncode:
            self.warning(f"recorder exited with code {self.process.returncode}; partial CSVs retained")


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
        "--graph", action="store_true",
        help="save four Cartesian joint graphs under output/<local timestamp>",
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
        help="intermediate helix cartesian ik waypoints, excluding endpoints; default: %(default)s",
    )
    parser.add_argument(
        "--planner", choices=("lspb", "cubic_bspline", "quintic"), default="quintic",
        help="compatibility selector; cartesian motion uses degree-five joint splines with quintic timing",
    )
    parser.add_argument("--duration", type=float, default=30.0, metavar="SECONDS",
                        help="helix duration in seconds; default: %(default)s")
    parser.add_argument("--dt", type=float, default=0.02, metavar="SECONDS",
                        help="sampling interval in seconds; default: %(default)s")
    parser.add_argument(
        "--positioning-duration", type=float, default=10.0, metavar="SECONDS",
        help="joint positioning duration in seconds; default: %(default)s",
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
    trace_timer = None
    verification = None
    execution_phase = None

    # optional recording must never change motion exceptions or return codes
    def verify(method, *values, **fields):
        try:
            if verification is not None:
                getattr(verification, method)(*values, **fields)
        except Exception as error:
            print(f"Warning: trajectory verification: {error}", file=sys.stderr)

    try:
        motion = load_motion()
        kinematics = importlib.import_module("m1013.m1013_inverse_kinematics")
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
        logger.info("positioning IK started")
        if not at_start:
            start_q = motion.solve_pose(start_target, current_q, lock_branch=False)
            node.validate_joint_angles(start_q)
            motion.check_pose(start_q, start_target)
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
        motion.trajectory_message(node, trajectory)
        try:
            verification = TrajectoryVerification(trajectory)
        except Exception as error:
            print(f"Warning: trajectory verification unavailable: {error}", file=sys.stderr)
        log_trajectory_diagnostics(trajectory)
        if parsed.graph:
            save_graphs(trajectory)
        logger.info("planning and configured joint-limit validation completed")
        print("planner: degree-five joint interpolation with quintic timing")
        print(f"--planner {parsed.planner}: retained compatibility selector")
        print("helix samples:", len(trajectory["t"]), "duration (s):", trajectory["t"][-1])
        if not at_start:
            print("joint positioning duration (s):", parsed.positioning_duration)
        if parsed.plan:
            verify("event", "planning_complete", detail="planning only; no motion commanded")
            print("planning complete: no motion commanded; positioning endpoint is a planned configuration")
            return 0

        action = parsed.trajectory_action or motion.DEFAULT_TRAJECTORY_ACTION
        logger.info(f"trajectory action: {action}")
        try:
            verify("start", node.resolve_topic_name(action),
                   node.resolve_topic_name(CONFIG["ros"]["joint_states_topic"]))
        except Exception as error:
            print(f"Warning: trajectory verification startup: {error}", file=sys.stderr)
        if not at_start:
            motion.confirm_configuration(
                node, current_q, initial_pose,
                "robot configuration changed before positioning",
            )
            execution_phase = "positioning"
            verify("event", "positioning_start")
            logger.info("positioning execution started")
            JointController.move_robot(node, start_q, parsed.positioning_duration)
            JointController.wait_for_motion(node, parsed.positioning_duration + 0.5)
            verify("event", "positioning_end", detail="existing command wait completed; endpoint check follows")
            execution_phase = None
            logger.info("positioning command wait completed")
        logger.info("confirming measured helix starting configuration")
        motion.confirm_configuration(
            node, start_q, start_target,
            "robot did not reach the helical starting configuration",
        )
        logger.info("measured positioning endpoint confirmed")
        if not at_start:
            verify("event", "positioning_confirmed")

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

        execution_phase = "helix"
        verify("event", "helix_start", detail="execute_trajectory call boundary; includes action discovery/submission")
        logger.info("helical execution started")
        motion.execute_trajectory(node, trajectory, action)
        verify("event", "helix_end", controller_status=4,
               controller_result="SUCCESSFUL (error_code=0)",
               detail="execute_trajectory returned after its existing success checks")
        execution_phase = None
        logger.info("helical execution completed: controller success")
        motion.confirm_configuration(
            node, trajectory["q"][-1], poses[-1],
            "robot did not reach the helical final configuration",
        )

        # capture the final measured position and retain the completed marker
        trace_timer.cancel()
        capture_trace_position()
        try:
            trace_publisher.publish(trace)
            trace_publisher.wait_for_all_acked(Duration(seconds=0.2))
        except Exception as error:
            node.get_logger().warning(f"could not finish end-effector trace: {error}")

        logger.info("motion complete: final measured joint configuration and pose confirmed")
        verify("event", "execution_success")
    except KeyboardInterrupt:
        if execution_phase is not None:
            verify("event", f"{execution_phase}_end", detail="interrupted")
        verify("event", "execution_interrupted")
        if node is not None:
            node.get_logger().error("helical motion interrupted")
        return 130
    except Exception as error:
        if execution_phase is not None:
            verify("event", f"{execution_phase}_end", controller_result=str(error), detail="failed")
        verify("event", "execution_failure", detail=str(error))
        if node is not None:
            node.get_logger().error(str(error))
        else:
            print(error, file=sys.stderr)
        return 1
    finally:
        verify("stop")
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
