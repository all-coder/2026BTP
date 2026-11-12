#!/usr/bin/env python3

import argparse
import importlib
import math
import signal
import time
import numpy as np
import rclpy

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from utils.config import CONFIG
from inverse_kinematics.pieper_ik import solve as solve_pieper
from m1013.m1013_mdh import d1, d2, a3, d4, d6
from m1013.m1013_inverse_kinematics import (
    MDH_VALUES,
    forward_kinematics,
    nearest_equivalent,
    orientation_error,
    print_joints,
    rpy_to_rotation,
)
from utils.m1013_joint_interface import M1013JointInterface


DEFAULT_TRAJECTORY_ACTION = "/dsr_moveit_controller/follow_joint_trajectory"

# shared configured bounds in rad, rad/s, and rad/s^2
MOVEIT_POSITION_LIMITS = np.array(CONFIG["joint_limits"]["position"]["upper"])
MOVEIT_VELOCITY_LIMITS = np.array(CONFIG["joint_limits"]["velocity"])
MOVEIT_ACCELERATION_LIMITS = np.array(CONFIG["joint_limits"]["acceleration"])
TERMINAL_STATUSES = (
    GoalStatus.STATUS_SUCCEEDED,
    GoalStatus.STATUS_CANCELED,
    GoalStatus.STATUS_ABORTED,
)

# load the selected trajectory planner
def load_planner(name):
    module = importlib.import_module(f"trajectory_planning.{name}")

    if not callable(getattr(module, "plan", None)):
        raise ValueError(f"{name}.py must contain plan(...)")

    return module.plan


# convert a rotation matrix to craig's angle-axis vector
def rotation_to_vector(rotation):
    value = (np.trace(rotation) - 1.0) / 2.0
    angle = math.acos(float(np.clip(value, -1.0, 1.0)))

    if angle < 1e-9:
        return np.zeros(3)

    if math.pi - angle < 1e-6:
        diagonal = np.maximum(0.0, (np.diag(rotation) + 1.0) / 2.0)
        axis = np.sqrt(diagonal)
        largest = int(np.argmax(axis))

        if axis[largest] < 1e-9:
            raise ValueError("could not determine the rotation axis.")

        if largest == 0:
            axis[1] = (rotation[0, 1] + rotation[1, 0]) / (4.0 * axis[0])
            axis[2] = (rotation[0, 2] + rotation[2, 0]) / (4.0 * axis[0])
        elif largest == 1:
            axis[0] = (rotation[0, 1] + rotation[1, 0]) / (4.0 * axis[1])
            axis[2] = (rotation[1, 2] + rotation[2, 1]) / (4.0 * axis[1])
        else:
            axis[0] = (rotation[0, 2] + rotation[2, 0]) / (4.0 * axis[2])
            axis[1] = (rotation[1, 2] + rotation[2, 1]) / (4.0 * axis[2])

        axis /= np.linalg.norm(axis)
    else:
        axis = np.array([
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]) / (2.0 * math.sin(angle))

    return axis * angle


# convert craig's angle-axis vector to a rotation matrix
def vector_to_rotation(vector):
    vector = np.asarray(vector, dtype=float)
    angle = np.linalg.norm(vector)

    if angle < 1e-9:
        return np.eye(3)

    x, y, z = vector / angle
    skew = np.array([
        [0.0, -z, y],
        [z, 0.0, -x],
        [-y, x, 0.0],
    ])

    return (
        np.eye(3)
        + math.sin(angle) * skew
        + (1.0 - math.cos(angle)) * (skew @ skew)
    )


# choose the equivalent angle-axis vector nearest to the current one
def nearest_rotation_vector(vector, reference):
    angle = np.linalg.norm(vector)

    if angle < 1e-9:
        return np.zeros(3)

    axis = vector / angle
    candidates = [
        axis * (angle + 2.0 * math.pi * turns)
        for turns in range(-2, 3)
    ]

    return min(
        candidates,
        key=lambda candidate: np.linalg.norm(candidate - reference),
    )


# solve one full pose with the existing pieper solver
def solve_pose(target, reference, lock_branch=False):
    solution, iterations, converged = solve_pieper(
        target,
        reference,
        MDH_VALUES[d1],
        MDH_VALUES[d2],
        MDH_VALUES[a3],
        MDH_VALUES[d4],
        MDH_VALUES[d6],
        lock_branch=lock_branch,
    )

    if not converged:
        raise RuntimeError("pieper ik did not converge.")

    return np.asarray(nearest_equivalent(solution, reference), dtype=float)


# build the target pose while preserving an unspecified orientation
def target_pose(current_q, position, pose):
    target = np.array(forward_kinematics(current_q), copy=True)
    target[:3, 3] = np.asarray(position, dtype=float)

    if pose is not None:
        target[:3, :3] = rpy_to_rotation(pose)

    return target


# share the cartesian scripts' fk pose checks without importing their cli modules
def check_pose(q, target, position_tolerance=1e-6, rotation_tolerance=1e-6):
    actual = forward_kinematics(q)
    position_error = np.linalg.norm(target[:3, 3] - actual[:3, 3])
    rotation_error = orientation_error(target[:3, :3], actual[:3, :3])
    if not (
        position_error <= position_tolerance
        and rotation_error <= rotation_tolerance
    ):
        raise RuntimeError(
            f"pose mismatch: position error {position_error:.6g} m, "
            f"orientation error {rotation_error:.6g} rad"
        )


# retain fresh feedback, one settling window, and the existing endpoint tolerances
def confirm_configuration(node, reference, target, error_message):
    for attempt in range(2):
        node.latest_joint_angles = None
        measured_q = np.asarray(node.get_joint_angles(timeout=2.0), dtype=float)
        joint_error = np.max(np.abs(measured_q - reference))
        node.get_logger().info(
            f"measured joints (rad): {measured_q.tolist()}; "
            f"maximum joint error: {joint_error:.6g} rad"
        )
        if joint_error <= 5e-3:
            try:
                check_pose(measured_q, target, 3e-3, 1e-3)
            except RuntimeError as error:
                raise RuntimeError(f"{error_message}: {error}") from error
            return measured_q
        if attempt == 1:
            raise RuntimeError(error_message)
        node.get_logger().info("waiting 2 seconds for the robot to settle")
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)


# generate straight-line poses with the existing orientation interpolation
def cartesian_path(plan, current_q, target, duration, dt, points=15, node=None,
                   phase="cartesian", lock_branch=True):
    current = forward_kinematics(current_q)
    start_rotation = rotation_to_vector(current[:3, :3])
    goal_rotation = rotation_to_vector(target[:3, :3])
    goal_rotation = nearest_rotation_vector(goal_rotation, start_rotation)

    start = np.concatenate((current[:3, 3], start_rotation))
    goal = np.concatenate((target[:3, 3], goal_rotation))
    if type(points) is not int or points < 0:
        raise ValueError("points must be a nonnegative intermediate waypoint count")

    # preserve angle-axis orientation interpolation at the compulsory poses
    def intended(s):
        sample = start + s * (goal - start)
        pose = np.eye(4)
        pose[:3, 3] = sample[:3]
        pose[:3, :3] = vector_to_rotation(sample[3:])
        return pose

    poses = np.array([intended(s) for s in np.linspace(0.0, 1.0, points + 2)])
    return cartesian_waypoints(current_q, poses, duration, dt, node, intended,
                               phase=phase, lock_branch=lock_branch)


# solve compulsory poses using each previous joint solution as the ik reference
def cartesian_waypoints(current_q, poses, duration, dt, node, intended, closed=False,
                        phase="cartesian", lock_branch=True):
    if node is None:
        raise ValueError("cartesian planning requires a joint interface")
    poses = np.asarray(poses, dtype=float)
    if poses.ndim != 3 or poses.shape[1:] != (4, 4) or len(poses) < 2 or not np.all(np.isfinite(poses)):
        raise ValueError("cartesian poses must be finite arrays of shape (samples, 4, 4).")
    reference = np.asarray(current_q, dtype=float)
    joint_samples = []
    last_index = len(poses) - 1
    progress_interval = max(1, last_index // 10)
    logger = node.get_logger()
    logger.info(
        f"{phase}: sequential Pieper IK for {len(poses)} Cartesian waypoints; "
        "indices are zero-based and waypoint 0 uses the starting configuration"
    )
    for index, pose in enumerate(poses):
        try:
            solution = reference if index == 0 else solve_pose(
                pose, reference, lock_branch=lock_branch
            )
            node.validate_joint_angles(solution)
            check_pose(solution, pose)
        except (RuntimeError, ValueError) as error:
            raise RuntimeError(
                f"{phase} waypoint {index}/{last_index}: "
                f"target position (m) {pose[:3, 3].tolist()}; "
                f"previous joint reference (rad) {reference.tolist()}; "
                f"original error: {error}"
            ) from error
        reference = solution
        joint_samples.append(reference.copy())
        if index % progress_interval == 0 or index == last_index:
            logger.info(f"{phase}: IK waypoint {index}/{last_index} accepted")
    logger.info(f"{phase}: final planned joints (rad): {reference.tolist()}")
    joint_samples = np.asarray(joint_samples, dtype=float)
    if closed:
        if np.max(np.abs(joint_samples[-1] - joint_samples[0])) > 1e-6:
            raise ValueError("full circle does not close on the starting joint configuration")
        joint_samples[-1] = joint_samples[0]
        check_pose(joint_samples[-1], poses[-1])
    try:
        trajectory = interpolate_joints(node, joint_samples, duration, dt, intended, closed)
    except (RuntimeError, ValueError) as error:
        raise RuntimeError(f"{phase} joint interpolation/validation: {error}") from error
    trajectory["waypoint_poses"] = poses
    trajectory["ik_branch_locked"] = lock_branch
    logger.info(
        f"{phase}: joint interpolation completed; {len(trajectory['t'])} samples, "
        f"duration {trajectory['t'][-1]:.6g} s"
    )
    return trajectory


# reuse one joint spline and timing law for both paths
def interpolate_joints(node, joints, duration, dt, intended=None, closed=False):
    from scipy.interpolate import make_interp_spline
    from trajectory_planning.quintic import sample_path, time_scaling

    joints = np.asarray(joints, dtype=float)
    if joints.ndim != 2 or joints.shape[1] != 6 or len(joints) < 2 or not np.all(np.isfinite(joints)):
        raise ValueError("joint waypoints must have finite shape (n, 6), n >= 2")
    if not np.isfinite(duration) or duration <= 0.0 or not np.isfinite(dt) or dt <= 0.0:
        raise ValueError("duration and dt must be positive and finite")
    parameters = np.linspace(0.0, 1.0, len(joints))
    boundary = [(2, np.zeros(6)), (3, np.zeros(6))]
    spline = make_interp_spline(parameters, joints, k=5,
                                bc_type="periodic" if closed else (boundary, boundary), axis=0)
    if not np.allclose(spline(parameters), joints, rtol=0.0, atol=1e-10):
        raise ValueError("joint spline failed compulsory interpolation")

    if intended is None:
        intended = lambda s: forward_kinematics(spline(s))
    trajectory = sample_path(spline, parameters, duration, dt)
    trajectory["q"][trajectory["waypoint_indices"]] = joints
    trajectory["joint_waypoints"] = joints
    reference = lambda t: intended(float(time_scaling(np.clip(t, 0.0, duration), duration)[0]))
    trajectory = validate_trajectory(node, trajectory)
    trajectory["intended"] = reference
    return trajectory


# validate planner output before sending any command
def validate_trajectory(node, trajectory):
    if list(node.joint_names) != CONFIG["joint_names"]:
        raise ValueError("trajectory joint order must be joint_1 through joint_6.")

    if len(node.joint_limits) != 6:
        raise ValueError("six configured joint position limits are required.")

    for name in ("t", "q", "qd", "qdd"):
        if name not in trajectory:
            raise ValueError(f"planner result is missing {name}.")

    t = np.asarray(trajectory["t"], dtype=float)
    q = np.asarray(trajectory["q"], dtype=float)
    qd = np.asarray(trajectory["qd"], dtype=float)
    qdd = np.asarray(trajectory["qdd"], dtype=float)

    if t.ndim != 1 or len(t) < 2:
        raise ValueError("planner must provide at least two time samples.")

    if q.shape != (len(t), 6) or qd.shape != q.shape or qdd.shape != q.shape:
        raise ValueError("planner joint arrays must have shape (samples, 6).")

    if not all(np.all(np.isfinite(values)) for values in (t, q, qd, qdd)):
        raise ValueError("planner output must contain only finite values.")

    if np.any(t < 0.0) or np.any(np.diff(t) <= 0.0):
        raise ValueError("planner times must be nonnegative and strictly increasing.")

    velocity_limits = np.minimum(MOVEIT_VELOCITY_LIMITS, CONFIG["ros2_control"]["velocity"])
    intervals = np.diff(t)[:, None]
    step_limits = np.minimum(velocity_limits * intervals, np.pi / 2.0)
    if np.any(np.abs(np.diff(q, axis=0)) > step_limits + 1e-9):
        raise ValueError(
            "joint step exceeds the velocity bound or pi/2 continuity threshold; "
            "increase duration or reduce dt"
        )

    velocity_steps = np.diff(qd, axis=0)
    violations = np.argwhere(
        np.abs(velocity_steps) > MOVEIT_ACCELERATION_LIMITS * intervals + 1e-9
    )
    if len(violations):
        sample, joint = violations[0]
        acceleration = velocity_steps[sample, joint] / intervals[sample, 0]
        raise ValueError(
            f"sample {sample + 1}, joint_{joint + 1}: joint velocity step "
            f"acceleration {acceleration:.6g} exceeds "
            f"+/-{MOVEIT_ACCELERATION_LIMITS[joint]:.6g} rad/s^2."
        )

    for sample in q:
        node.validate_joint_angles(sample)

    # retain the configured moveit and ros2_control bounds
    checks = (
        (q, MOVEIT_POSITION_LIMITS, "MoveIt position", "rad"),
        (q, CONFIG["ros2_control"]["position"], "ros2_control position", "rad"),
        (qd, MOVEIT_VELOCITY_LIMITS, "MoveIt velocity", "rad/s"),
        (qd, CONFIG["ros2_control"]["velocity"], "ros2_control velocity", "rad/s"),
        (qdd, MOVEIT_ACCELERATION_LIMITS, "MoveIt acceleration", "rad/s^2"),
    )
    for values, limits, name, units in checks:
        violations = np.argwhere(np.abs(values) > limits)
        if len(violations):
            sample, joint = violations[0]
            limit = float(np.broadcast_to(limits, (6,))[joint])
            raise ValueError(
                f"sample {sample}, joint_{joint + 1}: {name} "
                f"{values[sample, joint]:.6g} exceeds +/-{limit:.6g} {units}. "
                "Limits differ across configurations; samples were not changed."
            )

    # require a rest endpoint independently of controller configuration
    if np.any(qd[-1] != 0.0):
        raise ValueError("trajectory must end with zero joint velocity.")

    return {
        **trajectory,
        "t": t,
        "q": q,
        "qd": qd,
        "qdd": qdd,
    }


# serialize every generated sample, preserving signed derivatives and SI units
def trajectory_message(node, trajectory):
    trajectory = validate_trajectory(node, trajectory)
    message = JointTrajectory()
    message.joint_names = list(node.joint_names)
    # A zero header stamp requests the JTC's current time as the start time.
    # Keep it zero through server discovery so the message cannot become stale.
    previous_nanoseconds = -1

    for index, sample_time in enumerate(trajectory["t"]):
        seconds = math.floor(float(sample_time))
        nanoseconds = round((float(sample_time) - seconds) * 1_000_000_000)
        seconds, nanoseconds = divmod(
            seconds * 1_000_000_000 + nanoseconds, 1_000_000_000
        )
        total_nanoseconds = seconds * 1_000_000_000 + nanoseconds
        if seconds > 2_147_483_647:
            raise ValueError("trajectory time exceeds the ROS Duration int32 range.")
        if total_nanoseconds <= previous_nanoseconds:
            raise ValueError("trajectory times collapse at ROS nanosecond precision.")

        point = JointTrajectoryPoint()
        point.positions = trajectory["q"][index].tolist()
        point.velocities = trajectory["qd"][index].tolist()
        point.accelerations = trajectory["qdd"][index].tolist()
        point.time_from_start = Duration(sec=seconds, nanosec=nanoseconds)
        message.points.append(point)
        previous_nanoseconds = total_nanoseconds

    return message


# If the action cannot be confirmed terminal, prevent further JTC writes before
# requesting the vendor stop. Never reactivate automatically after this fallback.
def stop_unconfirmed_trajectory(node, action_name, wait):
    switch_client = None
    try:
        controller_path = action_name.rsplit("/", 1)[0]
        namespace, controller_name = controller_path.rsplit("/", 1)
        if not controller_name:
            raise RuntimeError("cannot infer the trajectory controller from the action name")
        switch_client = node.create_client(
            SwitchController, namespace + "/controller_manager/switch_controller"
        )
        if not switch_client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("controller-manager switch service is unavailable")
        request = SwitchController.Request()
        request.deactivate_controllers = [controller_name]
        request.strictness = SwitchController.Request.BEST_EFFORT
        request.timeout = Duration(sec=2)
        response = wait(switch_client.call_async(request), 3.0, interruptible=False)
        if not response.ok:
            raise RuntimeError("trajectory controller deactivation was not confirmed")
        node.get_logger().error(
            f"{controller_name} deactivated for stop fallback; "
            "inspect the robot before manually reactivating it"
        )
    except Exception as error:
        node.get_logger().error(
            f"{error}; the trajectory controller may still issue commands"
        )
    finally:
        if switch_client is not None:
            try:
                node.destroy_client(switch_client)
            except Exception as error:
                node.get_logger().error(f"switch-client cleanup failed: {error}")

    try:
        if not node.stop():
            raise RuntimeError("Doosan move_stop was not acknowledged")
        node.get_logger().error(
            "Doosan stop acknowledged; this does not verify physical standstill"
        )
    except Exception as error:
        node.get_logger().error(f"stop fallback failed: {error}")
    node.get_logger().error(
        "action termination was unconfirmed; motion/stop state requires operator verification"
    )


# Submit one complete FJT goal. JTC interpolates q/qd/qdd with quintic segments;
# this does not guarantee exact reproduction of the original continuous law.
# dsr_hardware2 filters writes and, in virtual mode, uses amovej with fixed
# 70-valued speed/acceleration arrays. Real mode uses zero acceleration in
# servoj_rt. Sending qdd to JTC therefore does not preserve SDK accelerations.
def execute_trajectory(node, trajectory, action_name=DEFAULT_TRAJECTORY_ACTION):
    message = trajectory_message(node, trajectory)
    action_name = node.resolve_topic_name(action_name)
    client = ActionClient(node, FollowJointTrajectory, action_name)
    send_future = None
    goal_handle = None
    result_future = None
    submission_started = False
    completed = False
    interrupted = False

    # Defer signals across async submission so its Future cannot be lost between
    # sending and assignment. Keep ROS alive while bounded cancellation spins.
    def on_interrupt(signum, frame):
        nonlocal interrupted
        interrupted = True

    def check_interrupt():
        if interrupted:
            raise KeyboardInterrupt
        if not rclpy.ok():
            raise RuntimeError("ROS shutdown interrupted trajectory execution")

    def wait(future, timeout, interruptible=True):
        deadline = time.monotonic() + timeout
        while True:
            if interruptible:
                check_interrupt()
            if not rclpy.ok():
                raise RuntimeError("ROS is unavailable during action cleanup")
            if future.done():
                result = future.result()
                if result is None:
                    raise RuntimeError("ROS request returned no response")
                return result
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError(f"ROS request timed out after {timeout:.1f} s")
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))

    def cancel_or_stop():
        nonlocal goal_handle, result_future
        try:
            # An interrupt/timeout can arrive before goal acceptance. Retain the
            # submission Future and allow a bounded late acceptance, then cancel.
            if goal_handle is None and send_future is not None:
                goal_handle = wait(send_future, 3.0, interruptible=False)
            if goal_handle is not None:
                if not goal_handle.accepted or goal_handle.status in TERMINAL_STATUSES:
                    return
                if result_future is None:
                    result_future = goal_handle.get_result_async()
                try:
                    response = wait(
                        goal_handle.cancel_goal_async(), 3.0, interruptible=False
                    )
                    matches = any(
                        info.goal_id.uuid == goal_handle.goal_id.uuid
                        for info in response.goals_canceling
                    )
                    if response.return_code != CancelGoal.Response.ERROR_NONE or not matches:
                        node.get_logger().warning(
                            "goal cancellation was not accepted; checking terminal result"
                        )
                except Exception as error:
                    node.get_logger().error(f"cancel request failed: {error}")
                # A cancel acknowledgement alone does not establish termination.
                result = wait(result_future, 3.0, interruptible=False)
                if result.status in TERMINAL_STATUSES:
                    node.get_logger().warning(
                        f"trajectory terminated during cleanup (status {result.status})"
                    )
                    return
        except Exception as error:
            node.get_logger().error(f"could not confirm action termination: {error}")
        if goal_handle is not None and goal_handle.status in TERMINAL_STATUSES:
            return
        stop_unconfirmed_trajectory(node, action_name, wait)

    old_handlers = {}
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            old_handlers[signum] = signal.signal(signum, on_interrupt)
        deadline = time.monotonic() + 5.0
        while True:
            check_interrupt()
            if client.server_is_ready():
                break
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError(f"trajectory action server unavailable: {action_name}")
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = message
        check_interrupt()
        submission_started = True
        send_future = client.send_goal_async(goal)
        goal_handle = wait(send_future, 5.0)
        if not goal_handle.accepted:
            raise RuntimeError(f"trajectory goal rejected by {action_name}")
        node.get_logger().info("trajectory goal accepted")
        result_future = goal_handle.get_result_async()
        last_time = message.points[-1].time_from_start
        result = wait(result_future, last_time.sec + last_time.nanosec * 1e-9 + 10.0)
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            raise RuntimeError(
                f"trajectory failed: status={result.status}, "
                f"error_code={result.result.error_code}, "
                f"error_string={result.result.error_string}"
            )
        check_interrupt()
        completed = True
    finally:
        try:
            if submission_started and not completed:
                cancel_or_stop()
        finally:
            try:
                client.destroy()
            finally:
                for signum, handler in old_handlers.items():
                    signal.signal(signum, handler)


def main(args=None):
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--planner",
        default="lspb",
        help="joint planner filename without .py (lspb, cubic_bspline, quintic); "
        "default: lspb; cartesian space always uses a joint spline with quintic timing",
    )

    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--joints",
        nargs=6,
        type=float,
        metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
        help="six target joint angles in degrees",
    )
    mode.add_argument(
        "--position",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="desired end-effector position in metres",
    )

    parser.add_argument(
        "--pose",
        nargs=3,
        type=float,
        metavar=("ROLL", "PITCH", "YAW"),
        help="optional desired end-effector rpy orientation in degrees",
    )
    parser.add_argument(
        "--space",
        choices=("joint", "cartesian"),
        default="joint",
        help="generate in joint or cartesian space; default: joint",
    )
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument("--points", type=int, default=15, help="intermediate cartesian ik waypoints")
    parser.add_argument("--controller-name", default=CONFIG["ros"]["controller_name"])
    parser.add_argument(
        "--trajectory-action",
        default=DEFAULT_TRAJECTORY_ACTION,
        help="FJT endpoint; default: %(default)s. Stop fallback expects the standard "
        "/<namespace>/<controller>/follow_joint_trajectory naming layout.",
    )

    parsed, ros_args = parser.parse_known_args(args)

    if parsed.pose is not None and parsed.position is None:
        parser.error("--pose requires --position")

    if parsed.space == "cartesian" and parsed.position is None:
        parser.error("--space cartesian requires --position")
    if parsed.points < 0:
        parser.error("--points must be nonnegative")

    # Default rclpy signal handling shuts the context down before cancellation.
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = None

    try:
        node = M1013JointInterface(parsed.controller_name)
        # Reuse measured-state acquisition and stop access without a servo sender.
        node.destroy_publisher(node.command_publisher)
        plan = load_planner(parsed.planner)

        # read the current robot joints
        current_q = np.asarray(node.get_joint_angles(timeout=2.0), dtype=float)
        print_joints("current joints", current_q)

        if parsed.joints is not None:
            goal_q = np.radians(np.asarray(parsed.joints, dtype=float))
            trajectory = plan(
                current_q,
                goal_q,
                parsed.duration,
                parsed.dt,
            )
        else:
            target = target_pose(current_q, parsed.position, parsed.pose)

            if parsed.space == "cartesian":
                trajectory = cartesian_path(
                    plan,
                    current_q,
                    target,
                    parsed.duration,
                    parsed.dt,
                    points=parsed.points, node=node,
                )
            else:
                goal_q = solve_pose(target, current_q)
                print_joints("ik solution", goal_q)
                trajectory = plan(
                    current_q,
                    goal_q,
                    parsed.duration,
                    parsed.dt,
                )

        trajectory = validate_trajectory(node, trajectory)
        print("planner:", "joint spline with quintic timing" if parsed.space == "cartesian" else parsed.planner)
        print("space:", parsed.space)
        print("samples:", len(trajectory["t"]))
        print("duration (s):", trajectory["t"][-1])

        execute_trajectory(node, trajectory, parsed.trajectory_action)
        print("motion complete")

    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().error("trajectory interrupted")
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
