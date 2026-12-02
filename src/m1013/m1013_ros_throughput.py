#!/usr/bin/env python3

import argparse
import csv
import io
import math
import os
import signal
import statistics
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import rclpy
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

# preserve direct script imports
if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from utils.config import CONFIG


JOINT_NAMES = list(CONFIG["joint_names"])
DEFAULT_TOPIC = CONFIG["ros"]["joint_states_topic"]
OUTPUT_DIRECTORY = Path(__file__).resolve().parents[2] / "temp"
VERIFICATION_DIRECTORY = Path(__file__).resolve().parents[2] / "output" / "trajectory_verification"
DEFAULT_TRAJECTORY_ACTION = "/dsr_moveit_controller/follow_joint_trajectory"
EVENT_COLUMNS = [
    "event", "wall_timestamp", "wall_time_ns", "monotonic_ns", "goal_id",
    "controller_status", "controller_result", "detail",
]


def verification_warning(error):
    print(f"Warning: trajectory verification: {error}", file=sys.stderr, flush=True)


def execution_event(directory, event, goal_id="", controller_status="",
                    controller_result="", detail="", wall_ns=None, reception_ns=None):
    wall_ns = time.time_ns() if wall_ns is None else wall_ns
    reception_ns = time.monotonic_ns() if reception_ns is None else reception_ns
    row = io.StringIO()
    csv.writer(row).writerow([
        event, datetime.fromtimestamp(wall_ns / 1e9).astimezone().isoformat(),
        wall_ns, reception_ns, goal_id, controller_status, controller_result, detail,
    ])
    # one append write per row permits the helix and recorder to share this log
    descriptor = os.open(directory / "execution_events.csv", os.O_WRONLY | os.O_APPEND)
    try:
        os.write(descriptor, row.getvalue().encode("utf-8"))
    finally:
        os.close(descriptor)


def prepare_event_file(directory):
    try:
        with (directory / "execution_events.csv").open("x", newline="", encoding="utf-8") as stream:
            csv.writer(stream).writerow(EVENT_COLUMNS)
    except FileExistsError:
        pass


class JointDataRecorder(Node):
    def __init__(self, topic, duration):
        super().__init__(
            "m1013_ros_throughput",
            enable_rosout=False,
            start_parameter_services=False,
        )
        self.duration = duration
        self.start_ns = None
        self.messages = []

        # accept reliable or best effort publishers without requesting old data
        qos = QoSProfile(
            depth=1000,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.subscription = self.create_subscription(
            JointState, topic, self.joint_state_callback, qos
        )

    def joint_state_callback(self, message):
        # retain each message and callback entry time without file io or printing
        reception_ns = time.monotonic_ns()
        wall_ns = time.time_ns()
        if self.start_ns is None:
            return
        elapsed = (reception_ns - self.start_ns) / 1e9
        if elapsed < self.duration:
            self.messages.append((elapsed, wall_ns, message))


def joint_values(message):
    # map published values by name and mark unavailable values with nan
    positions = [math.nan] * 6
    velocities = [math.nan] * 6
    if len(set(message.name)) != len(message.name):
        return positions, velocities

    indices = {name: index for index, name in enumerate(message.name)}
    for joint_index, name in enumerate(JOINT_NAMES):
        message_index = indices.get(name)
        if message_index is None:
            continue
        if message_index < len(message.position):
            value = message.position[message_index]
            if math.isfinite(value):
                positions[joint_index] = value
        if message_index < len(message.velocity):
            value = message.velocity[message_index]
            if math.isfinite(value):
                velocities[joint_index] = value
    return positions, velocities


def ordered_values(names, values):
    # verification retains every message, including incomplete joint arrays
    if len(set(names)) != len(names):
        return [math.nan] * len(JOINT_NAMES)
    indices = {name: index for index, name in enumerate(names)}
    return [
        values[indices[name]] if name in indices and indices[name] < len(values) else math.nan
        for name in JOINT_NAMES
    ]


class VerificationRecorder(JointDataRecorder):
    def __init__(self, topic, action):
        from action_msgs.msg import GoalStatusArray
        from control_msgs.action import FollowJointTrajectory

        self.joint_messages = deque()
        self.action_messages = deque()
        self.status_messages = deque()
        super().__init__(topic, math.inf)
        qos = QoSProfile(
            depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.feedback_subscription = self.create_subscription(
            FollowJointTrajectory.Impl.FeedbackMessage,
            action.rstrip("/") + "/_action/feedback", self.feedback_callback, qos,
        )
        try:
            self.status_subscription = self.create_subscription(
                GoalStatusArray, action.rstrip("/") + "/_action/status", self.status_callback, qos,
            )
        except Exception as error:
            verification_warning(f"action status unavailable: {error}")

    def joint_state_callback(self, message):
        reception_ns = time.monotonic_ns()
        wall_ns = time.time_ns()
        self.joint_messages.append((reception_ns, wall_ns, message))

    def feedback_callback(self, message):
        reception_ns = time.monotonic_ns()
        wall_ns = time.time_ns()
        self.action_messages.append((reception_ns, wall_ns, message))

    def status_callback(self, message):
        reception_ns = time.monotonic_ns()
        wall_ns = time.time_ns()
        self.status_messages.append((reception_ns, wall_ns, message))


def record_verification(parsed):
    """Stream raw CSVs outside callbacks; never plot or create command interfaces."""
    directory = Path(parsed.verification_directory).resolve()
    node = None
    streams = {}
    joint_count = 0
    feedback_count = 0
    stopping = False
    reason = "stop requested"
    handlers = {}
    statuses = {}
    goals = set()
    failed = False

    def event(name, **fields):
        try:
            execution_event(directory, name, **fields)
        except Exception as error:
            verification_warning(f"could not record {name}: {error}")

    def save_row(filename, row):
        nonlocal failed
        if filename not in streams:
            return
        stream, writer = streams[filename]
        try:
            writer.writerow(row)
            stream.flush()
        except Exception as error:
            failed = True
            verification_warning(f"{filename}: {error}; retaining other CSVs")
            streams.pop(filename)
            try:
                stream.close()
            except OSError:
                pass

    def drain():
        nonlocal joint_count, feedback_count
        while node.joint_messages:
            reception_ns, wall_ns, message = node.joint_messages.popleft()
            joint_count += 1
            stamp = message.header.stamp
            save_row("ros_throughput.csv", [
                joint_count, stamp.sec, stamp.nanosec,
                datetime.fromtimestamp(wall_ns / 1e9).astimezone().isoformat(),
                wall_ns, reception_ns, (reception_ns - node.start_ns) / 1e9,
                *ordered_values(message.name, message.position),
                *ordered_values(message.name, message.velocity),
                *ordered_values(message.name, message.effort),
            ])
        while node.action_messages:
            reception_ns, wall_ns, message = node.action_messages.popleft()
            feedback_count += 1
            goal_id = bytes(message.goal_id.uuid).hex()
            feedback = message.feedback
            stamp = feedback.header.stamp
            trajectory_time = feedback.desired.time_from_start
            common = [
                feedback_count, goal_id, stamp.sec, stamp.nanosec,
                datetime.fromtimestamp(wall_ns / 1e9).astimezone().isoformat(),
                wall_ns, reception_ns, (reception_ns - node.start_ns) / 1e9,
                trajectory_time.sec, trajectory_time.nanosec,
                trajectory_time.sec + trajectory_time.nanosec / 1e9,
            ]
            # the three rows share sample identity and reception/header timestamps
            for source in ("desired", "actual", "error"):
                point = getattr(feedback, source)
                duration = point.time_from_start
                save_row(f"trajectory_{source}.csv", [
                    *common, duration.sec, duration.nanosec,
                    duration.sec + duration.nanosec / 1e9,
                    *ordered_values(feedback.joint_names, point.positions),
                    *ordered_values(feedback.joint_names, point.velocities),
                    *ordered_values(feedback.joint_names, point.accelerations),
                ])
            if goal_id not in goals:
                goals.add(goal_id)
                event("action_goal_feedback", goal_id=goal_id, wall_ns=wall_ns,
                      reception_ns=reception_ns, detail="first feedback observed for this goal")
        while node.status_messages:
            reception_ns, wall_ns, message = node.status_messages.popleft()
            for status in message.status_list:
                goal_id = bytes(status.goal_info.goal_id.uuid).hex()
                if statuses.get(goal_id) != status.status:
                    statuses[goal_id] = status.status
                    event("action_status", goal_id=goal_id, controller_status=status.status,
                          wall_ns=wall_ns, reception_ns=reception_ns,
                          detail="observed action status; result payload is not published here")

    def request_stop(signum, frame):
        nonlocal stopping, reason
        stopping = True
        reason = f"signal {signum}"

    try:
        directory.mkdir(parents=True, exist_ok=True)
        try:
            prepare_event_file(directory)
        except OSError as error:
            verification_warning(f"execution events unavailable: {error}")
        common = [
            "sample_number", "ros_stamp_sec", "ros_stamp_nanosec",
            "wall_timestamp", "wall_time_ns", "monotonic_ns", "elapsed_s",
        ]
        joint_columns = common.copy()
        for quantity in ("position_rad", "velocity_rad_s", "effort_nm"):
            joint_columns += [f"{name}_{quantity}" for name in JOINT_NAMES]
        action_columns = [common[0], "goal_id", *common[1:],
                          "trajectory_time_sec", "trajectory_time_nanosec", "trajectory_time_s",
                          "time_from_start_sec", "time_from_start_nanosec", "time_from_start_s"]
        for quantity in ("position_rad", "velocity_rad_s", "acceleration_rad_s2"):
            action_columns += [f"{name}_{quantity}" for name in JOINT_NAMES]
        for filename, columns in (
            ("ros_throughput.csv", joint_columns),
            ("trajectory_desired.csv", action_columns),
            ("trajectory_actual.csv", action_columns),
            ("trajectory_error.csv", action_columns),
        ):
            try:
                stream = (directory / filename).open("x", newline="", encoding="utf-8")
                streams[filename] = (stream, csv.writer(stream))
                save_row(filename, columns)
            except OSError as error:
                failed = True
                verification_warning(f"{filename}: {error}")
        if not streams:
            return 1
        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, request_stop)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = VerificationRecorder(parsed.topic, parsed.trajectory_action)
        node.start_ns = time.monotonic_ns()
        event("recorder_started", reception_ns=node.start_ns,
              detail=f"joint states: {parsed.topic}; action: {parsed.trajectory_action}")
        ready = False
        while rclpy.ok() and not stopping and not (directory / ".recorder_stop").exists():
            rclpy.spin_once(node, timeout_sec=0.05)
            drain()
            if not ready and node.subscription.get_publisher_count() and node.feedback_subscription.get_publisher_count():
                ready = True
                event("recorder_ready", detail="both subscriptions matched publishers; fresh data not guaranteed")
                try:
                    (directory / ".recorder_ready").touch()
                except OSError as error:
                    verification_warning(f"readiness marker: {error}")
        if not rclpy.ok():
            reason = "ROS context stopped"
    except KeyboardInterrupt:
        reason = "interrupted"
    except Exception as error:
        failed = True
        reason = str(error)
        verification_warning(f"recorder failed: {error}")
        event("recorder_failure", detail=reason)
    finally:
        if node is not None:
            try:
                drain()
            except Exception as error:
                failed = True
                verification_warning(f"saving remaining samples: {error}")
            event("recorder_stopped", detail=f"{reason}; joint states: {joint_count}; action feedback: {feedback_count}")
            try:
                node.destroy_node()
            except Exception as error:
                verification_warning(f"recorder cleanup: {error}")
        for filename, (stream, writer) in streams.items():
            try:
                stream.close()
            except OSError as error:
                failed = True
                verification_warning(f"CSV close: {error}")
        try:
            rclpy.try_shutdown()
        except Exception as error:
            verification_warning(f"recorder ROS shutdown: {error}")
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
    if not joint_count:
        verification_warning("no joint-state messages received")
    if not feedback_count:
        verification_warning("no action feedback received; desired/actual/error CSVs contain no measurements")
    return 1 if failed or not joint_count or not feedback_count else 0


def print_recording(messages, start_number=1):
    # Support both live printing and printing buffered messages after capture.
    if start_number == 1:
        print(f"Joint order: {', '.join(JOINT_NAMES)}", flush=True)
    for number, (elapsed, wall_ns, message) in enumerate(messages, start=start_number):
        positions, velocities = joint_values(message)
        torques = [math.nan] * 6
        if len(set(message.name)) == len(message.name):
            indices = {name: index for index, name in enumerate(message.name)}
            for joint_index, name in enumerate(JOINT_NAMES):
                index = indices.get(name)
                if index is not None and index < len(message.effort):
                    value = message.effort[index]
                    if math.isfinite(value):
                        torques[joint_index] = value
        timestamp = datetime.fromtimestamp(wall_ns / 1e9).astimezone()
        stamp = message.header.stamp
        print(
            f"#{number:04d} | {timestamp.isoformat(timespec='microseconds')} | "
            f"elapsed {elapsed:.9f} s | ROS {stamp.sec}.{stamp.nanosec:09d} | "
            f"positions (rad): {positions} | velocities (rad/s): {velocities} | "
            f"torque from effort (Nm): {torques}",
            flush=True,
        )


def save_recording(output_folder, messages, duration, topic, reason):
    # keep samples with six finite positions even when velocities are unavailable
    samples = []
    missing_velocities = 0
    zero_stamps = 0
    for elapsed, wall_ns, message in messages:
        positions, velocities = joint_values(message)
        if not all(math.isfinite(value) for value in positions):
            continue
        if not all(math.isfinite(value) for value in velocities):
            missing_velocities += 1
        stamp = message.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            zero_stamps += 1
        wall_timestamp = datetime.fromtimestamp(wall_ns / 1e9).astimezone()
        samples.append([
            len(samples) + 1,
            wall_timestamp.isoformat(timespec="microseconds"),
            elapsed,
            stamp.sec,
            stamp.nanosec,
            *positions,
            *velocities,
        ])

    # save csv data with exact integer parts of the ros header timestamp
    columns = [
        "sample_number", "wall_timestamp", "elapsed_s",
        "ros_stamp_sec", "ros_stamp_nanosec",
    ]
    columns += [f"{name}_position_rad" for name in JOINT_NAMES]
    columns += [f"{name}_velocity_rad_s" for name in JOINT_NAMES]
    with (output_folder / "joint_data.csv").open(
        "w", newline="", encoding="utf-8"
    ) as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(columns)
        writer.writerows(samples)

    # calculate intervals from all received messages including invalid samples
    reception_times = [entry[0] for entry in messages]
    intervals_ms = [
        (current - previous) * 1000.0
        for previous, current in zip(reception_times, reception_times[1:])
    ]
    average_hz = len(messages) / duration if duration > 0.0 else 0.0
    interval_statistics = "unavailable (fewer than two messages)"
    if intervals_ms:
        interval_statistics = (
            f"min {min(intervals_ms):.6f}, max {max(intervals_ms):.6f}, "
            f"mean {statistics.mean(intervals_ms):.6f}, "
            f"jitter {statistics.pstdev(intervals_ms):.6f}"
        )

    # use consecutive one second windows and normalize the final partial window
    window_count = max(1, math.ceil(duration))
    window_counts = [0] * window_count
    for elapsed in reception_times:
        window_counts[min(int(elapsed), window_count - 1)] += 1
    window_durations = [min(1.0, duration - index) for index in range(window_count)]
    window_rates = [
        count / width if width > 0.0 else 0.0
        for count, width in zip(window_counts, window_durations)
    ]
    window_centers = [
        index + width / 2.0 for index, width in enumerate(window_durations)
    ]

    summary = [
        f"Topic: {topic} (sensor_msgs/msg/JointState)",
        f"Stopped: {reason}",
        f"Recording duration: {duration:.6f} s",
        f"Total messages received: {len(messages)}",
        f"Valid samples recorded: {len(samples)}",
        f"Rejected samples (missing/nonfinite positions or duplicate names): "
        f"{len(messages) - len(samples)}",
        f"Valid samples with unavailable velocities: {missing_velocities}",
        f"Valid samples with zero ROS header timestamp: {zero_stamps}",
        f"Average reception frequency: {average_hz:.6f} Hz (messages / duration)",
        f"Reception intervals (ms): {interval_statistics}",
    ]
    notes = [
        "Jitter is the population standard deviation of reception intervals.",
        "Valid samples require six finite positions; unavailable velocities are nan.",
        "ROS timestamp columns preserve the header; zero may be unset or sim time zero.",
        "Real mode: the inspected driver reads actual encoder position/velocity.",
        "Virtual mode: the inspected driver updates positions but leaves velocities zero.",
        "Published zeros are preserved; this recorder cannot determine robot mode.",
        "Timing uses local monotonic callback entry times, including executor delays.",
        "These are ROS reception rates, not fresh controller measurements or DRFL rates.",
        "Repeated feedback is counted; no samples are deduplicated or differentiated.",
        "Best effort QoS, depth 1000: transport loss or queue overflow is not measured.",
    ]
    if not messages:
        summary.append(
            "Error: no JointState messages received; check topic, publisher, "
            "ROS domain and QoS."
        )
    elif not samples:
        summary.append(
            "Error: no valid samples; expected finite positions named joint_1 through joint_6."
        )
    window_lines = [
        "", "Reception frequency in consecutive windows:",
        "start_s,end_s,messages,frequency_hz (final window may be partial)",
    ]
    for index, (count, width, rate) in enumerate(
        zip(window_counts, window_durations, window_rates)
    ):
        window_lines.append(f"{index:.6f},{index + width:.6f},{count},{rate:.6f}")
    (output_folder / "throughput_summary.txt").write_text(
        "\n".join(summary + notes + window_lines) + "\n", encoding="utf-8"
    )
    return samples, reception_times, intervals_ms, window_centers, window_rates, summary


def save_plots(output_folder, samples, reception_times, intervals_ms,
               window_centers, window_rates):
    # generate joint plots using a noninteractive canvas
    elapsed_times = [sample[2] for sample in samples]
    for measurement, offset, units in (
        ("positions", 5, "rad"), ("velocities", 11, "rad/s")
    ):
        figure = Figure(figsize=(10, 5))
        FigureCanvasAgg(figure)
        axes = figure.subplots()
        available = False
        for index, name in enumerate(JOINT_NAMES):
            values = [sample[offset + index] for sample in samples]
            available = available or any(math.isfinite(value) for value in values)
            axes.plot(elapsed_times, values, label=name, marker="." if len(samples) == 1 else None)
        if not available:
            axes.text(0.5, 0.5, "No available feedback", ha="center", transform=axes.transAxes)
        axes.set_title(f"Published joint {measurement}")
        axes.set_xlabel("Monotonic elapsed time (s)")
        axes.set_ylabel(f"Joint {measurement} ({units})")
        axes.legend()
        axes.grid(True)
        figure.tight_layout()
        figure.savefig(output_folder / f"joint_{measurement}.png")
        figure.clear()

    # generate reception interval and one second frequency plots
    for filename, times, values, title, ylabel in (
        ("sampling_intervals.png", reception_times[1:], intervals_ms,
         "Consecutive ROS message reception intervals", "Reception interval (ms)"),
        ("acquisition_frequency.png", window_centers, window_rates,
         "ROS reception frequency per 1 s window (last may be partial)", "Reception frequency (Hz)"),
    ):
        figure = Figure(figsize=(10, 5))
        FigureCanvasAgg(figure)
        axes = figure.subplots()
        if values:
            axes.plot(times, values, label=ylabel, marker=".")
            axes.legend()
        else:
            axes.text(0.5, 0.5, "Insufficient reception data", ha="center", transform=axes.transAxes)
        axes.set_title(title)
        axes.set_xlabel("Monotonic elapsed time (s)")
        axes.set_ylabel(ylabel)
        axes.grid(True)
        figure.tight_layout()
        figure.savefig(output_folder / filename)
        figure.clear()


def main(args=None):
    # parse command line arguments
    parser = argparse.ArgumentParser(description="Read-only M1013 ROS joint feedback recorder")
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--verbose", type=str.lower, choices=("true", "false"), default="false",
                        help="true: print every message live; false: print all messages after capture")
    parser.add_argument("--topic", default=DEFAULT_TOPIC, help="topic publishing sensor_msgs/msg/JointState")
    parser.add_argument("--verification-directory", metavar="EXPERIMENT",
                        help="record verification CSVs until stopped or Ctrl+C; no live plots")
    parser.add_argument("--trajectory-action", default=DEFAULT_TRAJECTORY_ACTION,
                        help="action endpoint for optional trajectory verification")
    parsed = parser.parse_args(args)
    if not math.isfinite(parsed.duration) or parsed.duration <= 0.0:
        parser.error("--duration must be positive and finite")
    if not parsed.topic.strip():
        parser.error("--topic must not be empty")
    if parsed.verification_directory:
        if Path(parsed.verification_directory).resolve().parent != VERIFICATION_DIRECTORY.resolve():
            parser.error(f"--verification-directory must be an experiment folder under {VERIFICATION_DIRECTORY}")
        return record_verification(parsed)

    output_folder = OUTPUT_DIRECTORY / datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
    node = None
    duration = 0.0
    reason = "duration reached"
    errors = []
    printed_count = 0
    try:
        output_folder.mkdir(parents=True, exist_ok=False)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = JointDataRecorder(parsed.topic, parsed.duration)
        node.start_ns = time.monotonic_ns()
        print(f"Recording started: {parsed.topic}", flush=True)

        # process feedback with a bounded monotonic deadline even without data
        while rclpy.ok():
            elapsed = (time.monotonic_ns() - node.start_ns) / 1e9
            remaining = parsed.duration - elapsed
            if remaining <= 0.0:
                break
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))

            # Print every new sample live, outside the subscription callback.
            if parsed.verbose == "true" and len(node.messages) > printed_count:
                print_recording(node.messages[printed_count:], printed_count + 1)
                printed_count = len(node.messages)
        if not rclpy.ok():
            reason = "ROS context stopped"
    except KeyboardInterrupt:
        reason = "interrupted by Ctrl+C"
    except Exception as error:
        reason = "acquisition error"
        errors.append(str(error))
    finally:
        # stop acquisition before saving and always release ros resources
        if node is not None and node.start_ns is not None:
            duration = min(parsed.duration, (time.monotonic_ns() - node.start_ns) / 1e9)
            print(f"Recording finished: {reason}", flush=True)
        try:
            if node is not None:
                node.destroy_node()
        except Exception as error:
            errors.append(f"ROS node cleanup failed: {error}")
        finally:
            try:
                rclpy.try_shutdown()
            except Exception as error:
                errors.append(f"ROS shutdown failed: {error}")

    # save every available sample after completion or interruption
    valid_count = 0
    if node is not None and node.start_ns is not None:
        if len(node.messages) > printed_count:
            print_recording(node.messages[printed_count:], printed_count + 1)
        try:
            samples, times, intervals, centers, rates, summary = save_recording(
                output_folder, node.messages, duration, parsed.topic, reason
            )
            valid_count = len(samples)
            print("\n".join(summary), flush=True)
            save_plots(output_folder, samples, times, intervals, centers, rates)
        except Exception as error:
            errors.append(f"Saving recording failed: {error}")
    for error in errors:
        print(f"Error: {error}", file=sys.stderr)
    if output_folder.is_dir():
        print(f"Output folder: {output_folder}", flush=True)
    return 1 if errors or valid_count == 0 else 0


if __name__ == "__main__":
    sys.exit(main())
