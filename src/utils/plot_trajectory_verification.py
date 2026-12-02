#!/usr/bin/env python3
"""Plot saved verification CSVs; optional Cartesian tracking queries MoveIt FK.

Tracking uses trajectory_time_s, copied from feedback.desired.time_from_start
into all three feedback CSVs, including actual and controller-reported error.
If that time is unavailable, tracking uses reception time. Trajectory
comparisons show only desired and actual feedback.
ROS comparisons and timing plots use local monotonic reception times, relative
to helix_start (or the first available recording event/sample). ROS header and
wall-clock epochs are never subtracted from monotonic time. No interpolation,
resampling, numerical differentiation, or missing-measurement estimates are used.
Cartesian tracking uses only paired helix feedback within reception boundaries.
Both flange positions come exclusively from MoveIt's /compute_fk responses;
actual XYZ is derived from reported actual joints, not independently measured.
MoveIt move_group must provide the FK service; no new robot execution is needed.
Joint plots remain available without ROS or MoveIt.
"""

import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np


COLORS = ("red", "blue", "green", "orange", "purple", "brown")
FILES = {
    "planned": "trajectory_planned.csv",  # Header/reference fallback only; never plotted.
    "desired": "trajectory_desired.csv",
    "actual": "trajectory_actual.csv",
    "error": "trajectory_error.csv",
    "ros": "ros_throughput.csv",
    "events": "execution_events.csv",
}
IDENTITY = (
    "sample_number", "goal_id", "ros_stamp_sec", "ros_stamp_nanosec",
    "wall_time_ns", "monotonic_ns",
)
QUANTITIES = (
    ("position_rad", "Position", "deg"),
    ("velocity_rad_s", "Velocity", "deg/s"),
    ("acceleration_rad_s2", "Acceleration", "deg/s²"),
)


def warn(message):
    print(f"Warning: {message}")


def read_csv(path):
    try:
        with path.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        if not rows:
            warn(f"{path.name}: no measurements")
        return rows
    except (OSError, csv.Error, UnicodeError) as error:
        warn(f"{path.name}: {error}")
        return []


def number(row, column):
    try:
        return float(row.get(column, "nan"))
    except (TypeError, ValueError):
        return math.nan


def nanoseconds(row):
    # parse as integers before subtraction, preserving nanosecond precision
    try:
        return int(row["monotonic_ns"])
    except (KeyError, TypeError, ValueError):
        return None


def reception_times(rows, reference):
    return np.array([
        (stamp - reference) / 1e9 if (stamp := nanoseconds(row)) is not None else math.nan
        for row in rows
    ])


def joint_values(rows, joints, quantity):
    return np.array([
        [math.degrees(number(row, f"{joint}_{quantity}")) for joint in joints]
        for row in rows
    ], dtype=float).reshape((-1, 6))


def identity(row):
    return tuple(row.get(column) for column in IDENTITY)


def pair_feedback(desired, actual):
    # sample identity includes the goal and all raw message/reception timestamps
    actual_by_sample = {identity(row): row for row in actual}
    pairs = [
        (row, actual_by_sample[identity(row)]) for row in desired
        if all(row.get(column) is not None for column in IDENTITY)
        and identity(row) in actual_by_sample
    ]
    if desired and actual and (len(pairs) != len(desired) or len(pairs) != len(actual)):
        warn("unpaired action rows are excluded from independently calculated errors")
    return pairs


def joint_layout(title, ylabel, xlabel="Trajectory time (s)"):
    figure = plt.figure(figsize=(16, 15))
    grid = figure.add_gridspec(4, 2)
    axes = [figure.add_subplot(grid[index // 2, index % 2]) for index in range(6)]
    axes.append(figure.add_subplot(grid[3, :]))
    figure.suptitle(title, fontsize=15)
    for index, axis in enumerate(axes):
        axis.set_title(f"Joint {index + 1}" if index < 6 else "All six joints")
        axis.set_xlabel(xlabel)
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.25)
    return figure, axes


def save_joint_figure(figure, axes, path, sources=None, source_legend=True):
    for axis in axes[:6]:
        handles, labels = axis.get_legend_handles_labels()
        if sources is not None:
            unique = dict(zip(labels, handles))
            handles, labels = list(unique.values()), list(unique)
        axis.legend(handles, labels, loc="best", fontsize=9)
    if sources is None:
        axes[6].legend(loc="upper left", bbox_to_anchor=(1.01, 1), ncol=2, fontsize=8)
    else:
        joint_handles = [
            Line2D([], [], color=color, linewidth=2.0, label=f"J{joint + 1} ({color.title()})")
            for joint, color in enumerate(COLORS)
        ]
        joint_legend = axes[6].legend(handles=joint_handles, title="Joint colors",
                                     loc="upper left", bbox_to_anchor=(1.01, 1), ncol=2, fontsize=9)
        if source_legend:
            axes[6].add_artist(joint_legend)
            source_handles = [
                Line2D([], [], color="black", linestyle=style, linewidth=2.0,
                       dash_capstyle="round", label=label)
                for label, style in sources
            ]
            axes[6].legend(handles=source_handles, title="Line styles",
                           loc="upper left", bbox_to_anchor=(1.01, 0.45), fontsize=9)
    figure.tight_layout(rect=(0, 0, 0.81, 0.965), h_pad=2.0, w_pad=2.0)
    figure.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(figure)


def joint_plot(directory, filename, title, ylabel, series, xlabel="Trajectory time (s)",
               zero_reference=False, source_legend=True):
    series = [
        (label, times, values, style) for label, times, values, style in series
        if len(times) and np.any(np.isfinite(values) & np.isfinite(times)[:, None])
    ]
    if not series:
        warn(f"skipped {filename}: required joint measurements/times unavailable")
        return
    sources = list(dict.fromkeys((label.split(" [", 1)[0], style)
                                for label, times, values, style in series))
    figure, axes = joint_layout(title, ylabel, xlabel)
    if zero_reference:
        for axis in axes:
            axis.axhline(0, color="0.4", linestyle="-", linewidth=1.0, zorder=1)
    for joint, color in enumerate(COLORS):
        available = False
        for label, times, values, style in series:
            if not np.any(np.isfinite(times) & np.isfinite(values[:, joint])):
                continue
            available = True
            options = dict(color=color, linestyle=style, linewidth=2.0,
                           zorder=2 if style == "-" else 3, dash_capstyle="round",
                           alpha=0.8 if style == "-" and len(sources) > 1 else 1.0,
                           marker="." if len(times) == 1 else None)
            axes[joint].plot(times, values[:, joint], label=label.split(" [", 1)[0], **options)
            axes[6].plot(times, values[:, joint], **options)
        if not available:
            axes[joint].plot([], [], color=color, label="No available measurements")
    save_joint_figure(figure, axes, directory / filename, sources=sources,
                      source_legend=source_legend)


def simple_plot(directory, filename, title, times, values, ylabel, label):
    if not len(values):
        warn(f"skipped {filename}: insufficient reception timestamps")
        return
    figure, axis = plt.subplots(figsize=(11, 4.5))
    axis.plot(times, values, color="blue", marker=".", linewidth=1.1, label=label)
    axis.set(title=title, xlabel="Time from shared monotonic reference (s)", ylabel=ylabel)
    axis.grid(True, alpha=0.25)
    axis.legend()
    figure.tight_layout()
    figure.savefig(directory / filename, dpi=300, bbox_inches="tight")
    plt.close(figure)


def event_time(events, name):
    return next((nanoseconds(row) for row in events
                 if row.get("event") == name and nanoseconds(row) is not None), None)


def event_metrics(events, emit):
    for phase in ("positioning", "helix"):
        start, end = event_time(events, f"{phase}_start"), event_time(events, f"{phase}_end")
        if start is not None and end is not None and end >= start:
            emit("execution_events", "", "", phase, "actual_execution_duration", (end - start) / 1e9, "s",
                 "Observed call boundaries; includes waits, discovery/result handling; not physical motion timing")
    # status reception intervals are also observations, not physical start/stop times
    starts = {}
    for row in sorted((row for row in events if nanoseconds(row) is not None), key=nanoseconds):
        if row.get("event") != "action_status":
            continue
        goal = row.get("goal_id", "")
        if row.get("controller_status") == "2":
            starts.setdefault(goal, nanoseconds(row))
        elif row.get("controller_status") in ("4", "5", "6") and goal in starts:
            emit("action_status", goal, "", "execution", "observed_execution_duration",
                 (nanoseconds(row) - starts.pop(goal)) / 1e9, "s", "EXECUTING to terminal status reception")


def timing_data(rows, events, reference, source, emit):
    stamps = [stamp for row in rows if (stamp := nanoseconds(row)) is not None]
    if not stamps:
        return [], [], [], []
    times = [(stamp - reference) / 1e9 for stamp in stamps]
    intervals = np.array([(current - previous) / 1e6
                          for previous, current in zip(stamps, stamps[1:])])
    emit(source, "", "", "reception", "message_count", len(stamps), "count", "Includes repeated measurements")
    for name, function in (("min", np.min), ("max", np.max), ("mean", np.mean),
                           ("std", np.std), ("median", np.median)):
        if len(intervals):
            emit(source, "", "", "reception", f"interval_{name}", float(function(intervals)), "ms", "Callback entry timing")
    start, end = event_time(events, "recorder_started"), event_time(events, "recorder_stopped")
    if start is None:
        start = stamps[0]
    if end is None:
        end = stamps[-1]
    duration = (end - start) / 1e9
    emit(source, "", "", "reception", "observation_duration", duration, "s", "Recording events, or first/last reception if absent")
    if len(stamps) > 1 and stamps[-1] > stamps[0]:
        emit(source, "", "", "reception", "mean_interval_frequency",
             (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0]), "Hz", "Inverse mean reception interval")
    if duration <= 0:
        return times[1:], intervals, [], []
    emit(source, "", "", "reception", "sampling_frequency", len(stamps) / duration, "Hz", "Messages / observed recording duration")
    edges = np.append(np.arange(0.0, duration, 1.0), duration)
    counts, _ = np.histogram([(stamp - start) / 1e9 for stamp in stamps], bins=edges)
    widths = np.diff(edges)
    centers = (edges[:-1] + widths / 2) + (start - reference) / 1e9
    return times[1:], intervals, centers, counts / widths


def timeline(directory, events, reference):
    rows = sorted((row for row in events if nanoseconds(row) is not None), key=nanoseconds)
    if not rows:
        warn("skipped 14_execution_timeline.png: no execution events")
        return
    groups = ("Recording", "Positioning", "Helix", "Outcome / action status")
    colors = ("blue", "orange", "green", "purple")
    status_names = {"0": "UNKNOWN", "1": "ACCEPTED", "2": "EXECUTING", "3": "CANCELING",
                    "4": "SUCCEEDED", "5": "CANCELED", "6": "ABORTED"}
    figure, axis = plt.subplots(figsize=(13, max(5, 0.32 * (len(rows) + 3))))
    labels = []
    for phase, lane in (("recorder", 0), ("positioning", 1), ("helix", 2)):
        start_name = "recorder_started" if phase == "recorder" else f"{phase}_start"
        end_name = "recorder_stopped" if phase == "recorder" else f"{phase}_end"
        start, end = event_time(events, start_name), event_time(events, end_name)
        if start is not None and end is not None:
            axis.plot([(start - reference) / 1e9, (end - reference) / 1e9], [len(labels)] * 2,
                      color=colors[lane], linewidth=5, alpha=0.3)
            labels.append(f"{groups[lane]} observed interval")
    for row in rows:
        name = row.get("event") or ""
        group = 0 if "recorder" in name or name == "experiment_created" else (
            1 if name.startswith("positioning") else 2 if name.startswith("helix") else 3
        )
        label = name
        if row.get("controller_status"):
            label += f" ({status_names.get(row['controller_status'], row['controller_status'])})"
        if row.get("goal_id"):
            label += f" [{row['goal_id'][:8]}]"
        axis.scatter((nanoseconds(row) - reference) / 1e9, len(labels), color=colors[group], s=25)
        labels.append(label)
    axis.set(yticks=range(len(labels)), yticklabels=labels,
             xlabel="Time from shared monotonic reference (s)", title="Observed execution and recording timeline")
    axis.invert_yaxis()
    axis.grid(True, axis="x", alpha=0.25)
    axis.legend(handles=[Patch(color=color, label=label) for color, label in zip(colors, groups)],
                loc="upper left", bbox_to_anchor=(1.01, 1))
    figure.tight_layout()
    figure.savefig(directory / "14_execution_timeline.png", dpi=300, bbox_inches="tight")
    plt.close(figure)


def error_statistics(values):
    finite = values[np.isfinite(values)]
    if not len(finite):
        return {}
    return {
        "sample_count": len(finite), "mae": float(np.mean(np.abs(finite))),
        "rmse": float(np.sqrt(np.mean(finite ** 2))), "max_abs": float(np.max(np.abs(finite))),
        "mean_signed": float(np.mean(finite)), "std": float(np.std(finite)),
        "final": float(values[-1]) if np.isfinite(values[-1]) else math.nan,
    }


def performance_plots(directory, errors):
    available = [(goal, values) for goal, times, values in errors if np.any(np.isfinite(values))]
    for filename, title, metric in (
        ("15_position_rmse.png", "Position tracking RMSE", "rmse"),
        ("16_position_mae.png", "Position tracking MAE", "mae"),
        ("17_max_position_error.png", "Maximum absolute position tracking error", "max_abs"),
    ):
        if not available:
            warn(f"skipped {filename}: no paired position measurements")
            continue
        figure, axis = plt.subplots(figsize=(11, 5))
        width = 0.8 / len(available)
        for group, (goal, values) in enumerate(available):
            statistics = [error_statistics(values[:, joint]).get(metric, math.nan) for joint in range(6)]
            axis.bar(np.arange(6) - 0.4 + width / 2 + group * width, statistics, width,
                     color=COLORS, alpha=max(0.35, 1 - 0.15 * group),
                     hatch=("", "//", "xx", "..")[group % 4])
        handles = [Patch(color=color, label=f"Joint {index + 1}") for index, color in enumerate(COLORS)]
        if len(available) > 1:
            handles += [Patch(facecolor="white", edgecolor="black", hatch=("", "//", "xx", "..")[group % 4],
                              label=f"Goal {goal[:8]}") for group, (goal, values) in enumerate(available)]
        axis.set(xticks=range(6), xticklabels=[f"J{index + 1}" for index in range(6)],
                 xlabel="Joint", ylabel="Position error (deg)", title=f"{title}: desired − actual")
        axis.grid(True, axis="y", alpha=0.25)
        axis.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=9)
        figure.tight_layout()
        figure.savefig(directory / filename, dpi=300, bbox_inches="tight")
        plt.close(figure)
    if not available:
        warn("skipped 18_joint_error_distribution.png: no paired position measurements")
        return
    figure, axes = joint_layout("Position error distributions: desired − actual", "Sample count", "Position error (deg)")
    for joint, color in enumerate(COLORS):
        plotted = False
        for goal, values in available:
            finite = values[:, joint][np.isfinite(values[:, joint])]
            if len(finite):
                plotted = True
                suffix = f" [{goal[:8]}]" if len(available) > 1 else ""
                axes[joint].hist(finite, bins=40, histtype="step", color=color, label=f"J{joint + 1} error{suffix}")
                axes[6].hist(finite, bins=40, histtype="step", color=color, label=f"J{joint + 1} error{suffix}")
        if not plotted:
            axes[joint].plot([], [], color=color, label="No available measurements")
    save_joint_figure(figure, axes, directory / "18_joint_error_distribution.png")


class MoveItFKClient:
    """One temporary node/client, reused for bounded asynchronous FK requests."""

    def __init__(self, frame, link, service):
        self.frame, self.link, self.service = frame, link, service
        self.context = self.node = self.executor = None

    def __enter__(self):
        import rclpy
        from moveit_msgs.srv import GetPositionFK
        from moveit_msgs.msg import MoveItErrorCodes
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor

        self.request_type = GetPositionFK.Request
        self.success = MoveItErrorCodes.SUCCESS
        self.context = Context()
        try:
            rclpy.init(args=[], context=self.context)
            self.node = rclpy.create_node("m1013_verification_fk", context=self.context,
                                         enable_rosout=False, start_parameter_services=False)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self.client = self.node.create_client(GetPositionFK, self.service)
            if not self.client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f"MoveIt FK service {self.service} unavailable; move_group must provide it")
        except BaseException:
            self.__exit__(None, None, None)
            raise
        return self

    def __exit__(self, *unused):
        try:
            if self.executor is not None:
                self.executor.shutdown(timeout_sec=1.0)
        finally:
            try:
                if self.node is not None:
                    self.node.destroy_node()
            finally:
                if self.context is not None:
                    self.context.try_shutdown()

    def position_mm(self, joint_names, q):
        request = self.request_type()
        request.header.frame_id = self.frame
        request.fk_link_names = [self.link]
        request.robot_state.joint_state.name = joint_names
        request.robot_state.joint_state.position = q
        request.robot_state.is_diff = False
        future = self.client.call_async(request)
        try:
            self.executor.spin_until_future_complete(future, timeout_sec=2.0)
            if future.cancelled() or not future.done():
                future.cancel()
                raise RuntimeError(f"MoveIt FK service {self.service}: no completed response within 2 s")
            response = future.result()
        finally:
            self.client.remove_pending_request(future)
        if response is None:
            raise RuntimeError("MoveIt FK returned no response")
        if response.error_code.val != self.success:
            raise ValueError(f"MoveIt FK error code {response.error_code.val}")
        if list(response.fk_link_names) != [self.link] or len(response.pose_stamped) != 1:
            raise ValueError(f"MoveIt FK did not return the requested link {self.link}")
        pose = response.pose_stamped[0]
        if pose.header.frame_id != self.frame:
            raise ValueError(f"MoveIt FK returned frame {pose.header.frame_id!r}, expected {self.frame!r}")
        position = pose.pose.position
        xyz_m = np.array([position.x, position.y, position.z], dtype=float)
        xyz_mm = xyz_m * 1000.0
        if not np.all(np.isfinite(xyz_m)) or not np.all(np.isfinite(xyz_mm)):
            raise ValueError("MoveIt FK returned nonfinite XYZ")
        return xyz_mm


def cartesian_comparison(directory, filename, title, times, desired, actual, quantity, unit,
                         xlabel="Trajectory time (s)"):
    figure, axes = plt.subplots(3, 1, figsize=(11, 10), sharex=True)
    try:
        figure.suptitle(title)
        for index, (axis, color, name) in enumerate(zip(axes, COLORS[:3], "XYZ")):
            axis.plot(times, desired[:, index], color=color, linestyle=":", label="Desired", zorder=3)
            axis.plot(times, actual[:, index], color=color, linestyle="-", label="Actual")
            axis.set(title=f"{name} {quantity.lower()}", ylabel=f"{quantity} ({unit})")
            axis.grid(True, alpha=0.25)
            axis.legend()
        axes[-1].set_xlabel(xlabel)
        figure.tight_layout()
        figure.savefig(directory / filename, dpi=300, bbox_inches="tight")
    finally:
        plt.close(figure)


def cartesian_plots(directory, plots, events, pairs, joints, emit,
                    fk_frame=None, fk_link=None, fk_service="/compute_fk"):
    start, end = event_time(events, "helix_start"), event_time(events, "helix_end")
    if start is None:
        warn("Cartesian plots skipped: no helix_start")
        return
    boundaries = [nanoseconds(row) for row in events
                  if row.get("event") in ("execution_failure", "execution_interrupted", "execution_success",
                                           "recorder_stop_requested", "recorder_failure", "recorder_stopped", "recorder_exited")
                  and nanoseconds(row) is not None and nanoseconds(row) >= start]
    if end is not None and end >= start:
        end = min([end, *boundaries])
    else:
        end = min(boundaries, default=None)
        warn("Cartesian helix_end missing/invalid: using the earliest recorded failure/stop/outcome boundary")
    if end is None or end < start:
        warn("Cartesian plots skipped: no valid helix end/stop boundary")
        return

    # pair_feedback already guarantees common message identity, goal and timestamps.
    selected = [(desired, actual) for desired, actual in pairs
                if (stamp := nanoseconds(desired)) is not None and start <= stamp <= end
                and desired.get("goal_id")]
    if not selected:
        warn("Cartesian plots skipped: no paired joint feedback within the helix boundaries")
        return
    # A positioning goal may still publish after helix_start; exclude known earlier goals.
    earlier_goals = {row.get("goal_id") for row in events
                     if (stamp := nanoseconds(row)) is not None and stamp < start and row.get("goal_id")}
    earlier_goals.update(desired.get("goal_id") for desired, actual in pairs
                         if (stamp := nanoseconds(desired)) is not None and stamp < start)
    goals = {desired["goal_id"] for desired, actual in selected} - earlier_goals
    boundary_goals = {row["goal_id"] for row in events
                      if row.get("event") in ("helix_start", "helix_end") and row.get("goal_id")}
    if boundary_goals:
        goals &= boundary_goals
    if len(goals) != 1:
        warn("Cartesian plots skipped: cannot identify one unambiguous helix feedback goal")
        return
    goal = next(iter(goals))
    selected = sorted(((desired, actual) for desired, actual in selected if desired["goal_id"] == goal),
                      key=lambda pair: nanoseconds(pair[0]))
    if len(set(joints)) != 6:
        warn("Cartesian plots skipped: six distinct joint names are required")
        return

    # Use the shared frame configuration, never inferred/hard-coded robot link names.
    # Explicit overrides support MoveIt configurations with different frame/link names.
    if fk_frame is None or fk_link is None:
        try:
            import yaml

            config_path = Path(__file__).resolve().parents[1] / "config.yaml"
            with config_path.open(encoding="utf-8") as stream:
                frames = yaml.safe_load(stream)["frames"]
            fk_frame = frames.get("base") if fk_frame is None else fk_frame
            fk_link = frames.get("end_effector") if fk_link is None else fk_link
        except Exception as error:
            warn(f"Cartesian plots skipped: cannot read configured frames ({error}); specify --fk-frame and --fk-link")
            return
    if not all(isinstance(value, str) and value.strip() for value in (fk_frame, fk_link, fk_service)):
        warn("Cartesian plots skipped: valid --fk-frame, --fk-link and --fk-service are required")
        return

    rows, desired_xyz, actual_xyz, trajectory_times = [], [], [], []
    skipped = 0
    print(f"{fk_service}, frame={fk_frame}, flange={fk_link}; {len(selected)} paired helix samples")
    with MoveItFKClient(fk_frame, fk_link, fk_service) as fk:
        for desired_row, actual_row in selected:
            q_desired = [number(desired_row, f"{joint}_position_rad") for joint in joints]
            q_actual = [number(actual_row, f"{joint}_position_rad") for joint in joints]
            if not np.all(np.isfinite(q_desired + q_actual)):
                skipped += 1
                continue
            try:
                desired_mm = fk.position_mm(joints, q_desired)
                actual_mm = fk.position_mm(joints, q_actual)
                error_mm = desired_mm - actual_mm
                if not np.all(np.isfinite(error_mm)) or not math.isfinite(float(np.linalg.norm(error_mm))):
                    raise ValueError("nonfinite Cartesian tracking error")
            except ValueError as error:
                if not skipped:
                    warn(f"Cartesian FK sample rejected: {error}")
                skipped += 1
                continue
            desired_time = number(desired_row, "trajectory_time_s")
            actual_time = number(actual_row, "trajectory_time_s")
            paired_time = desired_time if (math.isfinite(desired_time) and desired_time >= 0
                                          and math.isfinite(actual_time) and actual_time >= 0
                                          and math.isclose(desired_time, actual_time, rel_tol=0, abs_tol=1e-9)) else math.nan
            rows.append(desired_row)
            desired_xyz.append(desired_mm)
            actual_xyz.append(actual_mm)
            trajectory_times.append(paired_time)
    if skipped:
        warn(f"Cartesian tracking excluded {skipped} samples with invalid joints or FK responses")
    if not rows:
        warn("Cartesian plots skipped: no valid paired MoveIt FK results")
        return
    desired, actual = np.array(desired_xyz), np.array(actual_xyz)
    errors = desired - actual
    norm = np.linalg.norm(errors, axis=1)
    trajectory_times = np.array(trajectory_times)
    finite_times = trajectory_times[np.isfinite(trajectory_times)]
    if len(finite_times) > 1 and np.ptp(finite_times) == 0:
        warn("Cartesian trajectory time is constant: using reception time from helix_start")
        trajectory_times[:] = math.nan
    valid_times = np.isfinite(trajectory_times)
    times = np.where(valid_times, trajectory_times, reception_times(rows, start))
    xlabel = ("Trajectory time (s)" if np.all(valid_times) else
              "Trajectory time (s; reception fallback from helix_start)" if np.any(valid_times) else
              "Time from helix_start (s)")

    with (directory / "cartesian_fk_tracking.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "sample_number", "goal_id", "trajectory_time_s", "monotonic_ns",
            "desired_x_mm", "desired_y_mm", "desired_z_mm",
            "actual_x_mm", "actual_y_mm", "actual_z_mm",
            "error_x_mm", "error_y_mm", "error_z_mm", "error_norm_mm",
        ])
        for index, row in enumerate(rows):
            writer.writerow([row["sample_number"], goal,
                             trajectory_times[index] if valid_times[index] else "", row["monotonic_ns"],
                             *desired[index], *actual[index], *errors[index], norm[index]])

    source = "cartesian_moveit_fk_desired_minus_actual"
    label = f"flange {fk_link} in {fk_frame}: desired vs actual joint feedback"
    note = (f"{label}; helix only; {len(rows)} paired samples; actual XYZ is FK-derived from reported actual joints, "
            "not independently measured Cartesian position")
    for index, name in enumerate("XYZ"):
        values = errors[:, index]
        for metric, value in (("rmse", np.sqrt(np.mean(values ** 2))), ("mae", np.mean(np.abs(values))),
                              ("max_abs", np.max(np.abs(values)))):
            emit(source, goal, name, "position", metric, float(value), "mm", note)
    for metric, value in (("mean", np.mean(norm)), ("max", np.max(norm)), ("rmse", np.sqrt(np.mean(norm ** 2)))):
        emit(source, goal, "XYZ", "position_error_norm", metric, float(value), "mm", note)

    print(f"Cartesian comparison: {label}; {len(rows)} matched helix samples")
    print("Actual Cartesian positions are FK-derived from reported actual joints, not independently measured.")
    cartesian_comparison(plots, "19_cartesian_position_comparison.png", label,
                         times, desired, actual, "Position", "mm", xlabel)
    figure, axis = plt.subplots(figsize=(11, 5))
    try:
        for index, (name, color) in enumerate(zip("XYZ", COLORS[:3])):
            axis.plot(times, errors[:, index], color=color, label=f"{name}: Desired − Actual")
        axis.axhline(0, color="0.4", linewidth=1, label="Zero error")
        axis.set(title=f"Cartesian position error\n{label}", xlabel=xlabel, ylabel="Position error (mm)")
        axis.grid(True, alpha=0.25)
        axis.legend()
        figure.tight_layout()
        figure.savefig(plots / "20_cartesian_position_error.png", dpi=300, bbox_inches="tight")
    finally:
        plt.close(figure)
    figure = plt.figure(figsize=(10, 9))
    try:
        axis = figure.add_subplot(111, projection="3d")
        # Desired trajectory: thick blue background line
        axis.plot(
            *desired.T,
            color="blue",
            linestyle="-",
            linewidth=4.0,
            alpha=0.65,
            label="Desired",
            zorder=2,
        )

        # Actual trajectory: thinner red line with visible markers
        axis.plot(
            *actual.T,
            color="red",
            linestyle="-",
            linewidth=2.0,
            alpha=1.0,
            marker="o",
            markevery=max(1, len(actual) // 35),
            markersize=3.0,
            label="Actual",
            zorder=3,
        )
        combined = np.vstack((desired, actual))
        center = (np.min(combined, axis=0) + np.max(combined, axis=0)) / 2
        radius = max(float(np.max(np.ptp(combined, axis=0))) * 0.525, 1e-3)
        for index, set_limit in enumerate((axis.set_xlim, axis.set_ylim, axis.set_zlim)):
            set_limit(center[index] - radius, center[index] + radius)
        axis.set_box_aspect((1, 1, 1))
        axis.set(title=f"Cartesian 3D trajectory\n{label}", xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)")
        axis.grid(True)
        axis.legend()
        figure.tight_layout()
        figure.savefig(plots / "21_cartesian_3d_comparison.png", dpi=300, bbox_inches="tight")
    finally:
        plt.close(figure)
    figure, axis = plt.subplots(figsize=(11, 5))
    try:
        axis.plot(times, norm, color="purple", label="Euclidean XYZ error")
        axis.set(title=f"Cartesian position error magnitude\n{label}", xlabel=xlabel,
                 ylabel="Position error magnitude (mm)")
        axis.grid(True, alpha=0.25)
        axis.legend()
        figure.tight_layout()
        figure.savefig(plots / "23_cartesian_position_error_norm.png", dpi=300, bbox_inches="tight")
    finally:
        plt.close(figure)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment_directory", type=Path)
    parser.add_argument("--fk-frame", help="MoveIt FK output frame (default: config.yaml frames.base)")
    parser.add_argument("--fk-link", help="MoveIt flange link (default: config.yaml frames.end_effector)")
    parser.add_argument("--fk-service", default="/compute_fk", help="MoveIt GetPositionFK service")
    parsed = parser.parse_args(args)
    directory = parsed.experiment_directory.resolve()
    if not directory.is_dir():
        parser.error(f"experiment directory does not exist: {directory}")
    plots = directory / "plots"
    plots.mkdir(exist_ok=True)
    plt.rcParams.update({"font.size": 10, "axes.titlesize": 11, "axes.labelsize": 10,
                         "legend.fontsize": 9, "xtick.labelsize": 9, "ytick.labelsize": 9})
    data = {name: read_csv(directory / filename) for name, filename in FILES.items()}
    joints = next((
        [column.removesuffix("_position_rad") for column in rows[0]
         if isinstance(column, str) and column.endswith("_position_rad")]
        for name, rows in data.items() if name != "events" and rows
    ), [f"joint_{index + 1}" for index in range(6)])
    if len(joints) != 6:
        parser.error("CSV joint headers must identify six joints")
    events = data["events"]
    reference = event_time(events, "helix_start")
    if reference is None:
        reference = event_time(events, "recorder_started")
    if reference is None:
        reference = min((stamp for rows in data.values() for row in rows
                         if (stamp := nanoseconds(row)) is not None), default=0)
    print("Joint columns:", ", ".join(joints))
    print("Timing reference: monotonic_ns =", reference)
    print("Tracking uses desired.time_from_start; ROS comparisons use reception time. No interpolation is applied.")

    # retain all rows of goals observed within the helix call, including late feedback
    start, end = event_time(events, "helix_start"), event_time(events, "helix_end")
    all_feedback = max((data["desired"], data["actual"], data["error"]), key=len)
    action_rows = all_feedback
    if start is not None:
        goals = {row.get("goal_id", "") for row in action_rows
                 if (stamp := nanoseconds(row)) is not None and stamp >= start
                 and (end is None or stamp <= end)}
        if not goals and action_rows:
            warn("no feedback reception falls within the helix call; plotting available goals without assigning ownership")
            goals = {row.get("goal_id", "") for row in action_rows}
        for source in ("desired", "actual", "error"):
            data[source] = [row for row in data[source] if row.get("goal_id", "") in goals]
    else:
        goals = {row.get("goal_id", "") for row in action_rows}
    if len(goals) > 1:
        warn("multiple action goals observed; curves and metrics are separated by goal; ownership is not inferred")
    pairs = pair_feedback(data["desired"], data["actual"])
    metric_rows = []

    def emit(source, goal, joint, quantity, metric, value, unit, note=""):
        metric_rows.append([source, goal, joint, quantity, metric, value, unit, note])

    def trajectory_times(rows):
        return np.array([number(row, "trajectory_time_s") for row in rows])

    reception_tracking = False
    for source in ("desired", "actual", "error"):
        for goal in goals:
            rows = [row for row in data[source] if row.get("goal_id", "") == goal]
            if rows:
                times = trajectory_times(rows)
                finite = times[np.isfinite(times)]
                if not len(finite) or (len(finite) > 1 and np.ptp(finite) == 0):
                    reception_tracking = True
    if reception_tracking:
        warn("trajectory time unavailable or constant: tracking uses reception time")

    def feedback_times(rows):
        return reception_times(rows, reference) if reception_tracking else trajectory_times(rows)

    def curves(source, quantity, label, style, reception=False):
        result = []
        for goal in sorted(goals):
            rows = [row for row in data[source] if row.get("goal_id", "") == goal]
            if not rows:
                continue
            times = reception_times(rows, reference) if reception else feedback_times(rows)
            suffix = f" [{goal[:8]}]" if len(goals) > 1 else ""
            result.append((label + suffix, times, joint_values(rows, joints, quantity), style))
        return result

    position_errors = []
    for index, (quantity, title, unit) in enumerate(QUANTITIES):
        comparison = curves("desired", quantity, "Desired", ":") + curves("actual", quantity, "Actual", "-")
        xlabel = "Time from shared monotonic reference (s)" if reception_tracking else "Trajectory time (s)"
        joint_plot(plots, f"{1 + 2 * index:02d}_joint_{title.lower()}_comparison.png",
                   f"Joint {title.lower()} comparison", f"{title} ({unit})", comparison, xlabel)
        error_curves = []
        for goal in sorted(goals):
            selected = [(desired, actual) for desired, actual in pairs if desired.get("goal_id", "") == goal]
            if not selected:
                continue
            desired_rows, actual_rows = map(list, zip(*selected))
            times = feedback_times(desired_rows)
            values = joint_values(desired_rows, joints, quantity) - joint_values(actual_rows, joints, quantity)
            suffix = f" [{goal[:8]}]" if len(goals) > 1 else ""
            error_curves.append(("Desired − Actual" + suffix, times, values, "-"))
            if index == 0:
                position_errors.append((goal, times, values))
            for joint, name in enumerate(joints):
                for metric, value in error_statistics(values[:, joint]).items():
                    emit("desired_minus_actual", goal, name, title.lower(), metric, value,
                         "count" if metric == "sample_count" else unit,
                         "Last paired reception defines final; NaN if that row lacks this value")
        joint_plot(plots, f"{2 + 2 * index:02d}_joint_{title.lower()}_error.png",
                   f"Joint {title.lower()} tracking error: desired − actual", f"{title} error ({unit})",
                   error_curves, xlabel, zero_reference=True, source_legend=False)
        for goal in sorted(goals):
            rows = [row for row in data["error"] if row.get("goal_id", "") == goal]
            values = joint_values(rows, joints, quantity)
            for joint, name in enumerate(joints):
                for metric, value in error_statistics(values[:, joint]).items():
                    emit("controller_reported", goal, name, title.lower(), metric, value,
                         "count" if metric == "sample_count" else unit, "Raw feedback.error; not independently computed")
        if index < 2:
            ros = joint_values(data["ros"], joints, quantity)
            actual = curves("actual", quantity, "Controller Actual", "-", reception=True)
            series = [("/joint_states", reception_times(data["ros"], reference), ros, "-.")] + actual
            if not np.any(np.isfinite(ros)) or not any(np.any(np.isfinite(values)) for label, times, values, style in actual):
                series = []
            joint_plot(plots, f"{7 + index:02d}_ros_{title.lower()}_comparison.png",
                       f"ROS and controller actual joint {title.lower()} (reception alignment)", f"{title} ({unit})",
                       series, "Time from shared monotonic reference (s)")
        if index == 0:
            reported = curves("error", quantity, "Controller reported", "--")
            available = all(any(np.any(np.isfinite(values)) for label, times, values, style in group)
                            for group in (error_curves, reported))
            joint_plot(plots, "09_controller_error_comparison.png",
                       "Position error: controller reported and independently calculated", "Position error (deg)",
                       error_curves + reported if available else [], xlabel)

    # use an unfiltered feedback file for recorder throughput, including all goals
    for source, rows, first, label in (
        ("joint_states", data["ros"], 10, "/joint_states"),
        ("action_feedback", all_feedback, 12, "Action feedback"),
    ):
        interval_times, intervals, centers, rates = timing_data(rows, events, reference, source, emit)
        interval_name = "10_ros_sampling_intervals.png" if first == 10 else "12_action_feedback_intervals.png"
        frequency_name = "11_ros_throughput.png" if first == 10 else "13_action_feedback_frequency.png"
        simple_plot(plots, interval_name, f"{label} reception intervals", interval_times, intervals,
                    "Reception interval (ms)", label)
        simple_plot(plots, frequency_name, f"{label} messages per second (1 s windows; last partial normalized)",
                    centers, rates, "Reception frequency (Hz)", label)
    timeline(plots, events, reference)
    performance_plots(plots, position_errors)
    event_metrics(events, emit)
    try:
        cartesian_plots(directory, plots, events, pairs, joints, emit,
                        parsed.fk_frame, parsed.fk_link, parsed.fk_service)
    except Exception as error:
        warn(f"Cartesian plotting unavailable: {error}; retaining existing joint plots and metrics")
    with (directory / "metrics_summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["source", "goal_id", "joint", "quantity", "metric", "value", "unit", "note"])
        writer.writerows(metric_rows)
    print(f"Saved supported plots to {plots} and metrics to {directory / 'metrics_summary.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
