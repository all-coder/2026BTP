#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
import argparse
import numpy as np
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from my_doosanscripts.Forward_Kinematics import FK

JOINT_NAMES = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']


def joint_order(names, n_pos):
    if all(j in names for j in JOINT_NAMES):
        return [names.index(j) for j in JOINT_NAMES]
    if n_pos >= 6:
        return [0, 1, 2, 3, 4, 5]
    return None


def T_to_Euler323(R):
    b = np.arccos(np.clip(R[1, 1], -1.0, 1.0))
    if abs(np.sin(b)) > 1e-6:
        a = np.arctan2(R[0, 1], -R[2, 1])
        c = np.arctan2(R[1, 0],  R[1, 2])
    else:
        a = np.arctan2(-R[0, 2], R[0, 0]) if b > 0 else np.arctan2(R[0, 2], -R[0, 0])
        c = 0.0
    return np.degrees([a, b, c])


class RTMonitorAndPlot(Node):
    def __init__(self, topic: str, duration: float):
        super().__init__('m1013_rt_monitor_plot')

        self.target_duration = duration

        # State Variables
        self.q = np.zeros(6, dtype=float)
        self.qd = np.zeros(6, dtype=float)
        self.state_received = False
        self.report_count = 0

        # History buffers for plotting
        self.history_t = []
        self.history_q = []
        self.history_qd = []
        self.history_tcp = []

        self._start_time = None
        self._prev_q = None
        self._prev_t = None
        self.count = 0
        self.max_gap = 0.0
        self._last_rx = None
        self._last_report = None
        self._warned_order = False

        # Subscriptions (report is now called directly inside _on_msg so Sample 100/1000 is never skipped)
        self.create_subscription(JointState, topic, self._on_msg, 100)

        if self.target_duration > 0:
            self.get_logger().info(
                f"Monitor active on {topic}. Will run for {duration} seconds ({int(round(duration * 100))} samples)..."
            )
        else:
            self.get_logger().info(f"Monitor active on {topic}. Press Ctrl+C to stop and plot.")

    def _auto_stop(self):
        self.get_logger().info(f"Target duration of {self.target_duration}s reached. Generating plots...")
        self.plot_results()
        rclpy.shutdown()

    def _on_msg(self, msg):
        now = time.monotonic()
        if self._start_time is None:
            # Offset by one 100Hz period (0.01s) so Sample 1 = 0.010s and Sample 100 = 1.000s (Sample 1000 = 10.000s)
            self._start_time = now - 0.01
            self._last_report = now - 0.01

        if self._last_rx is not None:
            self.max_gap = max(self.max_gap, now - self._last_rx)
        self._last_rx = now
        self.count += 1

        order = joint_order(list(msg.name), len(msg.position))
        if order is None:
            if not self._warned_order:
                self.get_logger().error(f"Cannot find 6 joints in message names: {list(msg.name)}")
                self._warned_order = True
            return

        q_new = np.array([msg.position[i] for i in order], float)

        vel = None
        if len(msg.velocity) >= max(order) + 1:
            v = np.array([msg.velocity[i] for i in order], float)
            if np.any(v != 0.0):
                vel = v

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.current_stamp_sec = stamp if stamp > 0 else now
        t = self.current_stamp_sec

        if self._prev_t is not None and t > self._prev_t + 10.0:
            t = now

        if vel is None and self._prev_q is not None and t > self._prev_t:
            dt = t - self._prev_t
            if 1e-6 < dt < 1.0:
                vel = (q_new - self._prev_q) / dt

        if vel is not None:
            self.qd = vel

        # Log history for plotting (relative time from start)
        t_rel = now - self._start_time
        self.history_t.append(t_rel)
        self.history_q.append(q_new.copy())
        self.history_qd.append(self.qd.copy())
        
        _, pos_m, _ = FK(q_new)
        self.history_tcp.append(pos_m * 1000.0)

        self._prev_q, self._prev_t = q_new, t
        self.q = q_new
        self.state_received = True

        # Print BEFORE checking _auto_stop so the final sample is always printed
        self.report()

        if self.target_duration > 0 and len(self.history_t) >= int(round(self.target_duration * 100)):
            self._auto_stop()

    def report(self):
        if not self.state_received:
            return
        
        self.report_count += 1

        now = time.monotonic()
        dt = now - self._last_report
        rate = self.count / dt if dt > 0 else 0.0
        self.count, self.max_gap, self._last_report = 0, 0.0, now

        pos_deg = np.degrees(self.q)
        vel_deg = np.degrees(self.qd)
        T_tcp, pos_m, _ = FK(self.q)
        tcp_mm = pos_m * 1000.0
        R = T_tcp[:3, :3]
        euler_deg = T_to_Euler323(R)
        
        act_str = ", ".join([f"{x:6.2f}" for x in pos_deg])
        vel_str = ", ".join([f"{x:6.2f}" for x in vel_deg])

        self.get_logger().info(
            f"\n---------------------------({self.report_count})------------------------------"
            f"\nTimestamp: {self.current_stamp_sec:.3f}s | Time: {self.history_t[-1]:.3f}s | Frequency: {rate:.1f} Hz | Samples: {len(self.history_t)}\n"
            f"Joint Space (deg) : [{act_str}]\n"
            f"Speed (deg/s): [{vel_str}]\n"
            f"Pose: {np.round(tcp_mm.tolist())} (mm) and {np.round(euler_deg.tolist())} (deg)\n"
        )

    def plot_results(self):
        if not self.history_t:
            print("No data collected to plot.")
            return

        t = np.array(self.history_t)
        q_deg = np.degrees(np.array(self.history_q))
        qd_deg = np.degrees(np.array(self.history_qd))
        tcp = np.array(self.history_tcp)

        fig, axs = plt.subplots(3, 1, figsize=(10, 10), sharex=True)

        # Plot 1: Joint Positions
        for i in range(6):
            axs[0].plot(t, q_deg[:, i], label=f"J{i+1}")
        axs[0].set_ylabel("Joint Position (deg)")
        axs[0].set_title("Results")
        axs[0].legend(loc="upper right", ncol=6)
        axs[0].grid(True)

        # Plot 2: Joint Velocities
        for i in range(6):
            axs[1].plot(t, qd_deg[:, i], label=f"J{i+1}")
        axs[1].set_ylabel("Joint Velocity (deg/s)")
        axs[1].legend(loc="upper right", ncol=6)
        axs[1].grid(True)

        # Plot 3: Cartesian TCP Position (XYZ)
        axs[2].plot(t, tcp[:, 0], label="X (mm)")
        axs[2].plot(t, tcp[:, 1], label="Y (mm)")
        axs[2].plot(t, tcp[:, 2], label="Z (mm)")
        axs[2].set_ylabel("EE Position (mm)")
        axs[2].set_xlabel("Time (s)")
        axs[2].legend(loc="upper right")
        axs[2].grid(True)

        plt.tight_layout()
        plt.show()


def main(args=None):
    p = argparse.ArgumentParser(description=" Monitor for real-time pose and velocities")
    p.add_argument("--topic", default="/dsr01/joint_states")
    p.add_argument("--duration", type=float, default=10.0, help="Run duration in seconds (0 = run indefinitely until Ctrl+C)")
    parsed, ros_args = p.parse_known_args()

    rclpy.init(args=ros_args)
    node = RTMonitorAndPlot(parsed.topic, parsed.duration)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Stopping monitor and generating plots...")
        node.plot_results()
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()