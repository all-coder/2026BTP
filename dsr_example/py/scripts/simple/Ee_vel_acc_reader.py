#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ee_vel_acc_reader.py
End-effector pose, velocity and acceleration from the Doosan controller.

Source topic: /<ns>/state  (dsr_msgs/RobotState)
  current_posx  flange pose   [x y z mm, Rz Ry Rz deg = ZYZ Euler]
  current_velx  flange speed  [vx vy vz mm/s, wx wy wz deg/s]

The controller does NOT publish acceleration, so it is computed by
differentiating current_velx (with a low-pass filter to tame noise).

Usage:
  python3 ee_vel_acc_reader.py
  python3 ee_vel_acc_reader.py _print_hz:=10 _alpha:=0.3
  python3 ee_vel_acc_reader.py _log_csv:=/home/shiv/ee_log.csv
"""
import csv
import math
import threading

import rospy
from dsr_msgs.msg import RobotState


class EEVelAccReader(object):
    def __init__(self):
        self.ns = rospy.get_param("~ns", "dsr01m1013")
        self.print_hz = float(rospy.get_param("~print_hz", 100.0))
        self.alpha = float(rospy.get_param("~alpha", 0.5))  # 1.0 = no filtering
        self.log_csv = rospy.get_param("~log_csv", "")

        self.lock = threading.Lock()
        self.pos = [0.0] * 6
        self.vel = [0.0] * 6
        self.acc = [0.0] * 6       # filtered, [mm/s^2 , deg/s^2]
        self.prev_vel = None
        self.prev_t = None
        self.got_msg = False

        self.csv_file = None
        self.csv_writer = None
        if self.log_csv:
            self.csv_file = open(self.log_csv, "w")
            self.csv_writer = csv.writer(self.csv_file)
            header = ["t"]
            header += ["pos_" + a for a in ("x", "y", "z", "rz1", "ry", "rz2")]
            header += ["vel_" + a for a in ("x", "y", "z", "wx", "wy", "wz")]
            header += ["acc_" + a for a in ("x", "y", "z", "wdx", "wdy", "wdz")]
            self.csv_writer.writerow(header)
            rospy.loginfo("Logging to %s", self.log_csv)

        topic = "/%s/state" % self.ns
        self.sub = rospy.Subscriber(topic, RobotState, self.cb, queue_size=1)
        rospy.loginfo("Subscribed to %s", topic)

        if self.print_hz > 0:
            self.timer = rospy.Timer(rospy.Duration(1.0 / self.print_hz), self.print_cb)
        rospy.on_shutdown(self.close)

    def cb(self, msg):
        # Use the controller timestamp when it advances, else ROS time
        t = msg.sync_time if msg.sync_time > 0 else rospy.get_time()
        vel = list(msg.current_velx)

        with self.lock:
            self.pos = list(msg.current_posx)
            self.vel = vel
            self.got_msg = True

            new_sample = False
            if self.prev_t is None:
                self.prev_t, self.prev_vel = t, vel
                new_sample = True
            else:
                dt = t - self.prev_t
                # data updates at ~10 Hz while the topic publishes at 100 Hz:
                # only differentiate when sync_time has actually advanced
                if dt > 1e-4:
                    raw = [(v - p) / dt for v, p in zip(vel, self.prev_vel)]
                    self.acc = [self.alpha * r + (1.0 - self.alpha) * a
                                for r, a in zip(raw, self.acc)]
                    self.prev_t, self.prev_vel = t, vel
                    new_sample = True

            # robot at rest: report zero instead of the filter's decaying tail
            if all(abs(v) < 1e-6 for v in vel):
                self.acc = [0.0] * 6

            if self.csv_writer and new_sample:
                self.csv_writer.writerow([t] + self.pos + self.vel + self.acc)

    def print_cb(self, _event):
        with self.lock:
            if not self.got_msg:
                rospy.logwarn_throttle(2.0, "Waiting for /%s/state ...", self.ns)
                return
            fmt = lambda v: "[" + ", ".join("%9.3f" % x for x in v) + "]"
            lin_v = math.sqrt(sum(x * x for x in self.vel[:3]))
            lin_a = math.sqrt(sum(x * x for x in self.acc[:3]))
            print("-" * 76)
            print("pos [mm,ZYZ deg]  : " + fmt(self.pos))
            print("vel [mm/s,deg/s]  : " + fmt(self.vel))
            print("acc [mm/s2,deg/s2]: " + fmt(self.acc))
            print("|v_lin| = %.2f mm/s    |a_lin| = %.2f mm/s^2" % (lin_v, lin_a))

    def close(self):
        if self.csv_file:
            self.csv_file.close()


if __name__ == "__main__":
    rospy.init_node("ee_vel_acc_reader")
    EEVelAccReader()
    rospy.spin()
