#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
joint_space_reader.py
Reads real-time joint-space data from the Doosan controller.

Source topic : /<ns>/state   (dsr_msgs/RobotState)
  current_posj  joint angles            [deg]
  current_velj  joint velocities        [deg/s]
  actual_jts    joint torque sensor     [N.m]
  actual_ejt    external joint torque   [N.m]
  dynamic_tor   model dynamic torque    [N.m]
  actual_mt     motor torque            [N.m]

Usage:
  rosrun dsr_example joint_space_reader.py
  rosrun dsr_example joint_space_reader.py _ns:=dsr01m1013 _print_hz:=5
  rosrun dsr_example joint_space_reader.py _log_csv:=/home/shiv/joint_log.csv
"""
import csv
import math
import threading

import rospy
from dsr_msgs.msg import RobotState


class JointSpaceReader(object):
    def __init__(self):
        self.ns = rospy.get_param("~ns", "dsr01m1013")
        self.print_hz = float(rospy.get_param("~print_hz", 100.0))
        self.log_csv = rospy.get_param("~log_csv", "")

        self.lock = threading.Lock()
        self.q_deg = [0.0] * 6      # joint angles [deg]
        self.qd_deg = [0.0] * 6     # joint velocities [deg/s]
        self.tau_jts = [0.0] * 6    # joint torque sensor [N.m]
        self.tau_ext = [0.0] * 6    # external joint torque [N.m]
        self.tau_dyn = [0.0] * 6    # dynamic torque [N.m]
        self.tau_mot = [0.0] * 6    # motor torque [N.m]
        self.got_msg = False

        self.csv_file = None
        self.csv_writer = None
        if self.log_csv:
            self.csv_file = open(self.log_csv, "w")
            self.csv_writer = csv.writer(self.csv_file)
            header = ["t"]
            for name in ("q_deg", "qd_degps", "tau_jts", "tau_ext", "tau_dyn", "tau_mot"):
                header += ["%s_%d" % (name, i + 1) for i in range(6)]
            self.csv_writer.writerow(header)
            rospy.loginfo("Logging to %s", self.log_csv)

        topic = "/%s/state" % self.ns
        self.sub = rospy.Subscriber(topic, RobotState, self.cb, queue_size=1)
        rospy.loginfo("Subscribed to %s", topic)

        if self.print_hz > 0:
            self.timer = rospy.Timer(rospy.Duration(1.0 / self.print_hz), self.print_cb)

        rospy.on_shutdown(self.close)

    def cb(self, msg):
        with self.lock:
            self.q_deg = list(msg.current_posj)
            self.qd_deg = list(msg.current_velj)
            self.tau_jts = list(msg.actual_jts)
            self.tau_ext = list(msg.actual_ejt)
            self.tau_dyn = list(msg.dynamic_tor)
            self.tau_mot = list(msg.actual_mt)
            self.got_msg = True

        if self.csv_writer:
            row = [rospy.get_time()]
            row += self.q_deg + self.qd_deg + self.tau_jts + self.tau_ext + self.tau_dyn + self.tau_mot
            self.csv_writer.writerow(row)

    def get_q_rad(self):
        """Joint angles in radians (handy for IK / Jacobian work)."""
        with self.lock:
            return [math.radians(x) for x in self.q_deg]

    def get_torque(self):
        """Joint torque sensor values [N.m]."""
        with self.lock:
            return list(self.tau_jts)

    def print_cb(self, _event):
        with self.lock:
            if not self.got_msg:
                rospy.logwarn_throttle(2.0, "Waiting for /%s/state ...", self.ns)
                return
            fmt = lambda v: "[" + ", ".join("%8.3f" % x for x in v) + "]"
            print("-" * 72)
            print("q   [deg]  : " + fmt(self.q_deg))
            print("qd  [d/s]  : " + fmt(self.qd_deg))
            print("jts [N.m]  : " + fmt(self.tau_jts))
            print("ext [N.m]  : " + fmt(self.tau_ext))
            print("dyn [N.m]  : " + fmt(self.tau_dyn))

    def close(self):
        if self.csv_file:
            self.csv_file.close()


if __name__ == "__main__":
    rospy.init_node("joint_space_reader")
    JointSpaceReader()
    rospy.spin()
