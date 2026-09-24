#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from dsr_msgs2.msg import ServojStream
from dsr_msgs2.srv import MoveStop

from utils.joint_controller import JointController


class M1013JointInterface(Node):
    # reuse the existing joint-state and validation behavior
    joint_state_callback = JointController.joint_state_callback
    validate_joint_angles = JointController.validate_joint_angles
    get_joint_angles = JointController.get_joint_angles

    def __init__(self, controller_name="/dsr_controller2"):
        super().__init__("m1013_joint_interface")

        self.joint_names = [
            "joint_1",
            "joint_2",
            "joint_3",
            "joint_4",
            "joint_5",
            "joint_6",
        ]
        self.joint_limits = [
            (-6.2832, 6.2832),
            (-6.2832, 6.2832),
            (-2.7925, 2.7925),
            (-6.2832, 6.2832),
            (-6.2832, 6.2832),
            (-6.2832, 6.2832),
        ]
        self.latest_joint_angles = None

        self.joint_state_subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            10,
        )

        controller_name = "/" + controller_name.strip("/")
        command_topic = controller_name + "/servoj_stream"
        stop_service = controller_name + "/motion/move_stop"

        # publish individual samples through doosan's direct servo interface
        self.command_publisher = self.create_publisher(
            ServojStream,
            command_topic,
            20,
        )
        self.stop_client = self.create_client(MoveStop, stop_service)

    def _six_values(self, values, name):
        if values is None:
            return [0.0] * 6

        if len(values) != 6:
            raise ValueError(f"{name} must contain exactly 6 values.")

        values = [float(value) for value in values]

        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"{name} must contain only finite values.")

        return values

    def send_joint_positions(self, q, qd=None, qdd=None, duration=0.02):
        q = self.validate_joint_angles(q)
        qd = self._six_values(qd, "joint velocities")
        qdd = self._six_values(qdd, "joint accelerations")
        duration = float(duration)

        if not math.isfinite(duration) or duration <= 0.0:
            raise ValueError("sample duration must be greater than zero.")

        message = ServojStream()
        message.pos = [math.degrees(value) for value in q]
        message.vel = [abs(math.degrees(value)) for value in qd]
        message.acc = [abs(math.degrees(value)) for value in qdd]
        message.time = duration
        message.mode = 0

        self.command_publisher.publish(message)

    def stop(self):
        if not self.stop_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("doosan move_stop service is unavailable")
            return False

        request = MoveStop.Request()
        request.stop_mode = 1
        future = self.stop_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        if not future.done() or future.result() is None:
            self.get_logger().error("doosan move_stop request did not complete")
            return False

        return bool(future.result().success)
