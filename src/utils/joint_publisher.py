#!/usr/bin/env python3

# imports
import math
import argparse
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class JointAnglePublisher(Node):
    def __init__(self):
        super().__init__('joint_angle_publisher')

        # publish trajectories directly to the joint trajectory controller.
        self.publisher = self.create_publisher(
            JointTrajectory,
            '/dsr_moveit_controller/joint_trajectory',
            10
        )

        # define the robot joint order.
        self.joint_names = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5',
            'joint_6'
        ]

    
    # move the robot to six absolute joint angles in radians.
    def move_robot(self, joint_angles, duration=5.0):
        # assert the number of joint angles.
        if len(joint_angles) != 6:
            raise ValueError("Exactly 6 joint angles are required.")

        # assert that all values are finite numbers.
        if not all(math.isfinite(float(angle)) for angle in joint_angles):
            raise ValueError("Joint angles must contain only finite numbers.")

        # validate the motion duration.
        if duration <= 0:
            raise ValueError("Duration must be greater than zero.")

        # create the trajectory message.
        trajectory = JointTrajectory()
        trajectory.joint_names = self.joint_names

        # create one target trajectory point.
        point = JointTrajectoryPoint()
        point.positions = [float(angle) for angle in joint_angles]

        # convert the duration into ROS seconds and nanoseconds.
        seconds = int(duration)
        nanoseconds = int((duration - seconds) * 1e9)

        point.time_from_start.sec = seconds
        point.time_from_start.nanosec = nanoseconds

        trajectory.points.append(point)

        # publish the trajectory command.
        self.publisher.publish(trajectory)

        self.get_logger().info(
            f"Target: {joint_angles} rad | Duration: {duration:.2f} s"
        )


def main(args=None):
    parser = argparse.ArgumentParser()

    parser.add_argument(
        'joints',
        nargs=6,
        type=float,
        help='Six absolute joint angles in radians'
    )

    parser.add_argument(
        '--duration',
        type=float,
        default=5.0,
        help='Motion duration in seconds'
    )

    parsed_args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)

    node = JointAnglePublisher()

    try:
        node.move_robot(parsed_args.joints, parsed_args.duration)

        # Allow time for the trajectory message to be transmitted.
        rclpy.spin_once(node, timeout_sec=0.5)

    except Exception as error:
        node.get_logger().error(str(error))

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()