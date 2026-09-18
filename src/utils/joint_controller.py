#!/usr/bin/env python3

# imports
import math
import time
import random
import argparse
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener, TransformException


class JointController(Node):
    def __init__(self, base_frame, end_effector_frame):
        super().__init__('joint_controller')

        # publish trajectories to the joint trajectory controller
        self.publisher = self.create_publisher(
            JointTrajectory,
            '/dsr_moveit_controller/joint_trajectory',
            10
        )

        # define the robot joint order
        self.joint_names = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5',
            'joint_6'
        ]

        # joint limits (dummy values ; need to be replaced with actual doosan joint limits)
        self.joint_limits = [
            (-math.pi / 2, math.pi / 2),  # joint_1
            (-math.pi / 2, math.pi / 2),  # joint_2
            (-math.pi / 2, math.pi / 2),  # joint_3
            (-math.pi / 2, math.pi / 2),  # joint_4
            (-math.pi / 2, math.pi / 2),  # joint_5
            (-math.pi / 2, math.pi / 2)   # joint_6
        ]

        # store the latest measured joint positions
        self.latest_joint_angles = None

        self.joint_state_subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        # store the tf frame names
        self.base_frame = base_frame
        self.end_effector_frame = end_effector_frame

        # create the tf listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    # store measured joint states in the same order used by the controller
    def joint_state_callback(self, message):
        joint_positions = dict(zip(message.name, message.position))

        if all(name in joint_positions for name in self.joint_names):
            self.latest_joint_angles = [
                float(joint_positions[name])
                for name in self.joint_names
            ]

    # validate all six joint angles
    def validate_joint_angles(self, joint_angles):
        if len(joint_angles) != 6:
            raise ValueError("Exactly 6 joint angles are required.")

        joint_angles = [float(angle) for angle in joint_angles]

        if not all(math.isfinite(angle) for angle in joint_angles):
            raise ValueError("Joint angles must contain only finite numbers.")

        for i, (angle, limits) in enumerate(
            zip(joint_angles, self.joint_limits)
        ):
            lower, upper = limits

            if not lower <= angle <= upper:
                raise ValueError(
                    f"joint_{i + 1} angle {angle:.4f} rad is outside "
                    f"valid range [{lower:.4f}, {upper:.4f}] rad"
                )

        return joint_angles

    # generate six random valid joint angles
    def generate_random_joint_angles(self):
        # small margin avoids generating values exactly at the limit
        margin = math.radians(2.0)

        joint_angles = []

        for lower, upper in self.joint_limits:
            joint_angles.append(
                random.uniform(lower + margin, upper - margin)
            )

        self.get_logger().info(
            "random joint target (rad) "
            + ", ".join(f"{angle:.4f}" for angle in joint_angles)
            + " rad"
        )

        self.get_logger().info(
            "random joint target (rad) "
            + ", ".join(f"{math.degrees(angle):.4f}" for angle in joint_angles)
            + " deg"
        )

        return joint_angles

    # move the robot to six absolute joint angles in radians
    def move_robot(self, joint_angles, duration=5.0):
        joint_angles = self.validate_joint_angles(joint_angles)

        if duration <= 0:
            raise ValueError("Duration must be greater than zero.")

        # clear the previous sample so the next read comes from this motion
        self.latest_joint_angles = None

        # create the trajectory message
        trajectory = JointTrajectory()
        trajectory.joint_names = self.joint_names

        # create the target trajectory point
        point = JointTrajectoryPoint()
        point.positions = joint_angles

        # convert the duration to ros time
        seconds = int(duration)
        nanoseconds = int((duration - seconds) * 1e9)

        point.time_from_start.sec = seconds
        point.time_from_start.nanosec = nanoseconds

        trajectory.points.append(point)

        # publish the trajectory
        self.publisher.publish(trajectory)

        self.get_logger().info(
            f"target: {joint_angles} rad | duration: {duration:.2f} s"
        )

    # keep ros callbacks running while the robot moves
    def wait_for_motion(self, duration):
        end_time = time.time() + duration

        while rclpy.ok() and time.time() < end_time:
            rclpy.spin_once(self, timeout_sec=0.1)

    # read the latest measured six joint angles
    def get_joint_angles(self, timeout=1.0):
        end_time = time.time() + timeout

        while (
            rclpy.ok()
            and self.latest_joint_angles is None
            and time.time() < end_time
        ):
            rclpy.spin_once(self, timeout_sec=0.1)

        if self.latest_joint_angles is None:
            raise RuntimeError(
                "Could not read measured joint states from /joint_states"
            )

        return list(self.latest_joint_angles)

    # convert a quaternion into a rotation matrix
    def quaternion_to_rotation(self, x, y, z, w):
        return [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w)
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w)
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y)
            ]
        ]

    # read the end effector transform as a 4x4 matrix
    def get_end_effector_matrix(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.end_effector_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=2.0)
            )
        except TransformException as error:
            raise RuntimeError(f"Could not read TF transform: {error}")

        # read the position
        tx = transform.transform.translation.x
        ty = transform.transform.translation.y
        tz = transform.transform.translation.z

        # read the orientation quaternion
        qx = transform.transform.rotation.x
        qy = transform.transform.rotation.y
        qz = transform.transform.rotation.z
        qw = transform.transform.rotation.w

        # convert the quaternion to a rotation matrix
        rotation = self.quaternion_to_rotation(qx, qy, qz, qw)

        # create the homogeneous transformation matrix
        matrix = [
            [rotation[0][0], rotation[0][1], rotation[0][2], tx],
            [rotation[1][0], rotation[1][1], rotation[1][2], ty],
            [rotation[2][0], rotation[2][1], rotation[2][2], tz],
            [0.0, 0.0, 0.0, 1.0]
        ]

        return matrix

    # print the 4x4 transformation matrix
    def print_matrix(self, matrix):
        print("\nend effector transformation matrix:")
        for row in matrix:
            print(" ".join(f"{value: .6f}" for value in row))


def main(args=None):
    parser = argparse.ArgumentParser()

    # exactly one mode must be selected
    mode = parser.add_mutually_exclusive_group(required=True)

    mode.add_argument(
        '--random',
        action='store_true',
        help='generate and publish six random valid joint angles'
    )

    mode.add_argument(
        '--target',
        nargs=6,
        type=float,
        metavar=('J1', 'J2', 'J3', 'J4', 'J5', 'J6'),
        help='six absolute target joint angles in degrees'
    )

    parser.add_argument(
        '--duration',
        type=float,
        default=5.0,
        help='motion duration in seconds'
    )

    parser.add_argument(
        '--base-frame',
        default='base_link',
        help='base tf frame'
    )

    parser.add_argument(
        '--end-effector-frame',
        default='link_6',
        help='end effector tf frame'
    )

    parsed_args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)

    node = JointController(
        parsed_args.base_frame,
        parsed_args.end_effector_frame
    )

    try:
        # select target according to requested mode
        if parsed_args.random:
            joint_angles = node.generate_random_joint_angles()
        else:
            joint_angles = [
                math.radians(angle)
                for angle in parsed_args.target
            ]

        # validate and publish the selected target
        node.move_robot(joint_angles, parsed_args.duration)

        # wait for the commanded motion to finish
        node.wait_for_motion(parsed_args.duration + 0.5)

        # read and print the final end effector transform
        matrix = node.get_end_effector_matrix()
        node.print_matrix(matrix)

    except Exception as error:
        node.get_logger().error(str(error))

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()