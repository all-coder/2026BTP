#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener


class TCPPath(Node):
    def __init__(self):
        super().__init__('tcp_path_publisher')
        self.declare_parameter('max_points', 2000)
        self.max_points = self.get_parameter('max_points').value

        self.tf = Buffer()
        TransformListener(self.tf, self)

        self.path = Path()
        self.path.header.frame_id = 'base_link'

        self.create_subscription(JointState, '/dsr01/joint_states',
                                 self.on_msg, qos_profile_sensor_data)
        self.pub = self.create_publisher(Path, '/tcp_path', 10)

    def on_msg(self, msg):
        try:
            t = self.tf.lookup_transform('base_link', 'tool0', rclpy.time.Time())
        except Exception:
            return  # tool frame not ready yet, skip

        p = t.transform.translation
        ps = PoseStamped()
        ps.header.frame_id = 'base_link'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = p.x, p.y, p.z

        self.path.poses.append(ps)
        if self.max_points > 0 and len(self.path.poses) > self.max_points:
            self.path.poses.pop(0)

        self.path.header.stamp = ps.header.stamp
        self.pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = TCPPath()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()