import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point


class TrajectoryMarker(Node):

    def __init__(self):
        super().__init__('trajectory_marker')

        # Keep the latest path available to late-joining subscribers.
        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.path_sub = self.create_subscription(
            Path,
            '/planned_cartesian_path',
            self.path_callback,
            path_qos
        )
        self.marker_pub = self.create_publisher(
            Marker,
            '/planned_trajectory',
            10
        )
        self.path_msg = None

        # Republish periodically so RViz can be started at any time.
        self.timer = self.create_timer(1.0, self.publish_markers)
        self.get_logger().info('Trajectory visualizer started.')
        self.get_logger().info('Waiting for /planned_cartesian_path...')

    def path_callback(self, msg):
        if not msg.poses:
            self.get_logger().warning('Received an empty trajectory.')
            return

        self.path_msg = msg
        self.get_logger().info(
            f'Received trajectory with {len(msg.poses)} waypoints '
            f'in frame {msg.header.frame_id}'
        )

    def publish_markers(self):
        
        if self.path_msg is None:
            return
        path = self.path_msg
        frame = path.header.frame_id
        stamp = self.get_clock().now().to_msg()

        # Marker 1: Complete trajectory

        line = Marker()
        line.header.frame_id = frame
        line.header.stamp = stamp
        line.ns = 'planned_path'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.006

        line.color.r = 0.0
        line.color.g = 1.0
        line.color.b = 0.0
        line.color.a = 1.0

        for pose in path.poses:
            point = Point()
            point.x = pose.pose.position.x
            point.y = pose.pose.position.y
            point.z = pose.pose.position.z
            line.points.append(point)
        self.marker_pub.publish(line)

        # Marker 2: Starting position
        start = self.create_sphere_marker(
            path.poses[0].pose.position,
            frame,
            stamp,
            marker_id=1,
            color=(1.0, 0.0, 0.0)
        )
        self.marker_pub.publish(start)

        # Marker 3: Ending position
        end = self.create_sphere_marker(
            path.poses[-1].pose.position,
            frame,
            stamp,
            marker_id=2,
            color=(0.0, 0.0, 1.0)
        )
        self.marker_pub.publish(end)

    def create_sphere_marker(
        self, position, frame, stamp, marker_id, color
    ):
        marker = Marker()
        marker.header.frame_id = frame
        marker.header.stamp = stamp
        marker.ns = 'trajectory_points'
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position = position
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.025
        marker.scale.y = 0.025
        marker.scale.z = 0.025

        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = 1.0

        return marker

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()