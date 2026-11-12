import argparse
import itertools
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from rclpy.node import Node
from visualization_msgs.msg import (
    InteractiveMarker,
    InteractiveMarkerControl,
    InteractiveMarkerFeedback,
    Marker,
)

# preserve direct script imports
if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from utils.config import CONFIG


class RvizPointGrid(Node):
    def __init__(self, cube_size, points_per_axis):
        super().__init__('rviz_point_grid')

        self.frame_id = CONFIG["frames"]["base"]
        self.cube_size = cube_size
        self.points_per_axis = points_per_axis
        self.selected_name = None
        self.points = {}

        # automatically size markers from the grid spacing
        spacing = cube_size / max(points_per_axis - 1, 1)
        # self.point_size = max(min(spacing * 0.18, 0.04), 0.008)
        self.point_size = 0.10

        # create the interactive marker server used by rviz
        self.server = InteractiveMarkerServer(self, 'ik_point_grid')

        # publish the selected coordinate for later use by the ik solver
        self.point_publisher = self.create_publisher(
            PointStamped,
            '/ik_grid/selected_point',
            10,
        )

        self._build_grid()
        self.server.applyChanges()

        self.get_logger().info(
            f'created {len(self.points)} points in a {cube_size:.3f} m cube centered on {self.frame_id}'
        )

    # generate evenly spaced values including both cube faces
    def _linspace(self, minimum, maximum, count):
        if count == 1:
            return [0.0]

        step = (maximum - minimum) / float(count - 1)
        return [minimum + index * step for index in range(count)]

    # create a cubic cartesian grid centered at the configured base origin
    def _build_grid(self):
        half_size = self.cube_size / 2.0
        values = self._linspace(-half_size, half_size, self.points_per_axis)

        for index, (x, y, z) in enumerate(itertools.product(values, values, values)):
            name = f'grid_point_{index}'
            self.points[name] = (x, y, z)
            self._insert_point(name, x, y, z, selected=False)

    # create one clickable point at the requested coordinate
    def _insert_point(self, name, x, y, z, selected):
        interactive_marker = InteractiveMarker()
        interactive_marker.header.frame_id = self.frame_id
        interactive_marker.name = name
        interactive_marker.pose.position.x = float(x)
        interactive_marker.pose.position.y = float(y)
        interactive_marker.pose.position.z = float(z)
        interactive_marker.scale = max(self.point_size * 4.0, 0.02)

        control = InteractiveMarkerControl()
        control.name = 'click'
        control.interaction_mode = InteractiveMarkerControl.BUTTON
        control.always_visible = True

        sphere = Marker()
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.scale.x = self.point_size
        sphere.scale.y = self.point_size
        sphere.scale.z = self.point_size
        sphere.color.a = 1.0

        if selected:
            sphere.color.r = 1.0
            sphere.color.g = 0.25
            sphere.color.b = 0.0
        else:
            sphere.color.r = 0.1
            sphere.color.g = 0.65
            sphere.color.b = 1.0

        control.markers.append(sphere)

        if selected:
            label = Marker()
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.z = self.point_size * 1.8
            label.pose.orientation.w = 1.0
            label.scale.z = max(self.point_size * 0.8, 0.025)
            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0
            label.text = f'({x:.4f}, {y:.4f}, {z:.4f})'
            control.markers.append(label)

        interactive_marker.controls.append(control)
        self.server.insert(
            interactive_marker,
            feedback_callback=self._process_feedback,
        )

    # highlight the clicked point and publish its coordinates
    def _process_feedback(self, feedback):
        if feedback.event_type != InteractiveMarkerFeedback.BUTTON_CLICK:
            return

        name = feedback.marker_name

        if name not in self.points:
            return

        previous_name = self.selected_name
        self.selected_name = name

        if previous_name is not None and previous_name in self.points:
            x, y, z = self.points[previous_name]
            self.server.erase(previous_name)
            self._insert_point(previous_name, x, y, z, selected=False)

        x, y, z = self.points[name]
        self.server.erase(name)
        self._insert_point(name, x, y, z, selected=True)
        self.server.applyChanges()

        self._publish_selected_point(x, y, z)
        self.get_logger().info(
            f'selected point: x={x:.4f}, y={y:.4f}, z={z:.4f}'
        )

    # publish the selected point in the configured base frame
    def _publish_selected_point(self, x, y, z):
        point = PointStamped()
        point.header.frame_id = self.frame_id
        point.header.stamp = self.get_clock().now().to_msg()
        point.point.x = float(x)
        point.point.y = float(y)
        point.point.z = float(z)
        self.point_publisher.publish(point)


def parse_arguments():
    parser = argparse.ArgumentParser(
        description=f"display a clickable cubic point grid centered on {CONFIG['frames']['base']}"
    )

    parser.add_argument(
        '--size', '-s',
        type=float,
        default=1.0,
        help='cube side length in metres',
    )
    parser.add_argument(
        '--points', '-n',
        type=int,
        default=5,
        help='number of points along each cube axis',
    )

    parsed_args, ros_args = parser.parse_known_args()

    # validate the two grid parameters
    if parsed_args.size <= 0.0:
        parser.error('size must be greater than zero')

    if parsed_args.points < 1:
        parser.error('points must be at least 1')

    return parsed_args, ros_args


def main():
    parsed_args, ros_args = parse_arguments()

    rclpy.init(args=ros_args)
    node = RvizPointGrid(parsed_args.size, parsed_args.points)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
