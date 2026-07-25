#!/usr/bin/python3

import math

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class MapMarkerPublisher(Node):
    """Render an OccupancyGrid without RViz's indexed 8-bit map shader."""

    def __init__(self):
        super().__init__('map_marker_publisher')
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(MarkerArray, '/map_visualization', qos)
        self.subscription = self.create_subscription(
            OccupancyGrid, '/map', self._map_callback, qos
        )

    def _map_callback(self, grid):
        resolution = grid.info.resolution
        width = grid.info.width
        height = grid.info.height
        if resolution <= 0.0 or width == 0 or height == 0:
            return

        origin = grid.info.origin
        yaw = math.atan2(
            2.0 * origin.orientation.w * origin.orientation.z,
            1.0 - 2.0 * origin.orientation.z * origin.orientation.z,
        )
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        marker = Marker()
        marker.header = grid.header
        marker.ns = 'occupancy_map'
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = resolution
        marker.scale.y = resolution
        marker.scale.z = 0.02
        marker.pose.position.z = -0.02

        cells = min(len(grid.data), width * height)
        for index in range(cells):
            x_index = index % width
            y_index = index // width
            local_x = (x_index + 0.5) * resolution
            local_y = (y_index + 0.5) * resolution
            point = Point()
            point.x = origin.position.x + cos_yaw * local_x - sin_yaw * local_y
            point.y = origin.position.y + sin_yaw * local_x + cos_yaw * local_y
            marker.points.append(point)

            value = grid.data[index]
            if value < 0:
                shade = 0.45
            elif value >= 65:
                shade = 0.08
            else:
                shade = 0.92
            marker.colors.append(ColorRGBA(r=shade, g=shade, b=shade, a=0.95))

        self.publisher.publish(MarkerArray(markers=[marker]))


def main(args=None):
    rclpy.init(args=args)
    node = MapMarkerPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
