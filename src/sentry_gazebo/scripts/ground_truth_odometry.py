#!/usr/bin/python3

import copy

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class GroundTruthOdometry(Node):
    def __init__(self):
        super().__init__('ground_truth_odometry')
        # P3D is attached to Gazebo's canonical base_footprint link.
        self.declare_parameter('base_elevation', 0.52)
        self._publisher = self.create_publisher(Odometry, '/odom', 10)
        self._subscription = self.create_subscription(
            Odometry, '/ground_truth/odom', self._on_odometry, 10
        )
        self._tf_broadcaster = TransformBroadcaster(self)
        self._received_ground_truth = False
        self._initial_pose_timer = self.create_timer(
            0.1, self._publish_initial_pose
        )

    def _publish_initial_pose(self):
        if self._received_ground_truth:
            return

        odometry = Odometry()
        odometry.header.stamp = self.get_clock().now().to_msg()
        odometry.header.frame_id = 'odom'
        odometry.child_frame_id = 'base_footprint'
        odometry.pose.pose.orientation.w = 1.0
        self._publish(odometry)

    def _on_odometry(self, source):
        if not self._received_ground_truth:
            self._received_ground_truth = True
            self._initial_pose_timer.cancel()

        odometry = copy.deepcopy(source)
        odometry.header.frame_id = 'odom'
        odometry.child_frame_id = 'base_footprint'
        self._publish(odometry)

    def _publish(self, odometry):
        self._publisher.publish(odometry)

        transform = TransformStamped()
        transform.header = odometry.header
        transform.child_frame_id = odometry.child_frame_id
        transform.transform.translation.x = odometry.pose.pose.position.x
        transform.transform.translation.y = odometry.pose.pose.position.y
        transform.transform.translation.z = odometry.pose.pose.position.z
        transform.transform.rotation = odometry.pose.pose.orientation
        self._tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthOdometry()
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
