#!/usr/bin/env python3
"""Publish one initial pose after simulation time and odometry TF are ready."""

import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformException, TransformListener


class SimInitialPosePublisher(Node):
    def __init__(self):
        super().__init__('sim_initial_pose_publisher')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw_covariance', 0.0685)
        self.declare_parameter('timeout_sec', 15.0)
        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            '/initialpose',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.amcl_state_client = self.create_client(GetState, '/amcl/get_state')
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.started_at = self.get_clock().now()
        self.wall_started_ns = self.get_clock().now().nanoseconds
        self.attempts = 0
        self.state_request = None
        self.pending_transform = None
        self.timer = self.create_timer(0.25, self.try_publish)
        self.get_logger().info('waiting for simulation clock, odom TF, and active AMCL')

    def try_publish(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return
        self.attempts += 1
        try:
            # Use a small, known-past time.  With Gazebo running faster than
            # wall time, publishing at the latest TF stamp can already be in
            # the past by the time AMCL handles the message.
            initial_pose_time = now - Duration(seconds=0.20)
            if not self.tf_buffer.can_transform(
                'odom', 'base_footprint', initial_pose_time,
                timeout=Duration(seconds=0.05),
            ):
                raise TransformException('odom TF is not ready')
            transform = self.tf_buffer.lookup_transform(
                'odom', 'base_footprint', initial_pose_time
            )
        except TransformException as error:
            if self.attempts % 12 == 0:
                self.get_logger().info('still waiting for odom TF: %s' % error)
            if self.attempts * 0.25 >= float(
                self.get_parameter('timeout_sec').value
            ):
                self.get_logger().error(
                    'initial pose timed out; set 2D Pose Estimate in RViz'
                )
                rclpy.shutdown()
            return

        if self.state_request is not None:
            return
        if not self.amcl_state_client.service_is_ready():
            return
        self.pending_transform = transform
        self.state_request = self.amcl_state_client.call_async(GetState.Request())
        self.state_request.add_done_callback(self.amcl_state_received)

    def amcl_state_received(self, future):
        self.state_request = None
        transform = self.pending_transform
        self.pending_transform = None
        try:
            state = future.result().current_state
        except Exception as error:
            self.get_logger().warning('could not query AMCL state: %s' % error)
            return
        if state.id != State.PRIMARY_STATE_ACTIVE:
            return

        message = PoseWithCovarianceStamped()
        # Match a transform timestamp known to exist in the TF buffer.
        message.header.stamp = transform.header.stamp
        message.header.frame_id = 'map'
        message.pose.pose.position.x = float(self.get_parameter('x').value)
        message.pose.pose.position.y = float(self.get_parameter('y').value)
        message.pose.pose.orientation.w = 1.0
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = float(
            self.get_parameter('yaw_covariance').value
        )
        self.publisher.publish(message)
        self.get_logger().info(
            'published initial pose at simulation time %d.%09d'
            % (message.header.stamp.sec, message.header.stamp.nanosec)
        )
        self.timer.cancel()
        self.create_timer(0.5, rclpy.shutdown)


def main():
    rclpy.init()
    try:
        rclpy.spin(SimInitialPosePublisher())
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
