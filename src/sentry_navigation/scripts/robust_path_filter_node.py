#!/usr/bin/env python3
"""Publish a robust, collision-checked preview path as /plan_filtered."""

import math
import sys

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from trajectory_filter_core import FilterConfig, OccupancyMap, filter_route


def _stamp_nanoseconds(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _copy_orientation(target, source):
    values = (source.x, source.y, source.z, source.w)
    if not all(math.isfinite(value) for value in values):
        return False
    norm_squared = sum(value * value for value in values)
    if norm_squared < 1.0e-12:
        return False
    scale = 1.0 / math.sqrt(norm_squared)
    target.x = source.x * scale
    target.y = source.y * scale
    target.z = source.z * scale
    target.w = source.w * scale
    return True


class RobustPathFilter(Node):
    def __init__(self):
        super().__init__("robust_path_filter")
        self.declare_parameter("input_topic", "/plan")
        self.declare_parameter("output_topic", "/plan_filtered")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("diagnostics_topic", "/diagnostics")
        self.declare_parameter("spacing", 0.05)
        self.declare_parameter("smoothness", 12.0)
        self.declare_parameter("robust_scale", 0.08)
        self.declare_parameter("iterations", 8)
        self.declare_parameter("max_deviation", 0.18)
        self.declare_parameter("collision_sample_spacing", 0.025)
        self.declare_parameter("robot_radius", 0.0)
        self.declare_parameter("backoff_steps", 20)
        self.declare_parameter("max_route_points", 20000)
        self.declare_parameter("max_collision_samples", 200000)
        self.declare_parameter("maximum_path_age_sec", 2.0)
        self.declare_parameter("maximum_map_age_sec", 0.0)
        self.declare_parameter("preserve_endpoint_orientations", True)
        self.declare_parameter("free_threshold", 0.25)
        self.declare_parameter("occupied_threshold", 0.65)

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        map_topic = str(self.get_parameter("map_topic").value)
        diagnostics_topic = str(self.get_parameter("diagnostics_topic").value)
        topics = (input_topic, output_topic, map_topic, diagnostics_topic)
        if not all(topic.startswith("/") for topic in topics):
            raise ValueError("all topics must be absolute")
        if input_topic == output_topic:
            raise ValueError("input_topic and output_topic must differ")

        self.config = FilterConfig(
            spacing=float(self.get_parameter("spacing").value),
            smoothness=float(self.get_parameter("smoothness").value),
            robust_scale=float(self.get_parameter("robust_scale").value),
            iterations=int(self.get_parameter("iterations").value),
            max_deviation=float(self.get_parameter("max_deviation").value),
            collision_sample_spacing=float(
                self.get_parameter("collision_sample_spacing").value
            ),
            robot_radius=float(self.get_parameter("robot_radius").value),
            backoff_steps=int(self.get_parameter("backoff_steps").value),
            max_route_points=int(self.get_parameter("max_route_points").value),
            max_collision_samples=int(
                self.get_parameter("max_collision_samples").value
            ),
        )
        self.config.validate()
        self.maximum_path_age_sec = float(
            self.get_parameter("maximum_path_age_sec").value
        )
        self.maximum_map_age_sec = float(
            self.get_parameter("maximum_map_age_sec").value
        )
        if self.maximum_path_age_sec < 0.0 or self.maximum_map_age_sec < 0.0:
            raise ValueError("message age limits must be non-negative")
        self.preserve_endpoint_orientations = bool(
            self.get_parameter("preserve_endpoint_orientations").value
        )
        self.free_threshold = float(self.get_parameter("free_threshold").value)
        self.occupied_threshold = float(
            self.get_parameter("occupied_threshold").value
        )
        if not 0.0 <= self.free_threshold < self.occupied_threshold <= 1.0:
            raise ValueError("map occupancy thresholds are invalid")

        self.occupancy_map = None
        self.map_frame = None
        self.map_received_nanoseconds = None
        self.map_generation = 0

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_subscription = self.create_subscription(
            OccupancyGrid, map_topic, self.map_callback, map_qos
        )
        self.path_subscription = self.create_subscription(
            Path, input_topic, self.path_callback, 1
        )
        self.publisher = self.create_publisher(Path, output_topic, 1)
        self.diagnostics_publisher = self.create_publisher(
            DiagnosticArray, diagnostics_topic, 10
        )
        self._publish_diagnostic(
            DiagnosticStatus.WARN,
            "waiting for occupancy map",
            {"map_topic": map_topic, "input_topic": input_topic},
        )
        self.get_logger().info(
            "filtering %s to %s; output remains preview-only and is not connected "
            "to the controller" % (input_topic, output_topic)
        )

    def _publish_diagnostic(self, level, message, values=None):
        diagnostic = DiagnosticArray()
        diagnostic.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.level = level
        status.name = self.get_fully_qualified_name() + "/trajectory_filter"
        status.hardware_id = "sentry_navigation"
        status.message = message
        status.values = [
            KeyValue(key=str(key), value=str(value))
            for key, value in (values or {}).items()
        ]
        diagnostic.status.append(status)
        self.diagnostics_publisher.publish(diagnostic)

    def map_callback(self, message):
        if message.info.width <= 0 or message.info.height <= 0:
            self._reject("invalid occupancy map dimensions")
            return
        expected = message.info.width * message.info.height
        if len(message.data) != expected:
            self._reject("occupancy map data size does not match dimensions")
            return
        frame = message.header.frame_id.lstrip("/")
        if not frame:
            self._reject("occupancy map has an empty frame")
            return

        values = np.asarray(message.data, dtype=np.int16).reshape(
            (message.info.height, message.info.width)
        )
        image = np.zeros(values.shape, dtype=np.uint8)
        known = values >= 0
        image[known] = np.rint(
            (1.0 - np.clip(values[known], 0, 100) / 100.0) * 255.0
        ).astype(np.uint8)
        image = np.flipud(image)
        orientation = message.info.origin.orientation
        origin_yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        )
        occupancy_map = OccupancyMap(
            image=image,
            resolution=float(message.info.resolution),
            origin_x=float(message.info.origin.position.x),
            origin_y=float(message.info.origin.position.y),
            origin_yaw=origin_yaw,
            negate=False,
            occupied_threshold=self.occupied_threshold,
            free_threshold=self.free_threshold,
        )
        try:
            occupancy_map.validate()
        except ValueError as error:
            self._reject("invalid occupancy map: {}".format(error))
            return
        self.occupancy_map = occupancy_map
        self.map_frame = frame
        self.map_received_nanoseconds = self.get_clock().now().nanoseconds
        self.map_generation += 1
        self._publish_diagnostic(
            DiagnosticStatus.WARN,
            "occupancy map ready; waiting for path",
            {
                "map_generation": self.map_generation,
                "map_frame": self.map_frame,
                "map_cells": expected,
            },
        )

    def _reject(self, reason, level=DiagnosticStatus.ERROR, values=None):
        self.get_logger().warning("path filter rejected input: %s" % reason)
        self._publish_diagnostic(level, reason, values)

    def _message_age(self, message):
        stamp_nanoseconds = _stamp_nanoseconds(message.header.stamp)
        if stamp_nanoseconds == 0:
            return None
        return (self.get_clock().now().nanoseconds - stamp_nanoseconds) / 1.0e9

    def path_callback(self, message):
        if self.occupancy_map is None:
            self._reject("waiting for occupancy map", DiagnosticStatus.WARN)
            return
        if message.header.frame_id.lstrip("/") != self.map_frame:
            self._reject(
                "path and map frames differ",
                values={
                    "path_frame": message.header.frame_id,
                    "map_frame": self.map_frame,
                },
            )
            return
        if len(message.poses) < 2:
            self._reject("path contains fewer than two poses")
            return

        path_age = self._message_age(message)
        if path_age is not None and path_age < -1.0:
            self._reject(
                "path timestamp is in the future",
                values={"path_age_sec": "{:.3f}".format(path_age)},
            )
            return
        if (
            path_age is not None
            and self.maximum_path_age_sec > 0.0
            and path_age > self.maximum_path_age_sec
        ):
            self._reject(
                "path is stale",
                values={"path_age_sec": "{:.3f}".format(path_age)},
            )
            return
        now_nanoseconds = self.get_clock().now().nanoseconds
        map_age = (now_nanoseconds - self.map_received_nanoseconds) / 1.0e9
        if self.maximum_map_age_sec > 0.0 and map_age > self.maximum_map_age_sec:
            self._reject(
                "occupancy map is stale",
                values={"map_age_sec": "{:.3f}".format(map_age)},
            )
            return

        points = [
            (pose.pose.position.x, pose.pose.position.y) for pose in message.poses
        ]
        try:
            result = filter_route(points, self.config, self.occupancy_map)
        except (ValueError, np.linalg.LinAlgError) as error:
            self._reject("trajectory filtering failed: {}".format(error))
            return
        if not result.collision_safe:
            self._reject(
                "raw and filtered paths collide with the occupancy map",
                values={"map_generation": self.map_generation},
            )
            return

        output = Path()
        output.header = message.header
        for index, point in enumerate(result.filtered):
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            orientation_copied = False
            if self.preserve_endpoint_orientations and index == 0:
                orientation_copied = _copy_orientation(
                    pose.pose.orientation, message.poses[0].pose.orientation
                )
            elif self.preserve_endpoint_orientations and index + 1 == len(result.filtered):
                orientation_copied = _copy_orientation(
                    pose.pose.orientation, message.poses[-1].pose.orientation
                )
            if not orientation_copied:
                if index + 1 < len(result.filtered):
                    delta = result.filtered[index + 1] - point
                else:
                    delta = point - result.filtered[index - 1]
                yaw = math.atan2(float(delta[1]), float(delta[0]))
                pose.pose.orientation.z = math.sin(0.5 * yaw)
                pose.pose.orientation.w = math.cos(0.5 * yaw)
            output.poses.append(pose)
        self.publisher.publish(output)
        self._publish_diagnostic(
            DiagnosticStatus.OK,
            "collision-checked filtered path published",
            {
                "points": len(output.poses),
                "map_generation": self.map_generation,
                "safety_blend": "{:.2f}".format(result.safety_blend),
                "maximum_deviation_m": "{:.3f}".format(
                    result.metrics["maximum_deviation_m"]
                ),
                "robot_radius_m": "{:.3f}".format(self.config.robot_radius),
            },
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RobustPathFilter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ValueError) as error:
        if error:
            print("robust_path_filter: {}".format(error), file=sys.stderr)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
