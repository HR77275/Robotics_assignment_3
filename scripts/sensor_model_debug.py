#!/usr/bin/env python3

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from pf_utils import (  # noqa: E402
    compute_distance_field,
    load_map_arrays,
    pose_from_odom,
    quaternion_from_yaw,
    score_scan_pose,
)


class SensorModelDebugNode(Node):
    def __init__(self) -> None:
        super().__init__("sensor_model_debug")

        self.declare_parameter("map_yaml", "maps/house_map.yaml")
        self.declare_parameter("sigma_hit", 0.20)
        self.declare_parameter("beam_stride", 8)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("treat_unknown_as_occupied", True)
        self.declare_parameter("log_every_n_scans", 10)

        self.sigma_hit = float(self.get_parameter("sigma_hit").value)
        self.beam_stride = max(1, int(self.get_parameter("beam_stride").value))
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.treat_unknown_as_occupied = bool(self.get_parameter("treat_unknown_as_occupied").value)
        self.log_every_n_scans = max(1, int(self.get_parameter("log_every_n_scans").value))

        map_yaml = self.resolve_map_yaml(str(self.get_parameter("map_yaml").value))
        self.spec, _gray, occupied, _unknown = load_map_arrays(
            map_yaml,
            treat_unknown_as_occupied=self.treat_unknown_as_occupied,
        )
        self.distance_field = compute_distance_field(occupied, self.spec.resolution)

        self.current_pose: np.ndarray | None = None
        self.scan_counter = 0

        self.score_pub = self.create_publisher(Float32, "sensor_model_score", 10)
        self.hits_pub = self.create_publisher(PoseArray, "sensor_model_hits", 10)

        self.create_subscription(Odometry, "/odom", self.odom_callback, 20)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 20)

        self.get_logger().info(f"sensor_model_debug loaded map: {map_yaml}")

    @staticmethod
    def resolve_map_yaml(raw_value: str) -> Path:
        raw_path = Path(raw_value).expanduser()
        if raw_path.is_absolute():
            return raw_path.resolve()
        pkg_share = Path(get_package_share_directory("particle-filter-ros2"))
        return (pkg_share / raw_path).resolve()

    def odom_callback(self, msg: Odometry) -> None:
        self.current_pose = pose_from_odom(msg)

    def scan_callback(self, msg: LaserScan) -> None:
        if self.current_pose is None:
            return

        pose_tuple = (
            float(self.current_pose[0]),
            float(self.current_pose[1]),
            float(self.current_pose[2]),
        )
        score = score_scan_pose(
            self.distance_field,
            self.spec,
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            pose_tuple,
            beam_stride=self.beam_stride,
            sigma_hit=self.sigma_hit,
        )

        score_msg = Float32()
        score_msg.data = float(score)
        self.score_pub.publish(score_msg)
        self.publish_hit_endpoints(msg, pose_tuple)

        self.scan_counter += 1
        if self.scan_counter % self.log_every_n_scans == 0:
            self.get_logger().info(
                "sensor score=%.4f at pose x=%.2f y=%.2f yaw=%.2f"
                % (score, pose_tuple[0], pose_tuple[1], pose_tuple[2])
            )

    def publish_hit_endpoints(self, msg: LaserScan, pose_tuple: tuple[float, float, float]) -> None:
        x, y, yaw = pose_tuple
        pose_array = PoseArray()
        pose_array.header = msg.header
        pose_array.header.frame_id = self.frame_id

        for beam_idx in range(0, len(msg.ranges), self.beam_stride):
            beam_range = float(msg.ranges[beam_idx])
            if not np.isfinite(beam_range) or beam_range < msg.range_min or beam_range > msg.range_max:
                continue

            beam_angle = yaw + msg.angle_min + beam_idx * msg.angle_increment
            hit_x = x + beam_range * math.cos(beam_angle)
            hit_y = y + beam_range * math.sin(beam_angle)

            pose = Pose()
            pose.position.x = float(hit_x)
            pose.position.y = float(hit_y)
            pose.position.z = 0.0
            qx, qy, qz, qw = quaternion_from_yaw(beam_angle)
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw
            pose_array.poses.append(pose)

        self.hits_pub.publish(pose_array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SensorModelDebugNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()