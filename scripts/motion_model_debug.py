#!/usr/bin/env python3

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, Pose
from nav_msgs.msg import Odometry
from rclpy.node import Node

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from pf_utils import normalize_angle, pose_from_odom, quaternion_from_yaw  # noqa: E402


class MotionModelDebugNode(Node):
    def __init__(self) -> None:
        super().__init__("motion_model_debug")

        self.declare_parameter("sample_count", 250)
        self.declare_parameter("alpha1", 0.05)
        self.declare_parameter("alpha2", 0.05)
        self.declare_parameter("alpha3", 0.10)
        self.declare_parameter("alpha4", 0.10)
        self.declare_parameter("frame_id", "odom")

        self.sample_count = int(self.get_parameter("sample_count").value)
        self.alpha1 = float(self.get_parameter("alpha1").value)
        self.alpha2 = float(self.get_parameter("alpha2").value)
        self.alpha3 = float(self.get_parameter("alpha3").value)
        self.alpha4 = float(self.get_parameter("alpha4").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

        self.previous_pose: np.ndarray | None = None
        self.rng = np.random.default_rng()

        self.pose_array_pub = self.create_publisher(PoseArray, "motion_model_samples", 10)
        self.mean_pose_pub = self.create_publisher(PoseStamped, "motion_model_mean", 10)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_callback, 20)

        self.get_logger().info("motion_model_debug ready and listening on /odom")

    def odom_callback(self, msg: Odometry) -> None:
        current_pose = pose_from_odom(msg)
        if self.previous_pose is None:
            self.previous_pose = current_pose
            return

        delta_rot1, delta_trans, delta_rot2 = self.compute_motion_delta(self.previous_pose, current_pose)
        sampled_particles = self.sample_motion_model(self.previous_pose, delta_rot1, delta_trans, delta_rot2)
        self.publish_samples(sampled_particles, msg.header.stamp)

        self.previous_pose = current_pose

        self.get_logger().info(
            "delta_rot1=%.3f rad, delta_trans=%.3f m, delta_rot2=%.3f rad"
            % (delta_rot1, delta_trans, delta_rot2)
        )

    @staticmethod
    def compute_motion_delta(previous_pose: np.ndarray, current_pose: np.ndarray) -> tuple[float, float, float]:
        dx = current_pose[0] - previous_pose[0]
        dy = current_pose[1] - previous_pose[1]
        delta_trans = math.hypot(dx, dy)

        if delta_trans < 1e-9:
            delta_rot1 = 0.0
        else:
            delta_rot1 = normalize_angle(math.atan2(dy, dx) - previous_pose[2])

        delta_rot2 = normalize_angle(current_pose[2] - previous_pose[2] - delta_rot1)
        return delta_rot1, delta_trans, delta_rot2

    def sample_motion_model(
        self,
        previous_pose: np.ndarray,
        delta_rot1: float,
        delta_trans: float,
        delta_rot2: float,
    ) -> np.ndarray:
        particles = np.zeros((self.sample_count, 3), dtype=np.float32)

        rot1_var = self.alpha1 * delta_rot1 * delta_rot1 + self.alpha2 * delta_trans * delta_trans
        trans_var = self.alpha3 * delta_trans * delta_trans + self.alpha4 * (
            delta_rot1 * delta_rot1 + delta_rot2 * delta_rot2
        )
        rot2_var = self.alpha1 * delta_rot2 * delta_rot2 + self.alpha2 * delta_trans * delta_trans

        rot1_noise = self.rng.normal(0.0, math.sqrt(max(rot1_var, 1e-9)), size=self.sample_count)
        trans_noise = self.rng.normal(0.0, math.sqrt(max(trans_var, 1e-9)), size=self.sample_count)
        rot2_noise = self.rng.normal(0.0, math.sqrt(max(rot2_var, 1e-9)), size=self.sample_count)

        delta_rot1_hat = delta_rot1 - rot1_noise
        delta_trans_hat = delta_trans - trans_noise
        delta_rot2_hat = delta_rot2 - rot2_noise

        theta = previous_pose[2] + delta_rot1_hat
        particles[:, 0] = previous_pose[0] + delta_trans_hat * np.cos(theta)
        particles[:, 1] = previous_pose[1] + delta_trans_hat * np.sin(theta)
        particles[:, 2] = previous_pose[2] + delta_rot1_hat + delta_rot2_hat
        particles[:, 2] = np.arctan2(np.sin(particles[:, 2]), np.cos(particles[:, 2]))
        return particles

    def publish_samples(self, particles: np.ndarray, stamp) -> None:
        pose_array = PoseArray()
        pose_array.header.stamp = stamp
        pose_array.header.frame_id = self.frame_id

        for x, y, yaw in particles:
            pose_array.poses.append(self.pose_msg(float(x), float(y), float(yaw)))

        mean_pose = particles.mean(axis=0)
        mean_pose_msg = PoseStamped()
        mean_pose_msg.header = pose_array.header
        mean_pose_msg.pose = self.pose_msg(float(mean_pose[0]), float(mean_pose[1]), float(mean_pose[2]))

        self.pose_array_pub.publish(pose_array)
        self.mean_pose_pub.publish(mean_pose_msg)

    @staticmethod
    def pose_msg(x: float, y: float, yaw: float) -> Pose:
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotionModelDebugNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()