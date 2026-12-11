"""Obstacles straight from raw LiDAR scans, without FAST-LIO (teleop_raw mode).

Each scan is moved into the robot frame with the fixed, measured mount
(robot.yaml base_to_imu_*), cut to the self-filter, range and obstacle height
band, and published as /perception/obstacles in base_footprint. There is no
odometry: nothing is remembered between scans, so an obstacle that drops into
the near-field blind zone is forgotten. base_footprint is the robot's walking
frame at the floor; it is assumed level (the head is not compensated for body
pitch or roll while walking).
"""
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from diagnostic_msgs.msg import DiagnosticArray
from tf2_ros import StaticTransformBroadcaster
from .geometry import transform
from .raw_filter import RawObstacleFilter
from .ros_helpers import parameter, cloud, xyz, health, tf_message, spin


class RawObstacles(Node):
    def __init__(self):
        super().__init__('raw_obstacles')
        self.calibrated = parameter(self, 'calibration_confirmed', False)
        mount = transform(parameter(self, 'base_to_imu_xyz', [0., 0., 1.0]),
                          parameter(self, 'base_to_imu_xyzw', [0., 0., 0., 1.]))
        # The raw cloud is in the LiDAR frame, offset a few cm from the internal IMU.
        imu_to_lidar = transform(parameter(self, 'imu_to_lidar_xyz', [0., 0., 0.]))
        self.base_to_sensor = mount @ imu_to_lidar
        self.filter = RawObstacleFilter(
            self.base_to_sensor,
            parameter(self, 'self_filter_min', [-0.25, -0.35, -0.1]),
            parameter(self, 'self_filter_max', [0.25, 0.35, 1.8]),
            parameter(self, 'obstacle_min_height', 0.10),
            parameter(self, 'obstacle_max_height', 1.9),
            parameter(self, 'max_range', 15.0))
        topic = parameter(self, 'cloud_topic', '/g1/lidar/points')
        self.frame = 'g1_lidar'
        self.static_tf = StaticTransformBroadcaster(self)
        stamp = self.get_clock().now().to_msg()
        self.static_tf.sendTransform([
            tf_message('base_footprint', 'base_link', np.eye(4), stamp),
            tf_message('base_link', self.frame, self.base_to_sensor, stamp),
        ])
        self.obstacles = self.create_publisher(PointCloud2, '/perception/obstacles', 5)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/health/perception', 5)
        self.create_subscription(PointCloud2, topic, self.process, qos_profile_sensor_data)
        if not self.calibrated:
            self.get_logger().warning('Example mount geometry: perception will not authorize motion')
        self.get_logger().info(f'raw obstacles from {topic} (no FAST-LIO, no memory)')

    def process(self, scan):
        # Stamp with receipt time: the relay already restamps, and the gate checks freshness locally.
        stamp = self.get_clock().now().to_msg()
        try:
            selected = self.filter(xyz(scan))
            self.obstacles.publish(cloud(selected, 'base_footprint', stamp))
            health(self, self.diagnostics, 'perception', self.calibrated,
                   'fresh raw scan' if self.calibrated else 'uncalibrated mount', stamp)
        except (ValueError, TypeError) as exc:
            health(self, self.diagnostics, 'perception', False, str(exc), stamp)


def main():
    spin(RawObstacles)
