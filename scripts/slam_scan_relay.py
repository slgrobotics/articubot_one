#!/usr/bin/env python3
"""Publish lidar scans with no-return rays that SLAM Toolbox can trace.

Run from a sourced Articubot One workspace with a LaserScan publisher on /scan.

    ros2 run articubot_one slam_scan_relay.py --ros-args -p mapping_range_m:=11.9

The node publishes on /scan_slam. Positive infinity becomes a finite reading
just beyond the mapping range when the scan's advertised limits allow it.
The node publishes exclusively on its output topic.
"""

from array import array
import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class SlamScanRelay(Node):
    def __init__(self):
        super().__init__('slam_scan_relay')
        self.declare_parameter(
            'input_topic', '/scan', ParameterDescriptor(read_only=True))
        self.declare_parameter(
            'output_topic', 'scan_slam', ParameterDescriptor(read_only=True))
        self.declare_parameter(
            'mapping_range_m', 11.9, ParameterDescriptor(read_only=True))
        input_topic = self.resolve_topic_name(self.get_parameter('input_topic').value)
        output_topic = self.resolve_topic_name(self.get_parameter('output_topic').value)
        self.mapping_range = self.get_parameter('mapping_range_m').value
        if input_topic == output_topic:
            raise ValueError('input_topic and output_topic must resolve to different topics')
        if not math.isfinite(self.mapping_range) or self.mapping_range <= 0:
            raise ValueError('mapping_range_m must be finite and positive')

        # Use the actual float32 transmitted on LaserScan so the bounds check
        # also covers rounding at either end of the usable interval.
        self.no_return_range = array('f', [self.mapping_range + 0.01])[0]
        if not math.isfinite(self.no_return_range) or self.no_return_range <= self.mapping_range:
            raise ValueError('mapping_range_m cannot be represented with a float32 margin')

        self.get_logger().info(
            f'input_topic={input_topic}, output_topic={output_topic}, '
            f'mapping_range_m={self.mapping_range:g}, '
            f'no_return_range_m={self.no_return_range:.6g}, '
            f'use_sim_time={self.get_parameter("use_sim_time").value}')
        # A reliable publisher can serve reliable and best-effort subscribers.
        self.publisher = self.create_publisher(LaserScan, output_topic, 5)
        self.subscription = self.create_subscription(
            LaserScan, input_topic, self.relay, qos_profile_sensor_data)

    def relay(self, scan):
        if math.inf in scan.ranges:
            if scan.range_min < self.mapping_range < self.no_return_range < scan.range_max:
                scan.ranges = array(
                    'f', (self.no_return_range if reading == math.inf else reading
                          for reading in scan.ranges))
            else:
                self.get_logger().warning(
                    f'Relaying no-returns as-is. Mapping range {self.mapping_range:g} m '
                    f'and its encoded value {self.no_return_range:.6g} m must fit inside '
                    f'the sensor limits ({scan.range_min:.6g}, {scan.range_max:.6g}) m.',
                    throttle_duration_sec=30.0)
        self.publisher.publish(scan)


def main(args=None):
    with rclpy.init(args=args):
        node = SlamScanRelay()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()


if __name__ == '__main__':
    main()
