"""
Created by OpenAI GPT-6 (Codex) on 2026-12-25. This code was generated
by AI and likely has not been reviewed by a human.

Convert Dragger's rear-to-front F9P baseline to absolute ENU yaw.

The global EKF receives each accepted sample. For map alignment, send
navsat_transform only samples consistent with recent global odometry.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from ublox_ubx_msgs.msg import UBXNavRelPosNED


def heading_imu(msg, max_accuracy_deg, sigma_floor_deg):
    """Return a yaw-only measurement for the forward-aligned base, or None."""
    if not (msg.gnss_fix_ok and msg.diff_soln and msg.is_moving and msg.rel_pos_valid
            and msg.rel_pos_heading_valid and msg.carr_soln.status == 2
            and not msg.ref_pos_miss and not msg.ref_obs_miss):
        return None
    accuracy = msg.acc_heading / 100000.0
    if not 0 < accuracy <= max_accuracy_deg:
        return None

    yaw = math.radians(90.0 - msg.rel_pos_heading / 100000.0)
    out = Imu()
    out.header.stamp = msg.header.stamp
    out.header.frame_id = 'base_footprint'
    out.orientation.z = math.sin(yaw / 2)
    out.orientation.w = math.cos(yaw / 2)
    out.orientation_covariance[0] = out.orientation_covariance[4] = 1e6
    out.orientation_covariance[8] = math.radians(max(accuracy, sigma_floor_deg)) ** 2
    out.angular_velocity_covariance[0] = -1.0
    out.linear_acceleration_covariance[0] = -1.0
    return out


def aligned(heading, odom, tolerance_deg):
    """Compare two planar orientations, including across the ±pi boundary."""
    a, b = heading.orientation, odom.pose.pose.orientation
    if not math.isclose(math.hypot(b.z, b.w), 1.0, abs_tol=1e-3):
        return False
    delta = 2 * (math.atan2(a.z, a.w) - math.atan2(b.z, b.w))
    return abs(math.remainder(delta, math.tau)) <= math.radians(tolerance_deg)


class DraggerRtkHeading(Node):
    def __init__(self):
        super().__init__('dragger_rtk_heading')
        settings = {'max_accuracy_deg': 3.0, 'sigma_floor_deg': 1.5,
                    'max_age_sec': 0.5, 'alignment_tolerance_deg': 2.0}
        for key, default in settings.items():
            value = self.declare_parameter(key, default).value
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{key} must be positive and finite')
            settings[key] = value
        self.settings = settings
        self.last_stamp = 0
        self.last_itow = None
        self.odom = None
        self.heading = self.create_publisher(Imu, 'gps/heading', 10)
        self.alignment = self.create_publisher(Imu, 'gps/heading_aligned', 10)
        self.create_subscription(Odometry, 'odometry/global', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(UBXNavRelPosNED, 'gps/main/ubx_nav_rel_pos_ned',
                                 self.on_heading, qos_profile_sensor_data)
        self.get_logger().info(
            f"namespace={self.get_namespace()} input=gps/main/ubx_nav_rel_pos_ned "
            f"odom=odometry/global outputs=gps/heading,gps/heading_aligned "
            f"frame=base_footprint {settings}")

    def on_odom(self, msg):
        self.odom = msg

    def fresh(self, stamp, now):
        age = (now - Time.from_msg(stamp).nanoseconds) * 1e-9
        return 0 <= age <= self.settings['max_age_sec']

    def on_heading(self, msg):
        now = self.get_clock().now().nanoseconds
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (stamp <= self.last_stamp or msg.itow == self.last_itow
                or not self.fresh(msg.header.stamp, now)):
            return
        out = heading_imu(msg, self.settings['max_accuracy_deg'], self.settings['sigma_floor_deg'])
        if out is None:
            return
        self.last_stamp, self.last_itow = stamp, msg.itow
        self.heading.publish(out)
        # Keep the initial wheel-only yaw out of the geographic transform.
        if (self.odom is not None and self.fresh(self.odom.header.stamp, now)
                and aligned(out, self.odom, self.settings['alignment_tolerance_deg'])):
            self.alignment.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DraggerRtkHeading()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
