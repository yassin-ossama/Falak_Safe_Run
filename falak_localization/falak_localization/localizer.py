"""LiDAR + IMU localization: scan-to-scan ICP for translation, fused with IMU gyro for heading.

Publishes nav_msgs/Odometry on `odom_topic` and the odom -> base_link TF.
The IMU gives the initial guess for ICP (rotation) and is complementary-fused with the ICP yaw.
This is a starting point: drift is expected, and reducing it is part of the challenge
(scan-to-map matching, keyframes, better gating, ...).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster

from .icp import icp


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Localizer(Node):
    def __init__(self):
        super().__init__('lidar_imu_localizer')
        p = self.declare_parameter
        p('scan_topic', '/scan')
        p('imu_topic', '/imu/data')
        p('odom_topic', '/odom')
        p('odom_frame', 'odom')
        p('base_frame', 'base_link')
        p('lidar_x', 0.25)           # lidar offset from base_link (m), keep in sync with the URDF
        p('lidar_y', 0.0)
        p('max_range', 8.0)
        p('min_range', 0.15)
        p('voxel', 0.05)             # downsample grid (m)
        p('icp_max_dist', 0.4)
        p('icp_max_iter', 30)
        p('yaw_alpha', 0.98)         # weight of the IMU yaw in the complementary filter
        p('min_inliers', 30)
        g = self.get_parameter
        self.odom_frame, self.base_frame = g('odom_frame').value, g('base_frame').value
        self.lidar_off = np.array([g('lidar_x').value, g('lidar_y').value])
        self.pose = np.zeros(3)      # x, y, yaw in odom frame (base_link)
        self.prev_pts = None
        self.imu_yaw = 0.0           # integrated gyro yaw
        self.imu_yaw_at_prev_scan = 0.0
        self.last_imu_t = None
        self.have_imu = False
        self.pub = self.create_publisher(Odometry, g('odom_topic').value, 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Imu, g('imu_topic').value, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, g('scan_topic').value, self.on_scan, qos_profile_sensor_data)

    # --- IMU: integrate z gyro for heading --------------------------------
    def on_imu(self, m: Imu):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last_imu_t is not None:
            dt = t - self.last_imu_t
            if 0 < dt < 0.5:
                self.imu_yaw += m.angular_velocity.z * dt
        self.last_imu_t = t
        self.have_imu = True

    # --- LiDAR: scan matching ----------------------------------------------
    def to_points(self, scan: LaserScan):
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > max(scan.range_min, self.get_parameter('min_range').value)) \
            & (r < min(scan.range_max, self.get_parameter('max_range').value))
        pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1) + self.lidar_off  # base frame
        v = self.get_parameter('voxel').value
        if len(pts):
            _, keep = np.unique(np.floor(pts / v).astype(int), axis=0, return_index=True)
            pts = pts[keep]
        return pts

    def on_scan(self, scan: LaserScan):
        pts = self.to_points(scan)
        if self.prev_pts is None:
            self.prev_pts, self.imu_yaw_at_prev_scan = pts, self.imu_yaw
            self.publish(scan.header.stamp)
            return
        g = self.get_parameter
        d_imu = self.imu_yaw - self.imu_yaw_at_prev_scan if self.have_imu else 0.0
        res = icp(pts, self.prev_pts, init_yaw=d_imu, max_iter=g('icp_max_iter').value, max_dist=g('icp_max_dist').value)
        if res is not None and res[4] >= g('min_inliers').value:
            dx, dy, dyaw, _, _ = res
            if self.have_imu:
                a = g('yaw_alpha').value
                dyaw = a * d_imu + (1.0 - a) * dyaw      # complementary fusion of the heading increment
            c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
            self.pose[0] += c * dx - s * dy
            self.pose[1] += s * dx + c * dy
            self.pose[2] = wrap(self.pose[2] + dyaw)
        else:
            self.get_logger().warn('ICP failed or too few inliers; propagating IMU heading only', throttle_duration_sec=2.0)
            self.pose[2] = wrap(self.pose[2] + d_imu)
        self.prev_pts, self.imu_yaw_at_prev_scan = pts, self.imu_yaw
        self.publish(scan.header.stamp)

    def publish(self, stamp):
        x, y, yaw = self.pose
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, self.odom_frame, self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        self.pub.publish(o)
        t = TransformStamped()
        t.header, t.child_frame_id = o.header, self.base_frame
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(Localizer())
    rclpy.shutdown()
