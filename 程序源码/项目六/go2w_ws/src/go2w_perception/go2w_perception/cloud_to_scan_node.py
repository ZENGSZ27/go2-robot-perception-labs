#!/usr/bin/env python3
"""Unitree Go2-W competition PointCloud2 -> LaserScan perception node.

Transforms 3D PointCloud2 into base_footprint via TF2, removes self-chassis
envelope points, applies height [min_height, max_height] and range [range_min,
range_max] filtering, suppresses isolated 1D outlier spikes, bins into a
high-density LaserScan (720 beams by default), and clamps output timestamps
against the latest odom->base_footprint TF to eliminate MessageFilter drops.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, LaserScan
import tf2_ros


def filter_and_project_points(
    xyz: np.ndarray,
    R: np.ndarray,
    trans: np.ndarray,
    min_height: float,
    max_height: float,
    range_min: float,
    range_max: float,
    body_box_x: float,
    body_box_y: float,
    num_beams: int,
    angle_min: float,
    angle_increment: float,
    remove_isolated: bool = True,
) -> np.ndarray:
    """Transform 3D points, exclude chassis/floor/ceiling, project & denoise."""
    pts = (xyz @ R.T) + trans
    not_self = (np.abs(pts[:, 0]) > body_box_x) | (np.abs(pts[:, 1]) > body_box_y)
    r_vals = np.hypot(pts[:, 0], pts[:, 1])
    mask = (
        not_self
        & (pts[:, 2] >= min_height)
        & (pts[:, 2] <= max_height)
        & (r_vals >= range_min)
        & (r_vals <= range_max)
    )
    pts = pts[mask]
    r_vals = r_vals[mask]

    ranges = np.full(num_beams, float('inf'), dtype=np.float32)
    if pts.shape[0] > 0:
        angles = np.arctan2(pts[:, 1], pts[:, 0])
        idx = np.floor((angles - angle_min) / angle_increment).astype(np.int32)
        valid_idx = (idx >= 0) & (idx < num_beams)
        np.minimum.at(ranges, idx[valid_idx], r_vals[valid_idx])

    if not remove_isolated:
        return ranges

    clean = ranges.copy()
    for i in range(num_beams):
        ri = ranges[i]
        if not math.isfinite(ri):
            continue
        rl = ranges[(i - 1) % num_beams]
        rr = ranges[(i + 1) % num_beams]
        if math.isfinite(rl) and math.isfinite(rr):
            mid = 0.5 * (rl + rr)
            if abs(rl - rr) < 0.20 and abs(ri - mid) > 0.25:
                clean[i] = mid
        elif not math.isfinite(rl) and not math.isfinite(rr):
            rl2 = ranges[(i - 2) % num_beams]
            rr2 = ranges[(i + 2) % num_beams]
            if not math.isfinite(rl2) and not math.isfinite(rr2):
                clean[i] = float('inf')
    return clean


class Go2WCloudToScanNode(Node):
    def __init__(self):
        super().__init__('go2w_cloud_to_scan')

        self.declare_parameter('cloud_topic', '/lidar/scan')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('target_frame', 'base_footprint')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('min_height', 0.12)
        self.declare_parameter('max_height', 0.90)
        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('body_box_x', 0.42)
        self.declare_parameter('body_box_y', 0.28)
        self.declare_parameter('num_beams', 720)
        self.declare_parameter('scan_time', 0.1)
        self.declare_parameter('remove_isolated', True)

        self.cloud_topic = str(self.get_parameter('cloud_topic').value)
        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.target_frame = str(self.get_parameter('target_frame').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.body_box_x = float(self.get_parameter('body_box_x').value)
        self.body_box_y = float(self.get_parameter('body_box_y').value)
        self.num_beams = int(self.get_parameter('num_beams').value)
        self.scan_time = float(self.get_parameter('scan_time').value)
        self.remove_isolated = bool(self.get_parameter('remove_isolated').value)

        self.angle_min = -math.pi
        self.angle_increment = (2.0 * math.pi) / self.num_beams

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        reliable_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.scan_pub = self.create_publisher(LaserScan, self.scan_topic, reliable_qos)
        self.create_subscription(PointCloud2, self.cloud_topic, self.cloud_cb, reliable_qos)

        self._warned_tf = False
        self._last_stamp_ns = -1
        self._count = 0
        self.get_logger().info(
            f'Started Go2WCloudToScanNode: {self.cloud_topic} -> {self.scan_topic} '
            f'z=[{self.min_height}, {self.max_height}], range=[{self.range_min}, {self.range_max}], '
            f'beams={self.num_beams}'
        )

    def cloud_cb(self, msg: PointCloud2):
        source_frame = msg.header.frame_id
        try:
            tf = self.tf_buffer.lookup_transform(self.target_frame, source_frame, rclpy.time.Time())
            odom_tf = self.tf_buffer.lookup_transform(self.odom_frame, self.target_frame, rclpy.time.Time())
            self._warned_tf = False
        except Exception as e:
            if not self._warned_tf:
                self.get_logger().warn(f'Waiting for TF {self.odom_frame}->{self.target_frame}->{source_frame}: {e}')
                self._warned_tf = True
            return

        msg_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        odom_ns = odom_tf.header.stamp.sec * 1_000_000_000 + odom_tf.header.stamp.nanosec
        use_stamp = odom_tf.header.stamp if (odom_ns > 0 and msg_ns > odom_ns) else msg.header.stamp
        use_ns = use_stamp.sec * 1_000_000_000 + use_stamp.nanosec
        if use_ns <= self._last_stamp_ns:
            return
        self._last_stamp_ns = use_ns

        num_pts = msg.width * msg.height
        if num_pts == 0 or msg.point_step < 12:
            return
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(num_pts, msg.point_step)
        xyz = raw[:, :12].copy().view(np.float32).reshape(num_pts, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if xyz.shape[0] == 0:
            return

        t = tf.transform.translation
        q = tf.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),       2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w),       2.0 * (y * z + x * w),       1.0 - 2.0 * (x * x + y * y)],
        ], dtype=np.float32)
        trans = np.array([t.x, t.y, t.z], dtype=np.float32)

        ranges = filter_and_project_points(
            xyz,
            R,
            trans,
            self.min_height,
            self.max_height,
            self.range_min,
            self.range_max,
            self.body_box_x,
            self.body_box_y,
            self.num_beams,
            self.angle_min,
            self.angle_increment,
            self.remove_isolated,
        )

        scan = LaserScan()
        scan.header.stamp = use_stamp
        scan.header.frame_id = self.target_frame
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_min + (self.num_beams - 1) * self.angle_increment
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = self.scan_time
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)

        self._count += 1
        if self._count == 1:
            hits = int(np.isfinite(ranges).sum())
            self.get_logger().info(
                f'First filtered /scan published: valid_rays={hits}/{self.num_beams}, frame={self.target_frame}'
            )


def main():
    rclpy.init()
    node = Go2WCloudToScanNode()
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
