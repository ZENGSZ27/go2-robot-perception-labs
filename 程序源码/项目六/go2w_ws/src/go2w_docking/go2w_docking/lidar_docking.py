#!/usr/bin/env python3
"""Markerless 2D LiDAR RANSAC precision shelf docking node for Unitree Go2-W.

Extracts front-sector LaserScan points facing the shelf, fits the dominant
planar shelf front edge via deterministic RANSAC + TLS refinement, and runs a
20 Hz closed-loop controller on /cmd_vel_dock to achieve |e_d| <= 0.02 m and
|e_theta| <= 2.0 deg without any visual fiducials or external markers.
"""
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger


def extract_front_sector_points(
    ranges: np.ndarray,
    angle_min: float,
    angle_increment: float,
    fov_half_rad: float = math.radians(35.0),
    r_min: float = 0.20,
    r_max: float = 1.80,
) -> np.ndarray:
    """Convert front-sector LaserScan rays (in base_footprint) into (N, 2) XY points."""
    n = len(ranges)
    if n == 0:
        return np.empty((0, 2), dtype=np.float64)
    angles = angle_min + np.arange(n, dtype=np.float64) * angle_increment
    # Wrap to [-pi, pi]
    angles = np.arctan2(np.sin(angles), np.cos(angles))
    mask = (
        np.isfinite(ranges)
        & (ranges >= r_min)
        & (ranges <= r_max)
        & (np.abs(angles) <= fov_half_rad)
    )
    if not np.any(mask):
        return np.empty((0, 2), dtype=np.float64)
    r_sel = ranges[mask].astype(np.float64)
    a_sel = angles[mask]
    return np.column_stack([r_sel * np.cos(a_sel), r_sel * np.sin(a_sel)])


def fit_shelf_line_ransac(
    points_xy: np.ndarray,
    inlier_thresh: float = 0.025,
    max_iters: int = 80,
    min_points: int = 10,
):
    """Fit dominant front shelf line ax + by + c = 0 (a^2 + b^2 = 1, normal toward +X).

    Returns (distance_m, normal_angle_rad, inlier_count) or None if insufficient points.
    """
    n = points_xy.shape[0]
    if n < min_points:
        return None

    rng = np.random.default_rng(42)
    best_inliers = None
    best_count = 0

    for _ in range(max_iters):
        i0, i1 = rng.choice(n, size=2, replace=False)
        p0, p1 = points_xy[i0], points_xy[i1]
        dp = p1 - p0
        seg_len = math.hypot(dp[0], dp[1])
        if seg_len < 0.08:
            continue
        # Unit normal orthogonal to p1 - p0
        nx, ny = -dp[1] / seg_len, dp[0] / seg_len
        dists = np.abs((points_xy[:, 0] - p0[0]) * nx + (points_xy[:, 1] - p0[1]) * ny)
        inliers = dists <= inlier_thresh
        cnt = int(np.sum(inliers))
        if cnt > best_count:
            best_count = cnt
            best_inliers = inliers

    if best_inliers is None or best_count < min_points:
        return None

    pts_in = points_xy[best_inliers]
    mean = np.mean(pts_in, axis=0)
    centered = pts_in - mean
    cov = np.cov(centered.T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    # Normal corresponds to smallest eigenvalue
    normal = eigvecs[:, int(np.argmin(eigvals))]
    a, b = float(normal[0]), float(normal[1])
    # Orient normal away from origin (toward the shelf ahead of robot)
    if a * float(mean[0]) + b * float(mean[1]) < 0.0:
        a, b = -a, -b

    # Reject walls that aren't roughly facing the robot (within +/- 55 deg)
    if a < 0.57:
        return None

    distance = float(a * mean[0] + b * mean[1])
    angle = float(math.atan2(b, a))
    return distance, angle, best_count


class Go2WLidarDocking(Node):
    def __init__(self):
        super().__init__('go2w_lidar_docking')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_dock')
        self.declare_parameter('target_distance', 0.55)
        self.declare_parameter('dist_tol', 0.02)
        self.declare_parameter('angle_tol_deg', 2.0)
        self.declare_parameter('kp_d', 0.65)
        self.declare_parameter('kp_theta', 1.40)
        self.declare_parameter('max_vx', 0.12)
        self.declare_parameter('max_vyaw', 0.30)
        self.declare_parameter('min_vx', 0.03)
        self.declare_parameter('min_vyaw', 0.05)
        self.declare_parameter('fov_half_deg', 32.0)
        self.declare_parameter('min_inliers', 10)
        self.declare_parameter('settle_cycles', 5)
        self.declare_parameter('timeout_sec', 12.0)

        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.target_distance = float(self.get_parameter('target_distance').value)
        self.dist_tol = float(self.get_parameter('dist_tol').value)
        self.angle_tol_rad = math.radians(float(self.get_parameter('angle_tol_deg').value))
        self.kp_d = float(self.get_parameter('kp_d').value)
        self.kp_theta = float(self.get_parameter('kp_theta').value)
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vyaw = float(self.get_parameter('max_vyaw').value)
        self.min_vx = float(self.get_parameter('min_vx').value)
        self.min_vyaw = float(self.get_parameter('min_vyaw').value)
        self.fov_half_rad = math.radians(float(self.get_parameter('fov_half_deg').value))
        self.min_inliers = int(self.get_parameter('min_inliers').value)
        self.settle_cycles = int(self.get_parameter('settle_cycles').value)
        self.timeout_sec = float(self.get_parameter('timeout_sec').value)

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.status_pub = self.create_publisher(String, '/docking/status', latched_qos)

        self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, qos_profile_sensor_data)
        self.create_service(Trigger, '/docking/start', self.start_cb)
        self.create_service(Trigger, '/docking/cancel', self.cancel_cb)

        self._latest_scan = None
        self._state = 'IDLE'
        self._start_mono = 0.0
        self._settle_count = 0
        self._last_err = {'e_d': 0.0, 'e_theta_deg': 0.0, 'distance': 0.0, 'inliers': 0}
        self._publish_status('IDLE')

        self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            f'Go2WLidarDocking ready: target_d={self.target_distance:.2f}m, '
            f'tol=(+/-{self.dist_tol*100:.1f}cm, +/-{math.degrees(self.angle_tol_rad):.1f}deg)'
        )

    def _publish_status(self, state: str):
        self._state = state
        payload = {'state': state, **self._last_err}
        self.status_pub.publish(String(data=json.dumps(payload)))

    def scan_cb(self, msg: LaserScan):
        self._latest_scan = msg

    def start_cb(self, request, response):
        if self._latest_scan is None:
            response.success = False
            response.message = 'No /scan received yet'
            return response
        self._start_mono = time.monotonic()
        self._settle_count = 0
        self._publish_status('RUNNING')
        self.get_logger().info('Precision LiDAR docking started.')
        response.success = True
        response.message = 'Docking started'
        return response

    def cancel_cb(self, request, response):
        if self._state == 'RUNNING':
            self.cmd_pub.publish(Twist())
            self._publish_status('IDLE')
        response.success = True
        response.message = 'Docking cancelled'
        return response

    def _shape_vel(self, err: float, kp: float, max_v: float, min_v: float, tol: float) -> float:
        if abs(err) <= tol * 0.5:
            return 0.0
        raw = kp * err
        if abs(raw) < min_v:
            raw = math.copysign(min_v, err)
        return max(-max_v, min(max_v, raw))

    def control_loop(self):
        if self._state != 'RUNNING':
            return

        if (time.monotonic() - self._start_mono) > self.timeout_sec:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn(f'Docking timed out after {self.timeout_sec:.1f}s: {self._last_err}')
            self._publish_status('FAILED')
            return

        if self._latest_scan is None:
            return

        scan = self._latest_scan
        pts = extract_front_sector_points(
            np.asarray(scan.ranges, dtype=np.float32),
            scan.angle_min,
            scan.angle_increment,
            fov_half_rad=self.fov_half_rad,
            r_min=max(0.18, scan.range_min),
            r_max=min(1.40, scan.range_max),
        )
        fit = fit_shelf_line_ransac(pts, min_points=self.min_inliers)
        if fit is None:
            self.cmd_pub.publish(Twist())
            return

        dist, angle, inliers = fit
        e_d = dist - self.target_distance
        e_theta = angle
        self._last_err = {
            'distance': round(dist, 4),
            'e_d': round(e_d, 4),
            'e_theta_deg': round(math.degrees(e_theta), 3),
            'inliers': inliers,
        }

        if abs(e_d) <= self.dist_tol and abs(e_theta) <= self.angle_tol_rad:
            self._settle_count += 1
            self.cmd_pub.publish(Twist())
            if self._settle_count >= self.settle_cycles:
                self.get_logger().info(
                    f'Docking SUCCEEDED! d={dist:.3f}m (e_d={e_d:+.3f}m), '
                    f'e_theta={math.degrees(e_theta):+.2f}deg, inliers={inliers}'
                )
                self._publish_status('SUCCEEDED')
            return

        self._settle_count = 0
        tw = Twist()
        tw.linear.x = self._shape_vel(e_d, self.kp_d, self.max_vx, self.min_vx, self.dist_tol)
        tw.angular.z = self._shape_vel(e_theta, self.kp_theta, self.max_vyaw, self.min_vyaw, self.angle_tol_rad)
        self.cmd_pub.publish(tw)


def main():
    rclpy.init()
    node = Go2WLidarDocking()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
