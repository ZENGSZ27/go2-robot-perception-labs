#!/usr/bin/env python3
"""Safety monitor and velocity multiplexer for Unitree Go2-W competition.

Arbitrates between /cmd_vel_dock (active during precision docking) and Nav2
/cmd_vel_smoothed, enforces E-Stop, geofence bounds, close-front obstacle
brake, velocity clamping, and command timeout watchdogs before publishing /cmd_vel.
"""
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def check_geofence(x: float, y: float, x_min: float, x_max: float, y_min: float, y_max: float) -> bool:
    """Return True if (x, y) stays strictly inside arena geofence bounds."""
    return (x_min <= x <= x_max) and (y_min <= y <= y_max)


def footprint_in_bounds(x, y, yaw, bounds, half_x, half_y):
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    dx, dy = half_x * c + half_y * s, half_x * s + half_y * c
    return (check_geofence(x - dx, y - dy, *bounds)
            and check_geofence(x + dx, y + dy, *bounds))


def cloud_blocks_motion(points, half_x, half_y, vx, vy, yaw_rate, margin=0.10, min_z=0.10, rot_margin=0.05):
    x, y, z = points.T
    valid = np.isfinite(points).all(axis=1) & (z >= min_z) & (z <= 0.90)
    outside = (np.abs(x) > half_x) | (np.abs(y) > half_y)
    front = (x > half_x) & (x <= half_x + margin) & (np.abs(y) <= half_y)
    back = (x < -half_x) & (x >= -(half_x + margin)) & (np.abs(y) <= half_y)
    left = (y > half_y) & (y <= half_y + margin) & (np.abs(x) <= half_x)
    right = (y < -half_y) & (y >= -(half_y + margin)) & (np.abs(x) <= half_x)
    rot_hit = outside & (np.hypot(x, y) <= math.hypot(half_x, half_y) + rot_margin)
    return bool(np.any(valid & (((vx > 0) & front) | ((vx < 0) & back)
                                | ((vy > 0) & left) | ((vy < 0) & right)
                                | ((abs(yaw_rate) > 0.02) & rot_hit))))


def compute_front_min_distance(
    ranges: np.ndarray,
    angle_min: float,
    angle_increment: float,
    cone_half_rad: float = math.radians(28.0),
    sensor_noise_floor: float = 0.12,
) -> float:
    """Return closest valid return in front cone of base_footprint."""
    n = len(ranges)
    if n == 0:
        return float('inf')
    angles = angle_min + np.arange(n, dtype=np.float64) * angle_increment
    angles = np.arctan2(np.sin(angles), np.cos(angles))
    mask = np.isfinite(ranges) & (ranges > sensor_noise_floor) & (np.abs(angles) <= cone_half_rad)
    if not np.any(mask):
        return float('inf')
    return float(np.min(ranges[mask]))


def apply_safety_filters(
    vx: float,
    vy: float,
    vyaw: float,
    estop: bool,
    in_geofence: bool,
    front_min_dist: float,
    emergency_stop_dist: float = 0.36,
    max_vx: float = 0.25,
    max_vy: float = 0.15,
    max_vyaw: float = 0.50,
):
    """Apply E-Stop, geofence, close obstacle braking, and speed limits."""
    reason = ''
    if estop:
        return 0.0, 0.0, 0.0, 'ESTOP_ACTIVE'
    if not in_geofence:
        return 0.0, 0.0, 0.0, 'GEOFENCE_BREACH'

    vx_out = max(-max_vx, min(max_vx, float(vx)))
    vy_out = max(-max_vy, min(max_vy, float(vy)))
    vyaw_out = max(-max_vyaw, min(max_vyaw, float(vyaw)))

    if vx_out > 0.0 and front_min_dist < emergency_stop_dist:
        vx_out = 0.0
        reason = f'CLOSE_OBSTACLE({front_min_dist:.2f}m)'

    return vx_out, vy_out, vyaw_out, reason


class Go2WSafetyMonitor(Node):
    def __init__(self):
        super().__init__('go2w_safety_monitor')

        self.declare_parameter('nav_cmd_topic', '/cmd_vel_smoothed')
        self.declare_parameter('dock_cmd_topic', '/cmd_vel_dock')
        self.declare_parameter('out_cmd_topic', '/cmd_vel')
        self.declare_parameter('max_vx', 0.25)
        self.declare_parameter('max_vy', 0.15)
        self.declare_parameter('max_vyaw', 0.50)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('geofence_enabled', True)
        self.declare_parameter('geofence_x_min', -2.02)
        self.declare_parameter('geofence_x_max', 2.02)
        self.declare_parameter('geofence_y_min', -1.42)
        self.declare_parameter('geofence_y_max', 1.42)
        self.declare_parameter('emergency_obstacle_dist', 0.36)
        self.declare_parameter('require_live_sensors', False)
        self.declare_parameter('scan_timeout', 0.6)
        self.declare_parameter('cloud_timeout', 1.0)
        self.declare_parameter('chassis_half_x', 0.38)
        self.declare_parameter('chassis_half_y', 0.25)

        self.nav_cmd_topic = str(self.get_parameter('nav_cmd_topic').value)
        self.dock_cmd_topic = str(self.get_parameter('dock_cmd_topic').value)
        self.out_cmd_topic = str(self.get_parameter('out_cmd_topic').value)
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_vyaw = float(self.get_parameter('max_vyaw').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.geofence_enabled = bool(self.get_parameter('geofence_enabled').value)
        self.gx_min = float(self.get_parameter('geofence_x_min').value)
        self.gx_max = float(self.get_parameter('geofence_x_max').value)
        self.gy_min = float(self.get_parameter('geofence_y_min').value)
        self.gy_max = float(self.get_parameter('geofence_y_max').value)
        self.emergency_dist = float(self.get_parameter('emergency_obstacle_dist').value)
        self.require_live_sensors = self.get_parameter('require_live_sensors').value
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.cloud_timeout = float(self.get_parameter('cloud_timeout').value)
        self.half_x = self.get_parameter('chassis_half_x').value
        self.half_y = self.get_parameter('chassis_half_y').value

        self.cmd_pub = self.create_publisher(Twist, self.out_cmd_topic, 10)
        self.estop_pub = self.create_publisher(Bool, '/safety/estop', 10)
        self.fault_pub = self.create_publisher(String, '/safety/fault', 10)
        self.status_pub = self.create_publisher(String, '/safety/status', 10)

        self.create_subscription(Twist, self.nav_cmd_topic, self.nav_cb, 10)
        self.create_subscription(Twist, self.dock_cmd_topic, self.dock_cb, 10)
        self.create_subscription(String, '/docking/status', self.dock_status_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        if self.require_live_sensors:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_subscription(PointCloud2, '/utlidar/cloud_synced', self.cloud_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, '/safety/estop_in', self.estop_in_cb, 10)

        self.create_service(Trigger, '/safety/trigger_estop', self.trigger_estop_srv)
        self.create_service(Trigger, '/safety/reset_estop', self.reset_estop_srv)

        self._nav_cmd = Twist()
        self._nav_t = 0.0
        self._dock_cmd = Twist()
        self._dock_t = 0.0
        self._dock_running = False
        self._estop = False
        self._pose_xy = None
        self._front_min_dist = float('inf')
        self._scan_time = -math.inf
        self._cloud_time = -math.inf
        self._cloud = np.empty((0, 3))

        self.create_timer(0.05, self.loop)
        self.get_logger().info(
            f'Go2WSafetyMonitor active: ({self.nav_cmd_topic}, {self.dock_cmd_topic}) -> {self.out_cmd_topic}, '
            f'geofence=[{self.gx_min},{self.gx_max}]x[{self.gy_min},{self.gy_max}]'
        )

    def nav_cb(self, msg: Twist):
        self._nav_cmd = msg
        self._nav_t = time.monotonic()

    def dock_cb(self, msg: Twist):
        self._dock_cmd = msg
        self._dock_t = time.monotonic()

    def dock_status_cb(self, msg: String):
        try:
            self._dock_running = (json.loads(msg.data).get('state') == 'RUNNING')
        except Exception:
            self._dock_running = False

    def pose_cb(self, msg: PoseWithCovarianceStamped):
        self._pose_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def scan_cb(self, msg: LaserScan):
        if len(msg.ranges) and any(math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges):
            self._scan_time = time.monotonic()
        self._front_min_dist = compute_front_min_distance(
            np.asarray(msg.ranges, dtype=np.float32),
            msg.angle_min,
            msg.angle_increment,
        )

    def cloud_cb(self, msg: PointCloud2):
        layout = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
        if (msg.header.frame_id != 'base_footprint' or msg.is_bigendian
                or msg.height != 1 or msg.point_step != 12
                or layout != [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1)]
                or len(msg.data) != 12 * msg.width or msg.width == 0):
            return
        points = np.frombuffer(msg.data, dtype='<f4').reshape(-1, 3)
        if np.isfinite(points).all(axis=1).any():
            self._cloud = points
            self._cloud_time = time.monotonic()

    def real_motion_check(self, now, vx, vy, vyaw):
        if now - self._scan_time > self.scan_timeout or now - self._cloud_time > self.cloud_timeout:
            return 'SENSOR_STALE'
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return 'LOCALIZATION_TF_MISSING'
        age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds * 1e-9
        if not -0.75 <= age <= 0.75:
            return 'LOCALIZATION_TF_STALE'
        t, q = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        bounds = self.gx_min, self.gx_max, self.gy_min, self.gy_max
        if self.geofence_enabled:
            for dt in (0.0, 0.4):
                if not footprint_in_bounds(t.x + dt*(c*vx - s*vy), t.y + dt*(s*vx + c*vy),
                                           yaw + dt*vyaw, bounds, self.half_x, self.half_y):
                    return 'FOOTPRINT_GEOFENCE'
        if cloud_blocks_motion(self._cloud, self.half_x, self.half_y, vx, vy, vyaw):
            return 'CLOSE_POINTCLOUD_OBSTACLE'
        return ''

    def estop_in_cb(self, msg: Bool):
        if msg.data and not self._estop:
            self.get_logger().error('External E-STOP asserted!')
        if msg.data:
            self.trigger_estop_srv(None, Trigger.Response())

    def trigger_estop_srv(self, request, response):
        self._estop = True
        self.cmd_pub.publish(Twist())
        self.estop_pub.publish(Bool(data=True))
        self.fault_pub.publish(String(data='ESTOP_TRIGGERED_SERVICE'))
        self.get_logger().error('E-STOP triggered via service!')
        response.success = True
        response.message = 'E-STOP activated'
        return response

    def reset_estop_srv(self, request, response):
        self._nav_t = self._dock_t = -math.inf
        self._estop = False
        self.estop_pub.publish(Bool(data=False))
        self.get_logger().info('E-STOP reset via service.')
        response.success = True
        response.message = 'E-STOP reset'
        return response

    def loop(self):
        now = time.monotonic()
        if self._dock_running and (now - self._dock_t) <= self.cmd_timeout:
            raw = self._dock_cmd
            source = 'dock'
        elif (now - self._nav_t) <= self.cmd_timeout:
            raw = self._nav_cmd
            source = 'nav'
        else:
            raw = Twist()
            source = 'idle'

        in_geofence = True
        if not self.require_live_sensors and self.geofence_enabled and self._pose_xy is not None:
            in_geofence = check_geofence(
                self._pose_xy[0], self._pose_xy[1], self.gx_min, self.gx_max, self.gy_min, self.gy_max
            )

        vx, vy, vyaw, reason = apply_safety_filters(
            raw.linear.x,
            raw.linear.y,
            raw.angular.z,
            self._estop,
            in_geofence,
            self._front_min_dist,
            emergency_stop_dist=self.emergency_dist,
            max_vx=self.max_vx,
            max_vy=self.max_vy,
            max_vyaw=self.max_vyaw,
        )
        if self.require_live_sensors and not self._estop:
            guard = self.real_motion_check(now, vx, vy, vyaw)
            if guard or reason:
                vx = vy = vyaw = 0.0
                reason = guard or reason
                in_geofence = reason != 'FOOTPRINT_GEOFENCE'

        out = Twist()
        out.linear.x = vx
        out.linear.y = vy
        out.angular.z = vyaw
        self.cmd_pub.publish(out)

        if reason:
            self.fault_pub.publish(String(data=reason))
        self.status_pub.publish(
            String(
                data=json.dumps({
                    'estop': self._estop,
                    'in_geofence': in_geofence,
                    'source': source,
                    'front_min_dist': round(self._front_min_dist, 3) if math.isfinite(self._front_min_dist) else None,
                    'reason': reason,
                    'ready': not self._estop and not reason,
                })
            )
        )


def main():
    rclpy.init()
    node = Go2WSafetyMonitor()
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
