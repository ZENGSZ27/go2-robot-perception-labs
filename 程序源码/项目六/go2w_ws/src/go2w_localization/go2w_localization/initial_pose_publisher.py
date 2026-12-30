#!/usr/bin/env python3
"""Publishes initial competition start pose to AMCL and monitors convergence."""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool, String
import tf2_ros


class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__('go2w_initial_pose_publisher')

        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', -0.75)
        self.declare_parameter('initial_yaw', 1.5708)
        self.declare_parameter('max_pos_cov', 0.15)
        self.declare_parameter('max_yaw_cov', 0.10)
        self.declare_parameter('publish_delay', 1.5)

        self.initial_x = float(self.get_parameter('initial_x').value)
        self.initial_y = float(self.get_parameter('initial_y').value)
        self.initial_yaw = float(self.get_parameter('initial_yaw').value)
        self.max_pos_cov = float(self.get_parameter('max_pos_cov').value)
        self.max_yaw_cov = float(self.get_parameter('max_yaw_cov').value)
        self.publish_delay = float(self.get_parameter('publish_delay').value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.ready_pub = self.create_publisher(Bool, '/localization/ready', latched_qos)
        self.status_pub = self.create_publisher(String, '/localization/status', 10)

        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)

        self._start_mono = time.monotonic()
        self._sent_count = 0
        self._last_sent_mono = 0.0
        self._amcl_received = False
        self._pos_cov = 999.0
        self._yaw_cov = 999.0
        self._tf_ready = False
        self._ready = False

        self.create_timer(0.5, self.tick)
        self.get_logger().info(
            f'InitialPosePublisher ready: start=({self.initial_x:.2f}, {self.initial_y:.2f}, yaw={self.initial_yaw:.2f})'
        )

    def _publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = self.initial_x
        msg.pose.pose.position.y = self.initial_y
        msg.pose.pose.orientation.z = math.sin(self.initial_yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(self.initial_yaw * 0.5)
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.03
        self.init_pub.publish(msg)
        self._sent_count += 1
        self._last_sent_mono = time.monotonic()
        self.get_logger().info(
            f'Published /initialpose #{self._sent_count}: '
            f'({self.initial_x:.2f}, {self.initial_y:.2f}, yaw={self.initial_yaw:.2f})'
        )

    def amcl_cb(self, msg: PoseWithCovarianceStamped):
        self._amcl_received = True
        self._pos_cov = float(msg.pose.covariance[0] + msg.pose.covariance[7])
        self._yaw_cov = float(msg.pose.covariance[35])

    def tick(self):
        now = time.monotonic()
        try:
            self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            self._tf_ready = True
        except Exception:
            self._tf_ready = False

        # Re-publish initial pose up to 3 times until AMCL responds
        if not self._amcl_received and self._sent_count < 3:
            if (now - self._start_mono >= self.publish_delay) and (now - self._last_sent_mono >= 2.0):
                self._publish_initial_pose()

        converged = (
            self._amcl_received
            and self._tf_ready
            and (self._pos_cov <= self.max_pos_cov)
            and (self._yaw_cov <= self.max_yaw_cov)
        )
        if converged and not self._ready:
            self.get_logger().info(
                f'AMCL localization converged! pos_cov={self._pos_cov:.4f}, yaw_cov={self._yaw_cov:.4f}'
            )

        self._ready = converged
        self.ready_pub.publish(Bool(data=self._ready))
        self.status_pub.publish(
            String(
                data=json.dumps({
                    'ready': self._ready,
                    'amcl_received': self._amcl_received,
                    'tf_ready': self._tf_ready,
                    'pos_cov': round(self._pos_cov, 5),
                    'yaw_cov': round(self._yaw_cov, 5),
                })
            )
        )


def main():
    rclpy.init()
    node = InitialPosePublisher()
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
