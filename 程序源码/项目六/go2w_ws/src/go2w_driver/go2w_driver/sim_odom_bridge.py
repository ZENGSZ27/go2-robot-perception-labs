#!/usr/bin/env python3
"""Unitree Go2-W Gazebo odometry bridge with realistic Nav2/AMCL covariances."""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class Go2WSimOdomBridge(Node):
    def __init__(self):
        super().__init__('go2w_sim_odom_bridge')
        self.declare_parameter('publish_tf', True)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.sub = self.create_subscription(Odometry, '/odom/gazebo', self.cb, 20)
        self._init_xy = None
        self._logged = False
        self.get_logger().info(
            f'Started Go2WSimOdomBridge (/odom/gazebo -> /odom, publish_tf={self.publish_tf})'
        )

    def cb(self, msg: Odometry):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        q = msg.pose.pose.orientation

        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        if self._init_xy is None:
            self._init_xy = (px, py)
        ox = px - self._init_xy[0]
        oy = py - self._init_xy[1]

        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)

        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_footprint'
            t.transform.translation.x = ox
            t.transform.translation.y = oy
            t.transform.translation.z = 0.0
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(t)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = ox
        out.pose.pose.position.y = oy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.pose.covariance[0] = 0.01
        out.pose.covariance[7] = 0.01
        out.pose.covariance[14] = 0.05
        out.pose.covariance[21] = 0.02
        out.pose.covariance[28] = 0.02
        out.pose.covariance[35] = 0.01
        out.twist = msg.twist
        out.twist.covariance[0] = 0.02
        out.twist.covariance[7] = 0.02
        out.twist.covariance[35] = 0.01
        self.odom_pub.publish(out)

        if not self._logged:
            self._logged = True
            self.get_logger().info(f'First Gazebo odom received! origin=({px:.2f}, {py:.2f}), yaw={yaw:.2f}')


def main():
    rclpy.init()
    node = Go2WSimOdomBridge()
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
