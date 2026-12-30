#!/usr/bin/env python3
"""Python FSM mission controller for Unitree Go2-W outdoor delivery competition.

States:
  INIT -> LOCALIZATION -> WAIT_START -> NAV_TO_A -> DOCK_A -> WAIT_A ->
  NAV_TO_B -> DOCK_B -> WAIT_B -> RETURN_HOME -> FINISH
Any E-Stop or critical timeout immediately transitions to EMERGENCY_STOP / FAULT.
"""
import json
import math
import os
import time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
import tf2_ros


def is_chassis_in_zone(
    x: float,
    y: float,
    yaw: float,
    zone: dict,
    half_x: float = 0.38,
    half_y: float = 0.25,
) -> bool:
    """Verify all 4 chassis corners project inside the target 1m x 1m zone."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    corners_local = [
        (half_x, half_y),
        (half_x, -half_y),
        (-half_x, -half_y),
        (-half_x, half_y),
    ]
    for lx, ly in corners_local:
        wx = x + lx * cy - ly * sy
        wy = y + lx * sy + ly * cy
        if not (zone['x_min'] <= wx <= zone['x_max'] and zone['y_min'] <= wy <= zone['y_max']):
            return False
    return True


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class CompetitionFSM(Node):
    def __init__(self):
        super().__init__('go2w_competition_fsm')

        default_wp = os.path.join(
            get_package_share_directory('go2w_navigation'), 'config', 'waypoints.yaml'
        )
        self.declare_parameter('waypoints_file', default_wp)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('max_nav_retries', 2)
        self.declare_parameter('dock_fallback_on_fail', False)
        self.declare_parameter('require_safety_ready', False)

        wp_file = str(self.get_parameter('waypoints_file').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.max_nav_retries = int(self.get_parameter('max_nav_retries').value)
        self.dock_fallback = bool(self.get_parameter('dock_fallback_on_fail').value)
        self.require_safety_ready = self.get_parameter('require_safety_ready').value
        self._safety_ready_time = -math.inf

        with open(wp_file, 'r', encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)

        self.arena = self.cfg['arena']
        self.waypoints = self.cfg['waypoints']
        self.zones = self.cfg['zones']
        self.dock_cfg = self.cfg['docking']
        self.max_duration_sec = float(self.cfg['mission']['max_duration_sec'])

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(String, '/mission/state', latched_qos)
        self.report_pub = self.create_publisher(String, '/mission/report', latched_qos)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.dock_start_cli = self.create_client(Trigger, '/docking/start')
        self.dock_cancel_cli = self.create_client(Trigger, '/docking/cancel')
        self.estop_cli = self.create_client(Trigger, '/safety/trigger_estop')
        self.bt_state_cli = self.create_client(GetState, '/bt_navigator/get_state')
        self.vs_state_cli = self.create_client(GetState, '/velocity_smoother/get_state')

        self.create_subscription(Bool, '/localization/ready', self.loc_ready_cb, latched_qos)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)
        self.create_subscription(String, '/docking/status', self.dock_status_cb, latched_qos)
        self.create_subscription(Bool, '/safety/estop', self.estop_cb, 10)
        if self.require_safety_ready:
            self.create_subscription(String, '/safety/status', self.safety_status_cb, 10)

        self.create_service(Trigger, '/mission/start', self.start_srv)
        self.create_service(Trigger, '/mission/abort', self.abort_srv)

        self.state = 'INIT'
        self.history = []
        self._state_enter_mono = time.monotonic()
        self._mission_start_mono = None
        self._leg_durations = {}
        self._report = {}

        self._loc_ready = False
        self._robot_pose = None
        self._dock_status = {'state': 'IDLE'}
        self._estop = False
        self._manual_start_requested = False

        self._nav_goal_handle = None
        self._nav_pending = False
        self._nav_result_status = None
        self._nav_retries = 0
        self._nav_retry_wait_until = 0.0
        self._bt_active = False
        self._vs_active = False
        self._bt_state_fut = None
        self._vs_state_fut = None
        self._last_lc_poll = 0.0
        self._dock_call_sent = False
        self._dock_call_future = None
        self._dock_seen_running = False

        self._enter_state('INIT')
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'CompetitionFSM initialized (auto_start={self.auto_start}, waypoints={wp_file})')

    def _enter_state(self, new_state: str):
        now = time.monotonic()
        if self.history and self.history[-1] != new_state:
            prev = self.history[-1]
            self._leg_durations[prev] = round(now - self._state_enter_mono, 2)
        self.state = new_state
        self.history.append(new_state)
        self._state_enter_mono = now
        self.state_pub.publish(String(data=new_state))
        self.get_logger().info(f'[FSM] -> {new_state}')

    def loc_ready_cb(self, msg: Bool):
        self._loc_ready = bool(msg.data)

    def amcl_cb(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        self._robot_pose = (float(p.position.x), float(p.position.y), quat_to_yaw(p.orientation))

    def dock_status_cb(self, msg: String):
        try:
            st = json.loads(msg.data)
            self._dock_status = st
            if st.get('state') == 'RUNNING':
                self._dock_seen_running = True
        except Exception:
            pass

    def estop_cb(self, msg: Bool):
        self._estop = bool(msg.data)

    def safety_status_cb(self, msg: String):
        try:
            ready = json.loads(msg.data).get('ready') is True
        except (ValueError, AttributeError):
            ready = False
        self._safety_ready_time = time.monotonic() if ready else -math.inf

    def start_conditions_met(self):
        return (self._loc_ready and not self._estop
                and (not self.require_safety_ready or time.monotonic() - self._safety_ready_time < 0.5))

    def start_srv(self, request, response):
        if self.state != 'WAIT_START' or not self.start_conditions_met():
            response.success = False
            response.message = f'Cannot start in {self.state}. Check localization and /safety/status.'
            return response
        self._manual_start_requested = True
        response.success = True
        response.message = f'Start requested (current state={self.state})'
        return response

    def abort_srv(self, request, response):
        self._cancel_active_actions()
        self._enter_state('EMERGENCY_STOP')
        response.success = True
        response.message = 'Mission aborted'
        return response

    def _cancel_active_actions(self):
        if self._nav_goal_handle is not None:
            try:
                self._nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._nav_goal_handle = None
        if self.dock_cancel_cli.service_is_ready():
            self.dock_cancel_cli.call_async(Trigger.Request())

    def _send_nav_goal(self, wp_name: str):
        wp = self.waypoints[wp_name]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wp['x'])
        goal.pose.pose.position.y = float(wp['y'])
        yaw = float(wp['yaw'])
        goal.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(yaw * 0.5)

        self._nav_pending = True
        self._nav_result_status = None
        self._nav_goal_handle = None
        self.get_logger().info(f'Sending Nav2 goal {wp_name}: ({wp["x"]:.2f}, {wp["y"]:.2f}, yaw={yaw:.2f})')
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().warn('Nav2 goal rejected!')
            self._nav_pending = False
            self._nav_result_status = GoalStatus.STATUS_ABORTED
            return
        self._nav_goal_handle = handle
        res_fut = handle.get_result_async()
        res_fut.add_done_callback(self._goal_result_cb)

    def _goal_result_cb(self, future):
        res = future.result()
        self._nav_pending = False
        self._nav_goal_handle = None
        self._nav_result_status = res.status if res else GoalStatus.STATUS_ABORTED

    def _handle_nav_state(self, wp_name: str, next_state: str):
        if time.monotonic() < self._nav_retry_wait_until:
            return
        if not self._nav_pending and self._nav_result_status is None:
            self._send_nav_goal(wp_name)
            return

        if self._nav_pending:
            return

        if self._nav_result_status == GoalStatus.STATUS_SUCCEEDED:
            self._nav_result_status = None
            self._enter_state(next_state)
            return

        # Retry transient failures with a 1.0s backoff
        if self._nav_retries < self.max_nav_retries:
            self._nav_retries += 1
            self._nav_result_status = None
            self._nav_retry_wait_until = time.monotonic() + 1.0
            self.get_logger().warn(f'Scheduling retry for {wp_name} ({self._nav_retries}/{self.max_nav_retries})')
        else:
            self._nav_result_status = None
            self.get_logger().error(f'Navigation to {wp_name} failed after retries -> FAULT')
            self._enter_state('FAULT')

    def _handle_dock_state(self, dock_key: str, next_state: str):
        if not self._dock_call_sent:
            if not self.dock_start_cli.service_is_ready():
                if (time.monotonic() - self._state_enter_mono) > 5.0:
                    self._enter_state('FAULT')
                return
            self._dock_call_sent = True
            self._dock_seen_running = False
            self._dock_status = {'state': 'STARTING'}
            self._dock_call_future = self.dock_start_cli.call_async(Trigger.Request())
            return

        if self._dock_call_future is not None:
            if not self._dock_call_future.done():
                return
            res = self._dock_call_future.result()
            self._dock_call_future = None
            if not res or not res.success:
                self.get_logger().warn(f'/docking/start rejected: {res.message if res else "none"}')
                self._dock_call_sent = False
                if self.dock_fallback:
                    self._enter_state(next_state)
                else:
                    self._enter_state('FAULT')
                return

        if not self._dock_seen_running and (time.monotonic() - self._state_enter_mono) < 0.25:
            return

        st = self._dock_status.get('state', 'IDLE')
        if st == 'SUCCEEDED':
            self._report[dock_key] = dict(self._dock_status)
            self._dock_call_sent = False
            self._enter_state(next_state)
        elif st == 'FAILED':
            self._report[dock_key] = dict(self._dock_status)
            self._dock_call_sent = False
            if self.dock_fallback:
                self.get_logger().warn(f'{dock_key} failed, continuing under fallback mode.')
                self._enter_state(next_state)
            else:
                self.get_logger().error(f'{dock_key} FAILED -> FAULT')
                self._enter_state('FAULT')

    def _get_map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            tr = tf.transform.translation
            rot = tf.transform.rotation
            return float(tr.x), float(tr.y), quat_to_yaw(rot)
        except Exception:
            return self._robot_pose

    def _record_zone_compliance(self, zone_key: str):
        pose = self._get_map_pose()
        if pose is None:
            return False
        x, y, yaw = pose
        ok = is_chassis_in_zone(
            x,
            y,
            yaw,
            self.zones[zone_key],
            float(self.arena['chassis_half_x']),
            float(self.arena['chassis_half_y']),
        )
        self._report[f'{zone_key}_pose'] = {'x': round(x, 3), 'y': round(y, 3), 'yaw_deg': round(math.degrees(yaw), 2)}
        self._report[f'{zone_key}_compliant'] = ok
        self.get_logger().info(
            f'Zone compliance [{zone_key}]: compliant={ok} at x={x:.3f}, y={y:.3f}, yaw={math.degrees(yaw):.1f}deg'
        )
        return ok

    def tick(self):
        if self.state in ('FINISH', 'EMERGENCY_STOP', 'FAULT'):
            return

        if self._estop:
            self._cancel_active_actions()
            self._enter_state('EMERGENCY_STOP')
            return

        if self._mission_start_mono is not None:
            elapsed = time.monotonic() - self._mission_start_mono
            if elapsed > self.max_duration_sec:
                self.get_logger().error(f'Mission exceeded {self.max_duration_sec:.0f}s time limit -> FAULT')
                self._cancel_active_actions()
                self._enter_state('FAULT')
                return

        if self.state == 'INIT':
            now = time.monotonic()
            if self._bt_state_fut is not None and self._bt_state_fut.done():
                res = self._bt_state_fut.result()
                self._bt_active = bool(res and res.current_state.id == LifecycleState.PRIMARY_STATE_ACTIVE)
                self._bt_state_fut = None
            if self._vs_state_fut is not None and self._vs_state_fut.done():
                res = self._vs_state_fut.result()
                self._vs_active = bool(res and res.current_state.id == LifecycleState.PRIMARY_STATE_ACTIVE)
                self._vs_state_fut = None
            if (now - self._last_lc_poll) >= 0.4:
                self._last_lc_poll = now
                if not self._bt_active and self._bt_state_fut is None and self.bt_state_cli.service_is_ready():
                    self._bt_state_fut = self.bt_state_cli.call_async(GetState.Request())
                if not self._vs_active and self._vs_state_fut is None and self.vs_state_cli.service_is_ready():
                    self._vs_state_fut = self.vs_state_cli.call_async(GetState.Request())
            if (
                self.nav_client.server_is_ready()
                and self.dock_start_cli.service_is_ready()
                and self._bt_active
                and self._vs_active
            ):
                self._enter_state('LOCALIZATION')
            return

        if self.state == 'LOCALIZATION':
            if self._loc_ready and (self._get_map_pose() is not None):
                self._enter_state('WAIT_START')
            return

        if self.state == 'WAIT_START':
            start_requested = self.auto_start or self._manual_start_requested
            self._manual_start_requested = False
            if start_requested and self.start_conditions_met():
                self._mission_start_mono = time.monotonic()
                self._nav_result_status = None
                self._nav_pending = False
                self._nav_retries = 0
                self._enter_state('NAV_TO_A')
            return

        if self.state == 'NAV_TO_A':
            self._handle_nav_state('P1_shelf_a', 'DOCK_A')
            return

        if self.state == 'DOCK_A':
            self._handle_dock_state('dock_a', 'WAIT_A')
            return

        if self.state == 'WAIT_A':
            if 'pickup_zone_a_compliant' not in self._report:
                self._record_zone_compliance('pickup_zone_a')
            if (time.monotonic() - self._state_enter_mono) >= float(self.dock_cfg['wait_seconds']):
                self._nav_result_status = None
                self._nav_pending = False
                self._nav_retries = 0
                self._enter_state('NAV_TO_B')
            return

        if self.state == 'NAV_TO_B':
            self._handle_nav_state('P2_shelf_b', 'DOCK_B')
            return

        if self.state == 'DOCK_B':
            self._handle_dock_state('dock_b', 'WAIT_B')
            return

        if self.state == 'WAIT_B':
            if 'dropoff_zone_b_compliant' not in self._report:
                self._record_zone_compliance('dropoff_zone_b')
            if (time.monotonic() - self._state_enter_mono) >= float(self.dock_cfg['wait_seconds']):
                self._nav_result_status = None
                self._nav_pending = False
                self._nav_retries = 0
                self._enter_state('RETURN_HOME')
            return

        if self.state == 'RETURN_HOME':
            self._handle_nav_state('P3_return_home', 'FINISH')
            if self.state == 'FINISH':
                self._record_zone_compliance('home_zone')
                total = round(time.monotonic() - self._mission_start_mono, 2) if self._mission_start_mono else 0.0
                self._report['history'] = self.history
                self._report['leg_durations_sec'] = self._leg_durations
                self._report['total_elapsed_sec'] = total
                report_str = json.dumps(self._report, indent=2)
                self.report_pub.publish(String(data=report_str))
                self.get_logger().info(f'COMPETITION MISSION FINISHED in {total:.2f}s!\n{report_str}')


def main():
    rclpy.init()
    node = CompetitionFSM()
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
