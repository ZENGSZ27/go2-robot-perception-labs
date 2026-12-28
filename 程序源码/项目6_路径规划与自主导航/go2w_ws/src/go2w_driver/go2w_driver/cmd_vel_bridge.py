#!/usr/bin/env python3
"""Unitree Go2 EDU /cmd_vel -> Unitree SDK2 SportMode API bridge node.

Bridges standard ROS 2 geometry_msgs/Twist velocity commands on /cmd_vel to
Unitree's /api/sport/request (unitree_api/msg/Request) using official API IDs:
  - MOVE = 1008 (json {"x": vx, "y": vy, "z": vyaw})
  - STOPMOVE = 1003
  - BALANCESTAND = 1002
  - DAMP = 1001

In sim_mode:=true, republishes clamped Twist to sim_cmd_vel_topic instead of
sending hardware DDS requests. Includes watchdog timeout, deadband, velocity
clamping, keep-alive motion loop (Go2-W firmware stops after 1s without Move),
and E-Stop interruption via /safety/estop.
"""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from unitree_api.msg import Request
from unitree_go.msg import SportModeState

ROBOT_SPORT_API_ID_DAMP = 1001
ROBOT_SPORT_API_ID_BALANCESTAND = 1002
ROBOT_SPORT_API_ID_STOPMOVE = 1003
ROBOT_SPORT_API_ID_MOVE = 1008


# 接收平面速度指令。纵向、横向速度以米每秒计，绕竖直轴的角速度以弧度每秒计。
def clamp_twist(
    vx: float,
    vy: float,
    vyaw: float,
    max_vx: float = 0.25,
    max_vy: float = 0.15,
    max_vyaw: float = 0.50,
    deadband: float = 0.01,
):
    """Clamp planar velocities to safe bounds and zero out micro jitter."""
    vx = 0.0 if not math.isfinite(vx) else max(-max_vx, min(max_vx, float(vx)))
    vy = 0.0 if not math.isfinite(vy) else max(-max_vy, min(max_vy, float(vy)))
    vyaw = 0.0 if not math.isfinite(vyaw) else max(-max_vyaw, min(max_vyaw, float(vyaw)))
    if abs(vx) < deadband:
        vx = 0.0
    if abs(vy) < deadband:
        vy = 0.0
    if abs(vyaw) < deadband:
        vyaw = 0.0
    return vx, vy, vyaw


# 将请求类型、请求编号和运动参数打包为 Unitree 的运动服务消息。
def build_sport_request(api_id: int, req_id: int, param_dict=None) -> Request:
    """Build a Unitree API Request message matching official ros2_sport_client."""
    req = Request()
    req.header.identity.id = int(req_id)
    req.header.identity.api_id = int(api_id)
    req.parameter = json.dumps(param_dict, separators=(',', ':')) if param_dict is not None else ''
    return req


class Go2WCmdVelBridge(Node):
    # 启动时读取网卡、速度边界和超时参数，此后由订阅回调更新目标速度。
    def __init__(self):
        super().__init__('go2w_cmd_vel_bridge')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('sim_mode', False)
        self.declare_parameter('sim_cmd_vel_topic', '/sim/cmd_vel')
        self.declare_parameter('sport_request_topic', '/api/sport/request')
        self.declare_parameter('max_vx', 0.25)
        self.declare_parameter('max_vy', 0.15)
        self.declare_parameter('max_vyaw', 0.50)
        self.declare_parameter('min_vx', 0.0)
        self.declare_parameter('min_vyaw', 0.0)
        self.declare_parameter('deadband', 0.01)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('estop_damp', False)
        self.declare_parameter('sdk_interface', '')
        # Go2-W competition callers retain their existing SDK startup policy.
        self.declare_parameter('disable_onboard_obstacle_avoidance', False)
        self.declare_parameter('sport_timeout', 0.8)

        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.sim_mode = bool(self.get_parameter('sim_mode').value)
        self.sim_cmd_vel_topic = str(self.get_parameter('sim_cmd_vel_topic').value)
        self.sport_request_topic = str(self.get_parameter('sport_request_topic').value)
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_vyaw = float(self.get_parameter('max_vyaw').value)
        self.min_vx = float(self.get_parameter('min_vx').value)
        self.min_vyaw = float(self.get_parameter('min_vyaw').value)
        self.deadband = float(self.get_parameter('deadband').value)
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.estop_damp = bool(self.get_parameter('estop_damp').value)
        self.sport_timeout = float(self.get_parameter('sport_timeout').value)
        sdk_interface = self.get_parameter('sdk_interface').value
        self.sport_client = None
        if sdk_interface and not self.sim_mode:
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            from unitree_sdk2py.go2.sport.sport_client import SportClient

            ChannelFactoryInitialize(0, sdk_interface)
            if self.get_parameter('disable_onboard_obstacle_avoidance').value:
                try:
                    from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient
                    oac = ObstaclesAvoidClient()
                    oac.SetTimeout(1.0)
                    oac.Init()
                    if oac.SwitchGet() == (0, True):
                        oac.UseRemoteCommandFromApi(False)
                        oac.SwitchSet(False)
                        self.get_logger().info('Disabled Go2 onboard obstacles_avoid so Nav2 SportClient.Move works')
                except Exception as exc:
                    self.get_logger().warn(f'ObstaclesAvoid check skipped: {exc}')
            self.sport_client = SportClient()
            self.sport_client.SetTimeout(0.45)
            self.sport_client.Init()

        self.req_pub = self.create_publisher(Request, self.sport_request_topic, 10)
        self.sim_pub = self.create_publisher(Twist, self.sim_cmd_vel_topic, 10) if self.sim_mode else None

        self.create_subscription(Twist, self.cmd_vel_topic, self.cmd_cb, 10)
        self.create_subscription(Bool, '/safety/estop', self.estop_cb, 10)
        self.create_subscription(SportModeState, '/lf/sportmodestate', self.sport_state_cb, qos_profile_sensor_data)

        self._vx = 0.0
        self._vy = 0.0
        self._vyaw = 0.0
        self._last_cmd_mono = 0.0
        self._estop = False
        self._was_moving = False
        self._req_seq = 1
        self._sport_mode = None
        self._sport_time = -math.inf
        self._sport_error = 0
        self._last_sport_warn_mono = 0.0

        self.create_timer(1.0 / max(5.0, self.control_rate), self.control_loop)
        self.get_logger().info(
            f'Started Go2WCmdVelBridge (sim_mode={self.sim_mode}, max_vx={self.max_vx}, '
            f'max_vy={self.max_vy}, max_vyaw={self.max_vyaw}, rate={self.control_rate}Hz)'
        )

    def _next_id(self) -> int:
        val = self._req_seq
        self._req_seq += 1
        return val

    # 记录最近一次运动状态和错误码。控制定时器用它们检查反馈是否仍然有效。
    def sport_state_cb(self, msg: SportModeState):
        self._sport_mode = int(msg.mode)
        self._sport_time = time.monotonic()
        self._sport_error = int(msg.error_code)

    # 急停信号上升沿立即清空上一次指令，防止解除急停后恢复旧速度。
    def estop_cb(self, msg: Bool):
        new_estop = bool(msg.data)
        if new_estop and not self._estop:
            self.get_logger().error('E-STOP triggered in cmd_vel_bridge! Halting Go2-W immediately.')
            self._vx = self._vy = self._vyaw = 0.0
            self._was_moving = False
            self._send_stop(damp=self.estop_damp)
        elif not new_estop and self._estop:
            self.get_logger().info('E-STOP cleared in cmd_vel_bridge.')
        self._estop = new_estop

    # 速度回调只更新目标，周期性控制循环负责实际发送。
    def cmd_cb(self, msg: Twist):
        if self._estop:
            self._vx = self._vy = self._vyaw = 0.0
            return
        # 分别处理前后、侧向和转向分量，对接近零的微小输入应用死区。
        self._vx, self._vy, self._vyaw = clamp_twist(
            msg.linear.x,
            msg.linear.y,
            msg.angular.z,
            self.max_vx,
            self.max_vy,
            self.max_vyaw,
            self.deadband,
        )
        # 跨过起动阈值后沿用原方向，并把最低起动速度限制在最大允许值以内。
        if self.min_vx > 0.0 and abs(self._vx) >= 0.04:
            self._vx = math.copysign(max(abs(self._vx), min(self.min_vx, self.max_vx)), self._vx)
        # 原地转向使用单独的角速度门限，避免直行时同时抬高微小的转向量。
        elif self.min_vyaw > 0.0 and abs(self._vx) < 0.04 and abs(self._vyaw) >= 0.05:
            self._vyaw = math.copysign(max(abs(self._vyaw), min(self.min_vyaw, self.max_vyaw)), self._vyaw)
        # 以单调时钟判断指令是否过期，避免系统时间变化影响超时保护。
        self._last_cmd_mono = time.monotonic()

    def _send_stop(self, damp: bool = False):
        if self.sim_mode and self.sim_pub is not None:
            self.sim_pub.publish(Twist())
            return
        if self.sport_client is not None:
            # Send non-blocking zero velocity before potentially blocking RPC stop.
            self.sport_client.Move(0.0, 0.0, 0.0)
            code = self.sport_client.Damp() if damp else self.sport_client.StopMove()
            if code != 0:
                self.get_logger().error(f'Sport stop returned {code}')
            return
        api = ROBOT_SPORT_API_ID_DAMP if damp else ROBOT_SPORT_API_ID_STOPMOVE
        self.req_pub.publish(build_sport_request(api, self._next_id()))

    def _send_move(self, vx: float, vy: float, vyaw: float):
        if self.sim_mode and self.sim_pub is not None:
            tw = Twist()
            tw.linear.x = vx
            tw.linear.y = vy
            tw.angular.z = vyaw
            self.sim_pub.publish(tw)
            return
        if self.sport_client is not None:
            code = self.sport_client.Move(vx, vy, vyaw)
            if code != 0:
                self.get_logger().error(f'Sport Move returned {code}; zeroing buffered command')
                self._vx = self._vy = self._vyaw = 0.0
                self._was_moving = False
                self._last_cmd_mono = 0.0
            return
        req = build_sport_request(
            ROBOT_SPORT_API_ID_MOVE,
            self._next_id(),
            {'x': round(vx, 4), 'y': round(vy, 4), 'z': round(vyaw, 4)},
        )
        self.req_pub.publish(req)

    # 控制定时器先检查急停，再检查速度指令和机身反馈的时效性。
    def control_loop(self):
        if self._estop:
            return
        now = time.monotonic()
        # 启动后尚未收到指令或输入中断时，都按无有效速度处理。
        timed_out = (self._last_cmd_mono <= 0.0) or ((now - self._last_cmd_mono) > self.cmd_timeout)
        if self.sport_client is not None:
            sport_stale = (now - self._sport_time) > self.sport_timeout
            sport_err = self._sport_error not in (0, 100)  # Go2 EDU MCF V1.1.6+ reports 100 in normal Agile mode
            # 告警按时间节流。即使本轮不打印日志，状态异常仍会使速度归零。
            if (sport_stale or sport_err) and (not timed_out or self._was_moving) and (now - self._last_sport_warn_mono) >= 2.0:
                self._last_sport_warn_mono = now
                self.get_logger().warn(
                    f'Zeroing cmd_vel: sport_stale={sport_stale} (age={now - self._sport_time:.2f}s), '
                    f'sport_error={self._sport_error}'
                )
            timed_out = timed_out or sport_stale or sport_err
        # 输入过期或运动状态异常时，一并清除三个速度分量。
        if timed_out:
            self._vx = self._vy = self._vyaw = 0.0

        # 持续运动时周期发送速度；从运动切换到静止时单独发出停止请求。
        is_moving = (self._vx != 0.0) or (self._vy != 0.0) or (self._vyaw != 0.0)
        if is_moving:
            self._send_move(self._vx, self._vy, self._vyaw)
            self._was_moving = True
        elif self._was_moving:
            self._send_stop(damp=False)
            self._was_moving = False


def main():
    rclpy.init()
    node = Go2WCmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._send_stop(damp=False)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
