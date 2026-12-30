"""Go2 EDU 实机自主跟随核心安全逻辑与融合测距离线单元测试脚本。

无需连接实机即可验证以下五大核心模块：
  1. 四足起步死区补偿（min_vx=0.22m/s）与距离滞回防抖；
  2. 激光雷达地面拟合、单点噪点滤除与点簇障碍急停；
  3. 安全闸门 follow / hold / search 模式隔离与看门狗超时截断；
  4. 目标丢失后 360° 单向原地转圈搜索方向判定；
  5. 激光雷达投影测距与在线标定单目兜底测距精度。
"""
import math        # 数学函数库
import numpy as np # 数组与随机点云构造库

from real_guard import (
    command_gate,            # 硬件安全闸门
    compute_clearance,       # 聚类障碍净空计算
    compute_follow_command,  # 滞回与死区补偿速度整形
    compute_search_yaw,      # 原地转圈搜索角速度
)
from real_follow import estimate_target_range, rotation  # 融合测距与旋转矩阵


def test_breakaway_and_hysteresis():
    """测试 Go2 EDU 起步死区补偿与 1.70m/1.90m 距离滞回控制逻辑。"""
    # 场景 1：距离 1.50m 处于停稳区内，前进与转向速度均为 0
    vx, wz, fwd = compute_follow_command(1.5, 0.0, was_moving_fwd=False)
    assert vx == 0.0 and wz == 0.0 and not fwd

    # 场景 2：静止状态下距离 1.85m 未超过起步门限 1.90m，保持静止不抖动
    vx, wz, fwd = compute_follow_command(1.85, 0.0, was_moving_fwd=False)
    assert vx == 0.0 and not fwd

    # 场景 3：距离 2.05m 超过起步门限，速度跃升至 >=0.22m/s 以克服四足步态起步死区
    vx, wz, fwd = compute_follow_command(2.05, 0.0, was_moving_fwd=False)
    assert 0.22 <= vx <= 0.35 and fwd

    # 场景 4：已处于移动态时，1.80m 继续前进，进入 1.68m（<1.70m）平稳停止
    vx, wz, fwd = compute_follow_command(1.80, 0.0, was_moving_fwd=True)
    assert vx >= 0.22 and fwd
    vx, wz, fwd = compute_follow_command(1.68, 0.0, was_moving_fwd=True)
    assert vx == 0.0 and not fwd

    # 场景 5：偏角过大（0.60rad > 0.45rad）时停止前进，优先原地转向对准人体
    vx, wz, fwd = compute_follow_command(2.6, 0.60, was_moving_fwd=True)
    assert vx == 0.0 and wz >= 0.22 and not fwd


def test_clearance_rejects_single_noise_and_stops_on_cluster():
    """测试激光雷达地面自适应拟合、稀疏噪点滤除与真实障碍点簇急停。"""
    rng = np.random.default_rng(42)  # 固定随机种子保证测试可复现
    # 生成 200 个位于 z≈-0.35m 的平坦地面点云
    floor_pts = np.column_stack([
        rng.uniform(0.6, 4.0, 200),
        rng.uniform(-1.5, 1.5, 200),
        rng.normal(-0.35, 0.01, 200),
    ]).astype(np.float32)

    # 注入 2 个正前方散点噪点（<5 点）与 1 个机身包络内反射点，验证不会误触发避障停机
    noise = np.array([
        [0.70, 0.0, 0.10],
        [0.72, 0.05, 0.12],
        [0.10, 0.35, 0.05],
    ], dtype=np.float32)
    clr, flr, fn, sn, valid = compute_clearance(np.vstack([floor_pts, noise]))
    assert valid and -0.45 < flr < -0.25
    assert clr > 5.0 and fn == 2 and sn == 0

    # 在前方 0.55~0.59m 处注入 8 个真实障碍物点簇，验证立刻测出 <0.60m 净空
    obs = np.column_stack([
        rng.uniform(0.55, 0.59, 8),
        rng.uniform(-0.15, 0.15, 8),
        rng.uniform(0.05, 0.50, 8),
    ]).astype(np.float32)
    clr2, _, fn2, _, _ = compute_clearance(np.vstack([floor_pts, obs]))
    assert fn2 == 8 and clr2 < 0.60


def test_command_gate_follow_hold_and_circle_search():
    """测试安全闸门在 follow / hold / search 三种模式与看门狗超时下的硬约束行为。"""
    now = 100.0  # 模拟当前单调时钟基准时刻
    base_req = {
        'armed': True,             # 已武装允许运动
        'mode': 'follow',          # 正常跟随模式
        'heartbeat': now - 0.10,   # 心跳鲜活（0.10s <= 0.60s）
        'vision_time': now - 0.20, # 视觉帧鲜活（0.20s <= 1.50s）
        'distance': 2.4,           # 目标距离 2.4m
        'bearing': 0.15,           # 目标偏左 0.15rad
        'vx': 0.30,                # 请求前进速度 0.30m/s
        'wz': 0.30,                # 请求左转角速度 0.30rad/s
        'max_vx': 0.35,            # 线速度上限
        'max_wz': 0.60,            # 角速度上限
    }
    sensors = {
        'sport_time': now - 0.05,  # 运控话题鲜活
        'cloud_time': now - 0.10,  # 雷达点云鲜活
        'low_time': now - 0.05,    # 底层状态鲜活
        'state_ok': True,          # 倾角与电量健康
        'clearance': 1.8,          # 正前方净空 1.8m（无障碍）
    }
    # 正常跟随态：按请求输出安全速度
    v, w, reason = command_gate(now, base_req, sensors)
    assert reason == 'follow' and abs(v - 0.30) < 1e-6 and abs(w - 0.30) < 1e-6

    # 短暂 0.9s 相机抖动在 hold 模式下不触发硬故障撤防（硬上限 1.50s）
    hiccup_req = {**base_req, 'mode': 'hold', 'vision_time': now - 0.90}
    v, w, reason = command_gate(now, hiccup_req, sensors)
    assert reason == 'hold' and v == 0.0 and w == 0.0

    # 视觉线程真正卡死超过 1.50s：硬看门狗立刻截断输出并上报 stale_vision_time
    hung_req = {**base_req, 'vision_time': now - 1.60}
    v, w, reason = command_gate(now, hung_req, sensors)
    assert reason == 'stale_vision_time' and v == 0.0 and w == 0.0

    # 搜索模式：即使上层错误传入 vx=0.30，闸门也硬性强制 vx=0.0，仅放行 0.48rad/s 旋转
    search_req = {**base_req, 'mode': 'search', 'distance': 0.0, 'vx': 0.30, 'wz': 0.48}
    v, w, reason = command_gate(now, search_req, sensors)
    assert reason == 'search' and v == 0.0 and abs(w - 0.48) < 1e-6

    # 搜索模式净空 0.70m（>0.55m）允许原地转圈；0.50m（<=0.55m）自动暂停旋转
    mid_sens = {**sensors, 'clearance': 0.70}
    v, w, reason = command_gate(now, search_req, mid_sens)
    assert reason == 'search' and v == 0.0 and abs(w - 0.48) < 1e-6

    close_sens = {**sensors, 'clearance': 0.50}
    v, w, reason = command_gate(now, search_req, close_sens)
    assert reason == 'search_blocked' and v == 0.0 and w == 0.0


def test_continuous_circle_search_yaw():
    """测试 360° 原地转圈搜索优先朝最后消失侧向单向持续旋转。"""
    # 右侧消失（bearing < -0.05）-> 持续顺时针（-0.48rad/s）
    assert compute_search_yaw(1.0, last_bearing=-0.3, search_wz=0.48) == -0.48
    assert compute_search_yaw(10.0, last_bearing=-0.3, search_wz=0.48) == -0.48
    # 左侧消失（bearing >= -0.05）-> 持续逆时针（+0.48rad/s）
    assert compute_search_yaw(1.0, last_bearing=0.25, search_wz=0.48) == 0.48
    assert compute_search_yaw(10.0, last_bearing=0.25, search_wz=0.48) == 0.48


def test_range_lidar_and_mono_fallback():
    """测试激光雷达投影聚类测距及单目在线尺度兜底测距。"""
    rcam = rotation(0.0, -0.24, 0.0) @ rotation(-math.pi / 2, 0.0, -math.pi / 2)
    tcam = np.array([0.32715, -0.00003, 0.04297], dtype=np.float32)
    fx = 960.0 / (2.0 * math.tan(math.radians(100.0) / 2.0))

    # 构造位于正前方 2.5m 处的人体躯干点云簇（9 个点）
    person_pts = np.array(
        [[2.5, y, z] for y in (-0.1, 0.0, 0.1) for z in (0.4, 0.6, 0.8)],
        dtype=np.float32,
    )
    box = [420.0, 60.0, 540.0, 420.0]
    res = estimate_target_range(box, person_pts, 0.05, -0.35, rcam, tcam, fx)
    assert res is not None and res[3] == 'lidar' and abs(res[0] - 2.5) < 0.15

    # 模拟雷达短暂扫空（空点云），验证在线标定单目兜底误差 <0.15m
    scale = res[0] * (box[3] - box[1])
    res_cal = estimate_target_range(
        box, np.empty((0, 3), dtype=np.float32), 0.1, -0.35, rcam, tcam, fx,
        mono_scale=scale, last_lidar_age=0.8
    )
    assert res_cal is not None and res_cal[3] == 'mono_cal' and abs(res_cal[0] - 2.5) < 0.15


if __name__ == '__main__':
    # 依次执行全部 5 组离线单元测试
    test_breakaway_and_hysteresis()
    test_clearance_rejects_single_noise_and_stops_on_cluster()
    test_command_gate_follow_hold_and_circle_search()
    test_continuous_circle_search_yaw()
    test_range_lidar_and_mono_fallback()
    print('ALL_TESTS_PASSED')
