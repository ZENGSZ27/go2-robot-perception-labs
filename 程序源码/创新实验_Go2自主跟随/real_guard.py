"""Go2 EDU 实机自主跟随底层安全闸门、激光雷达聚类避障与速度整形模块。

本模块为纯数学与控制逻辑层，不导入任何硬件驱动 SDK，
导入时绝不触发机器人动作，可独立运行离线单元测试，
并由独立安全守护进程 actuator 以 20Hz 实时调用。
"""
import math  # 标准数学库：提供 isfinite、cos、copysign 等安全数值运算
import numpy as np  # 数值计算库：用于三维点云矩阵滤波与快速分位数排序

# Go2 EDU 四足版 mcf 运控固件在健康状态下常见的非致命状态码白名单：
# 0=空闲正常，100=常规运行标记，1002=平衡站立过渡，1006/1013=内部子状态切换码
KNOWN_NONFATAL_SPORT_CODES = frozenset({0, 100, 1002, 1006, 1013})


def compute_clearance(
    pts: np.ndarray,              # 机身坐标系下的三维点云数组，形状为 (N, 3)
    last_floor: float = -0.34,    # 上一帧有效地面高度（米），用于稀疏帧兜底
    min_cluster_pts: int = 5,     # 判定真实障碍所需的最小点簇数量 k
    body_half_x: float = 0.48,    # Go2 EDU 机身纵向半长自遮挡掩码（米）
    body_half_y: float = 0.36,    # Go2 EDU 机身与步态横向半宽自遮挡掩码（含足端摆动包络）
):
    """基于相对地面高度与第 k 近点聚类计算正前方及贴身侧向安全净空。

    返回值: (综合净空 clearance_m, 地面高度 floor_z, 前方点数, 侧向点数, 地面是否有效)
    """
    # 1. 空点云保护：无点云输入时返回 -1.0，触发安全闸门停机
    if pts is None or len(pts) == 0:
        return -1.0, last_floor, 0, 0, False

    # 2. 剔除包含 NaN 或 Inf 的非法点，避免后续直方图或距离计算崩溃
    finite_mask = np.isfinite(pts).all(axis=1)
    pts = pts[finite_mask]
    # 有效点云总数不足 40 个时视为雷达帧异常，拒绝更新净空
    if len(pts) < 40:
        return -1.0, last_floor, 0, 0, False

    # 3. 自适应地面高度估计：默认沿用上一帧可靠高度，防止稀疏帧跳变
    floor = float(last_floor)
    floor_valid = False
    # 点数 >=80 时在机身系 Z∈[-0.85, 0.30]m 内按 2.5cm 分箱统计高度直方图
    if len(pts) >= 80:
        bins, edges = np.histogram(pts[:, 2], bins=np.arange(-0.85, 0.30, 0.025))
        # 直方图最高峰 >=15 点说明存在明显平坦地面反射簇
        if int(bins.max()) >= 15:
            idx = int(bins.argmax())  # 取得最高频高度分箱索引
            cand = float((edges[idx] + edges[idx + 1]) * 0.5)  # 计算该分箱中心高度
            # 校验地面高度处于正常站立机身离地区间 (-0.60, -0.15)m 内
            if -0.60 < cand < -0.15:
                floor = cand
                floor_valid = True

    # 4. 构造机身与四足包络自遮挡掩码，过滤机器人自身外壳及腿部摆动反射点
    body = (np.abs(pts[:, 0]) < body_half_x) & (np.abs(pts[:, 1]) < body_half_y)
    # 5. 按相对地面高度截取障碍带：高于地面 20cm 滤除地板，低于 1.45m 滤除门框/天花板
    z_low = floor + 0.20
    z_high = floor + 1.45
    obs = pts[(pts[:, 2] > z_low) & (pts[:, 2] < z_high) & (~body)]

    # 6. 正前方走廊严格限定在机头前方 x>=0.48m、横向 ±0.38m 内，避免身侧行人误触发前停
    front = obs[(obs[:, 0] >= body_half_x) & (np.abs(obs[:, 1]) < 0.38)]
    # 7. 极近贴身侧向保护带：仅监控机身两侧 0.36~0.42m 极近剐蹭区域
    side = obs[
        (np.abs(obs[:, 0]) < body_half_x)   # 纵向位于机身前后范围内
        & (np.abs(obs[:, 1]) >= body_half_y)  # 横向位于机身与腿部包络外侧
        & (np.abs(obs[:, 1]) < 0.42)          # 横向距离小于 42cm
    ]

    # 统计前方与侧向候选障碍点数量
    front_count = int(len(front))
    side_count = int(len(side))
    k = max(1, int(min_cluster_pts))  # 确保聚类点数下限至少为 1

    # 8. 前方点簇达标时用 np.partition 取第 k 近点距离，滤除单点漂移噪点
    if front_count >= k:
        front_clr = float(np.partition(front[:, 0], k - 1)[k - 1])
    else:
        front_clr = 10.0  # 点数不足 k 视为前方无有效障碍（赋予 10m 极大值）

    # 9. 侧向需形成 >=12 点的实质障碍簇才判阻挡，过滤拖曳网线与偶发散点
    if side_count >= max(12, k):
        side_clr = 0.0
    else:
        side_clr = 10.0

    # 返回前向与侧向的最小综合净空以及地面高度和点数诊断信息
    return min(front_clr, side_clr), floor, front_count, side_count, floor_valid


def compute_follow_command(
    distance: float,              # 融合测距得到的目标水平距离（米）
    bearing: float,               # 目标相对机头的水平方位角（弧度，左正右负）
    was_moving_fwd: bool = False, # 上一周期是否处于前进态（用于距离滞回判断）
    target_dist: float = 1.60,    # 期望跟随基准距离（米）
    start_dist: float = 1.90,     # 静止态触发起步的距离上限（米）
    stop_dist: float = 1.70,      # 运动态触发停稳的距离下限（米）
    max_vx: float = 0.35,         # 前向线速度上限（m/s）
    min_vx: float = 0.22,         # Go2 EDU 步态起步死区补偿最小线速度（m/s）
    max_wz: float = 0.60,         # 转向角速度上限（rad/s）
    min_wz: float = 0.22,         # 最小有效起步转向角速度（rad/s）
    yaw_deadband: float = 0.10,   # 航向死区（±0.10rad ≈ ±5.7°），防直线高频微摆
    max_fwd_bearing: float = 0.45,# 允许边走边转的最大偏角（0.45rad ≈ 26°）
):
    """计算 Go2 EDU 跟随线速度与角速度，结合双阈值滞回与四足步态起步死区补偿。"""
    # 非有限数值输入保护：出现 NaN/Inf 时立刻输出零速
    if not (math.isfinite(distance) and math.isfinite(bearing)):
        return 0.0, 0.0, False

    # 1. 航向转向控制：超出死区时按比例增益 1.25 计算角速度，并补偿最小起步角速度
    if abs(bearing) > yaw_deadband:
        raw_w = 1.25 * bearing  # 比例控制律计算原始角速度
        mag_w = min(max_wz, max(min_wz, abs(raw_w)))  # 幅值钳位至 [min_wz, max_wz]
        wz = math.copysign(mag_w, bearing)  # 恢复左右转向符号（左正右负）
    else:
        wz = 0.0  # 目标处于中心死区内，停止多余转向

    # 2. 距离滞回控制：已移动时需近于 stop_dist 才停，静止时需远于 start_dist 才走
    need_fwd = (distance > stop_dist) if was_moving_fwd else (distance > start_dist)
    # 3. 仅当需要前进且目标位于正前方合理偏角内时输出前向线速度
    if need_fwd and abs(bearing) < max_fwd_bearing:
        align_scale = max(0.35, math.cos(bearing))  # 按偏角余弦衰减前向速度，转弯更稳
        raw_v = 0.45 * max(0.0, distance - target_dist) * align_scale  # 比例前向速度
        # 强制不低于 min_vx=0.22m/s，彻底解决 Go2 EDU 低速指令“只抬头不前进”问题
        vx = min(max_vx, max(min_vx, raw_v))
        moving_fwd = True
    else:
        vx = 0.0  # 到位保持或大偏角先原地转向对准
        moving_fwd = False

    return vx, wz, moving_fwd


def compute_search_yaw(
    search_elapsed: float,        # 已持续搜索的时间（秒）
    last_bearing: float = 0.0,    # 目标消失前最后一次有效水平方位角（弧度）
    search_wz: float = 0.48,      # 原地 360° 转圈搜索角速度（rad/s）
) -> float:
    """计算目标丢失后原地 360° 单向转圈搜索的角速度指令。"""
    # 异常计时保护：负数或非有限值时输出零角速度
    if not math.isfinite(search_elapsed) or search_elapsed < 0.0:
        return 0.0
    # 优先朝目标最后离开的侧向旋转（右侧离开取负顺时针，左侧或未知取正逆时针）
    direction = -1.0 if last_bearing < -0.05 else 1.0
    return direction * abs(float(search_wz))


def command_gate(
    now: float,                   # 当前单调时钟时间（秒）
    request: dict,                # 上层主控发来的控制请求字典
    sensors: dict,                # 守护进程实时采集的传感器状态字典
    max_vx: float = 0.35,         # 默认最大前向线速度（m/s）
    max_wz: float = 0.60,         # 默认最大转向角速度（rad/s）
    stop_clearance: float = 0.80, # 跟随模式正前方避障停机净空阈值（米）
    search_clearance: float = 0.55,# 原地转圈搜索模式的近距避障阈值（米）
    max_search_wz: float = 0.60,  # 搜索模式角速度硬上限（rad/s）
):
    """独立安全监督闸门：对即将下发至实机的速度指令执行多层硬安全校验。"""
    # 第 1 层：未武装状态下无条件阻断一切运动指令
    if not request.get('armed'):
        return 0.0, 0.0, 'disarmed'

    # 第 2 层：上层进程看门狗（主循环心跳 <=0.60s，视觉推理 <=1.50s 容忍短暂取帧抖动）
    for key, limit in [('heartbeat', 0.60), ('vision_time', 1.50)]:
        age = now - float(request.get(key, -math.inf))
        if not (0.0 <= age <= limit):
            return 0.0, 0.0, 'stale_' + key

    # 第 3 层：底层机器人传感器看门狗（运控状态、雷达点云、底层 IMU/BMS 均需 <=0.60s）
    for key, limit in [('sport_time', 0.60), ('cloud_time', 0.60), ('low_time', 0.60)]:
        age = now - float(sensors.get(key, -math.inf))
        if not (0.0 <= age <= limit):
            return 0.0, 0.0, 'stale_' + key

    # 第 4 层：机身硬件健康检查（倾角超限、低电量或通信异常时立即停机）
    if not sensors.get('state_ok'):
        return 0.0, 0.0, 'state_invalid'

    # 读取运行模式与当前激光雷达综合安全净空
    mode = str(request.get('mode', 'follow'))
    clearance = float(sensors.get('clearance', -1.0))

    # 第 5 层：'hold' 软停待命模式（过近等待、丢失防抖停顿、短暂相机等待），零速且不锁死
    if mode == 'hold':
        return 0.0, 0.0, 'hold'

    # 第 6 层：'search' 原地 360° 搜索模式（硬性锁死 vx=0.0，仅允许安全角速度原地旋转）
    if mode == 'search':
        if not (math.isfinite(clearance) and clearance > search_clearance):
            return 0.0, 0.0, 'search_blocked'  # 贴身遇障时暂停旋转等待
        w = float(request.get('wz', 0.0))
        if not math.isfinite(w):
            return 0.0, 0.0, 'nonfinite_command'
        lim_w = min(max_search_wz, max(0.25, float(request.get('max_wz', max_search_wz))))
        # 无论上层请求何值，搜索态强制前向速度恒为 0.0，杜绝盲目冲撞
        return 0.0, max(-lim_w, min(lim_w, w)), 'search'

    # 第 7 层：'follow' 正常跟随模式——先做正前方雷达净空校验
    if not (math.isfinite(clearance) and clearance > stop_clearance):
        return 0.0, 0.0, 'too_close_stop'  # 触发软停，由上层转入 TOO_CLOSE_HOLD 等待自动恢复

    # 第 8 层：目标距离与方位角合法性校验
    d = float(request.get('distance', 0.0))
    b = float(request.get('bearing', math.nan))
    if not (math.isfinite(d) and math.isfinite(b)):
        return 0.0, 0.0, 'target_distance_invalid'
    if d <= 0.90:
        return 0.0, 0.0, 'too_close_stop'  # 人体距离 <=0.90m 立即软停保护
    if d >= 6.5:
        return 0.0, 0.0, 'target_distance_invalid'  # 超出 6.5m 有效测距范围拒动

    # 第 9 层：速度指令数值有限性检查与全局物理安全上限钳位
    v = float(request.get('vx', 0.0))
    w = float(request.get('wz', 0.0))
    if not (math.isfinite(v) and math.isfinite(w)):
        return 0.0, 0.0, 'nonfinite_command'

    req_max_v = min(0.55, max(0.15, float(request.get('max_vx', max_vx))))  # 绝对线速上限 0.55m/s
    req_max_w = min(0.80, max(0.20, float(request.get('max_wz', max_wz))))  # 绝对角速上限 0.80rad/s
    return max(0.0, min(req_max_v, v)), max(-req_max_w, min(req_max_w, w)), 'follow'
