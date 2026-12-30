#!/usr/bin/env python3
"""Unitree Go2 EDU 四足机器人实机人体识别、激光雷达融合测距与自主跟随主程序。

系统采用四路异步解耦架构（主控交互进程 + 独立安全执行子进程 + 相机采集线程 + YOLO 推理线程）：
  1. STOPPED（停机态）：上电启动严格停机，须由操作员点击锁定目标并按 S 键才允许武装运动；
  2. FOLLOW（跟随态）：融合 L1 激光雷达与单目视觉测距，施加四足起步死区补偿与前向避障保护；
  3. TOO_CLOSE_HOLD（过近软停态）：目标/障碍过近时 50ms 内立即刹停，待目标退回安全区后自动重启；
  4. LOST_PAUSE -> SEARCH（防抖停顿 -> 原地 360° 转圈搜索）：丢失目标先停 0.6s，随后强制 vx=0
     单向原地转圈搜索最长 20s，通过长缓冲 ByteTrack ID 或上身 HSV 外观直方图重锁原目标并自动恢复。
"""
import argparse            # 命令行参数解析：支持外部调整限速、安全距离与搜索超时
from collections import deque  # 双端队列：实现 0.45s 滑动时间窗点云累积
import fcntl               # Linux 文件排他锁：防止重复启动多个实机控制实例抢占运动指令
import json                # JSON 序列化：用于保存运行参数档案、实时快照与逐帧审计日志
import math                # 数学库：提供三角函数、欧氏距离及有限性校验
import multiprocessing as mp  # 多进程模块：将底层安全守护进程与主控 UI 进程物理隔离
import os                  # 操作系统接口
from pathlib import Path   # 跨平台面向对象路径操作
import signal              # 系统信号捕获：将 SIGTERM 转为安全停机收尾流程
import threading           # 多线程模块：承载相机取帧线程与 YOLO/ByteTrack 推理线程
import time                # 单调时钟与墙钟：用于看门狗计时与状态机定时

import cv2                 # OpenCV：图像解码、缩放、HSV 直方图计算与 HUD 实时界面绘制
import numpy as np         # NumPy：三维点云矩阵变换、聚类滤波与坐标投影
from real_guard import (   # 导入纯逻辑安全与控制算法模块
    command_gate,          # 独立硬件安全闸门
    compute_clearance,     # 自适应地面估计与聚类障碍净空计算
    compute_follow_command,# 滞回距离控制与 Go2 EDU 起步死区补偿速度整形
    compute_search_yaw,    # 360° 原地转圈搜索角速度生成
)

# 非锁存状态原因集合：属于正常跟随、原地搜索或软停待命，不触发永久故障撤防
NON_LATCHING_REASONS = frozenset({'follow', 'search', 'hold', 'search_blocked', 'too_close_stop', 'disarmed'})


def rotation(r: float, p: float, y: float) -> np.ndarray:
    """根据滚转(r)、俯仰(p)、偏航(y)欧拉角（ZYX 顺序，弧度）构造 3x3 旋转矩阵。"""
    cr, sr = math.cos(r), math.sin(r)  # 滚转角余弦与正弦
    cp, sp = math.cos(p), math.sin(p)  # 俯仰角余弦与正弦
    cy, sy = math.cos(y), math.sin(y)  # 偏航角余弦与正弦
    # 返回 Rz(y) * Ry(p) * Rx(r) 标准三维刚体旋转矩阵
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],  # X 轴基向量
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],  # Y 轴基向量
            [-sp, cp * sr, cp * cr],                                     # Z 轴基向量
        ],
        dtype=np.float32,  # 采用单精度浮点提升实时点云矩阵乘法速度
    )


def extract_torso_hist(frame: np.ndarray, box):
    """提取人体检测框上身躯干区域的归一化 HSV 二维直方图，作为外观重识别指纹。"""
    if frame is None:  # 无有效图像帧时直接返回 None
        return None
    h, w = frame.shape[:2]  # 获取图像高与宽
    x1, y1, x2, y2 = box    # 解包检测框左上/右下像素坐标
    bw = x2 - x1            # 检测框宽度（像素）
    bh = y2 - y1            # 检测框高度（像素）
    # 过滤尺寸过小的远距离或噪声目标框，避免颜色分布失真
    if bw < 20 or bh < 40:
        return None
    # 裁剪人体中心上衣躯干区域（横向 20%~80%，纵向 15%~60%），剔除背景边缘与腿部干扰
    cx1 = max(0, min(w - 1, int(x1 + 0.20 * bw)))  # 躯干 ROI 左边界
    cx2 = max(cx1 + 1, min(w, int(x2 - 0.20 * bw)))# 躯干 ROI 右边界
    cy1 = max(0, min(h - 1, int(y1 + 0.15 * bh)))  # 躯干 ROI 上边界
    cy2 = max(cy1 + 1, min(h, int(y1 + 0.60 * bh)))# 躯干 ROI 下边界
    crop = frame[cy1:cy2, cx1:cx2]                 # 切片提取躯干子图
    if crop.size < 120:                            # 像素数过少则放弃提取
        return None
    # 转换至对亮度变化不敏感的 HSV 色彩空间，统计 16x16 色相(H)-饱和度(S)直方图
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    hist = cv2.calcHist([hsv], [0, 1], None, [16, 16], [0, 180, 0, 256])
    # 执行 L1 归一化，消除不同距离下目标框像素面积差异带来的幅值偏移
    cv2.normalize(hist, hist, alpha=1.0, norm_type=cv2.NORM_L1)
    return hist


def match_locked_appearance(frame, detections, ref_hist, pts, cloud_age, floor_z, rcam, tcam, fx):
    """当 360° 旋转导致 ByteTrack 2D IoU 重置编号时，通过上身 HSV 外观直方图重锁原目标。"""
    # 缺少候选检测、参考模板或图像帧时直接返回 None
    if not detections or ref_hist is None or frame is None:
        return None
    scored = []  # 存放 (相似度得分, ID, 检测框, 测距结果)
    # 遍历当前帧所有人体候选框，联合校验测距有效性与外观相似度
    for ident, box, conf in detections:
        rng = estimate_target_range(
            box=box,              # 候选人体框
            pts=pts,              # 0.45s 补偿点云
            cloud_age=cloud_age,  # 点云鲜活度
            floor_z=floor_z,      # 当前地面高度
            rcam=rcam,            # 相机外参旋转矩阵
            tcam=tcam,            # 相机外参平移向量
            fx=fx,                # 等效水平焦距
        )
        if rng is None:           # 无法估计合法距离的目标跳过
            continue
        h_cand = extract_torso_hist(frame, box)  # 提取候选目标上身 HSV 直方图
        if h_cand is None:
            continue
        # 采用相关系数 HISTCMP_CORREL（范围 [-1, 1]）量化与原锁定目标的衣着相似度
        score = float(cv2.compareHist(ref_hist, h_cand, cv2.HISTCMP_CORREL))
        scored.append((score, ident, box, rng))
    if not scored:  # 无有效候选则本次搜索未命中
        return None
    # 按外观相关系数由高到低排序
    scored.sort(key=lambda item: item[0], reverse=True)
    best_score, best_id, best_box, best_rng = scored[0]
    # 场景 1：视野内仅 1 名候选人，要求相关度 >=0.42（可拒绝衣着迥异的旁人）
    if len(scored) == 1:
        return (best_id, best_box, best_rng, best_score) if best_score >= 0.42 else None
    # 场景 2：多人场景，要求最高分 >=0.58 且领先第二名至少 0.08，防止多人交叉误锁
    second_score = scored[1][0]
    if best_score >= 0.58 and (best_score - second_score) >= 0.08:
        return best_id, best_box, best_rng, best_score
    return None


def estimate_target_range(
    box,                          # 人体 2D 检测框 [x1, y1, x2, y2]
    pts: np.ndarray,              # 机身坐标系下的 0.45s 融合点云
    cloud_age: float,             # 点云时间戳年龄（秒）
    floor_z: float,               # 当前地面高度（米）
    rcam: np.ndarray,             # 光学系->机身系外参旋转矩阵
    tcam: np.ndarray,             # 相机在机身系下的平移坐标
    fx: float,                    # 针孔模型等效焦距（像素）
    img_w: int = 960,             # 缩放后图像宽度
    img_h: int = 540,             # 缩放后图像高度
    mono_scale: float = None,     # 在线由雷达标定的单目尺度系数（d_lidar * bh）
    last_lidar_age: float = math.inf,  # 距离上次雷达命中该目标的时间（秒）
):
    """三级融合目标测距：激光雷达投影优先 -> 在线标定单目保持 -> 未截断名义身高初估。"""
    # 计算检测框几何中心、宽高与基于针孔相机模型的视觉方位角（左正右负）
    x1, y1, x2, y2 = box
    cx = (x1 + x2) * 0.5                                  # 检测框水平中心
    cy = (y1 + y2) * 0.5                                  # 检测框垂直中心
    bw = max(1.0, x2 - x1)                                # 检测框宽度（防零除）
    bh = max(1.0, y2 - y1)                                # 检测框高度（防零除）
    image_bearing = -math.atan((cx - img_w * 0.5) / fx)   # 视觉水平方位角（弧度）

    # 【第 1 级】激光雷达-视觉时空融合测距（点云鲜活 <=0.50s）
    if pts is not None and len(pts) > 0 and cloud_age <= 0.50:
        # 机身系点云刚体变换至相机光学坐标系：p_opt = Rcam^T * (p_base - tcam)
        optical = (pts - tcam) @ rcam
        valid = optical[:, 2] > 0.25  # 仅保留位于相机光心前方 25cm 以上的有效点
        if np.any(valid):
            optical = optical[valid]
            base = pts[valid]
            # 针孔透视投影至像素平面 (u, v)
            u = fx * optical[:, 0] / optical[:, 2] + img_w * 0.5
            v = fx * optical[:, 1] / optical[:, 2] + img_h * 0.5
            # 构造人体空间高度带 [floor+0.22, floor+2.05]m 与框中心投影掩码
            z_min = floor_z + 0.22
            z_max = floor_z + 2.05
            keep = (
                (np.abs(u - cx) < bw * 0.38)    # 水平投影落在人体框中心 76% 宽度内
                & (np.abs(v - cy) < bh * 0.42)  # 垂直投影落在人体框中心 84% 高度内
                & (base[:, 0] > 0.35)           # 机身前向距离 >35cm，剔除机头干扰
                & (base[:, 2] > z_min)          # 高于地面 22cm，剔除地板点
                & (base[:, 2] < z_max)          # 低于 2.05m，剔除上方吊灯/门楣
            )
            measured = base[keep]
            # 至少命中 3 个点时，按径向距离排序并以 0.35m 间隙做前景深度聚类
            if len(measured) >= 3:
                ranges = np.hypot(measured[:, 0], measured[:, 1])  # 各点水平距离
                order = np.argsort(ranges)                         # 按距离由近到远排序
                measured = measured[order]
                ranges = ranges[order]
                # 相邻点距离差 >0.35m 处切分簇，有效分离前景人体与后方墙壁
                splits = np.split(np.arange(len(ranges)), np.where(np.diff(ranges) > 0.35)[0] + 1)
                groups = [g for g in splits if len(g) >= 3]
                if groups:
                    g = groups[0]                        # 选取最近的有效前景簇（即人体躯干）
                    p = np.median(measured[g], axis=0)   # 用坐标中位数抑制个别离群点
                    d = float(math.hypot(p[0], p[1]))    # 计算人体水平直线距离（米）
                    b = float(math.atan2(p[1], p[0]))    # 计算雷达侧水平方位角（弧度）
                    # 交叉校验雷达方位角与视觉方位角偏差 <=0.32rad，防误匹配旁侧障碍物
                    if abs(b - image_bearing) <= 0.32 and 0.45 < d < 6.5:
                        return d, b, int(len(g)), 'lidar'

    # 【第 2 级】L1 雷达短暂扫空（<=3.0s）时，启用该目标自身雷达标定的单目尺度系数兜底
    if mono_scale is not None and math.isfinite(mono_scale) and last_lidar_age <= 3.0:
        d_cal = mono_scale / bh  # 相似三角形关系：距离与框高成反比
        if 0.55 < d_cal < 6.2:
            return float(d_cal), float(image_bearing), 0, 'mono_cal'

    # 【第 3 级】尚无雷达命中且人体完整在画面内未截断时，按名义身高 1.65m 给出安全初估
    if y1 > 8.0 and y2 < (img_h - 8.0) and bh >= 70.0:
        d_est = 1.65 * fx / bh
        if 0.65 < d_est < 5.5:
            return float(d_est), float(image_bearing), 0, 'mono_est'

    return None  # 三级测距均不满足条件，返回无效


def actuator(shared, cloud_q, exit_event, run, iface, allow_motion, max_vx, max_wz, stop_clearance):
    """独立硬件安全监督与 20Hz 运动执行子进程（与主控 UI 进程物理隔离）。"""
    # 在子进程中按需导入 ROS 2 与 Unitree SDK2，确保 spawn 进程上下文纯净
    import rclpy
    from sensor_msgs.msg import PointCloud2
    from unitree_go.msg import LowState, SportModeState
    from go2_driver.sensor_transforms import extract_pointcloud2_xyz_intensity
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.go2.sport.sport_client import SportClient

    # 初始化 CycloneDDS 通道，绑定连接机器狗的有线网卡 iface
    ChannelFactoryInitialize(0, iface)
    client = None
    # 仅在显式授权 --allow-motion 时初始化高层运动客户端 SportClient
    if allow_motion:
        client = SportClient()
        client.SetTimeout(0.25)  # RPC 超时设 250ms，避免网络阻塞控制周期
        client.Init()

    # 创建 ROS 2 订阅节点监听 Go2 EDU 三路核心传感话题
    rclpy.init(args=[])
    node = rclpy.create_node('go2_real_follow_guard')

    # 初始化实时传感状态缓存、防重放时间戳与滑动点云队列
    sensor = {
        'state_ok': False,             # 硬件综合健康标志
        'clearance': -1.0,             # 当前前方/侧向综合安全净空（米）
        'floor_z': -0.34,              # 自适应地面高度初值（米）
        'cloud_alignment': 'waiting',  # 地面拟合状态说明
    }
    last_stamp = {}                    # 各话题最新源时间戳（防旧包重放）
    fault = None                       # 底层硬件故障码（None 表示正常）
    recent_clouds = deque()            # 最近 0.45s 世界系点云缓存队列
    tilt_bad_count = 0                 # 连续倾角超限计数（防单帧 IMU 尖峰误报）

    # Go2 EDU 标定好的 L1 激光雷达至机身坐标系刚体外参
    R_lidar = rotation(-2.925655815, -0.116106845, -0.986111027)
    t_lidar = np.array([0.28945, 0.0, -0.046825], dtype=np.float32)

    def fresh(key: str, stamp: float) -> bool:
        """校验传感器源时间戳严格递增，规避机器狗与虚拟机约 15 分钟的系统时钟差。"""
        if not math.isfinite(stamp) or stamp <= last_stamp.get(key, -math.inf):
            return False
        last_stamp[key] = stamp
        return True

    def sport_cb(m):
        """运控里程计话题回调：更新位置、速度、航向角及 mcf 状态标记。"""
        st = m.stamp.sec + m.stamp.nanosec * 1e-9  # 组合浮点秒时间戳
        if not fresh('sport', st):
            return
        now = time.monotonic()                     # 记录本机单调接收时间
        sensor['sport_time'] = now
        marker = [int(m.mode), int(m.error_code)]  # 记录模式与状态码供遥测展示，不误锁正常切态
        position = [float(x) for x in m.position]  # 世界系三维位置 [x, y, z]
        velocity = [float(x) for x in m.velocity]  # 实测三维线速度 [vx, vy, vz]
        sensor.update(
            marker=marker,
            position=position,
            velocity=velocity,
            yaw=float(m.imu_state.rpy[2]),         # 机身偏航角（弧度）
        )

    def low_cb(m):
        """底层状态话题回调：监控 IMU 滚转/俯仰倾角与 BMS 电池电量。"""
        nonlocal fault, tilt_bad_count
        # LowState 无时间戳，使用严格递增的 tick 计数器判定帧鲜活度
        if not fresh('low', float(m.tick)):
            return
        sensor['low_time'] = time.monotonic()
        r, p, y = map(float, m.imu_state.rpy)      # 机身欧拉角（弧度）
        soc = int(m.bms_state.soc)                 # 电池剩余电量百分比
        sensor.update(roll=r, pitch=p, soc=soc)
        if not all(math.isfinite(x) for x in (r, p, y)):
            fault = 'nonfinite_imu'                # IMU 数据非法，立即锁存故障
            return
        # 连续 3 帧倾角 >0.45rad（约 25.8°）判定倾覆风险，触发硬件停机保护
        if max(abs(r), abs(p)) > 0.45:
            tilt_bad_count += 1
            if tilt_bad_count >= 3:
                fault = 'unsafe_tilt'
        else:
            tilt_bad_count = 0
        # 电池电量 <15% 禁止自主运动，防止过放掉电跌倒
        if soc < 15:
            fault = 'low_battery'

    def cloud_cb(m):
        """L1 雷达点云话题回调：计算实时避障净空并维护 0.45s 里程计运动补偿点云。"""
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not fresh('cloud', st):
            return
        try:
            # 1. 解析点云并变换至机身坐标系，过滤非有限值
            xyz, _ = extract_pointcloud2_xyz_intensity(m)
            pts = xyz @ R_lidar.T + t_lidar
            pts = pts[np.isfinite(pts).all(axis=1)]
            # 2. 计算相对地面聚类净空（最小点簇 k=5）
            clearance, floor_z, front_n, side_n, floor_valid = compute_clearance(
                pts, last_floor=float(sensor.get('floor_z', -0.34)), min_cluster_pts=5
            )
            if clearance < 0.0:
                return
            now = time.monotonic()
            sensor['cloud_time'] = now
            sensor['clearance'] = clearance
            sensor['floor_z'] = floor_z
            sensor['front_pts'] = front_n
            sensor['side_pts'] = side_n
            sensor['cloud_alignment'] = 'floor_consistent' if floor_valid else 'floor_held'

            # 3. 利用里程计位姿对非机身点云做 0.45s 世界系滑动累积并反投回当前机身系
            pose = sensor.get('position')
            yaw = sensor.get('yaw')
            if pose is None or yaw is None:
                return
            body = (np.abs(pts[:, 0]) < 0.48) & (np.abs(pts[:, 1]) < 0.36)
            planar = rotation(0.0, 0.0, yaw)            # 当前航向旋转矩阵
            position = np.array(pose, dtype=np.float32) # 当前世界系平移向量
            recent_clouds.append((now, pts[~body] @ planar.T + position))
            # 丢弃超过 0.45 秒的过期点云，保证运动拖影可控
            while recent_clouds and now - recent_clouds[0][0] > 0.45:
                recent_clouds.popleft()
            # 拼接窗口内全部点云并转回当前机身坐标系供视觉投影测距使用
            combined = (np.concatenate([item[1] for item in recent_clouds]) - position) @ planar
            packet = (now, floor_z, combined.astype(np.float32))
            # 以覆盖旧帧的方式写入跨进程队列，确保主进程总是拿到最新点云
            try:
                while not cloud_q.empty():
                    cloud_q.get_nowait()
                cloud_q.put_nowait(packet)
            except Exception:
                pass
        except Exception as e:
            sensor['cloud_error'] = str(e)

    # 采用 ROS 2 传感器专用 Best-Effort QoS 订阅三路实机高频话题
    qos = rclpy.qos.qos_profile_sensor_data
    node.create_subscription(SportModeState, '/lf/sportmodestate', sport_cb, qos)
    node.create_subscription(LowState, '/lowstate', low_cb, qos)
    node.create_subscription(PointCloud2, '/utlidar/cloud', cloud_cb, qos)

    # 控制循环内部状态变量及逐帧遥测审计日志 guard.jsonl
    moving = False          # 标记当前机器人是否处于下发非零速度的运动态
    was_armed = False       # 记录上一周期的武装状态，用于下降沿触发停机
    fault_request = 0       # 已锁存硬故障的最高武装序号
    last_command = (0.0, 0.0)  # 上一周期实际下发的 (vx, wz)，用于加速度平滑
    last_loop = time.monotonic()
    last_log = 0.0          # 上次写入 guard.jsonl 的时间
    last_fault_reason = None
    last_balance_seq = 0    # 已执行的 BalanceStand 序号
    last_reset_seq = 0      # 已执行的故障复位序号
    log = open(Path(run) / 'guard.jsonl', 'w', buffering=1)  # 行缓冲持久化日志

    def stop():
        """立即执行双重硬件刹停：先下发零速度 Move(0,0,0)，再调用 StopMove()。"""
        nonlocal moving, last_command
        if client is not None:
            try:
                client.Move(0.0, 0.0, 0.0)  # 非阻塞归零速度指令
                client.StopMove()           # 显式请求运控服务刹停
            except Exception:
                pass
        moving = False
        last_command = (0.0, 0.0)

    try:
        # 20Hz 独立安全闭环主循环（每 45ms 执行一次闸门裁决与硬件发令）
        while not exit_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.005)  # 非阻塞处理到达的 ROS 2 回调
            now = time.monotonic()
            if now - last_loop < 0.045:               # 控制主频约 20Hz
                continue
            dt = min(0.10, now - last_loop)           # 限制步长上限 0.1s 防突变
            last_loop = now

            req = dict(shared.get('request', {}))     # 拷贝主控进程提交的最新控制请求
            arm = bool(req.get('armed'))              # 读取当前是否处于武装状态

            # 仅在停机态响应 R 键故障复位（低电量保护禁止人工强制清除）
            reset_seq = int(req.get('reset_seq', 0))
            if reset_seq > last_reset_seq and not arm:
                last_reset_seq = reset_seq
                if fault != 'low_battery':
                    fault = None
                    last_fault_reason = None

            # 仅在停机态响应 B 键平衡站立请求，便于现场一键切换站立模式
            balance_seq = int(req.get('balance_seq', 0))
            if balance_seq > last_balance_seq and not arm:
                last_balance_seq = balance_seq
                if client is not None:
                    try:
                        b_code = client.BalanceStand()
                        sensor['last_balance_code'] = int(b_code)
                    except Exception as e:
                        sensor['last_balance_code'] = str(e)

            # 综合判定底层硬件是否健康（无故障且运控状态与底层状态均已就绪）
            sensor['state_ok'] = bool(
                fault is None and 'sport_time' in sensor and 'low_time' in sensor
            )

            # 若请求的武装序号不超过已锁存的故障序号，强制撤防阻止重复误动
            if arm and int(req.get('arm_sequence', 0)) <= fault_request:
                req['armed'] = False

            # 调用独立安全闸门函数校验全部看门狗、净空、模式与速度边界
            v, w, reason = command_gate(
                now,
                req,
                sensor,
                max_vx=max_vx,
                max_wz=max_wz,
                stop_clearance=stop_clearance,
            )

            # 仅对硬安全故障锁存 fault_request；软停态只刹停不锁死，以支持自动重启
            if arm and reason not in NON_LATCHING_REASONS:
                fault_request = max(fault_request, int(req.get('arm_sequence', 0)))
                last_fault_reason = reason

            # 施加加速度斜率限制：加速 0.80m/s² 快速跨越起步死区，减速 1.20m/s² 平稳停住
            if reason in ('follow', 'search'):
                v_up = last_command[0] + 0.80 * dt
                v_dn = last_command[0] - 1.20 * dt
                # 搜索态再次硬性锁死 v=0.0，角加速度限制 1.80rad/s²
                v = 0.0 if reason == 'search' else max(0.0, max(v_dn, min(v_up, v)))
                w = max(last_command[1] - 1.80 * dt, min(last_command[1] + 1.80 * dt, w))

            # 合法运动态且指令非零时调用 SportClient.Move；其余情况一律安全刹停
            if client is not None and reason in ('follow', 'search') and (abs(v) > 1e-4 or abs(w) > 1e-4):
                code = client.Move(float(v), 0.0, float(w))
                if code != 0:  # 底层通信报错立即锁存故障并急停
                    fault = f'sport_transport_error_{code}'
                    last_fault_reason = fault
                    fault_request = max(fault_request, int(req.get('arm_sequence', 0)))
                    stop()
                else:
                    moving = True
                    last_command = (v, w)
            elif moving or (was_armed and not arm):
                stop()         # 从运动态退回零速或刚撤防时立即发送 StopMove()
            else:
                last_command = (0.0, 0.0)

            # 将最新守护状态同步回主进程并按 10Hz 落盘 guard.jsonl 供实验分析
            was_armed = arm
            status = {
                **sensor,
                'reason': reason,
                'guard_fault': fault,
                'fault_sequence': fault_request,
                'command': [round(v, 4), round(w, 4)],
                'hardware_motion_enabled': allow_motion,
                'moving': moving,
                'last_fault_reason': last_fault_reason,
            }
            shared['status'] = status
            if now - last_log > 0.10:
                log.write(json.dumps({'time': now, **status}) + '\n')
                last_log = now
    finally:
        # 无论程序正常结束还是异常崩溃，必然执行硬件停机并释放 ROS 2 资源
        if moving or was_armed:
            stop()
        log.close()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    """主控交互进程：启动后台采集/推理线程、运行五态自主恢复状态机并渲染实时 HUD 界面。"""
    # 1. 解析命令行运行参数，支持现场免改代码调整速度、距离与搜索超时
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default='ens33')       # 连接 Go2 EDU 的网卡名
    parser.add_argument('--allow-motion', action='store_true')# 显式开启实机运动授权开关
    parser.add_argument('--duration', type=float, default=900.0)    # 单次运行最长时长（秒）
    parser.add_argument('--max-vx', type=float, default=0.35)       # 默认最高前进速度（m/s）
    parser.add_argument('--min-vx', type=float, default=0.22)       # 四足起步死区补偿速度（m/s）
    parser.add_argument('--max-wz', type=float, default=0.60)       # 默认最高转向速度（rad/s）
    parser.add_argument('--min-wz', type=float, default=0.22)       # 最小有效转向速度（rad/s）
    parser.add_argument('--target-dist', type=float, default=1.60)  # 期望跟随距离（米）
    parser.add_argument('--too-close-dist', type=float, default=1.00)  # 触发过近软停距离（米）
    parser.add_argument('--resume-dist', type=float, default=1.10)  # 自动恢复跟随距离（米）
    parser.add_argument('--stop-clearance', type=float, default=0.80)  # 雷达前向避障阈值（米）
    parser.add_argument('--lost-pause', type=float, default=0.6)    # 丢目标防抖停顿时长（秒）
    parser.add_argument('--search-timeout', type=float, default=20.0)  # 原地搜索超时上限（秒）
    parser.add_argument('--search-wz', type=float, default=0.48)    # 原地 360° 搜索角速度（rad/s）
    parser.add_argument('--imgsz', type=int, default=320)           # YOLO CPU 推理输入分辨率
    args = parser.parse_args()

    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('positive duration required')

    # 2. 获取进程排他文件锁，防止同时启动两个控制实例导致运控指令冲突
    lock = open('/tmp/go2-real-follow.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('Real follower already running')

    # 3. 启动前校验网口物理载波信号，网线未接通时直接安全退出
    carrier_path = Path(f'/sys/class/net/{args.interface}/carrier')
    if not carrier_path.exists() or carrier_path.read_text().strip() != '1':
        raise SystemExit(f'Robot Ethernet ({args.interface}) disconnected')

    # 4. 创建本次实验独立归档目录并写入运行配置 profile.json
    run = Path.home() / 'go2_p2_ws/real_runs' / time.strftime('%Y%m%d_%H%M%S')
    run.mkdir(parents=True)
    (run / 'profile.json').write_text(
        json.dumps(
            {
                'interface': args.interface,                # 绑定的机器人通信网口
                'allow_motion': args.allow_motion,          # 是否授权硬件下发运动指令
                'max_vx': args.max_vx,                      # 最大前进线速度（m/s）
                'min_vx': args.min_vx,                      # 最小起步死区补偿速度（m/s）
                'max_wz': args.max_wz,                      # 最大转向角速度（rad/s）
                'min_wz': args.min_wz,                      # 最小起步转向角速度（rad/s）
                'target_dist': args.target_dist,            # 期望跟随距离（米）
                'too_close_dist': args.too_close_dist,      # 过近软停触发距离（米）
                'resume_dist': args.resume_dist,            # 自动恢复跟随距离（米）
                'stop_clearance': args.stop_clearance,      # 正前方避障净空阈值（米）
                'lost_pause': args.lost_pause,              # 丢目标防抖停顿时间（秒）
                'search_timeout': args.search_timeout,      # 限时 360° 搜索总时长（秒）
                'search_wz': args.search_wz,                # 原地转圈搜索角速度（rad/s）
                'strict_same_id_resume': True,              # 启用原目标同 ID 锁定恢复策略
                'imgsz': args.imgsz,                        # YOLO CPU 推理输入分辨率
            },
            indent=2,
        )
    )

    # 5. 建立跨进程共享字典、点云队列与线程同步锁
    manager = mp.Manager()
    shared = manager.dict()            # 主控请求 request 与守护状态 status 共享通道
    cloud_q = mp.Queue(maxsize=1)      # 长度为 1 的最新融合点云队列
    done = mp.Event()                  # 通知子进程优雅退出的事件标志
    stop_threads = threading.Event()   # 通知后台采集与推理线程退出的标志

    cam_lock = threading.Lock()        # 相机帧读写互斥锁
    cam_ctx = {'frame': None, 'at': 0.0, 'seq': 0, 'error': None}

    vis_lock = threading.Lock()        # 视觉检测结果读写互斥锁
    vis_ctx = {'detections': [], 'infer_at': 0.0, 'infer_ms': 0.0, 'seq': 0, 'error': None}

    def camera_worker():
        """后台相机采集线程：持续调用 Unitree VideoClient 拉流并缩放至 960x540。"""
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.go2.video.video_client import VideoClient

        ChannelFactoryInitialize(0, args.interface)
        client = VideoClient()
        client.SetTimeout(0.5)  # 单帧取图 RPC 超时 0.5s
        client.Init()
        while not stop_threads.is_set():
            before = time.monotonic()  # 在取图前打时间戳，准确反映端到端视觉延迟
            try:
                code, data = client.GetImageSample()
                if code != 0:
                    with cam_lock:
                        cam_ctx['error'] = f'camera_rpc_{code}'
                    time.sleep(0.02)
                    continue
                # 解码 JPEG 字节流并统一缩放为 960x540 供检测与显示
                frame = cv2.imdecode(np.frombuffer(bytes(data), np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    resized = cv2.resize(frame, (960, 540))
                    with cam_lock:
                        cam_ctx['frame'] = resized
                        cam_ctx['at'] = before
                        cam_ctx['seq'] += 1
                        cam_ctx['error'] = None
            except Exception as e:
                with cam_lock:
                    cam_ctx['error'] = str(e)
                time.sleep(0.05)

    def vision_worker():
        """后台视觉推理线程：异步执行 CPU 版 YOLOv8n 检测 + 长缓冲 ByteTrack 跟踪。"""
        from ultralytics import YOLO

        # 加载本地预置 YOLOv8n 模型与自定义长记忆 ByteTrack 配置（track_buffer=600）
        model = YOLO(str(Path.home() / 'go2_tracking_assets/yolov8n.pt'))
        local_tracker = Path.home() / 'go2_real_follow/bytetrack_real.yaml'
        tracker_cfg = str(
            local_tracker
            if local_tracker.exists()
            else (Path.home() / 'go2_p2/go2_perception/config/bytetrack_go2.yaml')
        )
        seen_seq = -1  # 记录已处理过的最新图像帧序号，避免重复推理同一帧
        while not stop_threads.is_set():
            with cam_lock:
                seq = cam_ctx['seq']
                frame = cam_ctx['frame']
                cap_at = cam_ctx['at']
            if frame is None or seq == seen_seq:
                time.sleep(0.01)  # 无新帧时短暂休眠，降低 CPU 占用
                continue
            seen_seq = seq
            t0 = time.monotonic()
            try:
                # 仅检测人体类别（classes=[0]），CPU 上 imgsz=320 实测耗时约 13~20ms/帧
                res = model.track(
                    frame,
                    persist=True,
                    tracker=tracker_cfg,
                    imgsz=args.imgsz,
                    device='cpu',
                    classes=[0],
                    conf=0.38,
                    verbose=False,
                )[0]
                dets = []
                # 提取所有具备稳定跟踪编号 ID 的人体边界框与置信度
                if res.boxes is not None and res.boxes.id is not None:
                    for ident, box, conf in zip(
                        res.boxes.id.cpu(), res.boxes.xyxy.cpu(), res.boxes.conf.cpu()
                    ):
                        dets.append((int(ident), box.tolist(), float(conf)))
                dt_ms = (time.monotonic() - t0) * 1000.0
                # 将最新检测列表及抓图时刻原子写入共享视觉上下文
                with vis_lock:
                    vis_ctx['detections'] = dets
                    vis_ctx['infer_at'] = cap_at
                    vis_ctx['infer_ms'] = dt_ms
                    vis_ctx['seq'] += 1
                    vis_ctx['error'] = None
            except Exception as e:
                with vis_lock:
                    vis_ctx['error'] = str(e)
                time.sleep(0.05)

    # 6. 拉起独立硬件安全执行子进程与相机/视觉双后台线程
    worker = mp.Process(
        target=actuator,
        args=(
            shared,
            cloud_q,
            done,
            str(run),
            args.interface,
            args.allow_motion,
            args.max_vx,
            args.max_wz,
            args.stop_clearance,
        ),
    )
    worker.start()
    threading.Thread(target=camera_worker, daemon=True).start()
    threading.Thread(target=vision_worker, daemon=True).start()

    # 7. 初始化实时监控 GUI 窗口，注册鼠标左键选人回调
    window = 'Go2 EDU REAL person following | click person then S'
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window, 960, 790)
    click = [None]  # 单元素列表承载鼠标点击坐标 (x, y)
    control_file = Path.home() / 'go2_real_follow/start_selected.json'
    cv2.setMouseCallback(
        window,
        lambda event, x, y, flags, param: click.__setitem__(0, (x, y))
        if event == cv2.EVENT_LBUTTONDOWN
        else None,
    )

    # 8. 初始化五态状态机（FSM）变量、外观特征缓存与运行统计信息
    selected = None             # 当前跟踪的 ByteTrack ID
    locked_id = None            # 初始点击锁定的目标 ID
    selected_hist = None        # 锁定目标的上身 HSV 颜色直方图模板
    reid_cand_id = None         # 外观重识别候选 ID
    reid_cand_frames = 0        # 外观重识别连续命中帧数
    fsm_state = 'STOPPED'       # 当前状态：STOPPED | FOLLOW | TOO_CLOSE_HOLD | LOST_PAUSE | SEARCH
    recovery_since = None       # 进入过近等待或丢失搜索阶段的起始时刻
    safe_resume_frames = 0      # 满足安全恢复条件的连续确认帧数
    last_known_bearing = 0.0    # 目标消失前最后一次有效水平方位角（决定搜索旋转方向）

    arm_sequence = 0            # 武装递增序号（与守护进程故障序号配合防自动重武装）
    balance_seq = 0             # 平衡站立指令序号
    reset_seq = 0               # 故障清除指令序号
    cur_max_vx = float(args.max_vx)  # 当前生效的最高前进速度（支持 [ / ] 实时调节）
    cur_max_wz = float(args.max_wz)  # 当前生效的最高转向速度
    pts = None                  # 最新 0.45s 融合点云
    cloud_at = 0.0              # 最新点云时间戳
    floor_z = -0.34             # 最新地面高度
    start = time.monotonic()    # 本次程序启动时间
    last_save = 0.0             # 上次保存截图和快照的时间
    last_print = 0.0            # 上次打印控制台遥测的时间
    reacquire = 0               # 手动起步前连续有效观测帧数（需 >=3 帧）
    pause_reason = None         # 界面展示的当前停顿/状态原因
    last_start_key = 0.0        # 上次按 S 键时间（0.75s 防连按抖动）
    was_moving_fwd = False      # 上一周期前进滞回状态记忆
    mono_scale_by_id = {}       # 各 ID 的雷达在线标定单目尺度因子字典
    last_lidar_by_id = {}       # 各 ID 最近一次雷达有效命中时刻
    summary = {                 # 实验结束自动写入 summary.json 的统计摘要
        'motion_authorized': args.allow_motion,
        'max_observed_speed_mps': 0.0,
        'selected_ids': [],
        'auto_restarts': 0,
    }

    # 相机光学坐标系到机身坐标系外参（俯仰 -0.24rad 对应 Go2 EDU 前置斜下视安装角）
    Rcam = rotation(0.0, -0.24, 0.0) @ rotation(-math.pi / 2, 0.0, -math.pi / 2)
    tcam = np.array([0.32715, -0.00003, 0.04297], dtype=np.float32)
    # 按水平视场角 HFOV=100°、图像宽度 960px 计算针孔等效焦距 fx
    fx = 960.0 / (2.0 * math.tan(math.radians(100.0) / 2.0))

    # 注册 SIGTERM 信号处理器，保证外部关闭进程时仍走 finally 停机清理逻辑
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        # 9. 主控循环（约 30~40Hz）：拉取最新传感 -> 目标关联 -> 状态机决策 -> 刷新界面
        while time.monotonic() - start < args.duration:
            now = time.monotonic()
            status = dict(shared.get('status', {}))  # 读取守护进程回传的最新状态
            if not worker.is_alive():
                raise RuntimeError('Hardware guard exited')

            # 若守护进程触发硬安全故障锁存，主控状态机立刻同步退回 STOPPED 停机态
            armed = fsm_state != 'STOPPED'
            if armed and int(status.get('fault_sequence', 0)) >= arm_sequence:
                fsm_state = 'STOPPED'
                armed = False
                was_moving_fwd = False
                recovery_since = None
                pause_reason = status.get('last_fault_reason') or 'safety_stop'

            # 非阻塞排空跨进程点云队列，仅取最新一帧融合点云
            try:
                while True:
                    cloud_at, floor_z, pts = cloud_q.get_nowait()
            except Exception:
                pass

            # 加锁读取最新相机帧与异步 YOLO 检测列表
            with cam_lock:
                frame = cam_ctx['frame']
                cam_at = cam_ctx['at']
                cam_err = cam_ctx['error']

            with vis_lock:
                detections = list(vis_ctx['detections'])
                infer_at = vis_ctx['infer_at']
                infer_ms = vis_ctx['infer_ms']
                vis_err = vis_ctx['error']

            # 处理操作员鼠标左键点击选人：强制先停机，选取包含点击点且面积最小的人体框
            if click[0] is not None:
                px, py = click[0]
                click[0] = None
                matches = [
                    x for x in detections
                    if x[1][0] <= px <= x[1][2] and x[1][1] <= py <= x[1][3]
                ]
                fsm_state = 'STOPPED'
                armed = False
                was_moving_fwd = False
                recovery_since = None
                safe_resume_frames = 0
                pause_reason = None
                reacquire = 0
                if matches:
                    chosen = min(
                        matches, key=lambda x: (x[1][2] - x[1][0]) * (x[1][3] - x[1][1])
                    )
                    selected = chosen[0]
                    locked_id = chosen[0]
                    selected_hist = extract_torso_hist(frame, chosen[1])  # 提取初始外观模板
                    reid_cand_id = None
                    reid_cand_frames = 0
                    summary['selected_ids'].append(selected)
                else:
                    selected = None
                    locked_id = None
                    selected_hist = None
                    reid_cand_id = None
                    reid_cand_frames = 0

            # 10. 目标关联与融合测距：优先精确匹配当前锁定 ID；搜索/恢复期辅以 HSV 外观重识别
            vision_age = now - infer_at
            vision_fresh = vision_age <= 0.65  # 视觉帧在 0.65s 内视为实时有效
            target = None
            if selected is not None and vision_fresh:
                matches = [x for x in detections if x[0] == selected]
                if len(matches) == 1:
                    target_box = matches[0][1]
                    bh = max(1.0, target_box[3] - target_box[1])
                    prev_scale = mono_scale_by_id.get(selected)
                    lidar_age = now - last_lidar_by_id.get(selected, -math.inf)
                    # 执行激光雷达-视觉三级融合测距
                    target = estimate_target_range(
                        box=target_box,
                        pts=pts,
                        cloud_age=now - cloud_at,
                        floor_z=floor_z,
                        rcam=Rcam,
                        tcam=tcam,
                        fx=fx,
                        mono_scale=prev_scale,
                        last_lidar_age=lidar_age,
                    )
                    if target is not None:
                        last_known_bearing = target[1]  # 记录最新有效方位角用于引导转圈方向
                        # 激光雷达命中时，用 EMA 指数平滑在线标定该人体的单目尺度因子
                        if target[3] == 'lidar':
                            sample_scale = target[0] * bh
                            mono_scale_by_id[selected] = (
                                sample_scale
                                if prev_scale is None
                                else (0.7 * prev_scale + 0.3 * sample_scale)
                            )
                            last_lidar_by_id[selected] = now
                        # 正常中远距离跟踪时缓慢更新躯干直方图模板，适应光照与姿态变化
                        if fsm_state in ('STOPPED', 'FOLLOW') and target[0] >= 1.15:
                            h_now = extract_torso_hist(frame, target_box)
                            if h_now is not None:
                                selected_hist = (
                                    h_now
                                    if selected_hist is None
                                    else (0.85 * selected_hist + 0.15 * h_now)
                                )
                elif fsm_state in ('TOO_CLOSE_HOLD', 'LOST_PAUSE', 'SEARCH'):
                    # 360° 旋转导致 ByteTrack 2D IoU 编号重置时，通过外观直方图重锁原目标
                    cand = match_locked_appearance(
                        frame, detections, selected_hist, pts, now - cloud_at, floor_z, Rcam, tcam, fx
                    )
                    if cand is not None:
                        cid, cbox, crng, cscore = cand
                        if cid == reid_cand_id:
                            reid_cand_frames += 1
                        else:
                            reid_cand_id = cid
                            reid_cand_frames = 1
                        # 连续 2 帧一致命中后重新绑定并输出有效 target，触发自动恢复跟随
                        if reid_cand_frames >= 2:
                            selected = cid
                            target = crng
                            last_known_bearing = target[1]
                            reid_cand_id = None
                            reid_cand_frames = 0
                            summary['selected_ids'].append(selected)
                    else:
                        reid_cand_id = None
                        reid_cand_frames = 0
                else:
                    reid_cand_id = None
                    reid_cand_frames = 0

            # 更新稳定观测帧数计数，用于起步前防误触校验
            if selected is not None:
                if target is not None:
                    reacquire = min(reacquire + 1, 100)
                else:
                    reacquire = 0

            # 11. 汇总雷达净空与目标距离，计算“过近软停”与“安全恢复”判定标志
            clearance = float(status.get('clearance', -1.0))
            guard_reason = status.get('reason', 'connecting')
            too_close_now = (
                (clearance <= args.stop_clearance)                     # 雷达前方净空 <=0.80m
                or (guard_reason == 'too_close_stop')                  # 守护进程已报过近软停
                or (target is not None and target[0] <= args.too_close_dist)  # 人体距离 <=1.00m
            )
            resume_clear_now = (
                (clearance > args.stop_clearance)                      # 雷达净空恢复安全
                and (target is not None and target[0] >= args.resume_dist)    # 人体退回 >=1.10m
            )

            req_mode = 'hold'  # 默认发往守护进程的模式为安全零速待命
            vx = wz = 0.0
            recovery_rem = 0.0

            # ================= 12. 五态自主跟踪与自动恢复状态机 =================
            # 异常容错：相机短暂抖动（0.65~1.45s）时仅零速等待，不退出武装态
            if fsm_state != 'STOPPED' and not vision_fresh:
                req_mode = 'hold'
                was_moving_fwd = False
                pause_reason = f'waiting_camera ({vision_age:.2f}s)'

            # 【状态 1】FOLLOW：正常跟随态
            elif fsm_state == 'FOLLOW':
                if too_close_now:
                    # 人体或障碍过近 -> 立即切入过近软停等待态，不强制永久撤防
                    fsm_state = 'TOO_CLOSE_HOLD'            # 切换至过近软停态
                    recovery_since = now                    # 记录等待/恢复计时起点
                    safe_resume_frames = 0                  # 清零连续安全确认帧计数
                    was_moving_fwd = False                  # 重置前进滞回标志
                    pause_reason = 'too_close_hold'         # 更新界面停顿原因提示
                elif target is None:
                    # 锁定目标消失 -> 先进入 0.6s 防抖停顿态，吸收单帧漏检
                    fsm_state = 'LOST_PAUSE'                # 切换至目标丢失防抖态
                    recovery_since = now                    # 记录丢失计时起点
                    safe_resume_frames = 0                  # 清零恢复确认帧数
                    was_moving_fwd = False                  # 停止前进滞回记忆
                    pause_reason = 'target_lost_pause'      # 更新界面状态说明
                else:
                    # 目标有效且安全 -> 计算滞回与死区补偿后的跟随速度指令
                    req_mode = 'follow'                     # 下发跟随模式请求
                    d, b, npts, src = target                # 解包距离、方位角、点数与测距来源
                    vx, wz, was_moving_fwd = compute_follow_command(
                        distance=d,                         # 当前融合目标距离
                        bearing=b,                          # 当前目标水平偏角
                        was_moving_fwd=was_moving_fwd,      # 上周期前进状态（滞回）
                        target_dist=args.target_dist,       # 基准期望距离 1.60m
                        start_dist=args.target_dist + 0.30, # 起步门限 1.90m
                        stop_dist=args.target_dist + 0.10,  # 停稳门限 1.70m
                        max_vx=cur_max_vx,                  # 实时可调最大前进速度
                        min_vx=min(args.min_vx, cur_max_vx),# 四足起步死区补偿最小线速
                        max_wz=cur_max_wz,                  # 最大转向角速度
                        min_wz=min(args.min_wz, cur_max_wz),# 最小转向死区补偿角速
                    )
                    pause_reason = None                     # 正常跟随态无停顿原因

            # 【状态 2】TOO_CLOSE_HOLD：过近软停等待态（人退回自动重启，离开视野转搜索）
            elif fsm_state == 'TOO_CLOSE_HOLD':
                elapsed_rec = now - (recovery_since or now) # 已等待时长（秒）
                recovery_rem = max(0.0, args.search_timeout - elapsed_rec)  # 剩余自动恢复窗口
                req_mode = 'hold'                           # 持续向守护进程请求零速待命
                was_moving_fwd = False                      # 清除前进滞回状态
                if resume_clear_now:
                    # 人体退回 >=1.10m 且前方净空 >0.80m，连续稳定 2 帧即自动重启 FOLLOW
                    safe_resume_frames += 1                 # 累加安全恢复确认帧
                    if safe_resume_frames >= 2:             # 连续 2 帧确认防抖通过
                        fsm_state = 'FOLLOW'                # 自动切回正常跟随态
                        recovery_since = None               # 清除恢复计时器
                        safe_resume_frames = 0              # 复位确认计数
                        pause_reason = None                 # 清除停顿横幅
                        summary['auto_restarts'] += 1       # 统计自动重启次数
                elif target is None and clearance > 0.55 and elapsed_rec >= args.lost_pause:
                    # 人体绕出视野且旋转净空安全 -> 转入原地 360° 转圈搜索
                    fsm_state = 'SEARCH'                    # 切换至原地转圈搜索态
                    pause_reason = 'circle_search_after_close_stop'  # 界面显示搜索起因
                    safe_resume_frames = 0                  # 清零恢复计数
                elif elapsed_rec >= args.search_timeout:
                    # 超过限时 20s 仍未恢复 -> 彻底退回 STOPPED 停机
                    fsm_state = 'STOPPED'                   # 撤防停机，需人工重新按 S
                    recovery_since = None                   # 清除计时器
                    safe_resume_frames = 0                  # 复位确认计数
                    pause_reason = 'too_close_timeout'      # 记录超时原因
                else:
                    safe_resume_frames = 0                  # 未持续满足安全条件则重置计数

            # 【状态 3】LOST_PAUSE：目标丢失防抖停顿态（0.6s）
            elif fsm_state == 'LOST_PAUSE':
                elapsed_rec = now - (recovery_since or now) # 计算已丢失时长
                recovery_rem = max(0.0, args.search_timeout - elapsed_rec)  # 计算剩余搜索时间
                req_mode = 'hold'                           # 防抖期内保持零速停车
                was_moving_fwd = False                      # 清零前进记忆
                if target is not None:
                    if too_close_now:
                        fsm_state = 'TOO_CLOSE_HOLD'        # 重现但距离过近则转入过近软停
                        pause_reason = 'too_close_hold'
                        safe_resume_frames = 0
                    elif resume_clear_now:
                        # 停顿期内重新捕捉到目标，2 帧确认后立刻恢复跟随
                        safe_resume_frames += 1             # 累加确认帧数
                        if safe_resume_frames >= 2:         # 达到 2 帧自动切回 FOLLOW
                            fsm_state = 'FOLLOW'
                            recovery_since = None
                            safe_resume_frames = 0
                            pause_reason = None
                            summary['auto_restarts'] += 1   # 记录自动重启成功
                elif elapsed_rec >= args.lost_pause:
                    # 停顿结束仍未见目标 -> 自动转入原地 360° 转圈搜索
                    fsm_state = 'SEARCH'                    # 正式开始原地转圈搜索
                    pause_reason = 'circle_search'
                    safe_resume_frames = 0

            # 【状态 4】SEARCH：限时原地 360° 转圈搜索态（锁定原目标后直接自动启动跟随）
            elif fsm_state == 'SEARCH':
                elapsed_rec = now - (recovery_since or now) # 自丢失起的累计耗时
                recovery_rem = max(0.0, args.search_timeout - elapsed_rec)  # 倒计时剩余秒数
                was_moving_fwd = False                      # 搜索期间严禁前进
                if target is not None:
                    # 重新锁定原目标后立即停止旋转，2 帧安全确认直接自动切入 FOLLOW（无需按 S）
                    req_mode = 'hold'                       # 立即先刹停旋转，防止冲过目标
                    if too_close_now:
                        fsm_state = 'TOO_CLOSE_HOLD'        # 若目标贴脸则转入过近软停
                        pause_reason = 'too_close_hold'
                        safe_resume_frames = 0
                    elif resume_clear_now:
                        safe_resume_frames += 1             # 连续安全锁定计数加 1
                        if safe_resume_frames >= 2:         # 稳定锁定 2 帧直接自动恢复跟随
                            fsm_state = 'FOLLOW'
                            recovery_since = None
                            safe_resume_frames = 0
                            pause_reason = None
                            summary['auto_restarts'] += 1   # 自动重启计数加 1
                    else:
                        safe_resume_frames = 0
                elif elapsed_rec >= args.search_timeout:
                    # 搜索满 20s 仍未找回 -> 彻底退回 STOPPED 停车
                    fsm_state = 'STOPPED'                   # 超过限时安全撤防
                    recovery_since = None
                    safe_resume_frames = 0
                    req_mode = 'hold'
                    pause_reason = 'search_timeout'         # 界面标注搜索超时
                else:
                    # 持续输出原地旋转请求（vx=0.0），沿目标最后消失侧向单向转圈搜索
                    safe_resume_frames = 0
                    search_elapsed = max(0.0, elapsed_rec - args.lost_pause)  # 纯旋转耗时
                    req_mode = 'search'                     # 下发原地搜索模式
                    vx = 0.0                                # 显式将前向速度置零
                    wz = compute_search_yaw(                # 生成单向 360° 转圈角速度
                        search_elapsed=search_elapsed,
                        last_bearing=last_known_bearing,
                        search_wz=args.search_wz,
                    )
                    pause_reason = (
                        'search_blocked_by_obstacle'        # 净空 <=0.55m 时提示遇障暂停旋转
                        if clearance <= 0.55
                        else f'circle_search ID {selected} ({recovery_rem:.1f}s left)'
                    )

            # 13. 打包控制请求与主循环心跳，写入跨进程字典供 20Hz 守护进程校验执行
            armed = fsm_state != 'STOPPED'                  # 非 STOPPED 状态均保持武装
            shared['request'] = {
                'armed': armed,                             # 武装标志位
                'mode': req_mode,                           # 运行模式：follow / hold / search
                'arm_sequence': arm_sequence,               # 当前武装递增序号
                'balance_seq': balance_seq,                 # 平衡站立命令序号
                'reset_seq': reset_seq,                     # 故障复位命令序号
                'heartbeat': now,                           # 主控循环单调时钟心跳
                'vision_time': infer_at,                    # 最新视觉帧抓图时刻
                'distance': target[0] if target else 0.0,   # 当前融合目标距离（米）
                'bearing': target[1] if target else 0.0,    # 当前目标方位角（弧度）
                'vx': vx,                                   # 请求前向线速度（m/s）
                'wz': wz,                                   # 请求转向角速度（rad/s）
                'max_vx': cur_max_vx,                       # 当前生效线速度上限
                'max_wz': cur_max_wz,                       # 当前生效角速度上限
            }

            # ================= 14. 实时 HUD 监控画面绘制与键盘控制 =================
            canvas = np.zeros((790, 960, 3), np.uint8)
            if frame is not None:
                canvas[:540] = frame
                # 在视频画面上叠加全部检测到的人体框：锁定目标绿色高亮，旁人橙黄色显示
                for ident, box, conf in detections:
                    x1, y1, x2, y2 = map(int, box)
                    color = (0, 255, 0) if ident == selected else (0, 190, 255)
                    cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)
                    cv2.putText(
                        canvas,
                        f'ID {ident} {conf:.2f}',
                        (x1, max(20, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        color,
                        2,
                    )

            def put(s, y, color=(230, 230, 230)):
                """在底部遥测面板按指定纵坐标绘制状态文字。"""
                cv2.putText(canvas, s, (15, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)

            # 根据五态状态机设置不同颜色的顶栏横幅提示
            if fsm_state == 'FOLLOW':
                banner = 'FOLLOW (MOVING)' if (abs(vx) > 0 or abs(wz) > 0) else 'FOLLOW (IN ZONE)'
                b_color = (0, 255, 0)
            elif fsm_state == 'TOO_CLOSE_HOLD':
                banner = f'TOO CLOSE HOLD - auto-resume ID {selected} ({recovery_rem:.1f}s)'
                b_color = (0, 165, 255)
            elif fsm_state == 'LOST_PAUSE':
                banner = f'TARGET ID {selected} LOST - pausing before spin ({recovery_rem:.1f}s)'
                b_color = (0, 200, 255)
            elif fsm_state == 'SEARCH':
                banner = f'360 CIRCLE SEARCH (vx=0) for ID {selected} - {recovery_rem:.1f}s left'
                b_color = (0, 255, 255)
            else:
                banner = 'STOPPED / click person then S'
                b_color = (0, 220, 255)

            # 分行展示状态机、目标融合测距、下发/实测速度、雷达净空、快捷键与电量故障
            put(f'{banner} | {pause_reason or guard_reason}', 572, b_color)
            if target:
                put(
                    f'Locked ID {selected} | Range {target[0]:.2f}m ({target[3]}, pts={target[2]}) | '
                    f'Bearing {math.degrees(target[1]):+.1f} deg | Auto-restarts: {summary["auto_restarts"]}',
                    602,
                )
            else:
                put(
                    f'Locked ID {selected} | Searching same ID | Last bearing {math.degrees(last_known_bearing):+.1f} deg | '
                    f'Auto-restarts: {summary["auto_restarts"]}',
                    602,
                )

            cmd_sent = status.get('command', [0.0, 0.0])
            vel = status.get('velocity', [0.0, 0.0, 0.0])
            vel_norm = math.hypot(vel[0], vel[1]) if len(vel) >= 2 else 0.0
            put(
                f'CMD vx={cmd_sent[0]:.2f} wz={cmd_sent[1]:+.2f} (limit {cur_max_vx:.2f}/{cur_max_wz:.2f}) | '
                f'ACT v={vel_norm:.2f} m/s | pitch={math.degrees(status.get("pitch", 0.0)):+.1f} deg',
                632,
            )
            put(
                f'Clearance {clearance:.2f}m (stop<{args.stop_clearance:.2f}m) | '
                f'State {status.get("marker")} | YOLO {infer_ms:.0f}ms | CamAge {1000*(now - cam_at):.0f}ms',
                662,
            )
            put(
                'SPACE/E STOP | S start | B BalanceStand | R reset fault | [/] speed +/-0.05 | Q quit',
                696,
                (0, 220, 255),
            )
            put(
                f'Lost -> {args.lost_pause:.1f}s pause -> 360 spin ({args.search_wz:.2f} rad/s, {args.search_timeout:.0f}s) -> same-ID auto-follow',
                726,
            )
            put(
                f'Battery {status.get("soc", "?")}% | Fault: {cam_err or vis_err or status.get("guard_fault") or "none"}',
                758,
            )

            # 显示界面并响应急停/启动/调速/平衡站立键盘热键
            cv2.imshow(window, canvas)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):       # Q 或 ESC 退出程序
                break
            if key in (32, ord('e'), ord('E')):  # 空格或 E 键紧急停车（绝不自动重启）
                fsm_state = 'STOPPED'
                recovery_since = None
                safe_resume_frames = 0
                was_moving_fwd = False
                pause_reason = 'operator_stop'
            if key in (ord('b'), ord('B')) and fsm_state == 'STOPPED':  # 停机态发平衡站立
                balance_seq += 1
                pause_reason = 'balance_stand_sent'
            if key in (ord('r'), ord('R')) and fsm_state == 'STOPPED':  # 停机态清除故障横幅
                reset_seq += 1
                pause_reason = 'fault_cleared'
            if key == ord('['):             # 实时降低最高限速 0.05m/s
                cur_max_vx = round(max(0.20, cur_max_vx - 0.05), 2)
            if key == ord(']'):             # 实时提高最高限速 0.05m/s（最高不超过 0.55m/s）
                cur_max_vx = round(min(0.55, cur_max_vx + 0.05), 2)

            # 支持外部控制文件在 3 秒有效期内触发当前已选目标起步
            external_start = False
            if control_file.exists():
                try:
                    ext = json.loads(control_file.read_text())
                    control_file.unlink()
                    external_start = (
                        ext.get('target_id') == selected
                        and 0.0 <= time.time() - float(ext.get('time', 0.0)) < 3.0
                    )
                except (OSError, ValueError):
                    pass

            # S 键起步防抖（0.75s 间隔）及全部安全前置门限校验
            start_key = key in (ord('s'), ord('S'))
            fresh_key = start_key and (now - last_start_key) > 0.75
            if start_key:
                last_start_key = now
            if (
                (fresh_key or external_start)
                and fsm_state == 'STOPPED'
                and target is not None
                and reacquire >= 3                     # 目标连续稳定观测 >=3 帧
                and status.get('state_ok')             # 硬件与传感器链路全部健康
                and clearance > args.stop_clearance    # 正前方无近距障碍
                and target[0] > args.too_close_dist    # 目标距离 >1.00m 安全起步
            ):
                arm_sequence = max(arm_sequence + 1, int(status.get('fault_sequence', 0)) + 1)
                fsm_state = 'FOLLOW'
                recovery_since = None
                safe_resume_frames = 0
                pause_reason = None

            # 检测用户点击窗口右上角关闭按钮，立即退出循环执行安全停车
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break

            # 每秒保存一次实时画面 preview.jpg 与运行快照 current.json
            if now - last_save > 1.0:
                cv2.imwrite(str(run / 'preview.jpg'), canvas)  # 落盘当前可视化帧
                last_save = now                                # 更新截图保存时间
                (Path.home() / 'go2_real_follow/current.json').write_text(
                    json.dumps(
                        {
                            'time': time.time(),               # 当前系统 Unix 时间戳
                            'fsm_state': fsm_state,            # 当前五态状态机名称
                            'selected': selected,              # 当前锁定目标 ID
                            'target': target,                  # 当前融合测距结果元组
                            'confirmed_frames': reacquire,     # 连续稳定观测帧数
                            'armed': fsm_state != 'STOPPED',   # 是否处于武装允许运动态
                            'pause_reason': pause_reason,      # 当前停顿/搜索/故障说明
                            'recovery_rem_s': round(recovery_rem, 1),  # 剩余恢复搜索秒数
                            'auto_restarts': summary['auto_restarts'], # 累计自动重启次数
                            'max_vx': cur_max_vx,              # 当前生效最高前进速度
                            'infer_ms': round(infer_ms, 1),    # YOLO CPU 单帧推理耗时(ms)
                            'status': status,                  # 底层守护进程完整状态字典
                        }
                    )
                )

            # 统计全程实测最高水平运动速度，并每 5 秒打印控制台遥测摘要
            if status.get('velocity'):
                summary['max_observed_speed_mps'] = max(
                    summary['max_observed_speed_mps'],
                    float(np.linalg.norm(status['velocity'][:2])),
                )
            if now - last_print > 5.0:
                print(
                    json.dumps(
                        {
                            'fsm_state': fsm_state,
                            'selected': selected,
                            'target': target,
                            'infer_ms': round(infer_ms, 1),
                            'auto_restarts': summary['auto_restarts'],
                            'status': status,
                        }
                    ),
                    flush=True,
                )
                last_print = now

            # 25ms 周期休眠，维持约 30~40Hz 流畅刷新率并降低 CPU 负载
            time.sleep(0.025)
    except KeyboardInterrupt:
        pass
    finally:
        # 15. 安全收尾流程：先下发撤防请求 -> 通知并等待守护进程停机 -> 停线程关窗口 -> 写摘要
        shared['request'] = {'armed': False, 'mode': 'hold', 'heartbeat': time.monotonic()}
        time.sleep(0.15)
        done.set()
        worker.join(timeout=3.0)
        if worker.is_alive():
            print('Guard still shutting down', flush=True)
            worker.join(timeout=2.0)
        stop_threads.set()
        cv2.destroyAllWindows()
        summary['elapsed_s'] = time.monotonic() - start
        (run / 'summary.json').write_text(json.dumps(summary, indent=2))
        print('STOPPED. Evidence:', run, flush=True)


if __name__ == '__main__':
    # 强制采用 spawn 方式派生子进程，防止 ROS 2 / CycloneDDS 句柄跨 fork 异常
    mp.set_start_method('spawn')
    main()
