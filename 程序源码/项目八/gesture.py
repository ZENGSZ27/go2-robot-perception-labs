#!/usr/bin/env python3
"""识别 Go2 相机画面中的手势并按需调用 SportClient。"""

# 数据流为 Go2 相机 → JPEG 解码 → 关键点定位 → 伸指计数 → 持续时间判断。
# 图片测试和实时预览均可单独运行。只有显式开启动作选项时才启动控制进程。
import argparse
import json
from pathlib import Path
import select
import socket
import struct
import subprocess
import sys
import time
from contextlib import ExitStack

import cv2
import mediapipe as mp
import numpy as np


# 这里的整数表示检测到的伸指总数，动作名必须与 C++ 端识别的字符串一致。
# 其它手指数仅在画面中显示，不进入动作确认流程。
ACTIONS = {1: "Sit", 2: "Hello", 3: "Heart"}
HOLD_SECONDS = 5.0  # 保持时长，单位为秒
ROBOT_IP = "192.168.123.161"  # Go2 有线接口地址
# 按当前脚本位置寻找编译结果，允许从其它目录调用本程序。
BRIDGE = Path(__file__).resolve().parent / "build" / "go2_bridge"
WINDOW = "Go2 hand gestures - Q or Esc to quit"


# 同一台机器可能同时存在虚拟网卡和有线网卡。调用者可以直接指定网卡名。
def resolve_interface(interface):
    if interface is None:
        try:
            # 未指定网卡时，查询操作系统去往 Go2 的 IPv4 路由。
            # 读取 JSON 中的 dev 字段，比按固定列拆分终端文字更稳妥。
            route = subprocess.run(
                ["ip", "-j", "-4", "route", "get", ROBOT_IP],
                capture_output=True, text=True, check=True, timeout=3,
            )
            interface = json.loads(route.stdout)[0]["dev"]  # 内核选中的出口设备
        except (OSError, subprocess.SubprocessError, ValueError, IndexError, KeyError) as error:
            raise RuntimeError(
                f"无法确定 Go2 网卡。请用 ip -4 route get {ROBOT_IP} 查询，再传入网卡名。"
            ) from error
    # 查询路由只说明系统会选择哪张网卡，此处再检查接口是否存在。
    try:
        socket.if_nametoindex(interface)
    except OSError as error:
        raise RuntimeError(f"找不到网卡 {interface}，请用 ip -br -4 addr 查询。") from error
    return interface  # 相机与动作进程使用同一网卡


# MediaPipe Hands 为每只手输出 21 个关键点。使用三维坐标计算关节夹角。
# 手腕为 0，拇指为 1～4，其余四指分别从 5、9、13 和 17 开始。
def count_fingers(hand):
    points = np.array([(p.x, p.y, p.z) for p in hand.landmark])  # 每行对应一个三维点

    # 以关节点 b 为顶点，分别构造指向前后关节的两个向量。
    def straight(a, b, c, threshold):
        left = points[a] - points[b]
        right = points[c] - points[b]
        # 伸直时夹角接近 180°，点积除以两向量长度之积后接近 -1。
        # 将阈值乘到右边即可避免反余弦运算。关键点重合时不能判定方向。
        length = np.linalg.norm(left) * np.linalg.norm(right)
        return length > 0 and np.dot(left, right) <= threshold * length

    # 先处理食指到小指。单个关节伸直并不代表整根手指伸直。
    # 每根手指连续取四个点，近端和远端两个关节必须同时满足角度条件。
    fingers = sum(
        straight(mcp, mcp + 1, mcp + 2, -0.65)
        and straight(mcp + 1, mcp + 2, mcp + 3, -0.65)
        for mcp in (5, 9, 13, 17)  # 四个掌指关节的编号
    )
    # 拇指贴在手掌内侧时也可能局部伸直，因此还要检查它相对手掌的位置。
    # 小指根部到食指根部形成横跨手掌的向量，可同时适用于左右手。
    across_palm = points[5] - points[17]
    # 用点积检查拇指尖是否向食指外侧伸出，再用掌宽的平方归一化阈值。
    # 手掌距离相机改变时，判定依据仍与本只手的尺度相关。
    thumb_projection = np.dot(points[4] - points[5], across_palm)
    thumb = (
        straight(1, 2, 3, -0.5)  # 拇指掌指关节
        and straight(2, 3, 4, -0.65)  # 拇指指间关节
        and thumb_projection > 0.1 * np.dot(across_palm, across_palm)
    )
    # 单手得到 0～5 的计数，双手情形在 annotate 中求和。
    return int(fingers) + int(thumb)


# 对连续视频帧进行时间确认，短暂闪过的手势不会直接触发控制。
class Hold:
    def __init__(self):
        # count 是当前候选手势。started 记录本轮开始时刻，last_frame 记录上一帧。
        # sent 可以防止保持同一个手势时每隔 5 秒重复发送。
        self.count = None
        self.started = 0.0
        self.last_frame = 0.0
        self.sent = False  # 本轮是否已经确认

    def update(self, count, now):
        # 未检测到手、握拳和未配置动作的手指数都会清除当前候选。
        candidate = count if count in ACTIONS else None
        # 手势发生变化或两帧相隔超过 0.75 秒时重新计时。
        # 这样，视频中断期间经过的时间不会被计入连续保持时间。
        if candidate != self.count or now - self.last_frame > 0.75:
            self.count = candidate
            self.started = now  # 新一轮的计时起点
            self.sent = False
        self.last_frame = now
        # 显示进度上限为 5 秒。返回值分别供界面绘制和动作分支使用。
        elapsed = min(now - self.started, HOLD_SECONDS) if candidate else 0.0
        return elapsed, bool(candidate and elapsed >= HOLD_SECONDS and not self.sent)


# 把同一套检测逻辑用于静态照片和连续视频，便于核对识别结果。
def annotate(detector, image):
    # 等比例缩小较宽的图像，减少每帧计算量，同时保留手部几何比例。
    if image.shape[1] > 960:
        image = cv2.resize(image, (960, round(image.shape[0] * 960 / image.shape[1])))
    # OpenCV 解码给出 BGR 顺序，MediaPipe 输入要求 RGB。
    result = detector.process(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
    # 绘制骨架时使用图像上的归一化关键点。没有手时将空值转成空列表。
    landmarks = result.multi_hand_landmarks or []
    for hand in landmarks:  # 逐只手绘制
        mp.solutions.drawing_utils.draw_landmarks(image, hand, mp.solutions.hands.HAND_CONNECTIONS)
    # 计数时改用三维关键点。握拳的结果为 0，没有检测到手返回 None。
    # 这个区分能避免把空画面显示成握拳。
    world_hands = result.multi_hand_world_landmarks
    count = sum(count_fingers(hand) for hand in world_hands) if world_hands else None
    return image, count  # 返回带有手部骨架的画面及计数结果


# 在送往窗口或文件的图像上显示当前手指数、动作名和保持进度。
def draw_status(image, label):
    cv2.putText(image, label, (16, 36), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (0, 255, 0), 2, cv2.LINE_AA)


# 根据文件扩展名保存标注图，同时检查 OpenCV 的写入结果。
def save_image(path, image):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path), image):
        raise RuntimeError(f"无法保存 {path}")


# 相机进程通过标准输出传输连续的 JPEG，帧长度可变。
# 每帧前四字节只表示紧随其后的图像字节数，读满一帧后才开始解码。
def frames(camera):
    while header := camera.stdout.read(4):  # 先读取定长帧头
        # 长度头不完整说明管道已提前结束，此时无法确定该帧的边界。
        if len(header) != 4:
            break
        # <I 表示小端无符号 32 位整数，与 go2_bridge.cpp 的帧头约定一致。
        size, = struct.unpack("<I", header)
        # 长度检查与 C++ 端保持一致，避免异常长度造成大块无效分配。
        if not 4 <= size <= 16 * 1024 * 1024:
            raise RuntimeError("DDS 相机返回了无效帧长度")
        jpeg = camera.stdout.read(size)  # 再读取变长正文
        if len(jpeg) != size:
            break
        # 先将 JPEG 字节视作一维无符号数组，再由 OpenCV 还原为彩色图像。
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        yield image  # 一次向主循环交付一帧
    # 读不到后续帧时尝试获取子进程的退出码，便于区分解码异常和相机退出。
    try:
        exit_code = camera.wait(timeout=2)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError("DDS 相机关闭了视频管道，请检查相机进程日志。") from error
    raise RuntimeError(f"DDS 相机退出（退出码 {exit_code}）或视频帧不完整，请检查相机进程日志。")


# 退出时按用途回收子进程。动作进程需要留出完成当前动作的时间。
def stop_child(child, finish_action=False):
    if finish_action:
        # 关闭输入表示不再发送动作。优先让 C++ 端自行结束当前处理。
        child.stdin.close()
        try:
            child.wait(timeout=12)  # 为动作和恢复阶段预留时间
            return
        except subprocess.TimeoutExpired:
            pass
    # 进程未按时退出才发送终止信号，最后等待操作系统完成回收。
    if child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=2)
        except subprocess.TimeoutExpired:
            child.kill()  # 处理未响应的子进程
            child.wait()  # 读取子进程退出状态


# 静态图片不使用机器狗网卡。实时模式在开始收图之前解析有线接口。
def run(args):
    hold = Hold()  # 每次运行单独计时
    interface = resolve_interface(args.interface) if not args.image else None
    # ExitStack 按注册的相反顺序释放窗口、动作进程、相机进程和检测器。
    with ExitStack() as stack:
        detector = stack.enter_context(mp.solutions.hands.Hands(
            # 图片模式逐张检测；视频模式允许利用上一帧的跟踪结果，最多处理双手。
            static_image_mode=bool(args.image), max_num_hands=2,
            min_detection_confidence=0.5, min_tracking_confidence=0.5,
        ))
        # 单张图片分支在输出结果后直接返回，整个流程不启动硬件接口。
        if args.image:
            image = cv2.imread(str(args.image))
            if image is None:
                raise RuntimeError(f"无法读取 {args.image}")
            image, count = annotate(detector, image)
            print(f"手指数={count if count is not None else '未检测到手'}", flush=True)
            # 请求输出文件时才把手指数叠加到图像，终端文本始终保留。
            if args.output:
                draw_status(image, "No hands" if count is None else f"Fingers: {count}")
                save_image(args.output, image)
            return

        print(f"Go2 网卡 {interface}", flush=True)
        # 相机进程只输出图像帧，识别在当前 Python 进程中完成。
        camera = subprocess.Popen([BRIDGE, "camera", interface], stdout=subprocess.PIPE)
        stack.callback(stop_child, camera)  # 异常退出也关闭相机
        controller = None  # 预览模式的初始状态
        # 控制开关默认关闭。开启后用两条单向管道分别传递动作名和就绪消息。
        if args.control:
            controller = subprocess.Popen(
                [BRIDGE, "control", interface], stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, start_new_session=True,
            )
            # 回收动作进程时允许其请求恢复站立；窗口退出不会再发送新指令。
            stack.callback(stop_child, controller, finish_action=True)
        if not args.headless:
            stack.callback(cv2.destroyAllWindows)

        # busy 表示上一条动作还没有返回就绪消息。图像识别在此期间继续运行。
        busy = False
        decoded_frames = 0  # 用于判定 --frames 指定的结束位置
        invalid_frames = 0
        print("动作模式已开启" if controller else "预览模式", flush=True)
        for image in frames(camera):
            # 若控制子进程提前结束，停止继续发送指令并提示查看原始返回码。
            if controller and controller.poll() is not None:
                raise RuntimeError("动作进程已退出，请查看 SDK 返回码")
            # 零超时查询只读取已经到达的确认，避免主循环停在等待动作的位置。
            if busy and select.select([controller.stdout], [], [], 0)[0]:
                # 只有协议约定的 READY 才会解除忙状态，异常内容不能当成执行成功。
                if controller.stdout.readline() != b"READY\n":
                    raise RuntimeError("动作进程未确认恢复站立")
                busy = False  # 允许接受下一条动作
            # 损坏的 JPEG 不能作为连续手势的一部分，先清除确认计时再等待下一帧。
            if image is None:
                hold.update(None, time.monotonic())
                invalid_frames += 1
                if invalid_frames == 3:  # 连续失败才中断
                    raise RuntimeError("连续 3 帧 JPEG 解码失败")
                continue
            # 有效帧会重置连续解码错误计数，因此偶发丢帧不会被永久累积。
            invalid_frames = 0
            decoded_frames += 1
            image, count = annotate(detector, image)
            # 使用单调时钟，以实际经过的秒数确认手势，避免帧率变化影响触发时间。
            elapsed, confirmed = hold.update(count, time.monotonic())
            if confirmed:
                action = ACTIONS[count]
                # 上一条动作仍未完成时丢弃本次确认，避免过期手势排队执行。
                skipped = bool(controller and busy)
                if controller and not skipped:
                    # 控制协议每行只传送一个动作名，换行符用于标识指令结束。
                    controller.stdin.write((action + "\n").encode())
                    controller.stdin.flush()  # 立即送出整行命令
                    busy = True
                # 预览也会显示已确认的动作名。窗口中的动作提示本身不表示机器狗已动作。
                print(f"手势 {count} 已保持 5 秒，动作 {action}"
                      + ("（动作进程忙，已忽略）" if skipped else ""), flush=True)
                # 同一手势只确认一次。即使刚才因忙而跳过，也需要变换手势后再触发。
                hold.sent = True
            # 分别显示无手、伸指总数、候选动作的计时以及控制进程状态。
            label = "No hands" if count is None else f"Fingers: {count}"
            if count in ACTIONS:
                label += f"  {ACTIONS[count]}  {elapsed:.1f}/5.0 s"
            if busy:
                label += "  [busy]"
            # 没有图形窗口但要保存结果时，也需要在图像中绘制识别文字。
            if args.output or not args.headless:
                draw_status(image, label)
            if not args.headless:
                cv2.imshow(WINDOW, image)
                if (cv2.waitKey(1) & 0xff) in (ord("q"), 27):  # q 或 Esc 关闭预览
                    break
            # 限定帧数时按成功解码的帧计数，文件中只保存最后一张标注图。
            if decoded_frames == args.frames:
                if args.output:
                    save_image(args.output, image)
                print(f"已处理 {decoded_frames} 帧", flush=True)
                break


# 命令行入口把单张图片、实时预览和动作控制三种用途分开。
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interface", nargs="?", help="Go2 网卡，默认按到 192.168.123.161 的路由选择")
    parser.add_argument("--control", action="store_true", help="开启真机动作")
    parser.add_argument("--headless", action="store_true", help="在终端运行")
    parser.add_argument("--frames", type=int, help="处理指定帧数后退出")
    parser.add_argument("--image", type=Path, help="离线识别一张图片")
    parser.add_argument("--output", type=Path, help="保存离线标注图或指定帧数的最后一帧")
    args = parser.parse_args()
    # 限制帧数时至少应处理一张图，避免目标帧永远无法满足。
    if args.frames is not None and args.frames < 1:
        parser.error("--frames 必须大于 0")
    # 对静态图片禁止执行动作，防止测试文件触发真实设备。
    if args.image and args.control:
        parser.error("离线图片模式仅支持识别")
    # 实时模式需要指定结束帧，程序才能确定应该保存哪一张图。
    if args.output and not (args.image or args.frames):
        parser.error("--output 需要 --image 或 --frames")
    try:
        run(args)
    # 将用户中断与设备、图像处理错误区分开，方便终端脚本判断退出原因。
    except KeyboardInterrupt:
        return 130  # 用户中断
    except (OSError, RuntimeError, cv2.error) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
