#!/usr/bin/python3 -s
"""用 OpenCV 和 GStreamer 接收宇树 Go2 的 H.264 组播。"""

import argparse
import multiprocessing as mp
import os
from pathlib import Path
import socket
import sys
import time


# 父进程以最后一次成功解码的时间为基准，限制连续无帧时长（秒）。
FRAME_TIMEOUT = 12


# 接收、解码和图像显示在同一个子进程内完成。
# 父进程仅共享计时数据，避免跨进程反复复制整幅图像。
def receive(args, last_frame):
    try:
        import cv2  # 延迟导入，父进程无需加载图像后端
    except ImportError:
        sys.exit("缺少 OpenCV。请使用 /usr/bin/python3 -s 并检查 python3-opencv。")
    # 先检查 OpenCV 是否编入 GStreamer 支持，区分后端缺失与网络故障。
    if not cv2.videoio_registry.hasBackend(cv2.CAP_GSTREAMER):
        sys.exit("当前 OpenCV 缺少 GStreamer 后端。请用 /usr/bin/python3 -s 运行本文件。")

    # 网卡名会被拼入带双引号的管线字符串，需要先转义特殊字符。
    iface = args.interface.replace("\\", "\\\\").replace('"', '\\"')
    # 接收 Go2 在 230.1.1.1 的 UDP 1720 端口发送的 RTP 视频。
    # 90000 是 H.264 RTP 时间戳的时钟频率，不能当成视频帧率。
    # 抖动缓冲区用 100 毫秒整理乱序包，再依次解包、解析、解码。
    # 将解码结果转换为 OpenCV 使用的 BGR，接收端只缓存最新的一帧。
    pipeline = (
        f'udpsrc address=230.1.1.1 port=1720 multicast-iface="{iface}" '
        '! application/x-rtp,media=video,encoding-name=H264,clock-rate=90000 '
        '! rtpjitterbuffer latency=100 drop-on-latency=true '
        '! rtph264depay ! h264parse ! avdec_h264 ! videoconvert '
        '! video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false'
    )
    # 显式指定 CAP_GSTREAMER，确保按管线语法解析输入。
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    try:
        if not cap.isOpened():
            sys.exit("打开视频管线失败。请检查网卡以及 h264parse、avdec_h264 插件。")
        count = 0  # 有效帧计数器
        # 不限制帧数时持续预览；有上限时只统计成功解码的图像。
        while args.frames is None or count < args.frames:
            ok, frame = cap.read()  # 阻塞等待下一帧
            # 先确认得到有效图像，才能读取尺寸或调用 imshow。
            if not ok or frame is None:
                sys.exit("视频接收中断，未读到完整的一帧。")
            # 使用单调时钟，避免系统校时造成超时误判。
            last_frame.value = time.monotonic()
            count += 1
            # 只在第一帧读取实际分辨率。NumPy 的前两维按高度、宽度排列。
            if count == 1:
                height, width = frame.shape[:2]  # 忽略第三维的 BGR 通道数
                print(f"已解码首帧，实测 {width} × {height} 像素", flush=True)
                # 可选的首帧存档用于核对图传画质。编码格式由扩展名决定。
                if args.save_frame:
                    ok, encoded = cv2.imencode(args.save_frame.suffix.lower(), frame)
                    if not ok:  # 异常时不写入损坏的文件
                        sys.exit("首帧编码失败。")
                    # 先编码成功再创建输出文件，使用独占写入防止覆盖已有样本。
                    args.save_frame.parent.mkdir(parents=True, exist_ok=True)
                    with args.save_frame.open("xb") as output:  # 已有同名文件时保留原图
                        output.write(encoded.tobytes())
                    print(f"视频首帧已保存至 {args.save_frame.resolve()}", flush=True)
            # 有桌面环境时显示预览，并在刷新画面的同时处理退出按键。
            if not args.headless:
                cv2.imshow("Go2 video - q to quit", frame)
                if cv2.waitKey(1) & 0xff in (ord("q"), 27):  # q 或 Esc
                    break
        print(f"共解码 {count} 帧", flush=True)
    # OpenCV 异常或文件系统错误会让读取进程以失败状态退出。
    except (OSError, cv2.error) as error:
        sys.exit(str(error))
    finally:
        # 释放视频源和窗口，使下一次运行能重新绑定组播端口。
        cap.release()
        if not args.headless:
            cv2.destroyAllWindows()


# 主进程负责参数校验、启动接收器和超时处理。
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interface", help="WSL 中连接 Go2 的网卡名")
    parser.add_argument("--headless", action="store_true", help="只接收，不打开窗口，默认接收 30 帧")
    parser.add_argument("--frames", type=int, help="收到指定帧数后退出")
    parser.add_argument("--save-frame", type=Path, help="将第一帧保存到新的 .jpg 或 .png 文件")
    args = parser.parse_args()
    # 检查系统中确实存在该网卡，避免 GStreamer 回落到其它接口。
    try:
        socket.if_nametoindex(args.interface)  # 这里只查询接口，不发送数据
    except OSError:
        parser.error(f"找不到网卡 {args.interface}，请用 ip -br addr 查看。")
    if args.frames is not None and args.frames < 1:
        parser.error("--frames 需要大于 0。")
    # 无窗口运行时没有键盘退出事件，默认收到 30 帧后自动结束。
    if args.headless and args.frames is None:
        args.frames = 30  # 限定无窗口任务的长度
    # 只允许 OpenCV 可直接编码的 JPEG 和 PNG 图片文件。
    if args.save_frame and args.save_frame.suffix.lower() not in (".jpg", ".jpeg", ".png"):
        parser.error("--save-frame 文件名需要以 .jpg、.jpeg 或 .png 结尾。")
    # WSL 图形窗口依赖 X11 或 Wayland，也可以仅采集图像。
    if not args.headless and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("没有找到图形显示环境。请使用 --headless 接收视频。")

    print(f"正在 {args.interface} 上等待 230.1.1.1:1720 的视频帧…", flush=True)
    # Ubuntu 22.04 的 OpenCV 4.5 可在 open/read 中阻塞。用独立进程限制等帧时间。
    # 共享一个双精度时间戳。若接收器卡在打开管线阶段，也能检测到超时。
    last_frame = mp.Value("d", time.monotonic())
    reader = mp.Process(target=receive, args=(args, last_frame))
    reader.start()  # 由子进程打开视频源
    try:
        while reader.is_alive():
            # 短时间等待后返回主循环，既减少空转，又能及时响应中断。
            reader.join(timeout=0.5)
            if reader.is_alive() and time.monotonic() - last_frame.value > FRAME_TIMEOUT:
                print(f"连续 {FRAME_TIMEOUT} 秒没有解码出视频帧。请检查该网卡有无 UDP 1720 组播。",
                      file=sys.stderr)
                return 1
        # 将子进程的结果传给终端，脚本批量运行时可以据此判断成败。
        return 0 if reader.exitcode == 0 else 1
    except KeyboardInterrupt:
        return 130  # 终端中断的惯用退出码
    finally:
        # 用户按 Ctrl+C 或接收超时都要回收子进程。
        # 若子进程阻塞在底层解码调用中，先请求退出，等待后再强制结束。
        if reader.is_alive():
            reader.terminate()
            reader.join(timeout=1)  # 给接收器一秒钟退出
            if reader.is_alive():
                reader.kill()
            reader.join()  # 等待进程资源被回收


if __name__ == "__main__":
    sys.exit(main())
