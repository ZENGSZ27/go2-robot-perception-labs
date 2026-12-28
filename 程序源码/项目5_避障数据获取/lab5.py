#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Go2 实验5 · 激光雷达数据获取"""

# 命令行解析和离线预演只使用 Python 标准库。
import argparse
import csv
# 从系统环境读取实验机配置，换网卡时无需改源码。
import os
import struct
import sys
# 日志显示与持续时间计算共用本机时钟。
import time

# 网卡优先级为命令行、环境变量、默认值 ens33。
# 虚拟机网卡名称可能与宿主机不同。
DEFAULT_IFACE = os.environ.get("GO2_IFACE", "ens33")

# 统一记录本地时刻，便于对照两个终端的执行顺序。
def log(msg):
    # 立即刷新输出，避免重定向时日志滞留在缓冲区。
    print("[%s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)

# 公共工具

# 只在需要连接设备时检查 SDK，离线测试可以独立运行。
def need_sdk():
    try:
        # 此处仅检查可用性，各子命令按需加载具体接口。
        import unitree_sdk2py  # noqa: F401
    # SDK 的底层依赖缺失也可能导致导入失败。
    # 保留原始错误，方便区分包路径和动态库问题。
    except Exception as exc:
        sys.exit(
            "导入 unitree_sdk2py 失败：%s\n"
            "请先执行：cd ~/unitree_sdk2_python && python3 -m pip install -e ." % exc
        )

# 先检查 Python 接口，再初始化 DDS 通信。
def init_dds(args):
    need_sdk()
    # 通信工厂负责创建后续客户端依赖的 DDS 环境。
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    try:
        # 第一个参数是 DDS 域编号，实验统一使用域 0。
        # 第二个参数指定通信网卡，收发双方需能相互发现。
        ChannelFactoryInitialize(0, args.iface)
    # 初始化失败就终止命令，避免后续操作继续等待。
    except Exception as exc:
        # 网卡名存在但未分配地址时也需要排查网络配置。
        sys.exit("DDS 初始化失败（网卡名不对？先 ip addr 确认）：%s" % exc)

# 运动前展示实际将要执行的动作，由操作者确认。
def confirm_safe(args, what):
    # 显式传入 --yes 会跳过交互检查。
    if getattr(args, "yes", False):
        return
    print()
    # 将动作参数展示在确认提示之前。
    log("即将执行：%s" % what)
    print("安全确认：场地平整、2 m 内无人无障碍、遥控器在手、机器人处于 normal 运控模式。")
    # 去掉首尾空白并统一大小写，减少输入格式差异。
    try:
        ans = input("输入 yes 继续，其他任意键取消: ").strip().lower()
    # 终端重定向或管道结束都可能触发 EOF。
    except EOFError:
        # 输入流关闭时按未确认处理，避免无人值守时启动。
        ans = ""
    # 空输入或其他回答均取消动作。
    if ans != "yes":
        sys.exit("已取消。")

# 项目 5：雷达点云 / 高度图 / 障碍距离

# 将点字段的类型编号转换成 struct 解包格式。
# 例如 7 表示单精度浮点数，8 表示双精度浮点数。
_PFMT = {1: "b", 2: "B", 3: "h", 4: "H", 5: "i", 6: "I", 7: "f", 8: "d"}

# 依据消息描述解析坐标，返回按采样顺序排列的三元组。
def parse_cloud(msg, max_points=20000):
    """把 PointCloud2_ 解析成 [(x,y,z), ...]，按字段 offset 取值。"""
    # 分开记录字节偏移和数值类型，允许三个轴使用不同格式。
    offsets = {}
    fmts = {}
    # 字段顺序由发布端决定，不能假定前三项就是坐标。
    for f in msg.fields:
        # 偏移量相对于单个点的起始位置，单位为字节。
        offsets[f.name] = int(f.offset)
        # 未知类型查表得到 None，交给后面的字段检查处理。
        fmts[f.name] = _PFMT.get(int(f.datatype))
    # 任一坐标缺失或类型未知时，整帧返回空列表。
    if not all(k in offsets and fmts.get(k) for k in ("x", "y", "z")):
        return []

    # 将字节序列整理为可按偏移读取的连续缓冲区。
    data = bytes(bytearray(msg.data))
    # 点间距还可能包含强度字段或填充字节。
    step = int(msg.point_step)
    # 按行紧密排列的点云计算总点数。
    # 本实现未单独处理每行末尾的填充。
    n = int(msg.width) * int(msg.height)
    # 排除空帧或无效点间距。
    if n <= 0 or step <= 0:
        return []

    # 用整数步长均匀抽样，步长至少为 1。
    # 向下取整意味着输出数量可能超过目标点数。
    stride = max(1, n // max(1, max_points))
    # 发送端字节序决定解包方向，缺省按小端读取。
    prefix = ">" if getattr(msg, "is_bigendian", False) else "<"
    pts = []
    # 从首点开始等间隔取样，无需先解码整帧。
    for i in range(0, n, stride):
        # 先定位到第 i 个点，再加各字段的相对偏移。
        base = i * step
        # 缓冲区尾部不足一个完整点时停止读取。
        if base + step > len(data):
            break
        try:
            # unpack_from 返回元组，单个标量取第一个元素。
            x = struct.unpack_from(prefix + fmts["x"], data, base + offsets["x"])[0]
            y = struct.unpack_from(prefix + fmts["y"], data, base + offsets["y"])[0]
            z = struct.unpack_from(prefix + fmts["z"], data, base + offsets["z"])[0]
        except struct.error:
            # 格式或偏移异常时保留此前已成功解析的点。
            break
        # 保持 x、y、z 顺序，与 CSV 列名一致。
        pts.append((x, y, z))
    # 上层以空列表识别没有可用点的情况。
    return pts

# 从指定点云话题采集若干帧，统计各轴坐标范围。
def cmd_cloud(args):
    if args.dry_run:
        log("dry-run：订阅 %s，解析 PointCloud2" % args.topic)
        return
    # 预演分支已返回，只有实际订阅才加载 SDK。
    init_dds(args)
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_

    f = None
    writer = None
    # 仅在请求导出时打开文件，同名文件会被覆盖。
    if args.csv:
        f = open(args.csv, "w", newline="", encoding="utf-8")
        writer = csv.writer(f)
        # 每行对应一个采样点，多帧共用同一个表头。
        writer.writerow(["x", "y", "z"])

    # 主线程和回调共享接收帧数。
    state = {"n": 0}
    # 超时从开始准备订阅时计算。
    t0 = time.time()

    def cb(msg):
        # 达到指定帧数后忽略后续回调。
        if state["n"] >= args.frames:
            return
        # 先计数再解析，因此空帧也占用采集名额。
        # 统计有效帧时还需检查解析结果。
        state["n"] += 1
        # 将字节解码与通信分离，方便用合成数据独立测试。
        pts = parse_cloud(msg, args.max_points)
        # 没有有效坐标时跳过极值计算。
        if not pts:
            log("第 %d 帧：没有解析到点（检查 fields/point_step）" % state["n"])
            return
        # 按轴拆分采样点，为分别计算上下界做准备。
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        zs = [p[2] for p in pts]
        # 范围来自抽样结果，未必覆盖原始点云的所有极值。
        log(
            "第 %d 帧：%d 点，x[%.2f, %.2f] y[%.2f, %.2f] z[%.2f, %.2f]"
            % (state["n"], len(pts), min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))
        )
        # 文件只保存坐标，不额外写入帧号。
        # 若需逐帧分析，可每次只采一帧。
        if writer is not None:
            for p in pts:
                # 同一行的三个数来自同一个采样点。
                writer.writerow(p)

    # 根据命令行选择原始或去畸变点云。
    sub = ChannelSubscriber(args.topic, PointCloud2_)
    # 将回调队列长度设为 3。
    sub.Init(cb, 3)
    try:
        # 达到目标帧数或等待超时，任一条件满足即退出。
        while state["n"] < args.frames and time.time() - t0 < args.timeout:
            # 等待回调更新计数，避免主线程忙等。
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # 关闭订阅后再释放文件句柄。
        sub.Close()
        if f is not None:
            f.close()
    # 零帧说明未收到消息，与收到但解析失败分开诊断。
    if state["n"] == 0:
        log("超时：没收到点云，检查话题名、网卡、机器人是否在发布")

# 对高度栅格统计极值、平均高度和达到阈值的单元数。
def cmd_heightmap(args):
    if args.dry_run:
        log("dry-run：订阅 rt/utlidar/height_map_array")
        return
    init_dds(args)
    from unitree_sdk2py.core.channel import ChannelSubscriber
    # 高度图采用专用消息类型，不能用点云格式解包。
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import HeightMap_

    f = None
    writer = None
    # 按需导出行、列和高度，便于重新绘制栅格。
    if args.csv:
        f = open(args.csv, "w", newline="", encoding="utf-8")
        writer = csv.writer(f)
        # 行列为数组索引，换算空间位置还需原点与分辨率。
        writer.writerow(["row", "col", "height"])

    # 帧计数独立于每帧包含的栅格数量。
    state = {"n": 0}

    def cb(msg):
        # 限制回调处理的最大帧数。
        if state["n"] >= args.frames:
            return
        # 空高度图也会消耗一次接收额度。
        state["n"] += 1
        # 宽度对应列数，高度对应行数。
        w = int(msg.width)
        h = int(msg.height)
        # 复制一维高度数组，后续统计以实际数据长度为准。
        data = list(msg.data)
        # 空数组不能计算最值或均值。
        if not data:
            log("第 %d 帧：高度图为空" % state["n"])
            return
        # 最低与最高值描述当前帧的高度范围。
        mn, mx = min(data), max(data)
        # 每个栅格在平均值中权重相同。
        mean = sum(data) / len(data)
        # 等于阈值的单元也计入，结果是栅格数而非障碍物个数。
        high = sum(1 for v in data if v >= args.threshold)
        # 输出原点和分辨率，便于解释栅格的空间含义。
        log(
            "第 %d 帧：%dx%d res=%.3f origin=(%.2f,%.2f) cells=%d "
            "min=%.2f max=%.2f mean=%.2f >=%.2fm:%d"
            % (state["n"], w, h, msg.resolution, msg.origin[0], msg.origin[1],
               # 日志中的单元数取自实际数组长度。
               len(data), mn, mx, mean, args.threshold, high)
        )
        if writer is not None:
            # 只导出数据足够的完整行，避免末行越界。
            # 分母至少为 1，防止宽度为零时除零。
            for r in range(min(h, len(data) // max(1, w))):
                for c in range(w):
                    # 按行优先顺序将二维索引转换为一维下标。
                    idx = r * w + c
                    # 最后一次检查保证下标仍在当前数据范围内。
                    if idx < len(data):
                        # 保留原始高度，便于离线更换阈值重新统计。
                        writer.writerow([r, c, data[idx]])

    # 订阅高度图专用话题，回调中完成整帧处理。
    sub = ChannelSubscriber("rt/utlidar/height_map_array", HeightMap_)
    sub.Init(cb, 3)
    t0 = time.time()
    try:
        # 超时可防止发布端无数据时一直等待。
        while state["n"] < args.frames and time.time() - t0 < args.timeout:
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # 先停止订阅，再关闭可能已打开的 CSV。
        sub.Close()
        if f is not None:
            f.close()

# 按给定时长读取三个方向的距离。
def cmd_range(args):
    if args.dry_run:
        log("dry-run：订阅 rt/utlidar/range_info")
        return
    init_dds(args)
    from unitree_sdk2py.core.channel import ChannelSubscriber
    # 此话题以带时间戳的点消息承载三个距离值。
    from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PointStamped_

    def cb(msg):
        # 按本实验约定，三个分量依次表示前、左、右。
        # 这些值按方向分别读取，不计算三维向量长度。
        p = msg.point
        # 同时打印原始分量，方便与方向标签核对。
        log("range: 前=%.2f m 左=%.2f m 右=%.2f m (x=%.2f y=%.2f z=%.2f)"
            % (p.x, p.y, p.z, p.x, p.y, p.z))

    # 固定话题名称，接收端使用与发布端一致的类型。
    sub = ChannelSubscriber("rt/utlidar/range_info", PointStamped_)
    # 每条消息到达时调用一次距离输出函数。
    sub.Init(cb, 10)
    t0 = time.time()
    try:
        # 这里按时长退出，持续时间应设为正值。
        while time.time() - t0 < args.duration:
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # 计时结束或手动中断后释放订阅。
        sub.Close()

# 参数解析

# 统一声明子命令，让每个实验脚本都能独立查看帮助。
def build_parser():
    p = argparse.ArgumentParser(description="Go2 EDU 实训代码包（项目 5）")
    # 必须选择一个子命令，防止省略参数时执行默认动作。
    sub = p.add_subparsers(dest="cmd", required=True)

    # 将通用连接选项挂在子命令下。
    # 例如 --dry-run 应写在具体命令之后。
    def add(name, fn, help_text, robot=True):
        sp = sub.add_parser(name, help=help_text)
        if robot:
            sp.add_argument("--iface", default=DEFAULT_IFACE, help="网卡名，默认 %(default)s")
            sp.add_argument("--dry-run", action="store_true", help="只打印计划，不连 DDS")
            sp.add_argument("--yes", action="store_true", help="跳过安全确认")
        # 把处理函数保存在解析结果中，主入口据此分派。
        sp.set_defaults(func=fn)
        return sp

    # 默认读取去畸变点云，可切换为原始点云。
    sp = add("cloud", cmd_cloud, "项目5：点云订阅与解析")
    sp.add_argument("--topic", default="rt/utlidar/cloud_deskewed",
                    choices=["rt/utlidar/cloud", "rt/utlidar/cloud_deskewed"])
    # 采集帧数与每帧抽样点数分别控制。
    sp.add_argument("--frames", type=int, default=3)
    # 抽样参数影响单帧计算量和 CSV 文件大小。
    sp.add_argument("--max-points", type=int, default=20000)
    sp.add_argument("--csv", default=None)
    # 超时按整次采集计算，不会随新帧重置。
    sp.add_argument("--timeout", type=float, default=60.0)

    # 高度阈值以米为单位，仅影响统计计数。
    sp = add("heightmap", cmd_heightmap, "项目5：高度图订阅与统计")
    sp.add_argument("--frames", type=int, default=3)
    # 默认将高度达到 0.3 米的单元计入结果。
    sp.add_argument("--threshold", type=float, default=0.3, help="障碍高度阈值 m")
    sp.add_argument("--csv", default=None)
    sp.add_argument("--timeout", type=float, default=60.0)

    # 距离命令使用秒数控制观察窗口。
    sp = add("range", cmd_range, "项目5：障碍距离")
    sp.add_argument("--duration", type=float, default=30.0)

    return p

# 解析成功后只执行所选命令。
def main():
    args = build_parser().parse_args()
    try:
        # 参数对象同时携带处理函数和该命令的专用参数。
        args.func(args)
    except KeyboardInterrupt:
        # 用户按 Ctrl+C 时给出简短的退出提示。
        log("中断退出")
    except SystemExit:
        # 保留主动退出时的状态码，方便脚本判断是否成功。
        raise
    except Exception as exc:
        # 将其他异常转为终端可读的失败信息。
        sys.exit("运行失败：%s" % exc)

# 被测试程序导入时不解析命令行。
if __name__ == "__main__":
    main()
