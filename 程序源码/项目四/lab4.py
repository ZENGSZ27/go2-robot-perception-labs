#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Go2 实验4 · 高层运动控制"""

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

# 项目 4：运动控制与状态

# 实验动作按坐下、保持、起立的顺序执行。
def cmd_sit(args):
    if args.dry_run:
        log("dry-run：Sit，%.1fs 后 RiseSit" % args.hold)
        return
    # 操作者确认后才初始化运动客户端。
    confirm_safe(args, "Sit 坐下，%.1f s 后 RiseSit 起立" % args.hold)
    init_dds(args)
    # 仅运动指令需要该客户端，状态采集走订阅接口。
    from unitree_sdk2py.go2.sport.sport_client import SportClient

    sc = SportClient()
    # 这里限制接口等待时间，坐下保持时间由 hold 指定。
    sc.SetTimeout(10.0)
    # 初始化完成后才发送第一条姿态指令。
    sc.Init()
    # 记录 Sit 的返回码，便于排查指令是否被接受。
    log("Sit -> %s" % sc.Sit())
    # 等待按秒计时，程序没有通过状态话题确认姿态。
    time.sleep(args.hold)
    # 请求从坐姿起立，实际姿态需另行观察。
    log("RiseSit -> %s" % sc.RiseSit())

# 将用户输入约束在本实验使用的速度范围内。
def cmd_move(args):
    # 机体前方为 x 正方向，线速度单位为米每秒。
    vx = max(-0.5, min(0.5, args.vx))
    # 左侧为 y 正方向，侧移上限小于前进上限。
    vy = max(-0.3, min(0.3, args.vy))
    # 绕 z 轴逆时针为正，角速度单位为弧度每秒。
    vyaw = max(-0.5, min(0.5, args.vyaw))
    # 先限幅再预演，便于离线检查边界输入。
    if args.dry_run:
        log("dry-run：Move(vx=%.2f, vy=%.2f, vyaw=%.2f) %.1fs 后 StopMove" % (vx, vy, vyaw, args.seconds))
        return
    # 确认提示显示限幅后的值，与下发参数一致。
    confirm_safe(args, "以 vx=%.2f vy=%.2f vyaw=%.2f 运动 %.1f s" % (vx, vy, vyaw, args.seconds))
    # 取消确认时不会进入通信初始化。
    init_dds(args)
    from unitree_sdk2py.go2.sport.sport_client import SportClient

    sc = SportClient()
    # 十秒是接口超时设置，与默认两秒的运动窗口无关。
    sc.SetTimeout(10.0)
    sc.Init()
    # 把运动和等待放入同一个受保护的代码块。
    try:
        # 三个参数依次为前向速度、侧向速度和偏航角速度。
        log("Move -> %s" % sc.Move(vx, vy, vyaw))
        # 在本地计时，持续时间不代表实测位移。
        time.sleep(args.seconds)
    finally:
        # 正常结束或等待中断时均尝试停止运动。
        log("StopMove -> %s" % sc.StopMove())

# 订阅高层运动状态，按时间间隔打印或保存采样值。
def cmd_state(args):
    if args.dry_run:
        log("dry-run：订阅 rt/sportmodestate")
        return
    init_dds(args)
    from unitree_sdk2py.core.channel import ChannelSubscriber
    # 消息类型必须与运动状态话题匹配。
    # 消息中同时提供运动模式、机体状态和惯性数据。
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

    f = None
    writer = None
    # 只有指定 --csv 时才创建输出文件。
    # 写入模式会覆盖同名文件。
    if args.csv:
        # newline 交由 CSV 模块管理，避免多出空行。
        f = open(args.csv, "w", newline="", encoding="utf-8")
        writer = csv.writer(f)
        # 表头与回调写入的各列按相同顺序排列。
        writer.writerow(
            ["stamp", "mode", "gait", "x", "y", "z", "vx", "vy", "yaw_speed",
             "body_height", "roll", "pitch", "yaw"]
        )

    # 用列表保存上次采样时刻，供多次回调共享。
    last = [0.0]

    def cb(msg):
        # 本机时间用于节流，CSV 则保留消息原始时间戳。
        now = time.time()
        # 未满采样间隔时跳过本次打印和写盘。
        # period 为零时处理每条回调消息。
        if args.period and now - last[0] < args.period:
            return
        # 记录通过筛选的时刻，跳过的帧不重置间隔。
        last[0] = now
        # 兼容消息中没有惯性测量数据的情况。
        imu = getattr(msg, "imu_state", None)
        # 缺失时的三个零是占位值，不能作为实测姿态。
        rpy = list(imu.rpy) if imu is not None else [0.0, 0.0, 0.0]
        # 位置取三个分量，平面速度只用前两个分量。
        pos = list(msg.position)
        # 速度数据来自状态消息，可能与目标速度不同。
        vel = list(msg.velocity)
        # 终端的 yaw 对应偏航角速度，姿态角见 rpy。
        # 分析时要区分角速度与偏航角。
        log(
            "mode=%s gait=%s pos=(%.2f,%.2f,%.2f) vel=(%.2f,%.2f) yaw=%.2f "
            "body_h=%.3f rpy=(%.1f,%.1f,%.1f)"
            % (msg.mode, msg.gait_type, pos[0], pos[1], pos[2],
               vel[0], vel[1], msg.yaw_speed, msg.body_height,
               rpy[0], rpy[1], rpy[2])
        )
        # CSV 写入原始值，避免终端格式化带来的精度损失。
        if writer is not None:
            # 数据列以设备时间戳开头，便于按采样顺序分析。
            writer.writerow([msg.stamp, msg.mode, msg.gait_type,
                             pos[0], pos[1], pos[2], vel[0], vel[1],
                             msg.yaw_speed, msg.body_height,
                             rpy[0], rpy[1], rpy[2]])

    # 在固定话题注册订阅，消息到达后异步处理。
    sub = ChannelSubscriber("rt/sportmodestate", SportModeState_)
    # 回调队列长度与采样周期分别配置。
    sub.Init(cb, 5)
    t0 = time.time()
    try:
        # 时长为零时等待用户手动中断。
        while not args.duration or time.time() - t0 < args.duration:
            # 短暂休眠期间，接收回调仍可处理数据。
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # 先停止接收消息，再关闭文件并刷新剩余数据。
        sub.Close()
        if f is not None:
            f.close()

# 参数解析

# 统一声明子命令，让每个实验脚本都能独立查看帮助。
def build_parser():
    p = argparse.ArgumentParser(description="Go2 EDU 实训代码包（项目 4）")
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

    # hold 只控制坐姿保持时间。
    sp = add("sit", cmd_sit, "项目4：坐下再起立")
    sp.add_argument("--hold", type=float, default=3.0, help="坐下保持秒数")

    # 采样间隔和订阅总时长可以分别设置。
    sp = add("state", cmd_state, "项目4：订阅运动状态")
    # duration 决定观察窗口，单位为秒。
    sp.add_argument("--duration", type=float, default=0.0)
    sp.add_argument("--period", type=float, default=1.0, help="打印间隔秒")
    # 未提供文件路径时仅向终端输出。
    sp.add_argument("--csv", default=None, help="另存 CSV 路径")

    # 省略侧移和偏航参数时仅沿机体前方运动。
    sp = add("move", cmd_move, "项目4：低速移动（有限幅）")
    sp.add_argument("--vx", type=float, default=0.2)
    sp.add_argument("--vy", type=float, default=0.0)
    sp.add_argument("--vyaw", type=float, default=0.0)
    sp.add_argument("--seconds", type=float, default=2.0)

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
