#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Go2 实验3 · 基础模块与DDS通信"""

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

# 项目 3：HelloWorld 发布 / 订阅（对应指导书 2.2 的 UserData 例程）

# 用同一份类型定义创建发布端和订阅端，避免字段不一致。
def _user_data_cls():
    """按指导书定义 UserData：string_data + float_data，typename="UserData"。"""
    # 延迟导入 IDL 模块，让预演也能在未安装 DDS 时运行。
    from dataclasses import dataclass
    from cyclonedds.idl import IdlStruct

    # dataclass 提供按字段顺序构造消息的初始化方法。
    # IDL 类型名用于 DDS 的类型匹配。
    @dataclass
    class UserData(IdlStruct, typename="UserData"):
        # 字符串携带测试内容，浮点数记录发送时间。
        string_data: str
        float_data: float

    # 返回类型本身，发布端稍后才填入消息内容。
    return UserData

# 周期发布测试消息，统计尝试发送的次数。
def cmd_hello_pub(args):
    # 预演在创建通信对象前返回，不会发出数据。
    if args.dry_run:
        log("dry-run：向 %s 发布 UserData，网卡 %s，间隔 %.2fs" % (args.topic, args.iface, args.rate))
        return
    # 使用命令行指定的接口建立通信。
    init_dds(args)
    from unitree_sdk2py.core.channel import ChannelPublisher
# 创建发布者时同时指定话题名和消息类型。

    UserData = _user_data_cls()
    # 完成初始化后才能调用 Write。
    pub = ChannelPublisher(args.topic, UserData)
    # 每次启动发布命令都从零开始统计。
    pub.Init()
    # 从初始化完成后开始计算运行时间。
    n = 0
    t0 = time.time()
    # duration 为零时持续发布，直到用户中断。
    try:
        # 每次重新生成时间戳，便于识别不同消息。
        while not args.duration or time.time() - t0 < args.duration:
            # 写入结果只反映发送端状态。
            # 是否收到要结合订阅端回调日志判断。
            msg = UserData("Hello world", time.time())
            if pub.Write(msg, 0.5):
                log("Publish success. msg: %s" % msg)
            # 持续出现等待提示时，检查订阅端是否已启动。
            else:
                # 匹配失败也会计入尝试次数。
                log("等待订阅端匹配（Waitting for subscriber）")
            # rate 在这里表示间隔秒数，数值越大发送越慢。
            n += 1
            time.sleep(args.rate)
    except KeyboardInterrupt:
        # 中断后仍走清理流程并打印累计次数。
        pass
    # 无论到时还是手动中断，都释放发布资源。
    finally:
        pub.Close()
    log("共发送 %d 条" % n)

# 订阅与发布端一致的话题并统计回调次数。
def cmd_hello_sub(args):
    if args.dry_run:
        log("dry-run：订阅 %s（UserData），网卡 %s" % (args.topic, args.iface))
        return
    # 先选择网卡，再创建订阅对象。
    init_dds(args)
    from unitree_sdk2py.core.channel import ChannelSubscriber

    # 复用同一工厂，确保字段名称和顺序与发送端一致。
    UserData = _user_data_cls()
    # 用可变字典在回调与主流程之间共享计数。
    got = {"n": 0}

    # 每收到一条消息才触发一次回调。
    def cb(msg):
        # 计数依据是回调触发次数，不依赖发送端日志。
        got["n"] += 1
        # 打印消息内容，便于逐条核对发送时间戳。
        log("Subscribe success. msg: %s" % msg)

    sub = ChannelSubscriber(args.topic, UserData)
    # 注册接收回调，队列长度设为 10。
    sub.Init(cb, 10)
    t0 = time.time()
    try:
        # 主线程只负责控制时长，消息由回调处理。
        while not args.duration or time.time() - t0 < args.duration:
            # 短暂休眠，避免等待期间持续占用处理器。
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # 先关闭订阅，再输出本次接收总数。
        sub.Close()
    # 该计数仅覆盖本次订阅窗口。
    log("共收到 %d 条" % got["n"])

# 项目 3：避障开关 / VUI

# 通过避障客户端短时前进，结束时发送零速度。
def cmd_obstacle(args):
    if args.dry_run:
        log("dry-run：避障 SwitchSet(True) + Move(%.2f,0,0) %.1fs" % (args.speed, args.seconds))
        return
    # 确认内容包含实际速度和持续时间。
    confirm_safe(args, "打开避障 API 控制，以 %.2f m/s 前进 %.1f s" % (args.speed, args.seconds))
    init_dds(args)
    from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient

    # 避障前进使用专用客户端，区别于实验四的 SportClient。
    cli = ObstaclesAvoidClient()
    # 客户端超时与前进持续时间是两个独立参数。
    cli.SetTimeout(10.0)
    cli.Init()
    # 记录原始开关状态，供实验前后对照。
    # 下面的调用只记录返回值，未按失败码中止。
    log("SwitchGet -> %s" % (cli.SwitchGet(),))
    # 先请求启用避障，再请求接管运动指令。
    log("SwitchSet(True) -> %s" % cli.SwitchSet(True))
    # 请求由 API 提供运动指令。
    log("UseRemoteCommandFromApi(True) -> %s" % cli.UseRemoteCommandFromApi(True))
    # 给控制模式切换留出时间。
    time.sleep(0.5)
    try:
        # 仅设置前向速度，侧向和转向分量均为零。
        cli.Move(args.speed, 0.0, 0.0)
        # 持续时间由本地计时控制，程序没有测量行进距离。
        time.sleep(args.seconds)
    finally:
        # 即使等待期间被中断，也尝试发出停止指令。
        cli.Move(0.0, 0.0, 0.0)
        # 短暂等待后再切换开关，保留停止指令的执行时间。
        time.sleep(0.3)
        # 这里固定关闭避障开关，并未恢复此前的状态。
        log("SwitchSet(False) -> %s" % cli.SwitchSet(False))

# 通过 VUI 接口分别设置并读回亮度和音量。
def cmd_vui(args):
    if args.dry_run:
        log("dry-run：VUI 亮度/音量（网卡 %s）" % args.iface)
        return
    init_dds(args)
    from unitree_sdk2py.go2.vui.vui_client import VuiClient

    # 亮度和音量共用同一个客户端。
    cli = VuiClient()
    # 设置通信超时，避免把它与各档停留时间混淆。
    cli.SetTimeout(3.0)
    cli.Init()

    # 未指定档位时演示逐档变化，指定时只设置一次。
    def do_brightness(level):
        if level is None:
            # range 的上界不参与循环，因此最后一档为 10。
            for i in range(1, 11):
                log("SetBrightness(%d) -> %s" % (i, cli.SetBrightness(i)))
                # 每档保持 0.3 秒，便于观察亮度变化。
                time.sleep(0.3)
            # 演示结束后亮度归零。
            log("SetBrightness(0) -> %s" % cli.SetBrightness(0))
        else:
            # 单档模式保留所选亮度，跳过循环归零。
            log("SetBrightness(%d) -> %s" % (level, cli.SetBrightness(level)))
        # 同时记录返回码与读回值，便于判断设置结果。
        code, cur = cli.GetBrightness()
        log("GetBrightness -> code=%s level=%s" % (code, cur))

    # 音量演示每档停留半秒，便于分辨变化。
    def do_volume(level):
        if level is None:
            for i in range(1, 11):
                log("SetVolume(%d) -> %s" % (i, cli.SetVolume(i)))
                time.sleep(0.5)
            # 循环模式结束时音量归零。
            log("SetVolume(0) -> %s" % cli.SetVolume(0))
        else:
            # 显式指定 0 也会走单档分支。
            log("SetVolume(%d) -> %s" % (level, cli.SetVolume(level)))
        # 查询实际档位，不能仅凭写入参数判断结果。
        code, cur = cli.GetVolume()
        log("GetVolume -> code=%s level=%s" % (code, cur))

    # 两个条件分别判断，选择 both 时依次执行两项。
    if args.target in ("brightness", "both"):
        do_brightness(args.level)
    if args.target in ("volume", "both"):
        do_volume(args.level)

# 参数解析

# 统一声明子命令，让每个实验脚本都能独立查看帮助。
def build_parser():
    p = argparse.ArgumentParser(description="Go2 EDU 实训代码包（项目 3）")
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

    # 两端默认使用相同话题，可通过 --topic 配对修改。
    sp = add("hello-pub", cmd_hello_pub, "项目3：UserData 发布")
    sp.add_argument("--topic", default="topic", help="默认 topic（与指导书 Python 例程一致）")
    sp.add_argument("--duration", type=float, default=0.0, help="秒，0=一直发")
    # 参数名称为 rate，默认间隔为一秒。
    sp.add_argument("--rate", type=float, default=1.0, help="发布间隔秒")

    # 订阅时长独立设置，便于先启动接收端。
    sp = add("hello-sub", cmd_hello_sub, "项目3：UserData 订阅")
    sp.add_argument("--topic", default="topic", help="默认 topic（与指导书 Python 例程一致）")
    # 设为零时可通过 Ctrl+C 结束订阅。
    sp.add_argument("--duration", type=float, default=0.0, help="秒，0=一直收")

    # 前进速度单位为米每秒，持续时间单位为秒。
    sp = add("obstacle", cmd_obstacle, "项目3：避障开关+前进")
    sp.add_argument("--speed", type=float, default=0.3)
    sp.add_argument("--seconds", type=float, default=3.0)

    # target 选择设备，level 决定单档或循环模式。
    sp = add("vui", cmd_vui, "项目3：灯光亮度/音量")
    sp.add_argument("--target", choices=["brightness", "volume", "both"], default="both")
    # 不传 level 时保留 None，以区别于主动设为零。
    sp.add_argument("--level", type=int, default=None, help="0~10，不给则从 1 循环到 10")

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
