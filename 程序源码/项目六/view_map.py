#!/usr/bin/env python3
"""用 Nav2 地图服务和 RViz2 查看项目 6 保存的栅格地图。"""
import argparse
import os
from tempfile import TemporaryDirectory
from pathlib import Path

import yaml
from launch import LaunchDescription, LaunchService
from launch.actions import Shutdown
from launch_ros.actions import Node

# 以脚本所在目录为起点，解压到其它位置时也能找到同一份地图。
# 地图和 RViz 布局共用文件名的主干，防止加载错图。
ROOT = Path(__file__).resolve().parent
IMAGE = ROOT / "maps" / "go2_edu_map_164620.pgm"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nav2", action="store_true", help="直接使用原始导航阈值显示地图")
    args = parser.parse_args()
    image = IMAGE  # 选择随包地图
    # YAML 记录每个栅格的边长、原点和占用阈值；PGM 保留原始灰度。
    metadata = image.with_suffix(".yaml")
    config = ROOT / "rviz" / f"{image.stem}.rviz"
    # 在启动 ROS 前检查资源是否齐全，避免在窗口中等待缺失的话题。
    for path in (image, metadata, config):
        if not path.is_file():
            parser.error(f"缺少配套文件 {path}")

    # 将查看器限定在本机，并使用独立的 ROS 域，避免与正在运行的导航节点重名。
    # 默认使用域 86，给另一个查看窗口设置不同的 GO2_VIEW_DOMAIN 即可隔离两者。
    os.environ["ROS_LOCALHOST_ONLY"] = "1"  # 限制在本机
    os.environ["ROS_DOMAIN_ID"] = os.environ.get("GO2_VIEW_DOMAIN", "86")
    # 只给本次查看进程设置中间件，不改变其它终端中的 ROS 配置。
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    # WSL 的回环网卡可能不支持组播，显式指定本机作为发现对端。
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain><General><AllowMulticast>false</AllowMulticast></General><Discovery>'
        '<ParticipantIndex>auto</ParticipantIndex><Peers><Peer address="127.0.0.1"/>'
        '</Peers></Discovery></Domain></CycloneDDS>'
    )
    # 兼容 WSL 图形环境中不支持共享内存的窗口系统。
    os.environ.setdefault("QT_X11_NO_MITSHM", "1")

    # 原始 PGM 中的 205 表示未知区域。约 0.196 的占用概率低于导航配置中的 0.25，
    # 直接加载时这部分会变成白色。默认只调整显示阈值，保留三种栅格的区别。
    info = yaml.safe_load(metadata.read_text(encoding="utf-8"))
    # 原图的三种灰度分别为 0、205 和 254，表示占用、未知和可通行。
    with TemporaryDirectory(prefix="go2_map_") as directory:
        if not args.nav2:
            # 临时文件与 PGM 不在同一目录，因此改用绝对路径。
            info["image"] = str(image)
            info["free_thresh"] = 0.196  # 仅用于查看
            metadata = Path(directory) / image.with_suffix(".yaml").name
            metadata.write_text(yaml.safe_dump(info, allow_unicode=True), encoding="utf-8")
        # 临时配置只供地图服务读取，窗口关闭后自动清理，原图和原参数不变。
        return show_map(metadata, config, info["origin"])


def show_map(metadata, config, origin):
    # 只发布静态地图和栅格原点。这里没有启动运动控制、机器人驱动或定位节点。
    # 实机实验的地图分辨率、原点和图像数据全部来自保存的文件。
    server = Node(
        package="nav2_map_server", executable="map_server", name="map_server",
        parameters=[{"yaml_filename": str(metadata), "use_sim_time": False}],
        output="screen",
    )
    # map_server 是生命周期节点，配置并激活后才会向 /map 发布 OccupancyGrid。
    # 使用 autostart 使地图服务在启动时完成配置和激活。
    manager = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="map_lifecycle_manager",
        parameters=[{"autostart": True, "node_names": ["map_server"]}],
        output="screen",
    )
    # 栅格原点位于图像左下角，YAML 中的 x、y 以米为单位，偏航角以弧度为单位。
    # 这是地图自身的坐标变换，不涉及机器人的位置和姿态。
    x, y, yaw = map(str, origin)
    # 发布的是 map 到 grid_origin 的静态坐标关系。
    origin_tf = Node(
        package="tf2_ros", executable="static_transform_publisher",
        arguments=["--x", x, "--y", y, "--z", "0", "--yaw", yaw,
                   "--frame-id", "map", "--child-frame-id", "grid_origin"],
    )
    # RViz 以 map 为固定坐标系，按地图的原点和尺寸确定俯视中心。
    # 关闭窗口时一并退出本次启动的地图服务，不需要手动查找进程。
    window = Node(
        package="rviz2", executable="rviz2", arguments=["-d", str(config)],
        output="screen", on_exit=Shutdown(),  # 窗口退出时关闭查看器
    )
    # 把相关节点放在同一启动服务中，关闭窗口后一起退出。
    service = LaunchService()
    service.include_launch_description(LaunchDescription([server, manager, origin_tf, window]))
    return service.run()


if __name__ == "__main__":
    raise SystemExit(main())
