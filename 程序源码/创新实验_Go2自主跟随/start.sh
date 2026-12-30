#!/usr/bin/env bash
# ==============================================================================
# Unitree Go2 EDU 实机人体识别与自主跟随统一启动脚本
# ==============================================================================
# 遇到任意错误立即终止执行，避免在依赖未就绪时错误下发硬件控制
set -e

# 1. 加载虚拟机 XWayland 显示授权、Python 虚拟环境与 ROS 2 Humble 基础配置
source "$HOME/go2_p2/vm_env.sh" build
# 2. 加载 Unitree Go2 EDU 自定义 ROS 2 底层消息包（unitree_go / unitree_api）
source "$HOME/.local/share/go2w-vmware-field/underlay/local_setup.bash"
# 3. 加载 P2 感知与点云坐标变换工作区（提供 go2_driver.sensor_transforms 等）
source "$HOME/go2_p2_ws/install/local_setup.bash"

# 4. 追加 Python 依赖环境与 unitree_sdk2_python 源码路径至 PYTHONPATH
export PYTHONPATH="$HOME/go2_follow_venv/lib/python3.10/site-packages:$HOME/go2_follow_deps/unitree_sdk2_python:$PYTHONPATH"

# 5. 指定 ROS 2 中间件为 CycloneDDS，并将 DDS 通信严格绑定到连接 Go2 EDU 的有线网卡 ens33
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
unset FASTRTPS_DEFAULT_PROFILES_FILE
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="ens33"/></Interfaces></General></Domain></CycloneDDS>'

# 6. 关闭 Ultralytics 启动期联网检查，确保无外网环境下稳定启动
export YOLO_AUTOINSTALL=false

# 7. 进入程序目录并拉起 Go2 EDU 实机自主跟踪主程序（支持透传额外调参选项）
cd "$HOME/go2_real_follow"
exec python3 real_follow.py --interface ens33 --allow-motion "$@"
