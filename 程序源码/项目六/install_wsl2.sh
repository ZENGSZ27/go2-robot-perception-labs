#!/usr/bin/env bash
set -eo pipefail  # 任一安装步骤失败就停止，避免继续使用不完整的环境

# 脚本可从工程外部调用，所有源码路径都以安装脚本所在目录为准。
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# GO2W_PREFIX 可指定独立构建目录，避免覆盖另一套工作区。
prefix="${GO2W_PREFIX:-$HOME/.local/share/go2w-field}"

if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo "Install ROS 2 Humble on Ubuntu 22.04 first." >&2
    exit 1
fi
# 先加载 ROS 的基础环境，再按依赖顺序构建消息与应用包。
source /opt/ros/humble/setup.bash
for tool in colcon xacro; do
    if ! command -v "$tool" >/dev/null; then
        echo "Missing $tool. Install colcon and xacro before building." >&2
        exit 1
    fi
done

# 生成的构建文件放在安装目录中，与提交的源文件分开。
mkdir -p "$prefix" "$HOME/maps"
cd "$prefix"  # 在安装目录下构建
# 在临时副本中构建 Python SDK，避免向 vendor 写入安装缓存。
sdk_tmp="$(mktemp -d)"
trap 'rm -rf "$sdk_tmp"' EXIT
cp -a "$root/vendor/unitree_sdk2_python/." "$sdk_tmp/"
# 从随包 wheel 安装指定版本的 CycloneDDS，构建过程不需要重新下载。
python3 -m pip install --disable-pip-version-check --no-index \
    --find-links "$root/vendor/wheels" --target "$prefix/sdk-python" --upgrade 'cyclonedds==0.10.2'
python3 -m pip install --disable-pip-version-check --no-index --no-build-isolation --no-deps \
    --target "$prefix/sdk-python" --upgrade "$sdk_tmp"

# 第一层提供机器狗消息、机器人模型和连杆网格。
colcon --log-base "$prefix/log/underlay" build \
    --base-paths "$root/vendor/unitree_msgs" "$root/vendor/go2w_description" "$root/vendor/go2_edu_description" \
    --merge-install --build-base "$prefix/build/underlay" --install-base "$prefix/underlay"
# 加载刚生成的消息类型，使第二层的驱动和导航包能够找到它们。
source "$prefix/underlay/local_setup.bash"
# 第二层构建传感器桥接、定位、导航、安全监控等应用包。
colcon --log-base "$prefix/log/competition" build \
    --base-paths "$root/go2w_ws/src" \
    --merge-install --build-base "$prefix/build/competition" --install-base "$prefix/competition"
source "$prefix/competition/local_setup.bash"  # 让下面的检查指向新构建的应用包
# SDK 位于独立目录，只对本次环境添加导入路径。
export PYTHONPATH="$prefix/sdk-python${PYTHONPATH:+:$PYTHONPATH}"

# 检查运动接口和消息类型能否导入，不创建控制客户端也不发送指令。
python3 -c 'from unitree_sdk2py.go2.sport.sport_client import SportClient; from unitree_go.msg import LowState'
# 确认四足版模型和驱动入口可被 ROS 索引到。
test -r "$(ros2 pkg prefix --share go2_edu_description)/urdf/go2_description.urdf"
ros2 pkg executables go2w_driver  # 列出可用的驱动节点
echo "Go2 EDU install complete at $prefix"
