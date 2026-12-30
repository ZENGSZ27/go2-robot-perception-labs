#!/usr/bin/env bash
# 项目 6 · 启动 Go2 EDU 实机定位和 RViz 点选导航。
set -e
# 使用 Ubuntu 22.04 和 ROS 2 Humble，保持与实训时的依赖版本一致。
if [ "$(. /etc/os-release && echo "$VERSION_ID")" != "22.04" ]; then
    exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@"
fi

# 随包提供的是 16 时 46 分保存的地图；也可以通过第一个参数指定 YAML。
# 从脚本位置推导文件路径，避免依赖原电脑的用户名和工程目录。
kit_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
map_file="${1:-$kit_dir/maps/go2_edu_map_164620.yaml}"
# 地图无法读取时在启动任何硬件节点前退出。
if [[ ! -r "$map_file" ]]; then
    echo "Map file not found: $map_file" >&2
    echo "Usage: bash $0 [~/maps/your_map.yaml]" >&2
    exit 2
fi
# Nav2 在独立进程中加载地图，因此把相对路径转换成绝对路径。
map_file="$(realpath "$map_file")"  # 将目录展开为完整路径

# 按实机模式加载底层驱动和 DDS 配置，同时确定连接 Go2 的网卡。
source "$kit_dir/go2w_ws/scripts/competition_env.sh" real

# 限定网卡检查机器狗的有线地址，防止经其它网络误判为已连接。
if ! ping -I "$GO2W_REAL_IFACE" -c 1 -W 1 192.168.123.161 >/dev/null; then
    echo "Robot 192.168.123.161 unreachable on $GO2W_REAL_IFACE; check power and Ethernet." >&2
    exit 1
fi

# 检查当前 ROS 图，再决定是否启动。建图窗口仍在运行时先结束建图。
# 直接向 ROS 图查询，避免本地守护进程中的历史节点造成误判。
ros_nodes="$(ros2 node list --no-daemon --spin-time 1.5)"
# 同名的里程计桥、速度桥或导航器会使坐标与控制来源难以确定。
for existing in /slam_toolbox /go2w_real_slam_bridge /go2w_cmd_vel_bridge /bt_navigator; do
    if grep -Fxq "$existing" <<< "$ros_nodes"; then
        echo "Stop the existing ROS launch before starting navigation: $existing" >&2
        exit 1
    fi
done

# 这两项只影响 RViz 图形显示，不改变地图和导航算法。
export QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=1  # 使用软件渲染
# 加载四足版模型，后续由 robot_state_publisher 发布连杆变换。
model_dir="$(ros2 pkg prefix --share go2_edu_description)"
robot_description="$(cat "$model_dir/urdf/go2_description.urdf")"
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 记录本次启动的后台进程，退出时逐个回收，保留其它终端的进程。
pids=()
cleanup() {
    if (( ${#pids[@]} )); then
        kill -TERM "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
# 当关闭窗口或在启动终端按 Ctrl+C 时，统一执行清理函数。
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# 先发布机身模型，为后续传感器数据提供正确的坐标关系。
"$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" --ros-args \
    -p "robot_description:=$robot_description" &
pids+=($!)  # 模型发布

# 建图与定位共用同一套点云处理参数和雷达安装关系。
# body_box_x 和 body_box_y 设置机身附近的过滤范围，长度单位为米。
"$(ros2 pkg prefix go2w_driver)/lib/go2w_driver/real_slam_bridge" --ros-args \
    --params-file "$kit_dir/scripts/go2w_real_slam_params.yaml" \
    -p robot_model:=go2_edu \
    -p body_box_x:=0.48 \
    -p body_box_y:=0.38 &
pids+=($!)  # 里程计和雷达

# 速度桥将 ROS 速度请求转交给 Go2 运动接口。
# 线速度参数单位为米每秒，角速度参数单位为弧度每秒。
# 本脚本保留原工程对机载避障的设置，纯地图查看请运行 view_map.py。
"$(ros2 pkg prefix go2w_driver)/lib/go2w_driver/cmd_vel_bridge" --ros-args \
    -p sim_mode:=false \
    -p sdk_interface:="$GO2W_REAL_IFACE" \
    -p disable_onboard_obstacle_avoidance:=false \
    -p max_vx:=0.25 \
    -p min_vx:=0.20 \
    -p min_vyaw:=0.32 &
pids+=($!)  # 速度桥

# 如果已经打开 RViz，就复用现有窗口，避免为同一导航任务重复启动。
use_rviz="${USE_RVIZ:-true}"  # 可由调用终端关闭窗口显示
# 已存在窗口时不再启动第二个 RViz 实例。
if pgrep -x rviz2 >/dev/null 2>&1; then
    use_rviz="false"  # 保持已有窗口
fi

# 输出连接信息，核对网卡、地图以及是否会打开新的可视化窗口。
echo "Robot Ethernet: $GO2W_REAL_IFACE | Map: $map_file | launch_rviz: $use_rviz"
echo "In RViz2: 1) click '2D Pose Estimate' to align pose -> 2) click 'Nav2 Goal' anywhere on map."
# 实机模式使用系统时间。Nav2 读取实验参数文件和刚才选定的地图。
# AMCL 负责地图定位，规划器根据目标生成路径，控制器跟踪路径。
# 在 RViz 先核对定位与激光是否吻合，然后再选择可通行的目标点。
ros2 launch go2w_bringup navigation.launch.py \
    use_sim_time:=false \
    use_rviz:="$use_rviz" \
    field_mode:=false \
    geofence_enabled:=false \
    params_file:="$script_dir/go2_edu_nav2_params.yaml" \
    map:="$map_file"
