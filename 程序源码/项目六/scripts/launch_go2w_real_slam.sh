#!/usr/bin/env bash
# 项目 6 · 在 WSL2 启动 Go2 EDU 建图，保存地图由另一个终端完成。
set -e
# 默认读取四足版的模型。保留原工程中用于轮足版的型号选项。
robot_model=go2_edu
case "${1:-}" in
    "") ;;
    --go2w) robot_model=go2w; shift ;;
    --help|-h) echo "Usage: bash $0 [--go2w]"; exit 0 ;;
    *) echo "Usage: bash $0 [--go2w]" >&2; exit 2 ;;
esac
if (( $# )); then
    echo "Usage: bash $0 [--go2w]" >&2
    exit 2
fi
# 根据脚本路径确定项目目录，运行时不依赖当前终端所在的位置。
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 加载 Humble、机器狗接口包和工作区，按有线网卡选择 DDS 通信接口。
source "$script_dir/../go2w_ws/scripts/competition_env.sh" real
# 直接查询正在运行的节点，避免使用后台守护进程缓存的旧结果。
ros_nodes="$(ros2 node list --no-daemon --spin-time 1.5)"
# 建图与定位导航会共同使用地图和 TF。发现已有实例时先退出，
# 避免两个节点同时发布同一坐标变换，或让机器人收到重复速度指令。
for node in /slam_toolbox /go2w_real_slam_bridge /go2w_competition_fsm /bt_navigator /go2w_cmd_vel_bridge; do
    if grep -Fxq "$node" <<< "$ros_nodes"; then
        echo "Stop the existing ROS launch before mapping: $node" >&2
        exit 1
    fi
done

# WSL 图形窗口使用普通 X11 传输，避免共享内存兼容问题。
export QT_X11_NO_MITSHM=1
# Go2 EDU 使用已经展开的 URDF；带轮型号需要先展开 xacro 宏。
if [[ "$robot_model" == go2_edu ]]; then
    model_dir="$(ros2 pkg prefix --share go2_edu_description)"
    description="$(cat "$model_dir/urdf/go2_description.urdf")"
else
    model_dir="$(ros2 pkg prefix --share go2w_description)"
    description="$(xacro "$model_dir/urdf/go2w_description.urdf.xacro")"
fi
# 只跟踪由本脚本启动的后台进程，不影响其它终端的 ROS 节点。
pids=()
cleanup() {
    if (( ${#pids[@]} )); then
        # 先通知各节点结束，再等待系统回收它们的进程资源。
        kill -TERM "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
# 正常退出、Ctrl+C 和终止信号都通过同一个出口清理后台任务。
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# 发布机器人各连杆之间的坐标关系，供点云变换和 RViz 模型显示使用。
"$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" --ros-args \
    -p "robot_description:=$description" &
pids+=($!)  # 记录模型发布进程
# 桥接程序从传感器数据估计里程计，并把调平后的点云投影到二维扫描。
# 参数文件中的屏蔽范围用于剔除机身附近的回波。
"$(ros2 pkg prefix go2w_driver)/lib/go2w_driver/real_slam_bridge" --ros-args \
    --params-file "$script_dir/go2w_real_slam_params.yaml" \
    -p robot_model:="$robot_model" &
pids+=($!)  # 记录传感器桥接进程
# 异步 SLAM 接收扫描数据，结合里程计和坐标变换更新 /map。
# 实机数据使用系统时间，避免等待仿真环境才会发布的 /clock。
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false \
    slam_params_file:="$script_dir/go2w_real_slam_params.yaml" &
pids+=($!)  # 记录 SLAM 启动进程
# RViz 位于前台。先在另一终端保存地图，再关闭此窗口。
rviz2 -d "$script_dir/go2w_real_slam.rviz"
