#!/usr/bin/env bash
# 在 SLAM 正常发布 /map 时运行，导出同名的 PGM 图像和 YAML 配置。
set -e
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then  # 查看参数时不需要连接机器人
    echo "Usage: bash $0 [map_name]"
    echo "Default: go2_edu_map_YYYYMMDD_HHMMSS. Existing maps are preserved."
    exit 0
fi
if (( $# > 1 )); then
    echo "Usage: bash $0 [map_name]" >&2
    exit 2
fi
# 省略地图名时自动使用时间戳，便于区分不同轮次的建图。
name="${1:-go2_edu_map_$(date +%Y%m%d_%H%M%S)}"
# 只接收不含目录层级的基本文件名，避免把扩展名重复写入路径。
if [[ ! "$name" =~ ^[a-zA-Z0-9][a-zA-Z0-9_-]*$ ]]; then
    echo "Use a map name with ASCII letters, digits, underscores or hyphens." >&2
    exit 2
fi

# 将新实验结果放入用户主目录的 maps，保留提交包中的地图原件。
mkdir -p "$HOME/maps"
target="$HOME/maps/$name"  # 两个文件共用此前缀
# 先占用同名锁目录，避免两个终端同时向同一目标保存。
lock="$target.lock"  # 用于排除并发同名任务
# 利用目录创建的原子性，只有第一个保存请求能取得同名锁。
if ! mkdir "$lock"; then
    echo "Map name is locked at $target; choose a new name." >&2
    exit 1
fi
# 退出时释放锁。只要已有图像或参数文件，就要求使用新的名称。
trap 'rmdir -- "$lock" || true' EXIT
for output in "$target.yaml" "$target.pgm"; do
    # 符号链接也视作已存在的输出，避免间接写入其它文件。
    if [[ -e "$output" || -L "$output" ]]; then
        echo "Map exists at $target; choose a new name to preserve it." >&2
        exit 1
    fi
done

# 使用与建图进程相同的工作区和 DDS 域，才能订阅同一份地图。
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/../go2w_ws/scripts/competition_env.sh" real
# 从 /map 读取一帧栅格数据，最多等待 10 秒。-f 参数不带后缀。
ros2 run nav2_map_server map_saver_cli -t /map -f "$target" --ros-args -p save_map_timeout:=10.0
# 同时校验两份文件非空，地图服务读取 YAML 时还要访问其引用的 PGM。
# 只有图像及元数据都生成后才打印成功信息。
test -s "$target.yaml"
test -s "$target.pgm"  # 栅格图像必须已写入
printf 'Saved %s.yaml and %s.pgm\n' "$target" "$target"
