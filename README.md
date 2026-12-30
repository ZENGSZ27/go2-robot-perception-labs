# 宇树 Go2 EDU 机器人感知综合实训

**V1.6** 收录项目 3–8 和 Go2 自主跟随创新实验。项目 3–5 从 DDS 通信、运动控制入手，练习读取和解析雷达数据。项目 6–8 分别展示建图导航、相机采集和手势识别。创新实验将人体跟踪与雷达测距结合，用于跟随选定的人。

[浏览源码](程序源码) · [实验照片与视频](实验视频或照片) · [项目 3–5 报告源码索引](程序源码/报告源码索引.txt) · [自主跟随源码](程序源码/创新实验_Go2自主跟随)

## 快速开始

没有机器人也可以用 Python 3 预演 DDS 订阅并测试点云解析。以下两条命令在仓库根目录执行，只需 Python 标准库。

```bash
python3 程序源码/项目三/lab3.py hello-sub --duration 10 --dry-run
python3 程序源码/项目五/test_offline.py
```

## 项目导航

| 项目 | 主要程序 | 实验附件 |
| --- | --- | --- |
| [3 · 基础模块使用](程序源码/项目三) | `lab3.py` 进行 DDS 消息收发、避障与灯光音量控制 | — |
| [4 · 高层运动控制](程序源码/项目四) | `lab4.py` 控制坐下、起立和移动，支持运动状态采集 | — |
| [5 · 避障数据获取](程序源码/项目五) | `lab5.py` 读取激光点云、高度图和三向距离，`test_offline.py` 验证点云解析 | — |
| [6 · 路径规划与自主导航](程序源码/项目六) | 将雷达点云转为二维扫描，用 SLAM Toolbox 建图、AMCL 定位、Nav2 规划路径 | [栅格地图、RViz 地图视图和导航原截图](实验视频或照片/项目6_路径规划与自主导航) |
| [7 · 多媒体数据获取](程序源码/项目七) | `photo.cpp` 请求 JPEG，`video.py` 使用 GStreamer 和 OpenCV 接收 H.264 视频 | [三张照片、视频首帧和 MP4 样片](实验视频或照片/项目7_多媒体数据获取) |
| [8 · 手势识别](程序源码/项目八) | `gesture.py` 根据每只手的 21 个关键点计算伸指数量，`go2_bridge.cpp` 负责取图和动作请求 | [手部关键点、手指计数和无手势画面](实验视频或照片/项目8_手势识别) |
| [创新实验 · Go2 自主跟随](程序源码/创新实验_Go2自主跟随) | `real_follow.py` 跟踪目标并融合测距，`real_guard.py` 检查运动指令 | [离线测试](程序源码/创新实验_Go2自主跟随/test_real_follow.py) |

下文命令均在表中对应的源码目录执行。项目 6–8 的实验环境为 WSL2、Ubuntu 22.04 和 ROS 2 Humble。

## 项目 3–5　运行示例

三个实验脚本由 `go2_lab/go2lab.py` 拆分。预演和点云测试仅需 Python 3 标准库。`--dry-run` 只显示计划，不连接设备。连接实机需配置 Cyclone DDS 和 `unitree_sdk2py`，用 `--iface` 指定网卡。去掉预演参数可能触发实际动作。

### 项目 3　基础模块使用

```bash
python3 lab3.py hello-sub --duration 10 --dry-run
python3 lab3.py hello-pub --duration 5 --rate 1 --dry-run
python3 lab3.py obstacle --dry-run
python3 lab3.py vui --target brightness --level 3 --dry-run
```

### 项目 4　高层运动控制

```bash
python3 lab4.py sit --dry-run
python3 lab4.py move --vx 0.8 --vy -0.4 --vyaw 0.6 --seconds 2 --dry-run
python3 lab4.py state --duration 10 --period 1 --csv state.csv --dry-run
```

### 项目 5　避障数据获取

```bash
python3 lab5.py cloud --frames 1 --csv cloud.csv --dry-run
python3 lab5.py heightmap --threshold 0.3 --dry-run
python3 lab5.py range --dry-run
python3 test_offline.py
```

## 项目 6　建图与导航

[go2_edu_map_164620.yaml](程序源码/项目六/maps/go2_edu_map_164620.yaml) 与同名 PGM 需放在一起。地图为 576 × 1120 格，每格边长 2 厘米。地图预览中白色表示可通行区域，黑色表示障碍物，灰色表示未知区域。

```bash
source /opt/ros/humble/setup.bash
python3 view_map.py
```

查看地图需安装 RViz2、Nav2 和 Cyclone DDS 的 ROS 2 支持包。默认视图保留未知区域，添加 `--nav2` 可按原导航阈值显示。查看器不控制机器人。

实机工程在 `go2w_ws/src` 中。首次构建运行 `bash install_wsl2.sh`。在有线连接下，使用 `bash scripts/launch_go2w_real_slam.sh` 建图，另开终端运行 `bash scripts/save_go2w_map.sh`，新地图保存至 `~/maps`。结束建图后，运行 `bash scripts/launch_go2_nav_rviz.sh` 加载随包地图。先用 **2D Pose Estimate** 核对位置和朝向，再用 **Nav2 Goal** 选取目标。

## 项目 7　相机采集

项目 7、8 的 C++ 接口依赖 Unitree SDK2。视频程序使用带 GStreamer 支持的系统 OpenCV。将下方的 `eth0` 换成连接 Go2 的网卡名。

```bash
cmake -S . -B build && cmake --build build -j2
./build/go2_photo eth0 photos 3
/usr/bin/python3 -s video.py eth0
```

## 项目 8　手势识别

```bash
cmake -S . -B build && cmake --build build -j2
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -s gesture.py
```

默认只预览。按 `q` 或 `Esc` 退出。仅在实机周围有足够空间且有人看护时使用 `--control`。伸出 1、2、3 根手指并连续保持 5 秒，分别请求坐下、招手、比心。画面中的计数表示识别结果，动作是否执行需核对机身反馈。

## 创新实验　Go2 自主跟随

[主程序](程序源码/创新实验_Go2自主跟随/real_follow.py) 使用 YOLOv8n 检测行人，通过 [ByteTrack 配置](程序源码/创新实验_Go2自主跟随/bytetrack_real.yaml) 跟踪选定目标。程序优先利用 L1 雷达点云估计距离，缺少有效点云时可用单目估计。目标过近时暂停前进，丢失目标后先暂停，再原地旋转搜索。

### 离线测试

在已配置项目依赖的 Linux 环境中执行。主程序导入了 Linux 的 `fcntl` 模块，原生 Windows Python 无法直接运行。

```bash
python3 test_real_follow.py
```

五组测试覆盖起步与速度滞回、障碍物噪声过滤、运动指令限制、搜索转向和测距回退。全部通过时输出 `ALL_TESTS_PASSED`。

### 实机环境

> [!WARNING]
> [start.sh](程序源码/创新实验_Go2自主跟随/start.sh) 默认传入 `--allow-motion`，启用实机运动权限。程序启动后处于停止状态，选定目标并按 S 后可开始跟随。搜索时机器人可能原地转动，重新识别目标后可能自动恢复跟随。

启动脚本沿用原实验机配置。迁移到其他机器时，先核对以下设置。

- **工作区**　检查 `~/go2_p2/vm_env.sh`、Unitree 消息包、`~/go2_p2_ws` 和 Python 3.10 虚拟环境。脚本从 `~/go2_real_follow` 启动主程序。
- **模型**　主程序读取 `~/go2_tracking_assets/yolov8n.pt`，仓库未附权重。
- **网络**　脚本中的 Cyclone DDS 配置与 `--interface` 均使用 `ens33`，两处需与实际有线网卡一致。
