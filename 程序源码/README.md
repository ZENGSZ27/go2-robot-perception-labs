# 机器人感知综合实训 · Go2 实验三至五

每个实验目录都可单独使用。查找报告中的关键代码时，打开上级目录的《报告源码索引.txt》，按函数名和行号定位。各脚本从 go2_lab/go2lab.py 拆分，点云测试取自 test_offline.py。

## 运行环境

使用 Python 3，以下命令在对应实验目录内执行。若系统使用 python3，请将命令中的 python 换成 python3。离线预演和点云测试只需要标准库。运行 `python lab3.py --help` 可查看实验三的子命令，其他脚本同理。

连接设备时需另行配置 Cyclone DDS 和 unitree_sdk2py。网卡默认取环境变量 GO2_IFACE，未设置时使用 ens33。可用 --iface 指定实际网卡。所有预演命令均带 --dry-run，只显示计划，不建立 DDS 连接。去掉该参数可能触发实际动作。运动前应确认场地、设备状态与急停条件，保留交互确认。

## 实验三 · 基础模块与 DDS 通信

```text
python lab3.py hello-sub --duration 10 --dry-run
python lab3.py hello-pub --duration 5 --rate 1 --dry-run
python lab3.py obstacle --dry-run
python lab3.py vui --target brightness --level 3 --dry-run
```

**收发流程**　定义 UserData → 初始化 DDS → 先启动订阅端并注册回调 → 发布端周期写入消息 → 核对回调计数 → 关闭通道。

默认话题为 topic，发布间隔为 1 秒。收发双方的话题、类型和域编号需一致。报告可对照发布端的尝试次数与订阅端的接收次数。原实验记录显示回环接收 2 条消息，仅验证本机收发。避障及灯光、音量控制只有预演记录。

## 实验四 · 高层运动控制

```text
python lab4.py sit --dry-run
python lab4.py move --vx 0.8 --vy -0.4 --vyaw 0.6 --seconds 2 --dry-run
python lab4.py state --duration 10 --period 1 --csv state.csv --dry-run
```

**运动流程**　读取目标速度 → 三轴分别限幅 → 预演时打印并返回 → 实机模式下确认动作、初始化客户端、发送 Move → 等待 → 在 finally 中请求 StopMove。

第二条示例故意输入超限值，预演应显示 0.50 m/s、−0.30 m/s 和 0.50 rad/s。state 独立订阅 rt/sportmodestate，可记录位置、速度和姿态。预演不生成 CSV。现有记录未包含真机位移，不能据此计算实测速度误差。

## 实验五 · 激光雷达数据获取

```text
python lab5.py cloud --frames 1 --csv cloud.csv --dry-run
python lab5.py heightmap --threshold 0.3 --dry-run
python lab5.py range --dry-run
python test_offline.py
```

**点云流程**　读取字段名、类型与偏移 → 检查坐标是否齐全 → 按点间距与字节序解码 → 提取三维坐标 → 统计范围并按需导出。

默认话题为 rt/utlidar/cloud_deskewed，原始点云可用 --topic rt/utlidar/cloud 指定。高度图统计达到阈值的栅格数，距离命令按前、左、右打印三个分量。

离线测试构造两个点 (1, 2, 3) 和 (4, 5, 6)，核对解析结果，再验证缺少 z 字段时返回空列表。正常输出包含两条 [OK]。原实验没有留存真机点云，应将合成帧测试与实机采集结果分开说明。
