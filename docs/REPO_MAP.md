# 仓库目录结构

> 从第 1 章附录移出：读代码时按需查，不必作为正文读。


第一次 clone 下来会看到一堆目录，这张表说明每个是干什么的。

| 目录 | 内容 | 要不要动 |
|---|---|---|
| `PX4-Autopilot/` | PX4 固件源码（SITL 编译产物在这里） | 打补丁时才动 |
| `Micro-XRCE-DDS-Agent/` | Agent 源码（通常用预编译版即可） | 一般不动 |
| `third_party/` | XTDrone2、VINS-Fusion、ego-planner 等上游代码 | 打补丁时才动 |
| `ros2_ws/` | 课程自己的 ROS2 工作区（节点、launch、config、models） | **主要改这里** |
| `patches/` | 19 个补丁（第 2.8 节） | 只读 |
| `scripts/` | 启动/录屏/判分/同步等 20 个脚本 | 可读可改 |
| `tools/` | `grade.py`、`gen_params.py` 等 Python 工具 | 只读 |
| `catalog/` | `scenarios.yaml`、`params.yaml`（唯一事实源） | **不要手改**（由脚本生成） |
| `docs/` | 课程站点与全部文档 | 改文档时动这里 |
| `logs/` | 运行日志（判分读这里） | 可清 |
| `maps/` | 建图产物（`.pgm` + `.yaml`） | 可清 |
| `screenshots/` | 截图素材 | 只增 |
| `videos/` | 录屏素材（`.mp4` / `.gif`） | 可清（大） |
| `weights/` | 模型权重（YOLO 等，数百 MB） | 只读 |

**注意两类"大且可清"的目录**：`logs/`（几十 MB）、`videos/`（几十 MB）、`weights/`（数百 MB 到 GB）。**clone 后如果空间紧张，先看这三个。**

**课程自己的代码在哪**：

```text
ros2_ws/src/drone_sim/
├── drone_sim/        ← 14 个节点的 Python 源码
│   ├── px4_interface.py          所有节点的公共入口
│   ├── offboard_demo.py          首飞演示
│   ├── waypoint_mission.py       航点
│   ├── yolo_detector.py          检测
│   ├── aruco_precision_landing.py 降落
│   ├── lidar3d_adapter.py       点云适配
│   ├── odom_to_tf.py            里程计转 TF
│   ├── vio_evaluator.py         VIO 评测
│   ├── planner_reactive.py      反应式避障
│   ├── ego_bridge.py            ego-planner 桥接
│   ├── bt_mission.py            行为树
│   ├── safety_supervisor.py     安全监督
│   ├── formation_follower.py    编队
│   ├── swarm_agent.py           集群
│   └── vtol_demo.py             VTOL
├── launch/           ← 启动文件
├── config/           ← YAML 配置（任务、slam_toolbox、VINS 等）
└── models/           ← 模型权重（YOLO）
```

**一个规律**：**每章对应一个节点文件**。想深挖哪章，直接读对应文件。

## 附录 B：常用命令速查

### 环境

```bash
source /opt/ros/humble/setup.bash
source <仓库>/ros2_ws/install/setup.bash
echo $AMENT_PREFIX_PATH | tr ':' '\n' | grep -E "ros2_ws|opt/ros"
```

### 编译

```bash
cd <仓库>/ros2_ws
colcon build --symlink-install              # 全量
colcon build --packages-select drone_sim    # 只编本包
```

### 启动

```bash
bash scripts/run_simulation.sh xtd2 gz_x500 aruco          # 平台 机型 世界
bash scripts/clean_sim.sh                                   # 清残留进程
bash scripts/run_yolo.sh <image_topic> [model] [classes]
```

### 观察

```bash
ros2 topic list | grep fmu
ros2 topic hz <topic>
ros2 topic echo <topic> --once
ros2 topic info -v <topic>                  # 看 QoS
ros2 param list <node>
ros2 node list
ros2 pkg executables drone_sim
```

### TF

```bash
ros2 run tf2_tools view_frames              # 生成 frames.pdf
ros2 run tf2_ros tf2_echo map base_link
```

### 判分

```bash
bash scripts/grade.sh --list
bash scripts/grade.sh --scenario <id> --runs 3 --json out.json --md out.md
```

### 排障（本课程常用）

```bash
ps -ef | grep -E "px4|gz sim|MicroXRCE" | grep -v grep    # 看残留
bash scripts/clean_sim.sh                                  # 清场
bash scripts/sim2real_check.sh                             # 环境自检
```

**注意最后一条**：`ps | grep` 里带上 `grep -v grep` 是为了排除 grep 自己——**这是 shell 里最常见的误判来源**。

---

---

## 附录 C：从零安装的完整步骤

假设我们有一台干净的 **Ubuntu 22.04**。按顺序做，每步都有验证点。

### 步骤 0：系统依赖

```bash
sudo apt update
sudo apt install -y git curl build-essential python3-pip
```

**验证**：`python3 --version` 应 ≥ 3.10。

### 步骤 1：ROS2 Humble

按官方文档安装（`docs.ros.org` 的 Humble 安装页）。

```bash
source /opt/ros/humble/setup.bash
```

**验证**：

```bash
ros2 --version          # 有输出即成功
printenv | grep ROS_DISTRO   # 应显示 humble
```

**常见问题**：装了 Iron/Jazzy 却以为在跑 Humble。**版本对不上，`px4_msgs` 编译会失败。**

### 步骤 2：Gazebo Harmonic

```bash
bash scripts/install_gz_harmonic.sh
```

**验证**：

```bash
gz sim --versions       # 应显示 8.x
```

**为什么不是 Fortress**：`ros_gz` 需要按 Harmonic 编译（第 2.6 节）。

### 步骤 3：克隆仓库

```bash
git clone https://github.com/howe12/Drone_ros2.git
cd Drone_ros2
```

### 步骤 4：一键复现工作区

```bash
bash scripts/setup_workspace.sh
```

这个脚本做四件事：

| 动作 | 说明 |
|---|---|
| 克隆 PX4-Autopilot | 锁定 `v1.15.4`（含子模块） |
| 克隆第三方 | XTDrone2、VINS-Fusion、ego-planner 等（锁定 commit） |
| 应用 19 个补丁 | 见第 2.8 节的分类 |
| 编译 | `px4_msgs`、`ros_gz`（`GZ_VERSION=harmonic`）、`drone_sim` |

**这一步最慢**（首次约 20–60 分钟，取决于网络）。

**如果卡在克隆**：脚本注释里给了镜像方案（`ghfast.top` 前缀），并把 SHA 校验保留——**镜像只加速，不降低完整性要求**。

### 步骤 5：编译本项目

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

**验证**：

```bash
ros2 pkg executables drone_sim | wc -l    # 应为 14
```

### 步骤 6：自检

```bash
bash scripts/sim2real_check.sh    # 应为 9 通过 0 失败
```

### 步骤 7：首飞

```bash
bash scripts/run_simulation.sh xtd2 gz_x500 aruco
# 新终端
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
ros2 run drone_sim offboard_demo --ros-args -p px4_ns:=/x500_0
```

**验证**：日志出现 `Ready for takeoff!`，飞机起飞、画圆、降落。

### 七步的验证点汇总

| 步 | 验证命令 | 合格标准 |
|---|---|---|
| 0 | `python3 --version` | ≥ 3.10 |
| 1 | `printenv \| grep ROS_DISTRO` | humble |
| 2 | `gz sim --versions` | 8.x |
| 3 | `ls PX4-Autopilot 2>/dev/null` | 目录存在 |
| 4 | `ls patches/*.patch \| wc -l` | 19 |
| 5 | `ros2 pkg executables drone_sim \| wc -l` | 14 |
| 6 | `bash scripts/sim2real_check.sh` | 9 通过 |
| 7 | 日志 | `Ready for takeoff!` |

**任何一步不过，不要往下走。** 后面的所有奇怪现象都可能是前一步的残留。

### 三个最常见的安装失败

| 现象 | 原因 | 处理 |
|---|---|---|
| `colcon build` 报 `px4_msgs` 找不到 | ROS 版本不是 Humble | 检查 `ROS_DISTRO` |
| 桥接报 `failed to load transport plugin` | `ros_gz` 不是按 Harmonic 编的 | 重编，确认 `GZ_VERSION=harmonic` |
| `ros2 pkg` 找不到 `drone_sim` | 没 source 或 source 顺序反了 | 见第 2.9 节 |

**这三条覆盖了 90% 的安装问题**——因为它们分别是"版本错、编译参数错、环境变量错"。
