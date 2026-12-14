# 01 环境搭建与首飞

> 难度 L0 · 对应场景 `ctrl.takeoff_hover_land` · 10 分钟（环境已装好）／1–2 小时（含编译）

## 导语

这一节课我们让整套系统真正跑起来：启动 Gazebo 与 PX4，用一条命令把飞机送上天，在 Gazebo 窗口里亲眼看到它起飞、画圆、降落。这是第一次"先跑通、后理解"：先拿到能看见的结果，再回头拆开看这条链路是怎么搭起来的。后面每一章都按这个节奏走——先跑、再懂、再看案例、最后动手改。

跑通之后，我们会依次看清四件事：三个程序各自负责什么、消息怎么在两块之间流动、一条启动命令背后做了什么、以及怎么用四组证据判断每一步是否成功。这些是后面所有章节的地基：SLAM 建图、双机编队，用的都是这条链路，只是换了机型和算法节点。

需要的基础只有：会用终端、能看懂 Python 的基本语法。**环境必须先装好**——如果还没装，本节 1.1 给了安装命令，装完再回来。

## 1. 先让它飞起来（最小路径）

**下面所有命令都在工程根目录执行。** 打开终端后先做两件事：

```bash
cd ~/Drone_ros2        # 换成你自己的克隆位置
ls                      # 应看到 scripts/  ros2_ws/  catalog/  platform/  docs/
```

看不到 `scripts/` 就说明不在根目录，此时执行 `bash scripts/...` 会报 `No such file or directory`。

这一节只有一个目标：**让飞机飞起来**。原理先放一边。

### 1.1 前提：环境已安装

若环境尚未安装，先运行（耗时较长，可后台跑）：

```bash
bash scripts/install_gz_harmonic.sh   # 装 Gazebo Harmonic，需 sudo，已处理 /usr/bin/gz 冲突
bash scripts/setup_workspace.sh       # 克隆依赖 + 打补丁 + 全量编译
```

> 编译耗时 1–2 小时。卡住就看 `logs/` 下对应日志；无 GPU 的降级路径待补充（见 ROADMAP 待办）。

**命令小课堂（零基础先看这里）**：

- `sudo`：以管理员权限执行。装软件需要它，会提示输密码。
- **编译**：把源代码变成可执行程序的过程。PX4 是大型 C++ 工程，首次编译 1–2 小时；之后只重编改动的部分，快得多。
- `source xxx/setup.bash`：把环境变量加载进**当前终端**，让它能找到 ROS2 命令和编译好的包。**每开一个新终端都要先 source**，否则 `ros2` 会报找不到。
- **工作空间**（`ros2_ws`）：放我们的代码和编译产物的目录；`install/setup.bash` 是编译后生成的环境入口，source 它才能 `ros2 run` 我们写的节点。

### 1.2 启动仿真栈

```bash
bash scripts/run_simulation.sh xtd2
```

等 10–40 秒，日志出现 `Ready for takeoff!` 就算就绪：

```text
[px4_launch-3] INFO  [gz_bridge] world: aruco, model name: x500_0, simulation model: x500
[microxrceagent-2] info | create_client | client_key: 0x00000001
[px4_launch-3] INFO  [commander] Ready for takeoff!
```

日志里有两个名词。**世界（world）**是场景——地面、障碍、靶标；`aruco` 是一个地面摆着 ArUco 方形靶标的世界（后面做精准降落时要用它）。**模型（model）**是飞机的三维外形加物理参数；`x500` 是 PX4 的标准四旋翼模型，"500"指 **500mm 轴距**（对角两个电机的间距），是行业常见的机架尺寸级别。

<!-- SCREENSHOT_PLACEHOLDER
id: shot-ch01-stack-ready
caption: 图 1.1　`Ready for takeoff!` 出现时，三块拼图才真正咬合。
when: 运行 run_simulation.sh xtd2 之后，日志出现 Ready for takeoff! 时
what: 同时截 Gazebo Sim 窗口（能看到地面上的 x500 飞机与 aruco 靶标）和终端日志（能看到 Ready for takeoff!）
how: |
  WID=$(DISPLAY=:0 xwininfo -root -tree | grep -oE '0x[0-9a-f]+ "Gazebo Sim"' | head -1 | awk '{print $1}')
  DISPLAY=:0 import -window "$WID" docs/images/shot-ch01-stack-ready.png
-->
![图 1.1 栈就绪画面](../images/PLACEHOLDER-shot-ch01-stack-ready.png)

**图 1.1　`Ready for takeoff!` 出现时，三块拼图才真正咬合。**

### 1.3 让它飞（新终端）

新终端不需要 `cd`，但**必须重新 source**：环境变量只对当前终端有效。

```bash
source /opt/ros/humble/setup.bash
source ~/Drone_ros2/ros2_ws/install/setup.bash
ros2 run drone_sim offboard_demo --ros-args -p px4_ns:=/x500_0 -p circle_duration:=0.0
```

**成功的样子**：Gazebo 窗口里飞机离地、上升到约 5 米、画一个圆，最后落回地面、桨停转；终端依次出现下面四行：



```text
[drone_sim_offboard_demo]: 请求 Offboard 模式 + 解锁 ...
[drone_sim_offboard_demo]: 已解锁并进入 Offboard, 起飞至 5.0 m
[drone_sim_offboard_demo]: 到达目标高度, 开始画圆
[drone_sim_offboard_demo]: 已降落并上锁, 演示完成 ✔
```

这四行日志后面会反复用到。先看清它们长什么样，第 2 节会逐行拆开。

飞机起飞后的画面（真实运行截图）：

![首飞画面](../images/04_xtd2_x500_takeoff.png)

**起飞那一刻：桨转起来，机身离地，高度开始爬。**

**看懂这段日志的四件事**：

- **解锁 / 上锁（arm / disarm）**：解锁 = 允许电机转动，飞机才能飞；上锁 = 电机停转。出于安全，飞机在地面默认上锁。
- **Offboard 模式**：一种"由外部程序接管控制"的飞行模式——我们的节点发目标，PX4 负责执行。它为什么需要心跳和预流，后面会展开。
- **为什么高度写成 -5.0**：PX4 用 NED 坐标（北-东-地），**z 向下为正**，所以 5m 高度写作 z=-5；Gazebo 用相反的 ENU（z 向上为正）。先记这一句，后面会细讲。
- **解锁被拒怎么办**：PX4 解锁前会做**预检**（preflight：EKF 是否收敛、传感器是否健康）。不过就拒绝解锁——等 10–20 秒让估计收敛再试，通常就好。

## 2. 窗口里、终端里的每样东西是什么

跑通之后，屏幕上留下的东西只有两类：Gazebo 里的画面，终端里的日志。这一节按"先看见什么、再问什么"的顺序把它们拆开。

### 2.1 窗口里的世界、模型与飞机

打开 Gazebo 窗口，看到的是三样东西叠在一起：

| 看到的东西 | 术语 | 在这套系统里指什么 |
|---|---|---|
| 地面、靶标、障碍 | **世界**（world） | 一个 `.sdf` 场景文件。默认加载 `aruco` 世界：地面中央摆着一块 ArUco 方形靶标 |
| 飞机外形 + 质量、桨、传感器 | **模型**（model） | `x500`：PX4 的标准四旋翼，500 mm 轴距（对角电机间距） |
| 窗口里那架具体在飞的飞机 | **实例**（instance） | `x500_0`：同一个模型可以放多架，`_0` 是第几架 |

**为什么模型名和实例名要分开**：模型是"图纸"，实例是"这一架"。后面做多机时，同一个 `x500` 模型会被复制成 `x500_0`、`x500_1`，各自有独立的坐标与话题。

![图 1.1 栈就绪画面](../images/PLACEHOLDER-shot-ch01-stack-ready.png)

**图 1.1　`Ready for takeoff!` 出现时，三块拼图才真正咬合。**

### 2.2 一条命令起了哪些进程

`bash scripts/run_simulation.sh xtd2` 不是单个程序，它按顺序拉起四个：

| 顺序 | 进程 | 作用 | 少了它会怎样 |
|---|---|---|---|
| 1 | `gz sim` | 物理世界：重力、碰撞、传感器、画面 | 没有场景，飞机无处可飞 |
| 2 | `MicroXRCEAgent udp4 -p 8888` | 把 PX4 的 uXRCE-DDS 转成 ROS2 的 DDS | 节点看不到任何 `/fmu/` 话题 |
| 3 | `px4 -d -s .../rcS` | 飞控固件，通过 Gazebo 插件接入模型 | 飞机不会动，也不响应模式切换 |
| 4 | `ros_gz_bridge` 等 | 把 Gazebo 的传感器数据转成 ROS2 话题 | 相机、激光、时钟数据都收不到 |

`8888` 是**端口号**——同一台机器上区分不同服务的门牌号。排障时说的"端口被占"，就是别的程序已经占了这个门牌。

脚本替我们处理了启动顺序、命名空间推导和退出清理。**顺序不能反**：先起 PX4 再起 Agent，飞控会连不上代理，表现为一直等不到 `Ready for takeoff!`。

### 2.3 三个主角各自负责什么

| 组件 | 负责什么 | 运行形态 |
|---|---|---|
| **Gazebo Harmonic** | 物理世界：重力、碰撞、传感器数据、画面 | `gz sim` 进程 |
| **PX4 SITL** | 飞控固件：姿态控制、EKF、模式管理 | `px4` 进程（固件编译成 Linux 程序） |
| **我们的 ROS2 节点** | 任务逻辑：发指令、做感知 | 例如 `offboard_demo` |

三个职责展开说：

- **姿态控制**：让飞机保持目标朝向。姿态就是空中的朝向，用横滚 Roll、俯仰 Pitch、偏航 Yaw 三个角描述。它是内环，几百 Hz，直接输出电机转速。
- **EKF**：把 GPS、IMU、气压计这些互相矛盾的测量融合成"最可能真实"的位置、速度、姿态。副作用是 GPS 跳变太大时会**重置局部原点**，局部坐标跟着"瞬移"——后面章节里"飞机没动、坐标在跳"的现象就来自这里。
- **模式管理**：飞控同一时刻只处于一种模式——人工（遥控）、Position（遥控+飞控保位置）、**Offboard（我们的程序）**、RTL（自动返航）、LAND（自动降落）。程序崩了，飞控能切回安全模式，而不是跟着失控。

**SITL** 是 Software-In-The-Loop：飞控固件照原样编译成电脑程序，传感器和执行器用仿真替代。所以真机与仿真跑的是同一份代码，区别只在数据从哪来。

> 机型分类、四旋翼为什么能飞、EKF 的数学直觉，见[第 00 章](course/00-basics.md)；本章只讲"跑起来需要知道的部分"。

### 2.4 指令怎么从我们的节点走到电机

我们的节点想让飞机升高 1 米，这条指令要经过十步：

| 步 | 发生什么 | 谁在做 | 数据形态 |
|---|---|---|---|
| 1 | 代码算出目标点 `(0, 0, -4)` | 我们的 ROS2 节点 | Python 变量 |
| 2 | 打包成 `TrajectorySetpoint` 发出去 | 我们的节点 | ROS2 话题消息 |
| 3 | 转成 uXRCE-DDS 格式 | MicroXRCEAgent | DDS 序列化字节 |
| 4 | 飞控内部的 uORB 总线收到 | PX4 | 内部消息 |
| 5 | 位置控制器算"该往哪走" | PX4 | 期望速度/加速度 |
| 6 | 姿态控制器算"该倾斜多少" | PX4 | 期望姿态角 |
| 7 | 角速率控制器算"各电机转多快" | PX4 | 四个 PWM 值 |
| 8 | 电机转速改变，升力变化 | 电机 + 桨 | 物理量 |
| 9 | 飞机升高，传感器读到新状态 | IMU / 气压计 | 电信号 |
| 10 | 状态被估计、打包、回传 | PX4 → Agent → ROS2 | 话题消息 |

中间的第 3 步最容易忽略：**PX4 用的不是标准 DDS**。它跑在嵌入式硬件上，用的是轻量变体 uXRCE-DDS；ROS2 用标准 DDS。两种方言不同，所以必须有 `MicroXRCEAgent` 做翻译。

<!-- 官方图：PX4 用户指南《uXRCE-DDS (PX4-ROS 2 Bridge)》，CC BY 4.0，已下载至本地 external/ -->
![图 1.3 uXRCE-DDS 与 ROS2 的官方架构](../images/external/px4-uxrce-dds-ros2-arch.svg)

**图 1.3　官方架构：PX4 跑 uXRCE-DDS 客户端，Agent 把它转成标准 DDS，ROS2 侧看到的就是话题。**

*图源：PX4 User Guide《uXRCE-DDS (PX4-ROS 2 Bridge)》，CC BY 4.0。Gazebo 接在 PX4 左侧（提供传感器与执行器），图中未画出。*

确认链路通没通：

```bash
ros2 topic list | grep fmu      # 应出现 /x500_0/fmu/... 系列话题
```

**三个常用话题**：

| 话题 | 方向 | 内容 |
|---|---|---|
| `/x500_0/fmu/out/vehicle_status` | PX4 → 节点 | 是否解锁（`arming_state`）、当前模式（`nav_state`） |
| `/x500_0/fmu/out/vehicle_local_position` | PX4 → 节点 | 局部坐标 x/y/z（NED，z 向下为正） |
| `/x500_0/fmu/in/trajectory_setpoint` | 节点 → PX4 | 目标位置/速度 |

`arming_state` 为 1 表示上锁、2 表示解锁；`nav_state` 为 14 表示 Offboard。

### 2.5 为什么要分成三层

初学者常问：为什么不能直接给电机写 PWM？

能，但会失去这些：

| 层 | 提供什么 | 失去它的后果 |
|---|---|---|
| 姿态控制 | 抗风、抗扰动 | 手动一直修正 |
| 状态估计（EKF） | 知道自己在哪 | 只能盲飞 |
| 模式管理 | 失控时切安全模式 | 出事无人兜底 |
| Agent | ROS2 与 PX4 互通 | 只能用地面站 |
| 仿真器 | 无限次试错 | 每摔一次损失一台机器 |

三条设计理由：

1. **飞控不能被任务逻辑拖累**：姿态控制要 250 Hz–1 kHz 的稳定周期，和视觉算法挤在一个进程里，卡顿就会失稳。
2. **物理环境可替换**：换仿真器或接真机，PX4 与我们的节点都不用改——SITL 与真机共用同一份固件。
3. **算法可独立叠加**：我们的节点只依赖话题，SLAM、集群这些任务可以逐步加，不必重写底层。

一句话：**不常变的东西固化在下面，常变的东西放在上面。**

### 2.6 怎么确认这次真的跑对了

"看起来飞了"不算数，但也不需要判分系统——现场看画面和日志就能确认。四个阶段各有各的证据：

| 阶段 | 终端日志 | `vehicle_status` | Gazebo 画面 |
|---|---|---|---|
| 预流与请求 | `请求 Offboard 模式 + 解锁 ...` | `nav_state` 变为 14 | 静止在地面 |
| 起飞 | `已解锁并进入 Offboard, 起飞至 5.0 m` | `arming_state` 由 1 变 2 | 桨转动，高度上升 |
| 到达高度 | `到达目标高度, 开始画圆` | 保持解锁与 Offboard | 悬停在约 5 m |
| 降落上锁 | `已降落并上锁, 演示完成 ✔` | `arming_state` 回到 1 | 回到地面，桨停转 |

![图 1.4 首飞阶段](../images/PLACEHOLDER-fig-ch01-flight-phases.png)

**图 1.4　四个阶段，四组可以对着看的证据。**

**画面与日志对不上时，先看哪个**：画面不动但日志说"已解锁"——多半是 Agent 或桥接没起来，去查 2.2 的四号进程；日志停在"请求 Offboard"——模式没切过去，查 `vehicle_status` 的 `nav_state`。

## 3. 环境为什么装得这么麻烦

跑通之后回头看安装步骤，会明白那些麻烦不是随意的。这一节解释四件事：为什么要源码编译、补丁在修什么、`source` 到底做了什么、两套平台怎么选。

### 3.1 `ros_gz` 为什么必须源码编译

ROS2 Humble 官方源里的 `ros_gz` 默认按 **Gazebo Fortress** 编译，而这套环境用的是 **Gazebo Harmonic**（8.15.0）。两者 ABI 不兼容：用 Fortress 版桥接去连 Harmonic，会报符号找不到或直接崩溃。

所以必须源码编译并显式指定版本：

```bash
export GZ_VERSION=harmonic
colcon build --packages-up-to ros_gz_bridge ros_gz_sim
```

`apt install ros-humble-ros-gz-bridge` 也能装上、也能启动，**但连不上正确版本**，错误信息往往很含糊（`failed to load transport plugin`），容易被误判成环境损坏。

验证：

```bash
gz sim --versions          # 应显示 8.x（Harmonic）
ros2 pkg prefix ros_gz_bridge
```

### 3.2 19 个补丁在修什么

`patches/` 里 19 个补丁（编号 0001–0020，缺 0014）是这套环境能跑起来的关键，按性质分五类：

| 类别 | 补丁 | 修什么 |
|---|---|---|
| 环境依赖 | 0001、0002 | GStreamer 冲突、Qt5 缺失 |
| 参数化改造 | 0003、0009 | 把写死的 `px4_dir`、world 变成参数 |
| 桥接与时间 | 0006、0007、0011、0012 | 参数桥、传感器桥、`/clock`、里程计插件 |
| 机型与世界 | 0008、0013、0015、0016、0019、0020 | 激光机架、下视相机、3D 激光、障碍世界、YOLO 世界、室内大厅 |
| 多机与集成 | 0010、0017、0018 | 每实例工作目录、VINS CPU-only、px4-ros2-interface 字段兼容 |

**为什么打补丁而不是直接改上游**：补丁可追溯、可复现、**可甩掉**。上游哪天修了，删掉对应补丁即可，不用回忆"我当时改过哪一行"。

两个补丁值得单独看：

- **0011（`/clock` 桥接）**：没有它，所有依赖仿真时间的节点都会静默失效。
- **0010（每实例工作目录）**：没有它，多机的 `parameters.bson` 会互相覆盖。

两条都是"不修就静默坏"，靠报错查不出来——所以固化成补丁，而不是写进文档让人手动做。

### 3.3 `colcon` 与 `install/setup.bash`

ROS2 的编译产物是一组**环境变量**。`colcon build` 之后，`ros2_ws/install/` 下的 `setup.bash` 会设置：

| 变量 | 指向 | 作用 |
|---|---|---|
| `AMENT_PREFIX_PATH` | `install/drone_sim` | ROS2 靠它找包 |
| `PYTHONPATH` | `install/.../site-packages` | 找到 Python 模块 |
| `LD_LIBRARY_PATH` | `install/.../lib` | 找到 `.so` |
| `PATH` | 可执行文件目录 | `ros2 run` 能找到节点 |

所以"编译成功但 `ros2 run` 找不到包"，九成是没 source，不是没编译。

**顺序不能反**：

```bash
source /opt/ros/humble/setup.bash        # ① 先系统 ROS2
source ros2_ws/install/setup.bash        # ② 再自己的工作区
```

反了之后，工作区的 `AMENT_PREFIX_PATH` 被系统 ROS2 覆盖，我们的包就"消失"，表现为 `Package 'drone_sim' not found`。

**`setup.bash` 与 `local_setup.bash` 的区别**：前者会级联加载下层（系统 ROS2），后者只加载本工作区。已经手动 source 过系统 ROS2 时，用 `local_setup.bash` 更稳。

### 3.4 两套平台：classic 与 xtd2

`run_simulation.sh` 的第一个位置参数是平台：

| 平台 | 仿真器 | 机型命名 | 用途 |
|---|---|---|---|
| `classic` | Gazebo Classic 11 | `iris`、`typhoon_h480` | 兼容旧模型与旧世界 |
| `xtd2` | Gazebo Harmonic 8 | `gz_x500` 系列 | 课程主用，传感器更全 |

```bash
bash scripts/run_simulation.sh classic iris warehouse      # Classic 平台
bash scripts/run_simulation.sh xtd2 gz_x500_depth indoor1   # Harmonic 平台
```

两套共用同一份 PX4 编译产物——SITL 只关心"传感器数据从哪来"，不关心渲染器是谁。

**命名空间不同**：`classic` 用 `/iris_0`，`xtd2` 用 `/x500_0`。脚本里的节点都接受 `px4_ns`、`camera_ns` 参数，就是为了兼容两套。

### 3.5 环境可复现

环境按锁定版本复现：PX4 v1.15.4、`px4_msgs` release/1.15、XTDrone2 锁定 commit，再叠加 19 个补丁。实现见 `scripts/setup_workspace.sh` 与 `patches/`。

### 3.6 从零到跑通的完整命令序列

```bash
# ① 环境（假设已装好 ROS2 Humble 与 Gazebo Harmonic）
cd ~/Drone_ros2
bash scripts/setup_workspace.sh          # 打补丁、编译 px4_msgs 与 ros_gz

# ② 编译本项目
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# ③ 验证
ros2 pkg list | grep drone_sim           # 应能看到包
ros2 pkg executables drone_sim           # 应列出所有节点
```

## 4. 案例：四个真实故障与对应处置

四个案例来自本仓库实测记录，数据可在 `logs/grade/` 与 `catalog/scenarios.yaml` 对照。

### 案例 1：标准首飞（场景 `ctrl.takeoff_hover_land`）

**背景**：验证环境可用，并给出可核验结果。

**做法**：关闭画圆，只做起降：

```bash
ros2 run drone_sim offboard_demo --ros-args \
  -p px4_ns:=/x500_0 -p takeoff_altitude:=5.0 -p circle_duration:=0.0
```

**结果**（`logs/grade/demo8.md`，1 次运行）：

| 指标 | 中位数 | 阈值 | 结果 |
|---|---|---|---|
| 起飞高度误差 | 0.3 m | < 0.4 | PASS |
| 全程耗时 | 18.6 s | < 75 | PASS |
| 结束状态 | disarmed | disarmed | PASS |

汇总 3/3 通过。（"中位数"：多次运行时取排序后的中间值，避免用单次碰巧的成绩判定；本例只跑 1 次，中位数即该次值。）

**要点**：高度误差用 Gazebo 世界系真值算。PX4 局部坐标经过 EKF 估计，原点重置会让坐标"瞬移"（见 2.1），数字随之失真——第 4、7 章会反复遇到。

### 案例 2：故障复现——Agent 缺失导致"节点空转"

**背景**：只看到"等待 PX4 状态"，飞机不动，但不报明显错误。

```bash
pkill -x MicroXRCEAgent                 # 制造故障
ros2 topic list | grep fmu              # 无输出：话题消失
ros2 run drone_sim offboard_demo --ros-args -p px4_ns:=/x500_0
# 日志反复 "等待 PX4 状态..."，飞机不动
bash scripts/run_simulation.sh xtd2      # 重启栈恢复
```

<!-- SCREENSHOT_PLACEHOLDER
id: shot-ch01-no-topic
caption: 图 1.5　Agent 一停，话题立刻消失，节点只能空转。
when: 执行 pkill -x MicroXRCEAgent 后运行节点时
what: 截取终端，需同时看到 ros2 topic list 无输出 与 节点日志"等待 PX4 状态..."
how: |
  pkill -x MicroXRCEAgent
  ros2 topic list | grep fmu
  ros2 run drone_sim offboard_demo --ros-args -p px4_ns:=/x500_0
  截终端输出
-->
![图 1.5 故障现象](../images/PLACEHOLDER-shot-ch01-no-topic.png)

**图 1.5　Agent 一停，话题立刻消失，节点只能空转。**

**要点**：排障顺序为"先看代理在不在 → 再看话题在不在 → 最后看 QoS 与状态字段"。**QoS** 是 ROS2 的通信可靠性策略，两端设置不匹配会静默收不到消息（后面会详讲）。这条排查路径对 SLAM 与多机同样适用。

### 案例 3：`Package 'drone_sim' not found`

**现象**：刚 `colcon build` 成功，但 `ros2 run drone_sim ...` 报找不到包。

**原因**：三种可能，按概率排序：

| 原因 | 验证 |
|---|---|
| 没 source 工作区 | `echo $AMENT_PREFIX_PATH` 里有没有 `ros2_ws/install` |
| source 顺序反了 | 先 source 工作区、后 source 系统 ROS2（3.3 节） |
| 开的是新终端 | 每个新终端都要重新 source |

**诊断**：

```bash
echo $AMENT_PREFIX_PATH | tr ':' '\n' | grep -E "ros2_ws|opt/ros"
```

**看顺序**：`ros2_ws/install` 应该出现在 `/opt/ros/humble` **之前**（或至少在列表里）。

**处理**：在 `~/.bashrc` 末尾按正确顺序加两行 source，或每次开终端手动 source。

**为什么值得单列这个案例**：它是本章最高频的入门卡点，而且**错误信息完全不提示"我们没 source"**。

### 案例 4：改了 Python 代码但行为没变

**现象**：改了节点代码，`ros2 run` 后行为还是旧的。

**原因**：编译时**没用** `--symlink-install`，install 目录里是拷贝的旧文件。

**验证**：

```bash
ls -l ros2_ws/install/drone_sim/lib/python3.*/site-packages/drone_sim/<文件名>.py
```

如果显示的是普通文件（不是箭头 `->`），说明是拷贝。

**处理**：重新 `colcon build --symlink-install`，之后改 Python 就即时生效。

**注意**：C++ 改动仍要重编——软链接只对脚本类文件有效。

---

## 你可能卡在这里

零基础最常卡的四步。先看表，再翻[故障实验室](faq.md)。

| 现象 | 最可能原因 | 先跑这条命令 |
|---|---|---|
| `ros2: command not found` | 新终端没 source | `source /opt/ros/humble/setup.bash` |
| `gz: command not found` | Harmonic 与 Classic 的 `/usr/bin/gz` 冲突 | `ls -l ~/.local/bin/gz` |
| 日志一直"等待 PX4 状态" | Agent 没起或已退出 | `ps -ef \| grep MicroXRCEAgent` |
| 解锁被拒 | 预检未过（EKF 未收敛） | 等 10–20 秒后重试；仍失败看 `logs/` |
| 端口 8888 被占 | 上一个栈没退干净 | `ss -lunp \| grep 8888` |

---

## 任务卡

### 任务卡 1：复现一次完整首飞

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 飞机自动起飞到 5m、悬停、降落上锁，日志出现"演示完成 ✔" |
| 2 通信骨架/前置 | 栈已启动；节点发 `/x500_0/fmu/in/{offboard_control_mode, trajectory_setpoint, vehicle_command}`，收 `/x500_0/fmu/out/{vehicle_status, vehicle_local_position}` |
| 3 AI 提示 | 先自己判断问题可能在代理/话题/模式哪一段，再问 AI（**只许问排查顺序，不许要答案**）：<br>"环境 PX4 v1.15.4 / ROS2 Humble，命名空间 `/x500_0`。我的节点没让飞机起飞。**只告诉我按什么顺序查、每一步看什么现象，不要给我命令和结论**——命令我自己写。" |
| 4 执行步骤 | ① 启动栈等到 `Ready for takeoff!` ② 新终端 source 两层环境 ③ 跑命令 ④ 观察日志与 Gazebo ⑤ `ros2 topic echo /x500_0/fmu/out/vehicle_status --once` 看 `arming_state` 是否 1→2→1<br>**验证 AI 的说法**：用 `ros2 topic list \| grep fmu`、`ps -ef \| grep MicroXRCEAgent` 确认代理与话题真实存在——AI 可能忽略 Agent 或用错话题前缀 |
| 5 验收标准 | □ 日志四行齐全 □ 窗口看到爬升、画圆与降落 □ 能说出 `arming_state` 1 和 2 的区别 □ 能指出 Agent 没起来时哪个环节会断 |
| 6 原理 + 扩学 | 教**整条链路可用性**。扩学：`circle_duration` 设 10，观察遥测 x/y 是否落在半径 3m 圆上 |

### 任务卡 2：参数改造

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 起飞到 8m 并画 10 秒圆 |
| 2 通信骨架/前置 | 同任务卡 1；旋钮都是 ROS2 参数，用 `-p 名字:=值` 覆盖 |
| 3 AI 提示 | **先自己 grep 出参数名并写出命令**，再让 AI 挑错：<br>"我自己写了这条命令（贴我的命令）。请只指出：参数名有没有错、单位对不对、漏了哪个必填项。**不要给我新命令。**" |
| 4 执行步骤 | 从源码 `grep declare_parameter offboard_demo.py` 找参数名 → 再跑<br>**验证 AI 的说法**：AI 可能编造参数名，以 `declare_parameter` 的实际输出为准 |
| 5 验收标准 | □ 到达 8m（遥测 z≈-8）□ 画圆半径≈5m □ 窗口画面与日志四行对得上 |
| 6 原理 + 扩学 | 教**参数化优于改代码**。扩学：加一个 `yaw_rate` 参数让飞机边飞边转 |

### 任务卡 3：验证桥接版本与双平台切换

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 确认所用 `ros_gz` 与 Gazebo 版本匹配，并跑通两套平台各一次 |
| 2 通信骨架/前置 | `gz sim --versions`、`ros2 pkg prefix`、`run_simulation.sh` 的 platform 参数 |
| 3 AI 提示 | 先自己查，再问：<br>"我的 `ros2 pkg prefix ros_gz_bridge` 指向 /opt/ros/humble（贴输出）。请只判断：这是 apt 版还是源码编译版，以及它和 Gazebo 8 是否匹配。**只判断，不要修复步骤。**" |
| 4 执行步骤 | ① 查 Gazebo 版本 ② 查桥接来源 ③ 跑一次 `classic` ④ 跑一次 `xtd2` ⑤ 记录两者命名空间差异 |
| 5 验收标准 | □ 两者版本匹配 □ 两套平台都能出话题 □ 能说出 `/iris_0` 与 `/x500_0` 的差别 |
| 6 原理 + 扩学 | 教**版本匹配与平台抽象**。扩学：为什么两套平台能共用一份 PX4 编译产物？ |

### 任务卡 4：故障注入（本章的"刺"）

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 亲手制造并修复一个起步故障 |
| 2 通信骨架/前置 | **无 AI 区：本卡禁止使用 AI**。先用 `pkill -x MicroXRCEAgent` 杀掉 Agent，再跑 offboard_demo |
| 3 AI 提示 | 本卡不使用 AI。卡住可查 [故障实验室](faq.md)、看节点日志、读 `offboard_demo.py` 的 `loop()`；把排查过程写进笔记。 |
| 4 执行步骤 | ① 杀 Agent ② 跑节点观察"等待 PX4 状态" ③ `ros2 topic list \| grep fmu` 验证话题消失 ④ 重启 Agent 恢复<br>**验证 AI 的说法**：按它给的命令逐条执行，把输出反馈给它，而不是直接采信结论 |
| 5 验收标准 | □ 能复现"无话题、节点空转" □ 能说出 Agent 在链路中的位置 □ 恢复后首飞 PASS |
| 6 原理 + 扩学 | 教**链路分段排障法**：先桥、再话题，最后 QoS 与模式 |

## ✅ 检查清单

- [ ] 我能独立复现环境，并知道编译失败时看哪个日志
- [ ] 我能启动仿真栈并用 `ros2 topic list | grep fmu` 确认链路已通
- [ ] 我能完成一次首飞，并从画面与日志确认四个阶段都发生了
- [ ] 我能改参数（高度/半径/角速度）飞出不同轨迹，并预判耗时变化
- [ ] 我能复现并修复"Agent 缺失导致话题消失"的故障
- [ ] 我能说出 Gazebo / PX4 SITL / ROS2 节点三者的分工
- [ ] 我能关掉 AI，独立复现本章实验，并回答追问

> AI 可以帮我们理解报错、解释概念、指出代码问题，但**不替我们写实现**；任务卡 4 为无 AI 区。
> 规则见 [AI 使用指南](AI_GUIDE.md)；本课程锁版本，AI 的通用答案要用命令验证。

## 分层练习

**基础**

1. `source` 顺序为什么不能反？表现是什么？
   > 要点：工作区被系统 ROS2 覆盖，包"消失"，报 `Package not found`。

2. `--symlink-install` 对哪类文件生效？
   > 要点：只对 Python/脚本类；C++ 仍需重编。

3. `run_simulation.sh` 的三个位置参数分别是什么？
   > 要点：platform、model、world。

**进阶**

4. 把 `gz sim --versions` 与 `ros2 pkg prefix ros_gz_bridge` 的输出贴在一起，判断版本是否匹配。

5. 用 `classic` 平台跑一次 `iris`，记录命名空间与 `xtd2` 的差别。

6. 找出 19 个补丁中与"时间"相关的所有补丁，说明它们为什么必须存在。

**挑战**

7. 写一个脚本，自动检查本章的四个验证点（Gazebo 版本、桥接来源、包可见、launch 能起）。

8. 如果要在另一台机器上复现这套环境，最少需要记录哪些信息？

---

## 自查 12 问

1. `run_simulation.sh` 一次拉起哪几个进程？各自少了会怎样？
2. 为什么需要 MicroXRCEAgent？
3. `Ready for takeoff!` 意味着什么？
4. 模型名 `x500` 与实例名 `x500_0` 有什么区别？
5. 为什么 `ros_gz` 要源码编译？
6. `GZ_VERSION=harmonic` 解决什么问题？
7. classic 与 xtd2 的两套命名空间差别？
8. 19 个补丁分成哪五类？
9. 为什么用补丁而不是改上游？
10. `install/setup.bash` 设置了哪些环境变量？
11. `source` 顺序错了会怎样？
12. `setup.bash` 与 `local_setup.bash` 有什么区别？什么时候用后者？

---


## 小结与下一步

本章完成了环境复现和一次完整起降：我们在 Gazebo 里看到飞机离地、爬升、画圆、落回地面，终端四行日志与画面一一对应。

飞机能飞了，但我们还不知道它**为什么**听话：节点在请求解锁前做了什么判断、NED 下 `z` 为什么是负的、EKF 原点重置会怎样影响定位。这些后面会讲。

[下一章：Offboard 控制与 PX4Interface →](course/02-offboard.md)

---
