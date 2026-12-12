# 01 环境搭建与首飞

> 难度 L0 · 对应场景 `ctrl.takeoff_hover_land` · 10 分钟（环境已装好）／1–2 小时（含编译）

## 导语

这一节课我们让整套系统真正跑起来：启动 Gazebo 与 PX4，用一条命令把飞机送上天，再用判分系统确认"它确实飞对了"。这是第一次"先跑通、后理解"：先拿到能看见的结果，再回头拆开看这条链路是怎么搭起来的。后面每一章都按这个节奏走——先跑、再懂、再看案例、最后动手改。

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

日志出现 `演示完成 ✔` 就是成功：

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

### 1.4 用判分系统证明它成功

"看起来飞起来了"不算数。课程只认指标：

```bash
bash scripts/grade.sh --scenario ctrl.takeoff_hover_land --runs 1 --json out.json --md out.md
```

<!-- SCREENSHOT_PLACEHOLDER
id: shot-ch01-grade-report
caption: 图 1.2　判分不问"看起来飞了没有"，只问三个数字。
when: 运行 grade.py 之后
what: 截取终端输出或 out.md 内容，需能看到三项指标（起飞高度误差、全程耗时、结束状态）与 3/3 PASS
how: |
  bash scripts/grade.sh --scenario ctrl.takeoff_hover_land --runs 1 --md /tmp/out.md
  截终端输出，或 cat /tmp/out.md 后截图
-->
![图 1.2 判分报告](../images/PLACEHOLDER-shot-ch01-grade-report.png)

**图 1.2　判分不问"看起来飞了没有"，只问三个数字。**

---

## 2. 刚才发生了什么（回头理解原理）

现在把 1.3 那四行日志逐行拆开。我们看到的每个现象，都对应一个具体机制。

### 2.1 三个程序，一条链路

| 组件 | 职责 | 运行形态 |
|---|---|---|
| **Gazebo Harmonic** | 物理世界：重力、碰撞、传感器、画面 | `gz sim` 进程 |
| **PX4 SITL** | 飞控固件：**姿态控制**（让飞机保持平稳）、**EKF**（融合传感器估计"我在哪、什么姿态"）、**模式管理**（决定此刻谁在控制飞机） | `px4` 进程（固件编译为 Linux 程序） |
| **ROS2 节点** | 任务逻辑：发指令、做感知 | 我们写的节点，如 `offboard_demo` |

**为什么分成三块？**

1. **飞控不能被任务逻辑拖累**：姿态控制需要 250Hz–1kHz 稳定周期，和视觉算法同进程会因卡顿失稳。
2. **物理环境可替换**：换仿真器或接真机时，PX4 与我们的节点都不用改——SITL 与真机共用同一份固件，差别只在数据来源。
3. **算法可独立叠加**：我们的节点只依赖话题，因此 SLAM、集群这些任务可以逐步加，不必重写底层。

**先补两个背景事实**

无人机按升力来源主要分三类：**多旋翼**（多个螺旋桨直接向上拉，能悬停，续航短）、**固定翼**（机翼靠前进时的气流产生升力，不能悬停，续航长）、**复合翼 VTOL**（多旋翼垂直起降 + 固定翼巡航）。本课程从多旋翼开始，因为它能悬停、位置指令直接有效、失败现象明显，最适合学控制。分类对比图见[第 00 章](course/00-basics.md)。

四旋翼怎么飞？四个桨**两顺两逆**转（抵消反扭矩，机身才不自转），一切动作靠**转速差**：四桨同加速 = 上升；前后差速 = 俯仰；左右差速 = 横滚；顺逆两组打破平衡 = 转向。关键一点：**想水平移动，先倾斜姿态**——低头后升力向前倾，才产生向前的分力。所以飞控分两层：外层算"该倾斜多少"，内层算"电机怎么转才能保持这个倾斜"。

**表中三个职责到底指什么**

- **姿态控制**：姿态 = 飞机在空中的朝向，用三个角描述——横滚 Roll（左右侧倾）、俯仰 Pitch（机头抬低）、偏航 Yaw（原地转向）。姿态控制是内环，以数百 Hz 让飞机保持目标朝向，直接输出电机转速。
- **EKF（扩展卡尔曼滤波）**：GPS 会漂移、IMU 会累积误差，各传感器测量互相矛盾；EKF 把它们融合成"最可能真实"的位置/速度/姿态。副作用：GPS 跳变太大时它会**重置局部原点**，局部坐标随之"瞬移"——这是后面章节"贴地爬行"坑的根源，也是判分坚持用 Gazebo 世界系真值的原因。
- **模式管理**：飞控是个状态机，同一时刻只处于一种模式——人工（遥控）、Position（遥控+飞控保位置）、**Offboard（我们的程序）**、RTL（自动返航）、LAND（自动降落）。为什么需要模式：安全兜底——程序崩了，飞控能切回安全模式，而不是跟着失控。

> 想更深入（内外环频率、EKF 数学直觉、飞控分层图、更多机型与命名由来），见[第 00 章 认识无人机与仿真](course/00-basics.md)；全部术语速查见[术语表](GLOSSARY.md)。本章内容已自足，不读第 00 章也能继续。

#### 这几样东西各自干什么

除了上面三个主角，还有几样东西会反复出现：


| 组件 | 一句话 |
|---|---|
| **MicroXRCEAgent** | PX4(uXRCE-DDS) 与 ROS2(DDS) 之间的翻译代理 |
| **px4_msgs** | PX4 消息的 ROS2 定义（VehicleStatus 等），版本必须与 PX4 配套 |
| **XTDrone2** | 北大团队的仿真平台：机型/世界/通信/控制节点，本课程的平台层 |
| **colcon** | ROS2 的编译工具，`colcon build` 编译工作区 |

它们串起来是一条链路：Gazebo ↔ PX4 ↔ Agent ↔ 我们的 ROS2 节点。下一小节会把这条链路画出来。

#### 一条控制指令的完整旅程

把上面这张表串成一个故事：我们的节点想让飞机升高 1 米。

| 步 | 发生什么 | 谁在做 | 数据形态 |
|---|---|---|---|
| 1 | 我们的代码算出目标点 `(0, 0, -4)` | 我们的 ROS2 节点 | Python 变量 |
| 2 | 打包成 `TrajectorySetpoint` 发出去 | 我们的节点 | ROS2 话题消息 |
| 3 | 转成 uXRCE-DDS 格式 | MicroXRCEAgent | DDS 序列化字节 |
| 4 | 飞控内部的 uORB 总线收到 | PX4 | 内部消息 |
| 5 | 位置控制器算"该往哪走" | PX4 | 期望速度/加速度 |
| 6 | 姿态控制器算"该倾斜多少" | PX4 | 期望姿态角 |
| 7 | 角速率控制器算"各电机转多快" | PX4 | 四个 PWM 值 |
| 8 | 电机转速改变，升力变化 | 电机 + 桨 | 物理量 |
| 9 | 飞机升高，传感器读到新状态 | IMU/气压计 | 电信号 |
| 10 | 状态被估计、打包、回传 | PX4 → Agent → ROS2 | 话题消息 |

**这条链路说明三件事**：

1. **我们只控制"目标"**，剩下的（该倾斜多少、电机转多快）飞控全包了；
2. **每一层都有延迟**（各环节频率不同的原因就在这里）；
3. **任一环断了，整条链就断**——这也是为什么"没反应"要逐段排查，不能只看最后一步。

#### 为什么要有这么多层

初学者常问："为什么不能直接给电机写 PWM？"

能，但我们会失去这些：

| 层 | 提供什么 | 失去它的后果 |
|---|---|---|
| 姿态控制 | 抗风、抗扰动 | 手动一直修正 |
| 状态估计（EKF） | 知道自己在哪 | 只能盲飞 |
| 模式管理 | 失控时切安全模式 | 出事无人兜底 |
| Agent | ROS2 与 PX4 互通 | 只能用地面站 |
| 仿真器 | 无限次试错 | 每摔一次损失一台机器 |

**分层的本质是"把不常变的东西固化在下面，把常变的东西放在上面"**。姿态控制在固件里（几乎不改），任务逻辑在 ROS2 里（天天改）。

**这也解释了课程的结构**：第 1–4 章在"上面"写任务，第 7–13 章在"中间"加感知与规划，第 11、15 章回到"下面"谈安全与实机。

### 2.2 信息怎么在两块之间流动

先解释 **DDS**：一种"发布-订阅"通信标准——程序之间不直接调用，而是把消息发到**按名字区分的通道（话题）**，谁需要谁订阅。ROS2 底层就是它。PX4 跑在嵌入式硬件上，用的是它的轻量变体 **uXRCE-DDS**；两种"方言"不同，所以需要 `MicroXRCEAgent` 当翻译：

<!-- 官方图：PX4 用户指南《uXRCE-DDS (PX4-ROS 2 Bridge)》，CC BY 4.0，已下载至本地 external/ -->
![图 1.3 uXRCE-DDS 与 ROS2 的官方架构](../images/external/px4-uxrce-dds-ros2-arch.svg)

**图 1.3　官方架构：PX4 跑 uXRCE-DDS 客户端，Agent 把它转成标准 DDS，ROS2 侧看到的就是话题。**

*图源：PX4 User Guide《uXRCE-DDS (PX4-ROS 2 Bridge)》，CC BY 4.0。Gazebo 接在 PX4 左侧（提供传感器与执行器），图中未画出。*

Agent 是**必需的中间环节**。没有它，节点看不到 `/fmu/...` 话题，PX4 也收不到指令。确认链路：

```bash
ros2 topic list | grep fmu      # 栈启动后应出现 /x500_0/fmu/... 系列话题
```

**三个常用话题**（先看这三个）：

| 话题 | 方向 | 内容 |
|---|---|---|
| `/x500_0/fmu/out/vehicle_status` | PX4 → 节点 | 是否解锁（`arming_state`）、当前模式（`nav_state`） |
| `/x500_0/fmu/out/vehicle_local_position` | PX4 → 节点 | 局部坐标 x/y/z（NED，z 向下为正） |
| `/x500_0/fmu/in/trajectory_setpoint` | 节点 → PX4 | 目标位置/速度 |

查看状态：`ros2 topic echo /x500_0/fmu/out/vehicle_status --once`。`arming_state` 为 1 表示上锁、2 表示解锁；`nav_state` 为 14 表示 Offboard 模式。这两个字段是后续判断飞机状态的基础（后面会详述）。

### 2.3 一条启动命令做了什么

`bash scripts/run_simulation.sh xtd2` 按顺序拉起：

1. `gz sim`：加载 aruco 世界与 x500 模型
2. `MicroXRCEAgent udp4 -p 8888`：DDS 代理。`8888` 是**端口号**——同一台机器上区分不同服务的"门牌号"；排障时说的"端口被占"，就是别的程序已经占了这个门牌号
3. `px4 -d -s .../rcS`：飞控固件，通过 gz 插件接入模型
4. `ros_gz_bridge` 与通信节点：把 Gazebo 传感器数据转成 ROS2 话题

脚本处理了启动顺序、命名空间推导和退出清理。手动启动若顺序错（如先 PX4 后 Agent），飞控会连不上代理。

### 2.4 四个阶段，四组证据

| 阶段 | 日志标志 | `vehicle_status` 变化 | Gazebo 画面 |
|---|---|---|---|
| 预流与请求 | `请求 Offboard 模式 + 解锁 ...` | `nav_state` 变为 Offboard(14) | 静止在地面 |
| 起飞 | `已解锁并进入 Offboard, 起飞至 5.0 m` | `arming_state` 由 1 变 2 | 螺旋桨转动，高度上升 |
| 到达高度 | `到达目标高度, 开始画圆` | 保持解锁与 Offboard | 悬停在约 5m |
| 降落上锁 | `已降落并上锁, 演示完成 ✔` | `arming_state` 回到 1 | 回到地面，桨停转 |

<!-- IMAGE_PLACEHOLDER
id: fig-ch01-flight-phases
caption: 图 1.4　四个阶段，四组可以对着看的证据。
alt: 首飞阶段对照图，横轴为时间，标出预流请求、起飞、到达高度、降落上锁四阶段，对应日志标志、arming_state/nav_state 与画面
prompt: |
  技术教材插图，白底，扁平化风格，中文标注，无真人无卡通无水印。
  横向时间轴分四段："1 预流与请求"、"2 起飞"、"3 到达高度"、"4 降落上锁"。
  每段下方标注：
  1 "日志: 请求 Offboard 模式 + 解锁；状态: nav_state=14；画面: 静止地面"；
  2 "日志: 已解锁并进入 Offboard；状态: arming_state 1→2；画面: 高度上升"；
  3 "日志: 到达目标高度；状态: 保持解锁；画面: 悬停约 5m"；
  4 "日志: 已降落并上锁；状态: arming_state=1；画面: 回到地面"。
  每一段只高亮该阶段对应的日志与状态文字，其余灰显，体现"逐步揭示"。
  右侧画简化四旋翼高度曲线（平—升—平—降），配色蓝灰，标注清晰。
-->
![图 1.4 首飞阶段](../images/PLACEHOLDER-fig-ch01-flight-phases.png)

**图 1.4　四个阶段，四组可以对着看的证据。**

### 2.5 环境可复现

环境按锁定版本复现：PX4 v1.15.4、`px4_msgs` release/1.15、XTDrone2 锁定 commit，叠加 19 个补丁固化已踩过的坑（GStreamer 冲突、Qt5 缺失、QoS 死锁、多机工作目录冲突等）。实现见 `scripts/setup_workspace.sh` 与 `patches/`。

### 2.6 `ros_gz` 为什么要源码编译

ROS2 Humble 官方源里的 `ros_gz`（ROS 与 Gazebo 的桥接）默认按 **Gazebo Fortress** 编译。但这套环境用的是 **Gazebo Harmonic**（8.15.0）。

两者 ABI 不兼容：用 Fortress 版桥接去连 Harmonic，会报符号找不到或直接崩溃。

**所以必须源码编译**，并显式指定版本：

```bash
export GZ_VERSION=harmonic
colcon build --packages-up-to ros_gz_bridge ros_gz_sim
```

**为什么这事容易踩**：`apt install ros-humble-ros-gz-bridge` 也能装上、也能启动，**但连不上正确版本**。错误信息往往很含糊（"failed to load transport plugin"），很容易误判成环境损坏。

**验证方法**：

```bash
gz sim --versions          # 应显示 8.x（Harmonic）
ros2 pkg prefix ros_gz_bridge
```

### 2.7 两套平台：classic 与 xtd2

`run_simulation.sh` 有个位置参数 `platform`，可选 `classic` 或 `xtd2`：

| 平台 | 仿真器 | 机型命名 | 典型用途 |
|---|---|---|---|
| `classic` | Gazebo Classic 11 | `iris`、`typhoon_h480` | 兼容旧模型、旧世界 |
| `xtd2` | Gazebo Harmonic 8 | `gz_x500` 系列 | **课程主用**（传感器更全） |

**为什么保留两套**：

- `classic` 生态里有大量历史模型与世界（如 `warehouse`）；
- `xtd2`（XTDrone2）提供更完整的传感器与机架（相机/激光/深度/VTOL）。

**两套共用同一份 PX4 编译产物**——因为 SITL 只关心"传感器数据从哪来"，不关心渲染器是谁。

**切换方式**：

```bash
bash scripts/run_simulation.sh classic iris warehouse      # Classic 平台
bash scripts/run_simulation.sh xtd2 gz_x500_depth indoor1   # Harmonic 平台
```

**注意命名空间**：`classic` 用 `/iris_0`，`xtd2` 用 `/x500_0`。脚本里的节点都接受 `px4_ns` / `camera_ns` 参数，就是为了兼容两套。

### 2.8 19 个补丁都在修什么

`patches/` 里 19 个补丁（编号 0001–0020，缺 0014）是这套环境能跑起来的关键。按性质分五类：

| 类别 | 补丁 | 修什么 |
|---|---|---|
| **环境依赖** | 0001、0002 | GStreamer 冲突、Qt5 缺失 |
| **参数化改造** | 0003、0009 | 把写死的 `px4_dir`、world 变成参数 |
| **桥接与时间** | 0006、0007、0011、0012 | 参数桥、传感器桥、`/clock`、里程计插件 |
| **机型与世界** | 0008、0013、0015、0016、0019、0020 | 激光机架、下视相机、3D 激光、障碍世界、YOLO 世界、室内大厅 |
| **多机与集成** | 0010、0017、0018 | 每实例工作目录、VINS CPU-only、px4-ros2-interface 字段兼容 |

**为什么用补丁而不是直接改上游**：

| 做法 | 优点 | 缺点 |
|---|---|---|
| 直接改上游仓库 | 简单 | 上游更新时冲突；无法追溯改了什么 |
| **打补丁** | **可追溯、可复现、可甩掉** | 需要维护 |

**补丁的可贵之处在"可甩掉"**：如果上游哪天修了这个问题，删掉对应补丁即可，不用去回忆"我当时改过哪一行"。

**两个补丁值得单独看**：

- **0011（`/clock` 桥接）**：没有它，所有依赖仿真时间的节点都会静默失效（后面做 SLAM 时会遇到）。
- **0010（每实例工作目录）**：没有它，多机的 `parameters.bson` 会互相覆盖（后面做多机时会遇到）。

**这两条都是"不修就静默坏"，靠报错根本查不出来**——所以课程把它们固化成补丁，而不是写进文档让人手动做。

### 2.9 colcon 工作区：`install/setup.bash` 到底做了什么

ROS2 的编译产物是**可覆盖的环境变量集合**。`colcon build` 之后，`ros2_ws/install/` 下会生成一堆 `setup.bash`，它们的作用是：

| 设置什么 | 例子 | 作用 |
|---|---|---|
| `AMENT_PREFIX_PATH` | 指向 `install/drone_sim` | ROS2 靠它找包 |
| `PYTHONPATH` | 指向 `install/.../site-packages` | 找到 Python 模块 |
| `LD_LIBRARY_PATH` | 指向 `install/.../lib` | 找到 `.so` |
| `PATH` | 加上可执行文件目录 | `ros2 run` 能找到节点 |

**所以"编译成功但 `ros2 run` 找不到包"，九成是没 source**，不是没编译。

**source 的顺序很重要**：

```bash
source /opt/ros/humble/setup.bash        # ① 先系统 ROS2
source ros2_ws/install/setup.bash        # ② 再自己的工作区
```

**顺序反了会怎样**：工作区的 `AMENT_PREFIX_PATH` 被系统 ROS2 覆盖，我们的包就"消失"了。表现是 `Package 'drone_sim' not found`。

**还有一个隐蔽的坑**：`setup.bash` 与 `local_setup.bash` 的区别。前者会**级联**加载下层（系统 ROS2），后者只加载本工作区。**如果我们已经手动 source 过系统 ROS2，用 `local_setup.bash` 更稳**。

### 2.10 从零到跑通：完整的命令序列

把前面的碎片拼成一条完整流程：

```bash
# ① 环境（假设已装好 ROS2 Humble 与 Gazebo Harmonic）
cd <仓库根>
bash scripts/setup_workspace.sh          # 打补丁、编译 px4_msgs 与 ros_gz

# ② 编译本项目
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# ③ 验证
ros2 pkg list | grep drone_sim           # 应能看到包
ros2 pkg executables drone_sim           # 应列出所有节点

# ④ 起飞
cd <仓库根>
bash scripts/run_simulation.sh xtd2 gz_x500 aruco
# 新终端
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
ros2 run drone_sim offboard_demo --ros-args -p px4_ns:=/x500_0
```

**`--symlink-install` 的作用**：Python 文件用软链接而不是拷贝，**改代码不用重新编译**——只对 Python 有效，C++ 仍需重编。

**每一步的验证点**：

| 步 | 验证 |
|---|---|
| ① | `gz sim --versions` 有 8.x |
| ② | `colcon build` 无 error |
| ③ | 能看到包与节点 |
| ④ | 日志出现 `Ready for takeoff!` |

**第 ③ 步应该看到什么**（本仓库实测 `ros2 pkg executables drone_sim`）：

```text
drone_sim aruco_precision_landing     drone_sim odom_to_tf
drone_sim bt_mission                  drone_sim offboard_demo
drone_sim ego_bridge                  drone_sim planner_reactive
drone_sim formation_follower          drone_sim safety_supervisor
drone_sim lidar3d_adapter             drone_sim swarm_agent
drone_sim vio_evaluator               drone_sim vtol_demo
drone_sim waypoint_mission            drone_sim yolo_detector
```

**共 14 个节点**，对应全书各章：

| 节点 | 用于 |
|---|---|
| `offboard_demo` | 第 1–2 章首飞 |
| `waypoint_mission` | 第 4 章航点 |
| `yolo_detector` | 第 5 章检测 |
| `aruco_precision_landing` | 第 6 章降落 |
| `lidar3d_adapter`、`odom_to_tf` | 第 7 章 SLAM |
| `vio_evaluator` | 第 8 章评测 |
| `planner_reactive`、`ego_bridge` | 第 9 章避障 |
| `bt_mission` | 第 10 章行为树 |
| `safety_supervisor` | 第 11 章安全 |
| `formation_follower` | 第 12 章编队 |
| `swarm_agent` | 第 13 章集群 |
| `vtol_demo` | 第 14 章 VTOL |

**少一个就说明编译不全**——按上表能立刻定位是哪个功能缺。

**任何一步失败，不要往下走**——后面所有奇怪现象都可能是前一步的残留。

---

## 3. 扩展：案例与排障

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
| source 顺序反了 | 先 source 工作区、后 source 系统 ROS2（2.9 节） |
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
| 5 验收标准 | □ 日志四行齐全 □ 窗口看到爬升与降落 □ `grade.py` 三项 PASS □ 能解释 `arming_state` 1 和 2 的含义 |
| 6 原理 + 扩学 | 教**整条链路可用性**。扩学：`circle_duration` 设 10，观察遥测 x/y 是否落在半径 3m 圆上 |

### 任务卡 2：参数改造

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 起飞到 8m 并画 10 秒圆 |
| 2 通信骨架/前置 | 同任务卡 1；旋钮都是 ROS2 参数，用 `-p 名字:=值` 覆盖 |
| 3 AI 提示 | **先自己 grep 出参数名并写出命令**，再让 AI 挑错：<br>"我自己写了这条命令（贴我的命令）。请只指出：参数名有没有错、单位对不对、漏了哪个必填项。**不要给我新命令。**" |
| 4 执行步骤 | 从源码 `grep declare_parameter offboard_demo.py` 找参数名 → 再跑<br>**验证 AI 的说法**：AI 可能编造参数名，以 `declare_parameter` 的实际输出为准 |
| 5 验收标准 | □ 到达 8m（遥测 z≈-8）□ 画圆半径≈5m □ `grade.py` 仍 PASS |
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
- [ ] 我能完成一次首飞，并用 `grade.py` 拿到 3/3 PASS 报告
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

1. `run_simulation.sh` 的一次启动做了哪三件事？
2. 为什么需要 MicroXRCEAgent？
3. `Ready for takeoff!` 意味着什么？
4. 话题命名空间的推导规则是什么？
5. 为什么 `ros_gz` 要源码编译？
6. `GZ_VERSION=harmonic` 解决什么问题？
7. classic 与 xtd2 的两套命名空间差别？
8. 19 个补丁分成哪五类？
9. 为什么用补丁而不是改上游？
10. `install/setup.bash` 设置了哪些环境变量？
11. `source` 顺序错了会怎样？
12. `--symlink-install` 的收益与局限？

---


## 小结与下一步

本章完成了环境复现和一次自动起降，并用判分拿到可核验的指标：高度误差 0.3m、耗时 18.6s、3/3 PASS。

飞机能飞了，但我们还不知道它**为什么**听话：节点在请求解锁前做了什么判断、NED 下 `z` 为什么是负的、EKF 原点重置会怎样影响定位。这些后面会讲。

[下一章：Offboard 控制与 PX4Interface →](course/02-offboard.md)

---
