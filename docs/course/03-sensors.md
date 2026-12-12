# 03 传感器话题桥接

> 难度 L1 · 对应实验 E1 · 视觉/SLAM/避障三章的前置 · 预计 40 分钟

## 本章问题

前两章我们只用了一架"裸机"：除了 IMU，它什么传感器都没有。

可到了第 5 章要做 YOLO 检测，第 7 章要用激光建图，第 9 章要拿深度图避障——**同一架飞机，怎么突然就有了相机和激光？**

答案是：换机型。但要解决三个问题：

1. 哪个任务该用哪个机型，怎么一条命令换装。
2. Gazebo 里的传感器数据，是怎么变成 ROS2 话题的。
3. 拿到的数据是不是真的——频率够不够、内参对不对、有没有脏数据。

第三点最容易被忽略，也最容易在后面的章节里埋雷。

## 学习目标

| 维度 | 学习前 | 学习后 |
|---|---|---|
| 机型选择 | 只会用默认的 `gz_x500` | 能按任务选机型，知道每种机型带什么传感器 |
| 桥接原理 | 以为话题是"自然就有"的 | 能画出 Gazebo 插件 → `ros_gz_bridge` → ROS2 话题这条链 |
| 数据验证 | 看到话题有数据就以为没问题 | 会用 `ros2 topic hz` 和 `camera_info` 核对频率与内参 |
| 数据质量 | 不知道点云里会有坏点 | 能识别并处理 `inf` 点和缺失字段 |
| 排障 | 节点收不到数据就怀疑代码 | 能区分"没发布"和"QoS 不匹配" |

## 前置知识

需要会用 `ros2 topic list`、`ros2 topic echo`（第 1 章用过）。不要求懂图像处理或点云算法。

**先跑，再懂。** 第 1 节先换一架带相机的飞机，看到图像；第 2 节解释数据是怎么流过来的。频率和内参这类数字，第一遍不用记，会用命令查就行。

## 本章地图

| 步骤 | 我们做什么 | 拿到的证据 |
|---|---|---|
| 1 | 启动带相机机型，订阅图像话题 | `ros2 topic hz` 有稳定输出 |
| 2 | 回头理解桥接链路与命名空间 | 能说出话题名怎么来的 |
| 3 | 验证频率/内参，排查三种脏数据 | 能解释 QoS 静默失败 |

---

## 1. 先让它动起来（最小路径）

### 1.1 换一架带相机的飞机

```bash
bash scripts/run_simulation.sh xtd2 gz_x500_mono_cam
```

注意命令末尾多了个参数——这就是"换机型"。命名空间会跟着变：

```text
gz_x500            → /x500_0
gz_x500_mono_cam   → /x500_mono_cam_0
```

规则是固定的：**机型名去掉 `gz_` 前缀，加 `_实例号`**。第 1 架实例号是 0。

### 1.2 看图像与频率

新终端：

```bash
source /opt/ros/humble/setup.bash
source ~/Drone_ros2/ros2_ws/install/setup.bash

ros2 topic hz /x500_mono_cam_0/camera/image_raw
```

预期输出（约 3 秒后开始打印）：

```text
average rate: 23.6
	min: 0.035s max: 0.052s std dev: 0.003s window: 25
```

**23.6 Hz** —— 这个数决定了后面视觉算法的上限。相机只有 23.6 帧/秒时，我们的检测不可能比它更快。

![相机画面](../images/07_camera_frame.png)

**相机看到的画面：机头前方的世界，1280×960。**

### 1.3 确认内参

```bash
ros2 topic echo /x500_mono_cam_0/camera/camera_info --once | grep -A2 "k:"
```

预期能看到 `fx`、`fy` ≈ **539.94**，以及图像宽高 1280×960。**内参**是相机的"焦距与像素的换算比例"，测距、反投影、VIO 全靠它；内参错了，算出来的距离就全错。

---

## 2. 刚才发生了什么（回头理解原理）

### 2.1 为什么"换个任务"要换机型

传感器的**物理属性**，不是软件开关。多装一个相机，意味着模型上多一个挂载点、多一份质量、多一条数据线。所以课程把它们做成了不同机型：

| 机型 | 传感器 | 启动命令 | 后续用在哪 |
|---|---|---|---|
| `gz_x500` | IMU | `run_simulation.sh xtd2` | 控制入门 |
| `gz_x500_mono_cam` | 前置单目相机 | `run_simulation.sh xtd2 gz_x500_mono_cam` | 05 YOLO / 08 VIO |
| `gz_x500_depth` | OakD 深度相机 | `run_simulation.sh xtd2 gz_x500_depth` | 09 避障 |
| `gz_x500_mono_cam_down` | 下视相机（自建机架 4013） | `run_simulation.sh xtd2 gz_x500_mono_cam_down` | 06 精准降落 |
| `gz_x500_lidar_2d` | 2D 激光（自建机架 4012） | `run_simulation.sh xtd2 gz_x500_lidar_2d` | 07 2D SLAM |
| `gz_x500_lidar_3d` | 16 线 3D 激光（自建机架 4014） | `run_simulation.sh xtd2 gz_x500_lidar_3d` | 07 3D SLAM |

**机架（airframe）**是 PX4 的概念：一份"机型 + 参数"的配置模板，决定飞控用哪套控制器和混控。课程的 4012/4013/4014 是自建机架，用来让 PX4 认识这三种新机型。

### 2.2 数据是怎么流过来的

```text
Gazebo 传感器插件 --gz.transport--> ros_gz_bridge(parameter_bridge) --DDS--> ROS2 话题
```

三步：

1. **Gazebo 插件**在仿真里产生数据（相机渲染出图、激光算交点）；
2. **`ros_gz_bridge`** 把 gz.transport 的消息转成 ROS2 消息类型；
3. 转换后的消息发到 DDS，于是 `ros2 topic echo` 能看到。

桥接配置是 YAML 模板，按命名空间实例化；课程补丁 0007/0008 加了三个自建机架和传感器桥接扩展，补丁 0011 加了 `/clock` 与带协方差的里程计（SLAM 需要）。

> **Humble 的 `ros_gz` 必须源码编译才能对接 Harmonic**——官方二进制只支持 Fortress。这一步 `setup_workspace.sh` 已经处理，我们不需要手做。

### 2.3 各类传感器的实测频率

下表是本仓库实测值（`{ns}` 替换成实际命名空间）：

| 话题 | 类型 | 实测 |
|---|---|---|
| `{ns}/camera/image_raw` | sensor_msgs/Image | 23.6 Hz, 1280×960 |
| `{ns}/camera/camera_info` | CameraInfo | 内参 fx=fy=539.94 |
| `{ns}/imu` | sensor_msgs/Imu | 253 Hz（含重力） |
| `{ns}/scan` | sensor_msgs/LaserScan | 30.4 Hz, 270°/30m |
| `{ns}/depth_camera/image_raw` | Image（深度） | 25.6 Hz |
| `{ns}/depth_camera/points` | PointCloud2 | 28.1 Hz |
| `{ns}/lidar_3d/points` | PointCloud2（16 线） | 见第 7 章 |
| `{ns}/pose` | PoseArray | **gz 世界系真值**（判分用） |
| `/clock` | Clock | 仿真时钟（`use_sim_time` 全链路） |

几个名词：

- **IMU**：惯性测量单元，输出加速度和角速度，253 Hz。它是飞控和 VIO 的核心输入。
- **LaserScan**：2D 激光的一圈距离读数；**PointCloud2** 是三维点云。两者都是"点"，但 2D 是一圈、3D 是一片。
- **`/clock` 与 `use_sim_time`**：仿真里时间要跟着仿真走而不是墙上时钟，否则 TF 和消息时间戳会打架。节点必须设 `use_sim_time:=true`。

### 2.4 频率差意味着什么

IMU 253 Hz，相机 23.6 Hz，相差十倍。

这不是设计缺陷，而是物理现实：IMU 是电子器件，读得快；相机要曝光和传输，慢得多。**快的准不了（IMU 积分会漂），准的快不了（相机帧率低）**——所以要融合。这正是第 8 章 VIO（视觉惯性里程计）要解决的问题：用 253 Hz 的 IMU 补 23.6 Hz 相机的空档。

### 2.5 相机内参：那三个数字是怎么来的

`camera_info` 里的 `k` 数组：

```text
k = [fx,  0, cx,
      0, fy, cy,
      0,  0,  1]
```

| 符号 | 含义 | 本仿真值 |
|---|---|---|
| `fx` | x 方向焦距（像素） | 539.94 |
| `fy` | y 方向焦距（像素） | 539.94 |
| `cx` | 光心在图像上的 x 坐标（像素） | ≈ 640 |
| `cy` | 光心在图像上的 y 坐标（像素） | ≈ 480 |

**为什么焦距用"像素"表示**：物理焦距是毫米，但计算时我们要的是"像素偏移 → 角度"的换算系数。把物理焦距除以像元尺寸，就得到像素焦距。

**针孔模型的最小用法**：一个物体在图像上偏离光心 `Δpx` 像素，它的视线方向偏离光轴的角度约为：

```text
θ ≈ atan(Δpx / f)
```

例如 `Δpx = 200`、`f = 540`：`θ ≈ atan(0.37) ≈ 20°`。

**cx/cy 为什么可能不是正好一半**：装配误差会让光心略微偏移。本仿真是理想值（正好 640/480），实机需要标定（第 15 章）。

> **内参错了会怎样**：所有基于图像的测距、反投影、视觉伺服都会系统性偏。第 6 章精准降落的落点偏差，一部分就来自内参误差。

![图 3.1 下视相机的视锥](../images/ai-ch03-camera-fov.jpg)

**图 3.1　下视相机在 3 米高度时，视锥在地面落下约 7×5 米的矩形；高度翻倍，覆盖的边长也翻倍。**

*本图为 AI 生成示意图（不是仿真截图），仅用于建立直观印象。*

按本章实测内参（`fx≈540`、图像 1280×960）算：

```text
地面覆盖宽 = 1280 × 3 / 540 ≈ 7.1 m
地面覆盖高 =  960 × 3 / 540 ≈ 5.3 m
```

**这就是"为什么飞得越高，同样的像素误差对应的地面距离越大"**——第 6 章精准降落必须在 1 米以内收尾，原因就在这里。

### 2.6 激光扫描：一圈距离怎么读

`sensor_msgs/LaserScan` 的核心字段：

| 字段 | 含义 | 本仿真值 |
|---|---|---|
| `ranges` | 每个角度的距离数组（米） | 长度约 540 |
| `angle_min` / `angle_max` | 扫描起止角 | -135° / +135° |
| `angle_increment` | 相邻两束的角度差 | 约 0.5° |
| `range_min` / `range_max` | 有效量程 | 0.1 / 30 m |

**270° 视场、30m 量程**意味着：它只能看到前方和两侧，看不到正后方；超出 30m 或没有回波的点会填 `inf`。

**读法**：`ranges[i]` 对应角度 `angle_min + i × angle_increment`。要判断"正前方有没有障碍"，就取角度接近 0 的那几束，看最小值。

**为什么雷达是"一圈"而相机是"一片"**：激光是单束扫描（或少数线），相机是整幅成像。所以 2D 激光建图只得到一个平面切片（第 7 章）。

### 2.7 点云：三维点是怎么组织的

`sensor_msgs/PointCloud2` 是**二进制点数组**，字段由 `fields` 描述：

| 字段 | 类型 | 含义 |
|---|---|---|
| `x` / `y` / `z` | float32 | 点的三维坐标 |
| `intensity` | float32 | 反射强度（模拟量） |
| `ring` | uint16 | 线号（16 线激光时 0–15） |
| `time` | float32 | 点内时间偏移（0–扫描周期） |

课程里两个点云来源的差异：

| 来源 | 有 `ring`/`time` 吗 | 后果 |
|---|---|---|
| Gazebo 原生点云 | ❌ 只有 xyz+intensity | 3D LIO 拒收（第 7 章） |
| 课程适配器输出 | ✅ 补齐 | 可进 Point-LIO |

**`width` / `height` 的含义**：`height=1` 叫"无序点云"（一维数组）；`height>1` 叫"有序点云"（像图像一样按行列组织）。Gazebo 的点云通常是无序的。

### 2.8 时间：为什么所有节点都要 `use_sim_time`

仿真里的时间有三个来源：

| 来源 | 含义 |
|---|---|
| 墙上时钟 | 真实世界时间 |
| `/clock` | Gazebo 仿真时间 |
| 消息 `header.stamp` | 数据产生的时刻（仿真时间） |

**如果节点用墙上时钟**：它算出的"消息年龄"会是几十年（因为仿真时间从 0 开始），TF 会拒绝"来自太久以前"的变换，表现为**节点在跑、TF 在发、就是没结果**（第 7 章的静默失败就是这么来的）。

**正确做法**：所有节点都设 `use_sim_time:=true`，让它们统一读 `/clock`。

```bash
ros2 param get /slam_toolbox use_sim_time     # 应为 True
ros2 topic hz /clock                          # 应有数据
```

### 2.9 图像编码：rgb8、bgr8、mono8 的区别

`Image.encoding` 字段决定"这三通道怎么解释"：

| 编码 | 通道顺序 | 常见来源 |
|---|---|---|
| `rgb8` | 红、绿、蓝 | ROS 约定、Gazebo 相机 |
| `bgr8` | 蓝、绿、红 | **OpenCV 约定** |
| `mono8` | 单通道灰度 | 红外/深度可视化 |
| `32FC1` | 单通道 float32 | **深度图**（单位米） |

**这就是第 5 章那段转换的原因**：

```python
if msg.encoding == 'rgb8':
    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
```

**不转换会怎样**：检测照样能跑，但**颜色是反的**——红苹果被当成蓝色。模型对颜色敏感时，精度会莫名其妙地掉。

**怎么快速发现**：存一张图打开看，或用 `rqt_image_view` 对比。如果"红色物体检测不出来"或"整体偏色"，先查这个。

**`step` 与 `width × 3` 的关系**：`step` 是每行的字节数。理论上等于 `width × 通道数`，但**可能带填充字节**（对齐要求）。所以：

```python
img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)   # 去掉填充
```

直接 `reshape(h, w, 3)` 在有填充时会错位（图像斜切）。**本仿真的 `step` 恰好无填充，所以简单写法也能跑**——但实机不一定。

### 2.10 内参是"标"出来的：棋盘格与重投影误差

仿真里内参是写死的理想值。实机上要标定：

1. 打印棋盘格，拍 15–20 张不同角度的照片；
2. 用 `camera_calibration` 或 OpenCV 的 `calibrateCamera` 求内参与畸变系数；
3. 看**重投影误差**（reprojection error）判断标定质量。

| 重投影误差 | 评价 |
|---|---|
| < 0.3 px | 优秀 |
| 0.3–1.0 px | 可用 |
| > 1.0 px | 重标（照片角度不够或模糊） |

**为什么这个误差重要**：它衡量"用标定参数把三维点投回图像，与实测角点差多少"。差得多说明参数不准，后续所有几何计算都会偏。

**本课程不需要标定**（仿真理想值），但第 6 章精准降落的精度上限、第 8 章 VIO 的失败，都和"内参/外参准不准"直接相关。

### 2.13 IMU：三个字段撑起姿态估计

`sensor_msgs/Imu` 是全书出现频率最高的话题（250+ Hz），但它的字段最少被讲清。

**三个核心字段**：

| 字段 | 类型 | 含义 | 单位 |
|---|---|---|---|
| `orientation` | 四元数 `(x,y,z,w)` | 相对某参考系的朝向 | — |
| `angular_velocity` | `(x,y,z)` | 三轴角速度 | rad/s |
| `linear_acceleration` | `(x,y,z)` | 三轴线加速度（**含重力**） | m/s² |

**注意第三行那个括号**：`linear_acceleration` **包含重力**。静止平放时，它的模长约 9.8–10.5 m/s²（第 8 章输入验证表里就是查这个）。

**为什么"含重力"很关键**：很多人以为静止时应该是 `(0,0,0)`，看到 `z≈9.8` 就以为传感器坏了。实际上这是**加速度计的原理**——它测的是"比力"，静止时正好抵消重力。

**从四元数算姿态角**（欧拉角）：

```python
import math
w, x, y, z = q[3], q[0], q[1], q[2]        # 注意 ROS 顺序是 x,y,z,w

roll  = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
pitch = math.asin(max(-1.0, min(1.0, 2*(w*y - z*x))))
yaw   = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
```

**三个易错点**：

| 坑 | 后果 |
|---|---|
| 四元数顺序搞错（ROS 是 `x,y,z,w`，不是 `w,x,y,z`） | 算出的角完全乱 |
| `asin` 参数越界（浮点误差可能 >1） | 抛 `ValueError` |
| 用欧拉角做插值 | 万向锁（gimbal lock） |

**所以工程上都直接用四元数**，只在"给人看"的时候转欧拉角。第 11 章的倾角计算就绕开了欧拉角，直接取旋转矩阵的一个元素：

```python
cos_tilt = 2.0 * (q[0]*q[0] + q[3]*q[3]) - 1.0    # = R33 = 机体 z 与世界 z 的夹角余弦
```

**这比"先算 roll/pitch 再合成倾角"更稳**——少一次分解，少一次误差累积。

**量程与饱和**：MEMS 陀螺量程通常 ±2000°/s、加速度计 ±16g。**剧烈机动时可能饱和**（读数贴在上限），此时姿态估计会短暂失效。

---

## 3. 扩展：案例与排障

### 案例 1：`ros2 topic echo` 能收到，节点收不到

**现象**：手动 `ros2 topic echo` 有数据，但自己写的订阅节点一条也收不到，也不报错。

**原因**：QoS 不匹配。传感器话题发布端是 **BEST_EFFORT**，订阅端若用默认 **RELIABLE**，两者不兼容——**静默收不到，不报错**。

**修复**：订阅时显式指定：

```python
from rclpy.qos import QoSProfile, ReliabilityPolicy
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
self.create_subscription(Image, topic, self.cb, qos)
```

**要点**：这是本课程最隐蔽的一类故障——**没有错误信息**。凡是"话题有数据、节点收不到"，先查 QoS。

### 案例 2：点云里的 `inf` 点

**现象**：激光打到远处没有回波，点云里出现 `inf` 坐标。

**后果**：直接喂给 LIO（激光惯性里程计）会破坏内部数据结构（ikd-tree），导致位姿发散、建图崩掉。

**修复**：过滤。第 7 章的 `lidar3d_adapter.py` 做这件事——进算法前先剔除 `inf`/`nan` 点。

### 案例 3：点云缺 `ring` / `time` 字段

**现象**：Gazebo 产出的点云没有"线号"（`ring`）和"每点时间戳"（`time`）。

**后果**：3D LIO 需要按线号和点内时间做运动补偿，缺这两个字段会直接报错或用错数据。

**修复**：`lidar3d_adapter.py` 按线序补齐这两个字段。这是"仿真器给的"和"算法要的"不一致的典型例子。

### 案例 4：明明有图，检测却很慢

**现象**：图像话题正常 20+ Hz，但下游节点处理不过来，队列越积越多，延迟越来越大。

**原因**：订阅端处理速度 < 发布速度。ROS2 的队列（`depth`）满了会**丢最旧的**，于是我们看到的永远是"过期图像"。

**诊断**：

```bash
ros2 topic hz <输出话题>          # 输出频率是否远低于输入
ros2 topic delay <输入话题>       # 消息年龄是否在增长
```

**处理**：

| 手段 | 作用 |
|---|---|
| 降低订阅 `depth` | 只保留最新帧，不积压 |
| 提高处理速度（降分辨率/降频） | 从源头解决 |
| 显式丢帧（每 N 帧处理一次） | 第 5 章的 `infer_every_n` |

**教训**：**"话题有数据"不等于"数据是新的"**。实时系统关心的是**延迟**，不是吞吐。

### 案例 5：换机型后话题名对不上

**现象**：换了 `gz_x500_depth`，但脚本里写的还是 `/x500_mono_cam_0/camera/image_raw`，收不到数据。

**原因**：命名空间随机型变化（第 1 章的推导规则）。

**验证**：

```bash
ros2 topic list | grep -E "camera|depth|scan" | sort
```

**处理**：把命名空间做成参数，而不是写死在脚本里（这也是课程所有节点都声明 `camera_ns` / `px4_ns` 参数的原因）。

### 案例 6：图像"斜切"了

**现象**：保存下来的图像每一行往右错开一点，像被推倒的斜塔。

**原因**：`reshape(h, w, 3)` 时忽略了 `step`（行字节数）里的填充字节（2.9 节）。

**诊断**：

```bash
ros2 topic echo <图像话题> --once --field step
ros2 topic echo <图像话题> --once --field width
```

如果 `step != width × 3`，就说明有填充。

**处理**：先按 `step` 重塑，再裁掉填充。

**为什么仿真里少见**：宽度常是 4 的倍数，不需要填充。换分辨率（如 1279）就可能出现——**这是"换个参数就炸"的典型**。

### 案例 7：深度图全是 0

**现象**：深度话题有数据，但数值全是 0。

**原因**：订阅了**深度可视化**（8 位伪彩色）话题而不是**原始深度**话题；或者深度相机没启用。

**诊断**：

```bash
ros2 topic echo <深度话题> --once --field encoding    # 应为 32FC1
ros2 topic echo <深度话题> --once --field width
```

**处理**：认准 `32FC1` 的原始深度；`mono8`/`rgb8` 的通常是给人看的可视化。

**教训**：**同名不同物**的话题很多（`image_raw` vs `image_rect` vs `points`），要先看 `encoding` 再写代码。

---

## 常见误解

| 误解 | 实际情况 |
|---|---|
| "话题有数据就说明链路正常" | 还要看频率、延迟、QoS、内容是否合理 |
| "图像就是一张图片" | 是裸像素缓冲 + 编码 + step |
| "内参是相机出厂就对的" | 实机必须标定，仿真才是理想值 |
| "激光能看见四周" | 270° 视场，有盲区（正后方看不到） |
| "点云越密越好" | 含 `inf`/离群点会毁掉算法 |
| "频率越高越好" | 关键看端到端延迟与数据新鲜度 |
| "用默认 QoS 就行" | 传感器话题必须 BEST_EFFORT（第 2 章） |
| "仿真时间没必要管" | 不设 `use_sim_time` 会导致 TF 静默失效 |

### 2.11 点云怎么用起来：三个基本操作

拿到 `PointCloud2` 之后，最常用的三个操作。

**操作一：转成 numpy 数组**

```python
import numpy as np
# 每点 24 字节（x,y,z,intensity,ring,time 对齐后）
n = msg.width * msg.height
raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
xyz = raw[:, 0:12].copy().view(np.float32).reshape(n, 3)
```

**关键在 `point_step`**：它是"每个点占多少字节"。**不要假设 16 或 24**，要从消息里读——不同驱动的字段布局不同。

**操作二：范围裁剪**

```python
r = np.linalg.norm(xyz, axis=1)
keep = (r > 0.3) & (r < 20.0)
xyz = xyz[keep]
```

**为什么要裁剪**：太近的点是自身遮挡/噪声，太远的点精度差。第 7 章的适配器就是这么做的（`0.3 < r < 60`）。

**操作三：体素下采样**

```python
voxel = 0.2                                # 20cm 立方
keys = np.floor(xyz / voxel).astype(np.int32)
_, idx = np.unique(keys, axis=0, return_index=True)
xyz_down = xyz[idx]
```

**作用**：把几万个点降到几千个，保留结构。**这是所有点云算法的标准预处理**——`np.unique` 按体素格子去重，每格只留一个点。

**三个操作的顺序**：裁剪 → 下采样 → 算法。**先裁剪再下采样**，因为裁剪更便宜。

### 2.12 多传感器时间对齐的三种做法

第 2.4 节说频率不同要融合。但"融合"之前得先"对齐时间"。

| 做法 | 精度 | 复杂度 | 适用 |
|---|---|---|---|
| **就近取最近帧** | 毫秒级（取决于频率） | 低 | 松散融合（本课程多数节点） |
| **插值** | 亚毫秒 | 中 | 高精度融合（VIO） |
| **硬件同步** | 微秒 | 高（要硬件支持） | 实机高要求场景 |

**就近取帧的问题**：如果相机 20Hz、IMU 250Hz，一帧图像对应 12 个 IMU 样本。取"时间戳最接近的那一个"会丢掉信息，而且误差可达 25ms。

**插值的做法**：在相邻两帧之间按时间比例线性插值。

**怎么判断够不够**：看**运动速度 × 时间误差**。飞 1.5 m/s、误差 25ms → 位置误差 3.75cm。**对避障够用，对精准降落偏大。**

**这就是第 6 章降落为什么用"像素闭环"而不是"位置闭环"**：像素误差不受时间对齐影响（图像和靶标是同一帧的）。

---

## 4. 进阶：从"有数据"到"用得好"

### 4.1 带宽估算

多传感器同时开，带宽会迅速上去。粗算：

```text
图像：1280 × 960 × 3 字节 ≈ 3.7 MB/帧 × 20 Hz ≈ 74 MB/s
点云：每点 24 字节 × 4.4 万点 × 8 Hz ≈ 8.4 MB/s
```

**这就是为什么实机不能把所有原始数据都传回地面站**（第 15 章）。仿真里是内存/本地网络，看不出来；实机上会立刻卡死。

**对策**：机上处理、只传结果（检测框、位姿），或用压缩（`image_transport` 的 compressed 插件）。

### 4.2 传感器选择：什么任务用什么传感器

| 任务 | 首选传感器 | 理由 |
|---|---|---|
| 目标检测 | 单目相机 | 只要图像 |
| 精准降落 | 下视相机 + ArUco | 需要近距离、高分辨率 |
| 室内定位 | 激光 或 相机+IMU | 无 GPS |
| 避障 | 深度相机 / 3D 激光 | 需要距离与点云 |
| 室外长航时 | GPS + 气压计 | 不需要密集感知 |

**没有"最好的传感器"，只有"匹配任务的传感器"**——这也是第 4 章"场景—机型—指标"契约的另一面。

### 4.3 与后续章节的接口

| 后续章 | 用到本章什么 |
|---|---|
| 05 检测 | 图像话题、内参、QoS |
| 06 降落 | 下视相机、内参、像素→角度 |
| 07 SLAM | 激光、点云字段、`/clock` |
| 09 避障 | 深度图分块 |

---

## 你可能卡在这里

| 现象 | 最可能原因 | 先跑这条命令 |
|---|---|---|
| 话题列表里没有相机话题 | 机型没换对 | `ros2 topic list \| grep camera` |
| `ros2 topic hz` 无输出 | 话题名少了命名空间前缀 | `ros2 topic list \| grep image` |
| 节点收不到但 echo 能收到 | QoS 不匹配（RELIABLE vs BEST_EFFORT） | 见案例 1 |
| 图像时间戳跳变 | 节点没设 `use_sim_time` | `ros2 param get /<节点> use_sim_time` |
| 点云让算法崩 | 含 `inf` 或缺 `ring`/`time` | 见案例 2、3 |

---

## 任务卡

### 任务卡 1：换装并验证一台带传感器的机型

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 启动 `gz_x500_depth`，测出深度图与点云的实际频率，与实测表对照 |
| 2 通信骨架/前置 | 栈已启动；话题在 `/x500_depth_0/depth_camera/` 下 |
| 3 AI 提示 | **先自己列出要查的话题名**，再问 AI 核对：<br>"我用 `gz_x500_depth` 机型，命名空间应该是 `/x500_depth_0`。我自己推出了这两个话题名（贴出来），帮我看命名规则对不对。**不要给我命令。**" |
| 4 执行步骤 | ① `run_simulation.sh xtd2 gz_x500_depth` ② `ros2 topic list \| grep depth` ③ 对图像和点云分别 `ros2 topic hz` ④ 与上表对比<br>**验证 AI 的说法**：以 `ros2 topic list` 的真实输出为准，AI 可能编造话题名 |
| 5 验收标准 | □ 两个话题都测到频率 □ 数值与实测表接近（±20%）□ 能解释为什么深度图比点云快 |
| 6 原理 + 扩学 | 教**机型—传感器—话题的对应关系**。扩学：换成 `gz_x500_lidar_2d` 再看 `scan` |

### 任务卡 2：内参的实际用途

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 取到内参，用它把像素坐标换算成角度 |
| 2 通信骨架/前置 | `{ns}/camera/camera_info` 里的 `k` 数组：`[fx, 0, cx, 0, fy, cy, 0, 0, 1]` |
| 3 AI 提示 | 先自己写出公式，再让 AI 检查：<br>"相机内参 fx=fy=539.94，图像 1280×960。我写的换算公式是（贴公式）。请只指出公式对不对、单位对不对，**不要给我代码**。" |
| 4 执行步骤 | ① echo 出 `k` ② 记录 fx/fy/cx/cy ③ 自己推导"图像中心偏右 200 像素对应多少度" |
| 5 验收标准 | □ 能说出 cx/cy 的含义 □ 算出的角度与手算一致 □ 能解释内参错了会怎样 |
| 6 原理 + 扩学 | 教**内参是视觉测距的地基**。扩学：算图像四个角对应的视场角 |

### 任务卡 3：测出真实延迟并诊断积压

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 测出"图像从产生到被处理"的延迟，并判断是否在积压 |
| 2 通信骨架/前置 | `ros2 topic delay`、`ros2 topic hz`；订阅端设不同 `depth` |
| 3 AI 提示 | 先测数据，再问：<br>"输入 20Hz、输出 3Hz，`topic delay` 显示消息年龄从 0.1s 涨到 2s（贴数据）。请只判断：这是'处理慢'还是'网络慢'？依据是什么？**只判断。**" |
| 4 执行步骤 | ① 测输入/输出频率 ② 测 delay ③ 把 `depth` 从 10 改成 1 ④ 再测 delay ⑤ 画个结论 |
| 5 验收标准 | □ 三个数字都测到 □ 能说出 delay 增长的含义 □ 改 `depth` 后延迟下降 |
| 6 原理 + 扩学 | 教**延迟 vs 吞吐**。扩学：为什么"丢帧"反而让系统更实时？ |

### 任务卡 4：QoS 静默失败（本章的"刺"）

| 段 | 内容 |
|---|---|
| 1 要实现的功能 | 亲手制造并修复"echo 有数据、节点收不到" |
| 2 通信骨架/前置 | **无 AI 区：本卡禁止使用 AI**。写一个订阅图像的最小节点，先用默认 QoS |
| 3 AI 提示 | 本卡不使用 AI。卡住可查 [故障实验室](faq.md)、读 `sensor_msgs` 的 QoS 约定、对比 echo 与节点的行为差异 |
| 4 执行步骤 | ① 写节点订阅 `image_raw`，默认 QoS ② 跑起来，确认收不到且不报错 ③ 改成 `BEST_EFFORT` ④ 确认收到 |
| 5 验收标准 | □ 能复现"静默收不到" □ 能说出发布端 QoS 是什么 □ 修复后能收到图像 |
| 6 原理 + 扩学 | 教**QoS 兼容性**。扩学：查 `ros2 topic info -v` 看两端的 QoS 声明 |

## ✅ 检查清单

- [ ] 我能按任务选对机型，并推出它的话题命名空间
- [ ] 我能用 `ros2 topic hz` 测出传感器频率并与实测表对照
- [ ] 我能解释 `ros_gz_bridge` 在链路中的位置
- [ ] 我能说出内参 fx/fy 的物理含义
- [ ] 我能诊断并修复 QoS 不匹配导致的静默收不到
- [ ] 我知道点云里的 `inf` 和缺失字段会造成什么后果
- [ ] 我能关掉 AI，独立复现本章实验，并回答追问

> AI 可以帮我们解释 QoS、核对话题名，但**不替我们写实现**；任务卡 4 为无 AI 区。
> 规则见 [AI 使用指南](AI_GUIDE.md)。

## 分层练习

**基础**

1. `fx = 540`、物体偏离光心 270 像素，算出视线偏角。
   > 要点：`atan(270/540) = atan(0.5) ≈ 26.6°`。

2. 激光 `angle_min=-135°`、`angle_increment=0.5°`，第 270 个点对应哪个角度？
   > 要点：`-135 + 270×0.5 = 0°`（正前方）。

3. `height=1` 的点云叫什么？为什么不影响使用？
   > 要点：无序点云；三维坐标自带，只是没有行列结构。

**进阶**

4. 用 `camera_info` 的 `k` 反推"图像四个角对应的视场角"，并与"标称 FOV"对比。

5. 把深度图的 `0.1 < d < 20` 过滤条件改成 `0.5 < d < 10`，观察第 9 章避障行为变化。

6. 写一个脚本，同时打印三路传感器的 `header.stamp` 与 `/clock`，判断谁的时间戳不新鲜。

**挑战**

7. 设计一个"传感器健康检查"节点：频率低于阈值、或时间戳落后超过 0.5s 就报警。

8. 估算：如果要把 1280×960 图像以 20Hz 传到另一台机器，需要多大带宽？给出压缩方案。

---

## 自查 15 问

1. `sensor_msgs/Image` 的四个关键字段是什么？
2. `step` 与 `width×3` 一定相等吗？
3. 内参 `fx` 的单位是什么？
4. `cx/cy` 为什么可能不在正中？
5. 用内参怎么把像素偏移换成角度？
6. `LaserScan` 的 `ranges` 怎么对应角度？
7. 270° 视场的盲区在哪？
8. `PointCloud2` 的 `ring`/`time` 有什么用？
9. 为什么 Gazebo 点云进不了 Point-LIO？
10. 不设 `use_sim_time` 会出现什么现象？
11. 订阅端 `depth` 太大有什么问题？
12. "话题有数据"为什么还不能说明链路正常？
13. 换机型后为什么要更新命名空间？
14. 图像与点云的大致带宽是多少？
15. 什么任务该用什么传感器？

---


## 实验记录模板

| 项 | 我们的记录 |
|---|---|
| 机型 / 世界 | |
| 相机分辨率 / 编码 | |
| 相机实测频率 | |
| 内参 fx / fy / cx / cy | |
| IMU 实测频率 | |
| 静止时加速度模长 | |
| 激光视场 / 量程 / 频率 | |
| 点云点数 / `point_step` | |
| 是否出现 `inf` 点 | |
| QoS 是否匹配 | |
| 结论（一句话） | |

---

## 小结与下一步

我们已经有能力给飞机"装眼睛"：换机型、确认话题、验证频率、识别脏数据。

但有了传感器不等于会用它做任务。下一步是把"飞到某处"这件事从硬编码变成**可配置的任务文件**——这是第 4 章的内容。

[上一章](course/02-offboard.md) · [下一章：航点任务与场景画廊 →](course/04-waypoints.md)

---

## 附录 A：机型与话题速查

### 机型对照

| 机型 | 传感器 | 命名空间 |
|---|---|---|
| `gz_x500` | IMU | `/x500_0` |
| `gz_x500_mono_cam` | 前置相机 | `/x500_mono_cam_0` |
| `gz_x500_depth` | 深度相机 | `/x500_depth_0` |
| `gz_x500_mono_cam_down` | 下视相机（机架 4013） | `/x500_mono_cam_down_0` |
| `gz_x500_lidar_2d` | 2D 激光（机架 4012） | `/x500_lidar_2d_0` |
| `gz_x500_lidar_3d` | 16 线激光（机架 4014） | `/x500_lidar_3d_0` |

### 话题与频率

| 话题 | 类型 | 实测 |
|---|---|---|
| `{ns}/camera/image_raw` | Image | 23.6 Hz（负载高时约 20 Hz） |
| `{ns}/camera/camera_info` | CameraInfo | fx=fy=539.94 |
| `{ns}/imu` | Imu | 253 Hz |
| `{ns}/scan` | LaserScan | 30.4 Hz（270°/30m） |
| `{ns}/depth_camera/image_raw` | Image | 25.6 Hz |
| `{ns}/depth_camera/points` | PointCloud2 | 28.1 Hz |
| `{ns}/pose` | PoseArray | 世界系真值 |
| `/clock` | Clock | 仿真时钟 |

### 关键补丁

| 补丁 | 内容 |
|---|---|
| 0007 / 0008 | 自建机架 4012/4013/4014、传感器桥接扩展 |
| 0011 | `/clock` + 带协方差里程计桥接 |

---

## 附录 B：四类传感器消息字段速查

写节点时最常查的就是这些字段名。按"消息类型 → 关键字段"组织。

### `sensor_msgs/Image`

| 字段 | 类型 | 说明 |
|---|---|---|
| `header.stamp` | time | 采集时刻 |
| `header.frame_id` | string | 坐标系（如 `x500_mono_cam_0/link/camera_link`） |
| `height` / `width` | uint32 | 像素尺寸 |
| `encoding` | string | `rgb8` / `bgr8` / `mono8` / `32FC1` |
| `is_bigendian` | uint8 | 字节序（一般 0） |
| `step` | uint32 | **每行字节数**（可能含填充） |
| `data` | uint8[] | 裸字节 |

**最常用**：`msg.data` + `msg.height` + `msg.width` + `msg.encoding` + `msg.step`。

### `sensor_msgs/Imu`

| 字段 | 类型 | 说明 |
|---|---|---|
| `orientation` | Quaternion | 姿态四元数（顺序 x,y,z,w） |
| `orientation_covariance` | float64[9] | 姿态协方差（-1 表示无效） |
| `angular_velocity` | Vector3 | 角速度 rad/s |
| `angular_velocity_covariance` | float64[9] | 角速度协方差 |
| `linear_acceleration` | Vector3 | **含重力**的加速度 m/s² |
| `linear_acceleration_covariance` | float64[9] | 加速度协方差 |

**注意**：三个 `*_covariance` 是 3×3 矩阵展平成 9 个元素，**行优先**。

### `sensor_msgs/LaserScan`

| 字段 | 类型 | 说明 |
|---|---|---|
| `angle_min` / `angle_max` | float32 | 起止角（弧度） |
| `angle_increment` | float32 | 相邻束角度差 |
| `time_increment` | float32 | 相邻束时间差 |
| `scan_time` | float32 | 一帧扫描耗时 |
| `range_min` / `range_max` | float32 | 有效量程 |
| `ranges` | float32[] | 距离数组（无回波为 `inf`） |
| `intensities` | float32[] | 强度（可能为空） |

**最常用**：`ranges[i]` 对应角度 `angle_min + i*angle_increment`。

### `sensor_msgs/PointCloud2`

| 字段 | 类型 | 说明 |
|---|---|---|
| `height` / `width` | uint32 | `height=1` 即无序点云 |
| `fields` | PointField[] | 每个字段的名字/偏移/类型 |
| `is_bigendian` | bool | 字节序 |
| `point_step` | uint32 | **每点字节数** |
| `row_step` | uint32 | 每行字节数 |
| `data` | uint8[] | 裸字节 |
| `is_dense` | bool | 是否含无效点（`inf`/`nan`） |

**`fields` 长什么样**（课程的激光点云）：

```text
name=x         offset=0   datatype=FLOAT32  count=1
name=y         offset=4   datatype=FLOAT32  count=1
name=z         offset=8   datatype=FLOAT32  count=1
name=intensity offset=12  datatype=FLOAT32  count=1
name=ring      offset=16  datatype=UINT16   count=1
name=time      offset=20  datatype=FLOAT32  count=1
```

**`point_step = 24`**（22 字节内容 + 2 字节对齐）。

**解析点云的通用做法**（不依赖具体字段顺序）：

```python
import numpy as np
n = msg.width * msg.height
buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
# 按 fields 里的 offset 取 x/y/z
off = {f.name: f.offset for f in msg.fields}
xyz = np.stack([buf[:, off['x']:off['x']+4].view(np.float32).ravel(),
                buf[:, off['y']:off['y']+4].view(np.float32).ravel(),
                buf[:, off['z']:off['z']+4].view(np.float32).ravel()], axis=1)
```

**为什么不要硬编码 offset**：不同驱动、不同点类型（`PointXYZ` vs `PointXYZIRT`）的偏移不同。**读 `fields` 才是稳妥做法。**

### `nav_msgs/Odometry`（对比用）

| 字段 | 说明 |
|---|---|
| `pose.pose` | 位置 + 姿态 |
| `pose.covariance` | 6×6 协方差（36 个元素） |
| `twist.twist` | 线速度 + 角速度 |

**`pose.covariance` 是关键**：第 7 章说"带协方差的里程计桥接"就是指这个字段必须有有效值。

---

---

## 附录 C：一个可直接用的传感器自检脚本

把本章的检查固化成脚本，比手动一条条敲省事。存成 `check_sensors.sh`。

```bash
#!/usr/bin/env bash
# 传感器自检：频率 / 内容 / 时间戳
set -u
NS="${1:-/x500_mono_cam_0}"

echo "== 命名空间: $NS"

echo "-- 1. 话题是否存在"
for t in camera/image_raw camera/camera_info imu pose; do
  if ros2 topic list | grep -q "^${NS}/${t}$"; then
    echo "   [OK]   ${t}"
  else
    echo "   [MISS] ${t}"
  fi
done

echo "-- 2. 频率（取 5 秒平均）"
for t in camera/image_raw imu; do
  f=$(timeout 6 ros2 topic hz "${NS}/${t}" 2>/dev/null | grep -m1 average | awk '{print $3}')
  echo "   ${t}: ${f:-无数据} Hz"
done

echo "-- 3. 图像编码与尺寸"
ros2 topic echo "${NS}/camera/image_raw" --once --field encoding 2>/dev/null
ros2 topic echo "${NS}/camera/image_raw" --once --field width 2>/dev/null
ros2 topic echo "${NS}/camera/image_raw" --once --field step 2>/dev/null

echo "-- 4. 内参"
ros2 topic echo "${NS}/camera/camera_info" --once --field k 2>/dev/null

echo "-- 5. 静止时的加速度模长（应约 9.8–10.5）"
ros2 topic echo "${NS}/imu" --once --field linear_acceleration 2>/dev/null

echo "-- 6. 时间戳与 /clock 是否同步"
ros2 topic hz /clock 2>/dev/null | grep -m1 average
```

### 用法

```bash
bash check_sensors.sh /x500_mono_cam_0
bash check_sensors.sh /x500_depth_0        # 换机型就换命名空间
```

### 六项检查对应本章哪节

| 检查 | 对应 | 不过说明什么 |
|---|---|---|
| 1 话题存在 | 2.1 | 机型不对或桥接没起 |
| 2 频率 | 2.3 | 桥接卡了 / 世界太重 |
| 3 编码与 `step` | 2.9 | 编码错颜色反；`step` 有填充会斜切 |
| 4 内参 | 2.5 | 内参文件没加载 |
| 5 加速度模长 | 2.13 | IMU 没数据或坐标系异常 |
| 6 `/clock` | 2.8 | `use_sim_time` 会失效 |

### 两个注意点

**第一，`ros2 topic hz` 会一直跑**，所以用 `timeout 6` 限定。

**第二，`grep -m1 average` 只取第一次统计**——`topic hz` 前几秒数据不稳，正常。

### 脚本化检查的价值

| 手动检查 | 脚本检查 |
|---|---|
| 每次都要回忆命令 | 一条命令 |
| 容易漏项 | 六项固定 |
| 结果在脑子里 | 输出可存档 |

**建议**：每次换机型或改动桥接后跑一次，把输出存进 `logs/`。**出问题时能对比"上次好的时候是什么样"。**

---
