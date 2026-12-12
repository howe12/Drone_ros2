# 排障与扩展案例

> 从第 1 章 §3 移出：遇到再查，不作为正文阅读。

## 参数变体：改高度与画圆

**背景**：想飞 8m 并画 10 秒圆，确认参数化接口够用。

```bash
ros2 run drone_sim offboard_demo --ros-args \
  -p px4_ns:=/x500_0 -p takeoff_altitude:=8.0 \
  -p circle_radius:=5.0 -p circle_speed:=0.5 -p circle_duration:=10.0
```

`offboard_demo` 可调参数：

| 参数 | 默认值 | 含义 |
|---|---|---|
| `takeoff_altitude` | 5.0 | 起飞高度（m） |
| `circle_radius` | 3.0 | 画圆半径（m） |
| `circle_speed` | 0.3 | 画圆角速度（rad/s） |
| `circle_duration` | 25.0 | 画圆时长（s，0 跳过） |
| `px4_ns` | `''` | 命名空间（话题前缀）；单机留空由 launch 自动给话题改名，多机显式写 `/x500_0` |
| `target_system` | 1 | 目标飞机编号（MAV_SYS_ID）；多机时命令必须发给对应编号，第 N 架的编号是 N+1 |

**要点**：`circle_speed` 是**角速度**——每秒转多少弧度。0.3 rad/s ≈ 17°/s，转一整圈（2π≈6.28 弧度）约 21 秒，所以画圆耗时 ≈ `2π / circle_speed`。扩学里"观察遥测 x/y"的**遥测**，指飞机实时回传的数据（这里就是 `vehicle_local_position` 话题）。参数写进命令而非源码，后面的航点任务、行为树任务沿用此思路。


## 多机命名空间推导（为第 12 章预热）

机型名去掉 `gz_` 加实例号：

```text
gz_x500            → /x500_0
gz_x500_mono_cam   → /x500_mono_cam_0
gz_x500_lidar_3d   → /x500_lidar_3d_0
```

第 N 架实例号是 N，第二架 `/x500_1` 的 `target_system` 必须为 2。本章先用单机熟悉 `/x500_0`；第 12 章命名空间写错会直接导致"2 号机不解锁"。


## 桥接报 `failed to load transport plugin`

**现象**：仿真起来了，但 ROS2 侧一条 `/fmu/` 话题都没有；桥接节点日志含糊地报插件加载失败。

**原因**：`ros_gz` 版本与 Gazebo 版本不匹配（2.6 节）——多半是装了 apt 的 Fortress 版。

**诊断**：

```bash
gz sim --versions                        # 确认是 8.x
ros2 pkg prefix ros_gz_bridge            # 看是 apt 包还是工作空间
```

如果 `ros2 pkg prefix` 指向 `/opt/ros/humble`，说明用的是 apt 版本。

**修复**：卸载 apt 版 `ros-humble-ros-gz*`，用 `GZ_VERSION=harmonic` 源码编译。


## `gz sim` 起不来，报与显示相关

**现象**：命令行启动，Gazebo 窗口不出现；日志提到 `DISPLAY`、`X11` 或 `EGL`。

**原因**：无图形环境下启动 GUI，或 `DISPLAY` 未设置。

**诊断与处理**：

```bash
echo $DISPLAY          # 应为 :0 之类
gz sim -s -r world.sdf # 只跑服务端（无界面），用于无头验证
```

**为什么值得提**：本仓库的判分脚本需要 GUI（`DISPLAY=:0`），但**服务端能跑不代表 GUI 能跑**——这两个问题要分开排查。

