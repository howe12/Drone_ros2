# Drone_ros2 平台（Web 应用）

把仿真画面、实时遥测、任务梯度、环境/模型清单放进**一个网页**。
面向"打开就能用"的场景：课程演示、多场景对比、远程看实验进度。

## 启动

```bash
# 必须 source ROS（遥测与指令都走 ROS2）
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

DISPLAY=:0 python3 platform/app.py --port 8091
# 浏览器打开 http://127.0.0.1:8091/
```

> `DISPLAY` 必须传：平台会把仿真作为子进程拉起，没有 DISPLAY 时 Gazebo 只能无头运行
> （无头模式见下文，画面改走机载相机）。

## 页面有哪几块

| 区域 | 内容 | 数据来源 |
|---|---|---|
| 仿真画面 | Gazebo 窗口的 MJPEG 推流 / 机载相机 | X11 抓窗（`ffmpeg x11grab`）或 ROS 图像话题 |
| 三维数据视图 | Three.js 渲染的机体位姿、轨迹、目标点 | PX4 `/fmu/out/vehicle_local_position` |
| 任务梯度 | 按 L0–L6 分组的 14 个场景，点击即跑判定 | `catalog/scenarios.yaml` |
| 实时参数 | 解锁状态、飞行模式、高度、速度、姿态、EKF 有效性 | PX4 遥测 |
| 环境与模型 | 可用世界（点名字复制启动命令）、本地模型数、Fuel 缓存 | 文件系统扫描 |

## HTTP / WebSocket 接口

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/` | 页面 |
| GET | `/api/state` | 状态快照（遥测 + 任务 + 流统计 + 世界/模型） |
| WS | `/ws` | 5 Hz 推送遥测/任务/流统计 |
| GET | `/stream/gz` | Gazebo 窗口 MJPEG |
| GET | `/stream/cam?topic=...` | ROS 图像话题 MJPEG |
| POST | `/api/sim/start` | `{world, model, headless, teleop}` 启动仿真（可无头） |
| POST | `/api/sim/stop` | 停止仿真并清理 |
| POST | `/api/job` | `{scenario}` 跑一次判定 |
| POST | `/api/job/stop` | 停止判定 |
| POST | `/api/cmd` | `{ns, cmd:{...}}` 网页遥控指令 |

遥控指令经 `<ns>/web_teleop/cmd` 交给 `drone_sim/web_teleop` 节点：
`takeoff` / `vel` / `stop` / `land` / `disarm`，带限速与 **1.5 s 指令超时自动悬停**。

## 无头模式（服务器/无桌面）

```bash
curl -X POST localhost:8091/api/sim/start \
     -H 'Content-Type: application/json' \
     -d '{"world":"indoor_hall","model":"gz_x500_mono_cam","headless":true}'
```

无头依赖补丁 `0021`（`gz sim -s`，只跑物理与传感器）。此时：
- Gazebo 不弹窗 → `/stream/gz` 无画面，请把画面切到「机载相机」
- 控制只能走网页（`web_teleop` 会随仿真自动启动）

## 视频管线（实测数据与设计取舍）

当前：`X11 抓窗 → ffmpeg(scale=960, mjpeg q6) → 单槽广播 → MJPEG`

| 配置 | 单帧 | 带宽 | 帧率 |
|---|---|---|---|
| 1200×1000 q6（原始）| 107 KB | 1052 KB/s | 9.8 fps |
| **960×800 q6（当前）** | 72 KB | 706 KB/s | 9.8 fps |
| 640×533 q5 | 41 KB | 410 KB/s | 10 fps |

设计要点（借鉴自另一套视频管线的经验）：
1. **单槽（mailbox）而非队列**：预览只关心最新一帧，排队会让延迟越堆越大；
   慢客户端自动丢帧，不拖累别人。
2. **单生产者**：一个 ffmpeg 服务所有客户端（早期每请求一个 ffmpeg，被卡住的客户端会挡住全部）。
3. **异步子进程**：早期用同步 `subprocess.run` 查窗口，会把整个事件循环堵死（所有 HTTP 请求挂起）。
4. 帧率上限在**上游**：x11grab 与 gz 渲染本身，不是编码。要更高帧率应换 H.264（有帧间压缩）。

## 已知限制

- MJPEG **没有帧间压缩**，单帧大小恒定；想显著降带宽需要 H.264 + MSE/WebRTC（未实现）。
- 页面与仿真必须在同一台机器（本地 `127.0.0.1`）；远程访问需自己加反代与鉴权。
- 三维视图只画位姿/轨迹，不渲染世界几何（世界由 Gazebo 渲染）。
