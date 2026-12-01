# Drone_ros2 平台（Web 应用）

把仿真画面、实时遥测、任务梯度、环境/模型清单放进**一个网页**。
面向"打开就能用"的场景：课程演示、多场景对比、远程看实验进度。

## 双击启动（桌面图标）

装一次快捷方式，之后**双击图标**即可：没运行就启动并自动打开浏览器，已在运行就关闭。

```bash
bash scripts/install_desktop_shortcut.sh            # 安装（桌面 + 应用菜单）
bash scripts/install_desktop_shortcut.sh --remove   # 卸载
```

- **推荐：应用菜单启动**（按 Super 键 → 搜索 `Drone` → 回车）。这条路径不受文件管理器信任策略影响，最稳。
  可以右键图标 → **添加到收藏夹**，以后在侧边栏一键打开。
- 桌面图标：`~/Desktop/drone_ros2_platform.desktop`
- 应用菜单文件：`~/.local/share/applications/drone_ros2_platform.desktop`
- 双击后不弹终端，结果用桌面通知显示，成功会自动开浏览器

> **桌面图标被"用文本编辑器打开"怎么办**：GNOME 对桌面启动器有信任校验。
> 右键文件 → **允许启动 / Allow Launching**（只需一次），之后双击就正常了。
> 如果仍然不行，直接用应用菜单启动——效果完全一样。

## 启动（命令行一条命令）

```bash
bash scripts/start_platform.sh            # 自动选空闲端口并打开浏览器
bash scripts/start_platform.sh 8123       # 指定端口
NO_BROWSER=1 bash scripts/start_platform.sh   # 不自动开浏览器
```

脚本会做：source ROS → 检查 aiohttp → 端口被占就往后找 → 起服务 → 等到 `/api/state`
可访问 → 打印地址。成功输出类似：

```
✓ 平台已就绪: http://127.0.0.1:8091/   (pid 1716017)
```

也可以手动起（等价）：

```bash
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
DISPLAY=:0 python3 platform/app.py --port 8091
```

> `DISPLAY` 必须传（脚本默认 `:0`）：平台会把仿真作为子进程拉起，没有 DISPLAY 时
> Gazebo 只能无头运行（画面改走机载相机）。

## 关闭

三种方式，按从简到彻底：

| 方式 | 命令/操作 | 停什么 |
|---|---|---|
| 只停仿真 | 界面右上角「**停止仿真**」 | 仿真 + 遥控节点（平台继续跑） |
| **关闭平台**（推荐）| `bash scripts/stop_platform.sh` | 先经 API 停仿真 → 再停平台进程 → 清 Xvfb/遗留节点 |
| 彻底清理 | `bash scripts/stop_platform.sh --all` | 追加 `clean_sim.sh` 全局清理（**会停掉命令行起的仿真**） |

脚本会做残留检查，输出类似：

```
== 检查残留:
   平台进程: 0   Xvfb:99: 0
   gz 进程: 0     px4 进程: 0
✓ 平台与仿真都已关闭
```

> 默认**不执行**全局清理，所以不会影响你在命令行启动的仿真。

## 打开之后怎么用

1. **启动仿真**：左上角下拉选世界（默认 `indoor_hall`）→ 点「启动世界」。
   等 60–90 s，画面区出现 Gazebo 画面，右上角频率变成 ~95 Hz。
2. **跑一个任务**：下方「任务梯度」按 L0–L6 分组，点任意卡片 → 确认 → 平台会起仿真并判定，
   右侧显示实时日志，结束后给出指标。
3. **看遥测**：右下角高度/速度/姿态/EKF；三维视图里是机体位姿与轨迹。
4. **停止**：右上角「停」（停仿真）或「停止任务」（停判定）。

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

## 与命令行互不干扰（重要设计）

平台**不改变**任何命令行用法，两者可以共存：

| 原则 | 实现 |
|---|---|
| 不执行全局清理 | 平台**从不**调用 `scripts/clean_sim.sh`（那是全局 pkill，会杀掉别人起的仿真）|
| 只杀自己的进程组 | 所有子进程用 `start_new_session=True` 启动并登记 PID，停止时只 `killpg` 自己的 |
| 启动前先检测 | 扫 `/proc/*/cmdline`，若发现**非本平台**启动的仿真（靠 `DRONE_PLATFORM=1` 标记区分），直接拒绝启动并说明原因，而不是去清理它 |
| 独立日志 | `logs/platform/`，不与 `logs/grade/` 混 |

实测：先命令行 `run_simulation.sh` 起一个仿真 → 平台 `/api/sim/start` 返回
"检测到 1 个非本平台启动的仿真进程…"，且平台点"停止"后该仿真**仍然存活**。

## 静默运行（Gazebo 不弹窗）

勾选「静默运行」后，平台在 **Xvfb 虚拟屏 :99** 上启动 Gazebo GUI：

- 桌面上**不会**出现 Gazebo 窗口
- GUI 与 `/gui/*` 服务仍然存在 → **视角控制、抓帧照常工作**
- 实测：仿真实时因子 **1.00**，推流 **8.8 fps / 78 KB/帧**（软件渲染，与桌面模式 9.8 fps 接近）

> 纯无头（`gz sim -s`，补丁 0021）也可用，但没有 GUI 就没有 `/gui/*` 服务，
> 也就**不能控制视角**；画面只能走机载相机。

## 视角控制

画面区直接操作：

| 操作 | 效果 |
|---|---|
| 在画面上拖拽 | 绕焦点旋转（左右=方位角，上下=俯仰角） |
| 滚轮 | 拉近/拉远 |
| 跟随 / 前视 / 侧视 / 俯视 / 复位 | 预设视角（预设会把焦点移到机体当前位置） |

实现：`tools/gz_camera.py` 计算位姿 → `gz service /gui/move_to/pose`
（**请求类型是 `gz.msgs.GUICamera`，不是 `gz.msgs.Pose`**，传错会直接超时）。

## 手动控制

| 操作 | 指令 |
|---|---|
| 起飞（可设高度）| `{"cmd":"takeoff","alt":2.0}` |
| 前后左右 | WASD 或按住方向键（机头方向前进）|
| 升降 | R / F |
| 停止 | 空格 |
| 降落 | 按钮 |

- 走 `<ns>/web_teleop/cmd` → `drone_sim/web_teleop` → PX4 Offboard 速度设定点
- 限速：水平 1.0 m/s、垂直 0.6 m/s
- **1.5 s 无指令自动悬停**（网页断开不会一直飞）

## 组件自检

右上角「自检」逐项检查：ROS 桥接、PX4 遥测、Gazebo、补丁 0021、`web_teleop`、
Three.js 资源、世界/模型/Fuel 缓存、Xvfb、DISPLAY、磁盘、与命令行隔离状态。
每一项失败都给出处置建议。

## 3D 视图风格

- **浅色背景**（`#f2f5f8`）+ 浅灰网格：深色机体在浅底上对比度高，民航/教学演示也更清楚
- 机体是程序化 X 型四旋翼（机身/机臂/电机/双叶桨/起落架/云台/LED），真实尺寸 0.5 m，视觉放大 1.8×
- 默认视距 2.6 m、跟随机体；滚轮 0.8–60 m 缩放；坐标轴缩到 0.8 m 不抢镜
- 画布用 ResizeObserver 跟随容器尺寸（卡片变高不会留黑边）

## 运行日志与状态（排查用）

「仿真控制」下方有一块**运行日志**，显示三样东西：

1. **实际执行的命令**，例如
   `$ DRONE_HEADLESS=0 DISPLAY=:99 bash scripts/run_simulation.sh xtd2 gz_x500_mono_cam indoor_hall`
2. **当前阶段**：未启动 / 启动中（等 PX4 与桥接）/ 运行中 / 已退出（退出码 N）
3. **子进程输出尾部**（12 行），启动失败时这就是第一手线索

对应的接口字段：`GET /api/state` 里 `sim.cmd`、`sim.phase`、`sim.exit_code`、`sim.log_tail`。

### 排查过的两类"启动不起来"

| 现象 | 根因 | 现在怎么暴露 |
|---|---|---|
| 点启动后什么都没发生 | **`/tmp/.X99-lock` 残留**，Xvfb 认为显示已被占用，立刻退出 | 报错信息带出 Xvfb 的输出；日志落 `logs/platform/xvfb.log` |
| 启动了但马上"已清理全部仿真进程" | 静默模式下 Xvfb 未真正运行（只检查了 socket 文件，没检查进程）| 改为 `pgrep Xvfb :99` 判活 + 清理残留 socket/锁 |

> 这两条都是"子进程默默退出、上层毫无提示"的典型，所以日志面板比任何猜测都有用。

## 画面与 3D 视图的取舍（2026-11 调整）

| 项目 | 处理 |
|---|---|
| Gazebo 窗口里的 Entity Tree 面板 | **移除**（占窗口约 1/3 且网页用不到），3D 视图直接铺满整个窗口 |
| 启动后的镜头 | **自动锁定机体**（等遥测出现位置后自动 `front` 取景，焦点在飞机上）|
| 预设视距 | 按室内标定：前视/侧视 **5 m**、俯视 10 m、复位 6 m（原来 9–14 m 机体太小）|
| 拖拽灵敏度 | 水平 0.55°/px、垂直 0.40°/px；每 60 ms 批量下发，减少 gz service 往返延迟 |
| 3D 视图的机体 | 程序化 X 型四旋翼（机身/机臂/电机/双叶桨/起落架/云台/LED），真实尺寸 0.5 m，视觉放大 1.8 倍；解锁后桨叶加速旋转 |

> 3D 视图只画**数据**（位姿/轨迹），世界外观始终以 Gazebo 渲染为准。

## 平台模式：launch 层分流（关键）

平台启动仿真时会带 `DRONE_PLATFORM_MODE=1`，launch 层据此**不启动 XTDrone2 的通信节点**：

| | 命令行默认 | 平台模式 |
|---|---|---|
| XTDrone2 通信节点 | 启动（键盘遥控等示例依赖） | **不启动** |
| `trajectory_setpoint` 写入者 | 通信节点 + 你自己的节点 | **只有 web_teleop** |
| 网页遥控 | 不可用 | 可用（直连 PX4 位置设定点）|

原因：通信节点在 `OFFBOARD_STATE != DISABLED` 时会以 20 Hz 发布它缓存的指令，
与平台遥控节点形成两个写入者，PX4 收到矛盾设定点后表现为"解锁了但飞机不动"。

平台另有两道防线：
1. `/api/cmd` 执行前统计设定点发布者，**>1 直接拒绝**（HTTP 409）并说明原因
2. 启动前/停止后清理带 `DRONE_PLATFORM=1` 的遗留 PX4/gz 进程（否则新旧同名飞机会同时发数据）
