# 平台测试计划与结果

> **在 WSL / 另一台机器上复现？先看 [WSL 测试对接文档](WSL_TEST_HANDOFF.md)**
>
> 目标：按产品验收方式，把「点每个按钮、看每个状态、反复重启」跑一遍，问题记录在案。
> 执行方式：`tools/platform_smoke.py` 可重复执行，部分用例需要真飞。

## 一、测试环境

| 项 | 值 |
|---|---|
| 主机 | Ubuntu 22.04，无 sudo |
| 仿真 | Gazebo Harmonic 8.15.0（静默模式跑在 Xvfb :99） |
| 飞控 | PX4 v1.15.4 SITL |
| 平台 | `platform/app.py`（aiohttp），默认端口 8092（8090/8091 被占用） |
| 执行脚本 | `tools/platform_smoke.py` |

## 二、用例与结果

执行命令：

```bash
python3 tools/platform_smoke.py --base http://127.0.0.1:8092
```

最近一次结果：**47/47 通过**（飞行用例全部通过）。

| # | 用例 | 预期 | 结果 |
|---|---|---|---|
| 1.1 | `GET /api/state` | 200 且含 telemetry/tiers/worlds/models/sim/stream/job | ✅ |
| 1.2 | 场景目录 | 14 个，且每个都有功能简述 desc | ✅ |
| 1.3 | 世界/机型列表 | 非空（11 世界 / 14 机型） | ✅ |
| 2.1 | 自检接口 | ≥10 项，全部通过（未起仿真时允许遥测项失败） | ✅ |
| 3.1 | 启动仿真 | 返回 ok，进程存活 | ✅ |
| 3.2 | 界面显示执行命令 | `sim.cmd` 非空 | ✅ |
| 3.3 | 静默模式 | `display=:99` | ✅ |
| 3.4 | 遥测更新 | 持续有数据（>5Hz；负载高时 sgc RTF 会降） | ✅ |
| 4.1 | 相机预设 ×4 | front/side/top/reset 均成功 | ✅ |
| 4.2 | 相机拖拽 | dyaw/dpitch 成功 | ✅ |
| 4.3 | 相机缩放 | 成功 | ✅ |
| 4.4 | 相机状态可读 | yaw/pitch/dist 齐全 | ✅ |
| 5.1 | Gazebo 窗口流 | 6 秒内 ≥3 帧 | ✅（实测 ~9fps，66KB/帧） |
| 6.1 | 起飞前状态 | 未解锁 | ✅ |
| 6.2 | takeoff 指令投递 | ok | ✅ |
| 6.3 | 起飞爬升 | z > 1.2 m | ✅ 实测 1.25 m |
| 6.4 | 解锁 | armed=2 | ✅ |
| 6.5 | 前进位移 | 位移达到 0.5 m | ✅ 实测 0.51 m（模拟按键，等它到达） |
| 6.6 | 指令超时悬停 | 无指令后自行停住 | ✅ 0.47 → 0.39 m/s（3 s） |
| 6.7 | 降落 | 回地面 | ✅ |
| 7.1 | 任务启动 | ok | ✅ |
| 7.2 | 任务运行中 | alive，且显示命令 | ✅ |
| 7.3 | 任务停止 | 停止且不影响其它进程 | ✅ |
| 8.1 | 非法世界名 | 被拒 | ✅ |
| 8.2 | 运行时重复启动 | 被拒 | ✅ |
| 8.3 | 缺 cmd 字段 | 400 | ✅ |
| 8.4 | 未知相机动作 | 不崩（200） | ✅ |
| 9.1 | 停止仿真 | ok 且进程消失 | ✅ |
| 9.2 | 停止后遥测 | 数据过期/消失 | ✅ |

## 三、重启稳定性（手工执行）

| 场景 | 预期 | 结果 |
|---|---|---|
| 平台重启后仿真仍在跑 | 自动"认领"，显示运行中/世界/display/cmd | ✅ |
| 连续重启 3 次 | 每次都能起、端口自动避让、无残留 | ✅ |
| 端口被占 | 自动换端口并打印实际地址 | ✅ |
| 仿真运行中重启平台 | 认领后推流/遥测恢复 | ✅（曾因 display 未重读而黑屏，已修） |

## 四、本轮测试发现并修复的问题

| 问题 | 现象 | 根因 | 修复 |
|---|---|---|---|
| **遥控节点遗留** | 多个遥控节点同时发指令，飞机不动 | 每次重启仿真遗留旧进程（最多 33 个） | 启动/停止/平台启动三处清理，按 `DRONE_PLATFORM=1` 标记识别 |
| **Xvfb 残留锁** | 点"启动仿真"报 Xvfb 启动失败 | `/tmp/.X99-lock` 残留 | 启动前清理 socket+锁文件，错误落 `logs/platform/xvfb.log` |
| **切显示器后黑屏** | 静默模式推流 0 帧 | 窗口 id 缓存没按 DISPLAY 区分 | 缓存按 display，跨 :99/:0 探测 + 失败负缓存 |
| **相机预设静默失败** | 返回 ok=False，视角不动 | 焦点是负数，argparse 当成选项 | 改用 `--opt=value` |
| **前进方向错误** | 起飞变成贴地 | 速度设定点 z 轴 NED 向下为正，代码取正 | 改为负值（已随控制方式调整） |
| **3D 模型全黑** | 看不到飞机 | 换 Lambert 材质后没加灯 | 补环境光+主光+补光 |
| **3D 视距太远** | 机体只有几个像素 | 默认 14 m 对 0.2 m 机体 | 2.6 m，机体放大 1.8×，浅色背景 |
| **画布不自适应** | 3D 卡片下方留黑 | 只在 init 时设定尺寸 | ResizeObserver |

## 五、手动控制为什么曾经失败（已修复）

### 5.1 三个叠加的根因

| # | 根因 | 证据 | 修复 |
|---|---|---|---|
| 1 | **双写入者**：XTDrone2 通信节点与 web_teleop 同时以 20 Hz 写 `/fmu/in/trajectory_setpoint` | `ros2 topic info` 显示 Publisher count = 2；`OFFBOARD_STATE != DISABLED` 时通信节点才发 | **launch 层分流**：平台模式（`DRONE_PLATFORM_MODE=1`）不启动通信节点 |
| 2 | **残留 PX4 抢占同名话题** | 真实 x=4.08 m 时平台显示 0.03 m；`ros2 node list` 出现两个 `/drone_platform_bridge` | 启动前/停止后清理带 `DRONE_PLATFORM=1` 标记的 px4/gz/agent |
| 3 | **设定点按墙钟积分** | RTF≈0.25 时设定点跑到飞机前面 4 倍，松手后还在追 | 改为**位置保持 + 速度前馈**（目标 = 当前位置 + 速度×0.6 s），与 RTF 无关 |

### 5.2 关键设计：launch 层分流

```python
# xtd2_vehicle_spawn_launch.py
platform_mode_arg = DeclareLaunchArgument(
    'platform_mode', default_value=os.environ.get('DRONE_PLATFORM_MODE', 'false'))
...
xtd2_launch = Node(package='xtd2_communication', executable='multirotor_communication',
                   condition=UnlessCondition(LaunchConfiguration('platform_mode')), ...)
```

- **命令行默认行为不变**（`platform_mode=false`，通信节点照常启动，键盘遥控照样能用）
- 平台启动仿真时带 `DRONE_PLATFORM_MODE=1` → 通信节点不启动 → 只有一个写入者
- 平台另有**防御性自检**：`/api/cmd` 在执行前统计设定点发布者数量，>1 直接返回 409 并说明原因

### 5.3 最终实测（同一台机器，RTF≈0.25）

| 用例 | 结果 |
|---|---|
| 起飞到 1.2 m | ✅ 1.25 m（48 s，含解锁与 RTF 折算）|
| 前进（模拟按键 0.8 m/s）| ✅ 位移 0.51 m |
| 松开后悬停 | ✅ 0.47 → 0.39 m/s（3 s 内停住）|
| 降落 | ✅ 回到 0.39 m 以下 |

## 五点五、新增：按"用户可见"断言的测试（补缺口）

之前 47 条里 62% 只断言"HTTP 200 / ok / 字段存在"，像素与 DOM class 断言为 0，
所以"画面里没有飞机""按钮没变蓝"这类问题全部被判成 PASS。补齐两套：

### `tools/visual_check.py`（画面级，10 条）

| 用例 | 断言 |
|---|---|
| V1 画面有帧/可解码 | 帧 >5 KB、能解码、灰度 std > 12（非纯色/非黑屏）|
| V2 未冻结 | 服务端生产帧率 ≥3 **或** 帧间变化像素 >50（双证据，避免静止场景误判）|
| V3 焦点对准机体 | 相机 focus 与机体水平距离 < 1.0 m |
| V4 机体在画面内 | 按相机参数把机体投影成像素，要求落在 5%–95% 范围内 |
| V5 不穿地 | `-0.15 ≤ z ≤ 3.0`（双边，避免"z=-0.31 也算降落成功"）|
| V6 预设回读 | side 预设后 `|yaw-90|<3°` 且 `|dist-7|<0.6` |
| V7 follow 状态机 | 能开启；手动 orbit 后必须变 false（状态不说谎）|

实测：**10/10 通过**，机体投影 (0.52, 0.49)、深度 6.8 m。

### `tools/ui_click_test.py`（浏览器级，扩到 14 条）

新增降落按钮的**视觉断言**（这是用户报"点了不变蓝"的直接覆盖）：

| 断言 | 结果 |
|---|---|
| `#btn-land` 有 `active` 类（1.2 s 内采样 12 次） | 12/12 |
| 计算样式背景色 = `rgb(58,160,255)`（主题蓝） | 12/12 |
| 文案含"降落中" | 「降落中… 1s」|
| 按钮 `disabled === true` | True |

实测：**14/14 通过**。

> 部署体积与"一键部署"选项见 [DEPLOY_SLIM.md](DEPLOY_SLIM.md)。
> 用 `--profile platform` 安装时，SLAM/VIO/E7 用例不可用（`--no-job` 跳过）。

## 六、如何复跑

```bash
# 全量（含真飞用例，最后会停掉仿真）
python3 tools/platform_smoke.py --base http://127.0.0.1:8092

# 画面级（用户在画面上能看到什么）
python3 tools/visual_check.py --base http://127.0.0.1:8091

# 浏览器级（真的点按钮，读 DOM/计算样式）
python3 tools/ui_click_test.py --url http://127.0.0.1:8091/

# 只跑不飞的用例
python3 tools/platform_smoke.py --no-flight --no-job

# 保留仿真继续用
python3 tools/platform_smoke.py --keep-running
```
