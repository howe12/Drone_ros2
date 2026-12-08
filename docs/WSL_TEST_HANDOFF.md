# WSL 测试对接文档（给测试 Agent）

> 本文是**交接契约**：告诉你在 Windows WSL 上怎么把这个项目跑起来、按什么标准判定通过/失败、
> 出问题怎么上报。请严格按本文执行，不要自行"优化"判定标准。

- 仓库：`https://gitee.com/huo-haijie/Drone_ros2`（主）/ `https://github.com/howe12/Drone_ros2`（镜像）
- 当前基线：`main` @ `2a61c20`
- 参考文档：`docs/PLATFORM_APP.md`（平台功能）、`docs/PLATFORM_TEST_PLAN.md`（测试计划）

---

## 一、角色与边界

| 角色 | 负责 |
|---|---|
| **开发方（我方）** | 代码、测试脚本、判定标准、修复缺陷 |
| **测试方（你）** | 在 WSL 上从零复现、执行测试套件、上报**带证据**的结果与差异 |

**硬性要求**：

1. **不要修改** `tools/` 下的测试脚本和 `catalog/scenarios.yaml` 的阈值——那是判定标准。发现标准不合理，写成建议上报。
2. **不要伪造结果**。跑不通就写"跑不通 + 报错原文"，不要写"应该可以"。
3. 每个失败项必须带：命令、退出码、日志片段、必要的截图/接口返回。
4. 改动只能发生在 `docs/` 或新建的 `logs/wsl-test-*.md`；代码问题一律上报，不自行修。

---

## 二、目标环境

| 项 | 要求 |
|---|---|
| Windows | 10 (21H2+) 或 11；**强烈建议 Windows 11**（自带 WSLg，GUI 开箱可用）|
| WSL | WSL2（**不要用 WSL1**，WSL1 没有完整内核特性，PX4/Gazebo 跑不起来）|
| 发行版 | Ubuntu 22.04 LTS |
| 内存 | **≥ 8 GB**（`C:\Users\<你>\.wslconfig` 里设 `memory=8GB`，默认可能只有一半）|
| 磁盘 | ≥ 40 GB 可用（PX4 + Gazebo + 构建产物约 15–20 GB）|
| 网络 | 能访问 GitHub / Gitee（克隆 PX4 与 XTDrone2 需要）|

**关键：仓库必须放在 WSL 自己的文件系统里**（如 `~/Drone_ros2`），**不要放 `/mnt/c/...`**。
`/mnt/c` 的 I/O 性能差 5–10 倍，colcon 构建会慢到不可接受，且文件权限/换行符容易出问题。

---

## 三、一次性环境搭建

### 3.1 基础依赖

```bash
# 在 WSL 里执行
sudo apt update
sudo apt install -y build-essential cmake git python3-pip python3-dev \
    libeigen3-dev libxml2-dev libyaml-cpp-dev libspdlog-dev libfmt-dev \
    xvfb ffmpeg curl lsb-release gnupg
```

### 3.2 ROS2 Humble

```bash
# 官方源
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
     -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
     | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools
```

### 3.3 Gazebo Harmonic

仓库自带脚本：

```bash
bash scripts/install_gz_harmonic.sh
gz sim --version     # 期望 8.x
```

> **在 Windows 上从零布置？** 见 [WINDOWS_DEPLOY.md](WINDOWS_DEPLOY.md)（WSL2 安装、.wslconfig、Docker 路径、局域网访问）。
>
> **嫌下载太多？** 有三条瘦身路径（实测 slim 包仅 **429 MB**，全量 4.1 GB）：
> 分档安装 `--profile platform` / 预构建包 `pack_release.sh` / Docker 镜像。
> 详见 [DEPLOY_SLIM.md](DEPLOY_SLIM.md)。Docker 方案可跳过本文第三、四章的大部分步骤。

### 3.4 克隆与构建

```bash
cd ~
git clone https://gitee.com/huo-haijie/Drone_ros2.git
cd Drone_ros2
git config core.autocrlf false          # 必须：防止 .sh 被转成 CRLF 后无法执行
bash scripts/setup_workspace.sh         # 克隆 PX4/XTDrone2、应用补丁、装 pip 依赖
```

`setup_workspace.sh` 会做：克隆 PX4 v1.15.4、px4_msgs、XTDrone2、VINS/Point-LIO/Ego-Planner 等，
按 `patches/0001–0022` 打本地适配补丁，安装 `empy==3.3.4` 等 pip 依赖。
**这一步失败最常见的原因**是 GitHub 网络，可加代理或改用 Gitee 镜像（脚本里已带 fallback）。

### 3.5 构建

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install \
  --base-paths src ../third_party/XTDrone2 ../third_party/point_lio_ros2 \
    ../third_party/ego_planner_ros_humble/src/planner \
    ../third_party/ego_planner_ros_humble/src/uav_simulator/Utils \
    ../third_party/vins_fusion_ros2 ../third_party/px4_ros2_interface
```

预期：`Summary: N packages finished`，允许有 stderr 警告，**不允许有 failed**。

### 3.6 Python 依赖（平台与测试工具）

```bash
/usr/bin/python3 -m pip install --user aiohttp websockets pillow numpy pyyaml
```

> 注意用 `/usr/bin/python3`（系统 Python），不要用 conda 的——conda 的 libstdc++ 版本过低，
> 加载不了 `rclpy`（这是本项目踩过的坑）。

---

## 四、WSL 专属注意事项（**请逐条确认**）

| # | 事项 | 说明 / 处理 |
|---|---|---|
| W1 | **GUI 显示** | Windows 11 用 WSLg，`echo $DISPLAY` 应有值（`:0` 或 `:1`）；Windows 10 需自装 X Server（VcXsrv/X410）并设 `DISPLAY=:0` |
| W2 | **OpenGL** | Gazebo 需要 OpenGL 3.3+。WSLg 通常可用；若报 `Failed to create OpenGL context`，改用**静默模式**（平台勾选「静默运行」→ 跑在 Xvfb，软件渲染）|
| W3 | **软件渲染慢** | 静默模式下用 llvmpipe，帧率会低（本项目在 8 核机器实测 ~9 fps）。**这是预期行为，不是缺陷**，只需记录实测值 |
| W4 | **访问平台页面** | 平台默认只监听 `127.0.0.1`。在 **Windows 浏览器**直接访问 `http://127.0.0.1:<端口>/` 即可（WSL2 会自动转发 localhost）|
| W5 | **端口占用** | 平台会自动避开被占端口（8090→8091→…），实际地址看 `logs/platform_url.txt` 或启动输出 |
| W6 | **换行符** | 克隆后确认 `file scripts/*.sh` 不是 CRLF；若是，`git config core.autocrlf false` 后重新 checkout |
| W7 | **内存** | 构建 PX4 时可能 OOM；`~/.wslconfig` 里 `memory=8GB`，必要时 `swap=4GB` |
| W8 | **时间** | WSL 休眠后时钟可能漂移，导致 ROS 时间戳异常；`sudo hwclock -s` 或重启 WSL |
| W9 | **systemd** | 本项目不依赖 systemd，无需开启 |
| W10 | **音频/摄像头** | 不需要，本项目不使用真实硬件 |

---

## 五、验收基线（**判定标准，不要放宽**）

### 5.1 启动平台

```bash
bash scripts/start_platform.sh          # 会打印实际地址，如 http://127.0.0.1:8091/
cat logs/platform_url.txt               # 或从这里读
```

判定：输出含 `✓ 平台已就绪`，且 `curl -s http://127.0.0.1:<端口>/api/state` 返回 200。

### 5.2 三套测试（按顺序）

| 顺序 | 命令 | 期望 | 允许差异 |
|---|---|---|---|
| 1 | `python3 tools/platform_smoke.py --base http://127.0.0.1:<端口>` | **47/47** | 机器慢时用例会自动等待（"等到到达"），**通过数不应下降**；若超时导致失败，记录实测耗时 |
| 2 | `python3 tools/visual_check.py --base http://127.0.0.1:<端口>` | **10/10** | 软件渲染下"未冻结"可能依赖帧率判据，记录 fps 实测值 |
| 3 | `python3 tools/ui_click_test.py --url http://127.0.0.1:<端口>/` | **14/14** | 需 Chrome/Chromium；WSL 里装 `google-chrome` 或用 `chromium-browser`（脚本 `--chrome` 参数可指定）|

> 三套都需要**仿真在跑**（第 1 套会自己启停；第 2、3 套要求已有仿真在跑）。
> 建议顺序：先手动起一次仿真 → 跑 2、3 → 再跑 1（第 1 套结束会停仿真）。

### 5.3 平台功能手工核对（每项都要点，记录"看到什么"）

| # | 操作 | 期望 |
|---|---|---|
| M1 | 启动仿真（勾静默）| 60–90 s 内画面出现室内场景，右上角 `已连接`、频率 >5 Hz |
| M2 | 观察画面 | **能看到无人机**（自动跟随，机体在画面中部）|
| M3 | 拖拽画面 | 视角跟着转；拖动时不被"跟随"抢回去 |
| M4 | 点「起飞」| 按钮变「起飞中… Ns」；`状态` 变 `已解锁`；高度上升到设定值 |
| M5 | 点「升」一次 | 提示「上升一步 → 约 X.X m」，高度上升约 0.3 m |
| M6 | 按住 W | 飞机前进，松开后停住 |
| M7 | 点「降落」| 按钮**变蓝** + 「降落中… Ns」+ 禁用；落地后恢复 |
| M8 | 点「停止仿真」| 仿真停止，状态回到未启动 |
| M9 | 自检按钮 | 弹出检查清单，≥10 项 |
| M10 | 关闭平台 | `bash scripts/stop_platform.sh` 后 `platform/gz/px4` 进程均为 0 |

---

## 六、问题上报模板（**必须按这个格式**）

```markdown
### [编号] 一句话现象
- 环境：WSL2 / Ubuntu 22.04 / Windows 版本 / GPU 或软件渲染
- 复现步骤：1) ... 2) ... 3) ...
- 期望：
- 实际：
- 证据：
  - 命令与退出码：
  - 日志（logs/platform_app.log 或 logs/platform/sim_*.log 的相关片段）：
  - 接口返回（curl /api/state 的关键字段）：
  - 截图/帧文件路径：
- 影响面：阻塞测试 / 影响体验 / 仅提示
- 已排除：我试过 X、Y 均无效
```

**禁止**的写法："起飞不行"、"画面有问题"、"感觉慢"——必须有数值或截图。

---

## 七、已知问题与不要重复踩的坑

这些都是本项目**已经踩过并修复**的，如果你遇到相似现象，先对照这里：

| 现象 | 根因 | 现状 |
|---|---|---|
| 点按钮没反应 | 前端 `bindManual()` 漏调用 / 旧缓存 | 已修；`/static/*` 与 `/` 均 `no-store` |
| 页面显示 OFFBOARD 但其实在降落 | NAV 表把 18 写成 OFFBOARD（实际 = AUTO_LAND）| 已按 `VehicleStatus.msg` 全量修正 |
| 起飞后不动 | 飞控停在 AUTO_LAND，状态机不切模式 | 已修：已解锁但不在 OFFBOARD 时主动切 |
| 画面看不到飞机 | Gazebo GUI 处于 FOLLOW 覆盖了 move_to | 已修：自动 follow + 偏移 (0,-6,3)，手动视角前先 unfollow |
| 平台重启后点起飞没反应 | 认领仿真时没拉起遥控节点 | 已修：`ensure_teleop()` 自愈 |
| 多个遥控节点抢指令 | 残留进程 | 已修：按 `DRONE_PLATFORM=1` 标记清理 |
| 推流黑屏 | 窗口 id 缓存没按 DISPLAY 区分 | 已修：按 display 缓存 + 跨 display 探测 |

**仍未解决 / 需你重点验证的**：

1. 软件渲染下的帧率是否可接受（记录实测 fps）
2. WSLg 的 OpenGL 能否直接跑非静默模式（窗口模式）
3. 高负载下"起飞/悬停"用例的耗时是否稳定

---

## 八、协作约定

| 项 | 约定 |
|---|---|
| 分支 | 你的测试记录写在你自己的分支（如 `test/wsl-2026xx`），**不要直接推 main** |
| 提交内容 | 只提交 `docs/` 下的报告或 `logs/wsl-test-*.md`；**不要提交**构建产物、`third_party/`、`logs/` 里的原始日志 |
| 大文件 | 截图/视频放 `docs/images/` 并在报告里引用，单文件 < 5 MB |
| 反馈频率 | 每完成一个阶段（环境搭建 / 冒烟 / 画面 / UI / 手工）发一次阶段结论 |
| 失败处理 | 同一问题重试 **≤2 次**，仍失败就上报，不要反复尝试掩盖 |

---

## 九、快速自检清单（贴到你的工作台）

```text
[ ] WSL2 + Ubuntu 22.04，内存 ≥8G，仓库在 ~/ 不在 /mnt/c
[ ] git config core.autocrlf false
[ ] setup_workspace.sh 成功（PX4 + XTDrone2 + 补丁）
[ ] colcon build 无 failed
[ ] /usr/bin/python3 -m pip list | grep -E "aiohttp|websockets|pillow|numpy"
[ ] gz sim --version = 8.x
[ ] start_platform.sh 打印就绪地址
[ ] platform_smoke.py 47/47
[ ] visual_check.py 10/10
[ ] ui_click_test.py 14/14
[ ] M1–M10 手工核对完成，截图齐全
[ ] 报告按模板提交，含环境/步骤/证据/影响面
```

---

## 十、需要我方配合时

遇到以下情况直接上报，由我方处理：

- `setup_workspace.sh` 在 WSL 上失败（贴完整输出）
- `colcon build` 报依赖缺失（贴 CMake 错误）
- 测试脚本本身报 Python 异常（贴 traceback）
- 判定标准与 WSL 实际能力冲突（例如软件渲染下帧率必然低）——**由我方决定是否调整阈值，你只需提供实测数据**

---

## 十一、WSL 实测发现的问题与修复（2026-12，据测试 agent 报告）

在干净的 WSL 上从零部署时，暴露出 12 个"开发机不暴露、干净机器必踩"的问题。**均已修复**：

| # | 问题 | 修复 | 影响 |
|---|---|---|---|
| B1 | Ubuntu 22.04 的 OpenCV 4.5.4 没有 `cv2.aruco.generateImageMarker`（4.7+ 才有），setup 在 ArUco 那步崩溃 | 加 `hasattr` 判断，没有就跳过并用仓库自带纹理 | 不再中断 |
| B2 | 装 opencv 4.8 后与 SciPy 1.8 的 numpy 要求冲突 | pip 固定 `numpy<1.25` | cv2/scipy 可共存 |
| B3 | PX4 的 NuttX 子模块浅克隆无 tag → `px_update_git_header.py` 取 `[-1]` 越界，编译中断 | setup 无条件移除 NuttX 的 `.git` | 编译不再中断 |
| B4 | setup 硬编码 `sitl_gazebo-classic` 目标，Harmonic 环境没这个目标 → PX4 编译后整体中止 | 先探测目标是否存在，不存在就跳过 | 不再中止 |
| B5 | 缺 `actuator_msgs` | 加入依赖清单 / Dockerfile | CMake 通过 |
| B6 | 缺 `gps_msgs`、`vision_msgs` | 同上 | 同上 |
| B7 | Harmonic 分支额外要 `marine_acoustic_msgs` | 文档注明（按需装）| 同上 |
| B8 | `camera_models` 缺 Ceres | 加 `libceres-dev` | 同上 |
| B9 | `odom_visualization` 的 CMakeLists 硬编码 ROS1 时代的 `install/pose_utils/.../libpose_utils.so` | **补丁 0023**：改为按包名链接 | 干净机器可编译 |
| B10 | 同上的 `package.xml` 没声明 `quadrotor_msgs`/`pose_utils` | 补丁 0023 一并补上 | colcon 能正确排序 |
| B11 | `point_lio` 缺 `pcl_ros` | 加 `ros-humble-pcl-ros` | 构建通过 |
| B12 | `indoor_hall` 需要 7 个 Fuel 模型，`model://` 不会自动下载；干净克隆必然报 `Unable to find uri[model://Desk]` | **把 7 个模型（5 MB）vendored 进仓库** `assets/models_indoor/`，setup 自动拷入 | 完全离线可用 |

### 11.1 WSL 环境特性（不全是代码问题，但要有对策）

| # | 现象 | 原因 | 对策 |
|---|---|---|---|
| C1 | Xvfb 启动失败：`Mode of /tmp/.X11-unix should be 1777` | WSLg 把 `/tmp/.X11-unix` 挂成**只读** tmpfs，权限 777 | 平台已加**自动降级**：检测不可写就改用 TCP 显示（`Xvfb -nolisten unix -listen tcp` + `DISPLAY=127.0.0.1:99`）|
| C2 | 平台推流 0 帧、找不到 Gazebo 窗口 | 缺 `python-xlib` | setup 已加 pip 安装；也可 `sudo apt install python3-xlib` |
| C3 | 窗口操作/录屏工具缺失 | 缺 `xdotool`/`wmctrl`/`import` | `sudo apt install xdotool wmctrl imagemagick` |
| C4 | 代理拖慢下载 | 本地代理限速（实测 444 kB/s vs 直连 13.7 MB/s）| 见 11.2 |

### 11.2 国内网络建议（实测有效）

| 源 | 实测速度 |
|---|---|
| 走本地代理拉 `archive.ubuntu.com` | 444 kB/s，且频繁 502 |
| **直连 + 阿里云镜像** | **13.7 MB/s（快约 30 倍）** |

```bash
# apt 换阿里云源（Ubuntu 22.04）
sudo sed -i 's|http://archive.ubuntu.com|https://mirrors.aliyun.com|g; s|http://security.ubuntu.com|https://mirrors.aliyun.com|g'     /etc/apt/sources.list
# pip 换源
pip config set global.index-url https://pypi.tuna.tsinghua.edu.cn/simple
```

结论：**先花 1 分钟测速再决定要不要走代理**，比直接配代理省 20+ 分钟。

### 11.3 静默模式与窗口模式

| 模式 | 适用 | 说明 |
|---|---|---|
| **窗口模式** | WSLg 正常（Win11）| `platform_smoke.py --windowed`；实测 OpenGL 4.2 硬件加速、10 fps |
| **静默模式** | 无桌面 / WSLg 异常 | 默认；Xvfb 不可写时自动降级 TCP |

> 测试脚本原来把 `silent=True` 写死在 `t_sim_start()` 里，WSL 上 Xvfb 一坏就整轮失败。
> 现在支持 `--windowed` 开关，两种模式都能跑完整套件。
