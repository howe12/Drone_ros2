# Windows 部署指南

> 目标：在 **Windows** 机器上把这个项目跑起来，浏览器里操作仿真平台。
> 结论先行：**必须借助 WSL2（或 Docker Desktop 的 WSL2 后端）**，Windows 原生跑不通，原因见第二节。

- 平台入口：`http://127.0.0.1:<端口>/`（端口自动选，见 `logs/platform_url.txt`）
- 平台默认只监听 `127.0.0.1`，**同一台 Windows 的浏览器可直接访问**；要从局域网其他机器访问见第六节

---

## 一、三条路径怎么选

| 路径 | Windows 需要装什么 | 下载量 | 适合 |
|---|---|---|---|
| **A. WSL2 + Docker 镜像** | Docker Desktop | 镜像 tar 2.5–3.5 GB | 只想跑起来、不想装环境 |
| **B. WSL2 + 预构建包** | 无需 Docker | 包 429 MB + apt 依赖约 1.5 GB | 网络一般、要改配置 |
| **C. WSL2 + 源码全量** | 无需 Docker | 4.1 GB + 构建 20 min | 要跑 SLAM/VIO 全场景 |

三者都要求 **Windows 11 或 Windows 10 21H2+，且开启虚拟化**。

---

## 二、为什么不能原生 Windows

| 依赖 | Windows 原生可行性 | 说明 |
|---|---|---|
| ROS2 Humble | ✗ | 官方主力只支持 Linux；Windows 社区包不完整（rclpy、ros_gz、slam_toolbox 缺失）|
| PX4 SITL | △ | 需 MSVC 工具链，且 SITL 与 Gazebo 的联动在 Windows 上维护很差 |
| Gazebo Harmonic | △ | 有 Windows 版，但与 `ros_gz_bridge`（依赖 ROS）组合基本不可用 |
| 我们的脚本 | ✗ | 全是 bash + `gz service` + `ss`/`pgrep` 等 Linux 工具 |

**结论**：用 WSL2 装一个 Ubuntu 22.04，在里面按 Linux 的方式部署；Windows 只负责浏览器访问。

---

## 三、准备 Windows（一次性，约 20 分钟）

### 3.1 开启 WSL2

以**管理员 PowerShell** 执行：

```powershell
# 1) 启用子系统与虚拟机平台
dism.exe /online /enable-feature /featurename:Microsoft-Windows-Subsystem-Linux /all /norestart
dism.exe /online /enable-feature /featurename:VirtualMachinePlatform /all /norestart

# 2) 重启电脑（必须）

# 3) 重启后安装 WSL2 内核并设为默认
wsl --install --no-distribution
wsl --set-default-version 2
```

> 若提示“虚拟化未启用”，进 BIOS 打开 `Intel VT-x` / `AMD-V`。

### 3.2 安装 Ubuntu 22.04

```powershell
wsl --install -d Ubuntu-22.04
# 或已装 WSL：wsl --list --online  然后  wsl --install -d Ubuntu-22.04
```

首次启动会让你创建 Linux 用户名和密码（记住它，后面 `sudo` 要用）。

### 3.3 配置资源（**很重要**，默认只给一半内存）

在 Windows 用户目录新建 `C:\Users\<你>\.wslconfig`：

```ini
[wsl2]
memory=8GB          # 至少 8G；跑 Gazebo + PX4 + 构建建议 12G
processors=6        # 按你的 CPU 核数给一半左右
swap=4GB
localhostForwarding=true

# 可选：把 WSL 的数据盘放到空间大的分区
# 默认在 C 盘，若 C 盘紧张可按官方文档迁移
```

改完执行 `wsl --shutdown` 使其生效（**会关掉所有 WSL 会话**）。

### 3.4 装好 Windows 侧的显示/剪贴板支持

- **Windows 11**：自带 WSLg，Linux GUI 程序可直接弹窗，无需额外配置
- **Windows 10**：装 WSLg 不可用，需要：
  - 跑平台时勾「静默运行」（Gazebo 在 Xvfb 虚拟屏里跑，不弹窗）—— **推荐**
  - 若要窗口模式，装 VcXsrv/X410 并设 `export DISPLAY=$(awk '/nameserver/{print $2}' /etc/resolv.conf):0`

---

## 四、路径 A：Docker 镜像（最省事）

### 4.1 Windows 装 Docker Desktop

1. 下载安装 Docker Desktop（勾选 **Use WSL 2 based engine**）
2. Settings → Resources → WSL Integration → 勾选 `Ubuntu-22.04`
3. Settings → Resources → 磁盘镜像位置：若 C 盘紧张，换到其他盘

### 4.2 在 WSL 里加载镜像并运行

```bash
# 把镜像 tar 放到 WSL 能访问的位置（建议 cp 到 ~/，不要直接在 /mnt/c 上解压，慢）
gunzip drone_ros2_platform_20261207.tar.gz -c | docker load

docker run -d --name drone --network host drone_ros2_platform:latest
docker logs -f drone          # 看到 "平台: http://127.0.0.1:8091/" 即可
```

**Windows 浏览器打开 `http://127.0.0.1:8091/`**。

> 说明：镜像里自带 Xvfb，容器用静默模式跑 Gazebo，**不需要把 X11 挂进容器**；
> `--network host` 让容器直接占宿主机端口，Windows 侧才能访问。

常用操作：

```bash
docker stop drone && docker rm drone     # 停止
docker exec -it drone bash               # 进容器排查
docker system prune -a --volumes -f      # 回收磁盘（构建后能省几 GB）
```

---

## 五、路径 B/C：WSL 里直接部署（不用 Docker）

在 WSL（Ubuntu 22.04）里执行，Windows 只当浏览器用。

### 5.1 基础环境

```bash
sudo apt update
sudo apt install -y build-essential cmake git python3-pip python3-dev \
    libeigen3-dev libxml2-dev libyaml-cpp-dev libspdlog-dev libfmt-dev \
    xvfb ffmpeg curl lsb-release gnupg
# ROS2 Humble：见 docs/WSL_TEST_HANDOFF.md 3.2
# Gazebo Harmonic：
bash scripts/install_gz_harmonic.sh
```

### 5.2 取代码（**必须放在 WSL 文件系统**，不要 `/mnt/c`）

```bash
cd ~
git clone https://gitee.com/huo-haijie/Drone_ros2.git
cd Drone_ros2
git config core.autocrlf false     # 防止 .sh 被转成 CRLF
```

| 选择 | 命令 | 体积 |
|---|---|---|
| 预构建包（已由我方打好）| `tar -xzf drone_ros2_<日期>.tar.gz -C ~/Drone_ros2` | 429 MB |
| 源码全量 | `bash scripts/setup_workspace.sh --profile full` | 4.1 GB |
| 精简 | `bash scripts/setup_workspace.sh --profile platform` | 约 1.3 GB |

### 5.3 构建与启动

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws && colcon build --symlink-install \
  --base-paths src ../third_party/XTDrone2 ../third_party/px4_ros2_interface
cd ..
bash scripts/start_platform.sh        # 打印地址
```

---

## 六、从 Windows 访问

### 6.1 同一台机器（默认）

WSL2 有 **localhost 转发**：Windows 浏览器直接开 `http://127.0.0.1:8091/` 即可。
若打不开，先确认：

```bash
# WSL 内
curl -s -o /dev/null -w "%{http_code}\n" http://127.0.0.1:8091/   # 期望 200
ss -ltn | grep 8091
```

### 6.2 从局域网其他机器访问

平台默认只监听 `127.0.0.1`，要开放：

```bash
# WSL 内：监听所有网卡
pkill -f "platform/ap[p].py"
cd ~/Drone_ros2 && DISPLAY=:99 python3 platform/app.py --port 8091 --host 0.0.0.0
```

```powershell
# Windows 管理员 PowerShell：把 Windows 的 8091 转发到 WSL
# 先查 WSL IP（wsl 内 `ip addr show eth0 | grep inet`）
netsh interface portproxy add v4tov4 listenport=8091 listenaddress=0.0.0.0 `
      connectport=8091 connectaddress=<WSL_IP>
netsh advfirewall firewall add rule name="Drone_8091" dir=in action=allow protocol=TCP localport=8091
```

> 注意：WSL2 的 IP 在重启后会变；若经常用，考虑 `wsl --set-networking-mode mirrored`（Windows 11 23H2+），
> 开启后 WSL 与 Windows 共享网络，无需 portproxy。

### 6.3 撤销转发

```powershell
netsh interface portproxy delete v4tov4 listenport=8091 listenaddress=0.0.0.0
```

---

## 七、目录与备份

| 项 | 建议 |
|---|---|
| 代码 | `\\wsl$\Ubuntu-22.04\home\<user>\Drone_ros2`（Windows 资源管理器可直接打开）|
| 不要放 | `/mnt/c/...`（I/O 慢 5–10 倍，构建可能慢到不可接受）|
| 备份 WSL 整机 | `wsl --export Ubuntu-22.04 D:\backup\ubuntu.tar` |
| 恢复 | `wsl --import Ubuntu-22.04 D:\wsl\ubuntu D:\backup\ubuntu.tar` |
| 回收空间 | `wsl --shutdown` 后在管理员 PowerShell：`Optimize-VHD -Path <vhdx> -Mode Full` 或 `wsl --manage Ubuntu-22.04 --set-sparse true` |

---

## 八、故障排查（Windows 侧最常见）

| 现象 | 原因 | 处理 |
|---|---|---|
| `wsl --install` 报错 0x80370102 | BIOS 虚拟化没开 | 进 BIOS 开 VT-x/AMD-V |
| WSL 里 `gz sim` 报 OpenGL 失败 | WSLg/驱动问题 | 平台勾「静默运行」走 Xvfb；或装 Windows 侧显卡驱动（含 WSL 组件）|
| Windows 浏览器打不开 127.0.0.1:8091 | 端口被占/平台没起 | WSL 内 `curl` 自测；看 `logs/platform_url.txt` 实际端口 |
| 内存被吃满、系统卡 | `.wslconfig` 没配 | 设 `memory=8GB` 后 `wsl --shutdown` |
| 构建极慢 | 代码在 /mnt/c | 移到 `~/`（WSL 文件系统）|
| `bash: $'\r': command not found` | CRLF 换行 | `git config core.autocrlf false` 后重新 checkout |
| Docker 提示端口被占用 | 其他容器/服务 | `docker ps` 查，或换 `-e PORT=8092` |
| WSL 时间漂移导致 ROS 报错 | 休眠后时钟不同步 | `sudo hwclock -s`，或 `wsl --shutdown` 重开 |
| 磁盘只增不减 | vhdx 不自动收缩 | 第七节的 `set-sparse` / `Optimize-VHD` |

---

## 九、一步一步的最短路径（推荐给测试机）

```text
1. 管理员 PowerShell:
     dism ... /enable-feature 两条 + 重启
     wsl --install -d Ubuntu-22.04
2. 建 C:\Users\<你>\.wslconfig（memory=8GB, swap=4GB）→ wsl --shutdown
3. 装 Docker Desktop，勾 WSL Integration → Ubuntu-22.04
4. WSL 里:
     gunzip drone_ros2_platform_20261207.tar.gz -c | docker load
     docker run -d --name drone --network host drone_ros2_platform:latest
5. Windows 浏览器打开 http://127.0.0.1:8091/
6. 页面里：选世界 → 勾「静默运行」→ 启动仿真（等 60–90s）→ 起飞 → WASD
```

磁盘预留：**第 3 步装 Docker Desktop 约 3 GB；第 4 步镜像展开约 8 GB** → 建议 C 盘（或镜像盘）留 **20 GB**。
