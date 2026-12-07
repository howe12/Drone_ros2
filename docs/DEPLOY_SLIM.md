# 瘦身部署：三条一键路径

> 从零部署一次要下载 **4.1 GB 源码 + 构建约 20 分钟**，对 WSL 测试机太重。
> 本文给三条替代路径，并附**实测体积**（不是估算）。
> 目标读者：要在另一台机器（含 Windows WSL）上跑起平台的测试/使用方。

## 一、先看体积去哪了（实测）

| 目录 | 体积 | 说明 |
|---|---|---|
| `PX4-Autopilot/` | 2.0 GB | 其中 `gazebo-classic` 186M、`jmavsim` 68M、`flightgear` 59M、`jsbsim` 18M —— **本项目全部不用**（我们用 Gazebo Harmonic）|
| `third_party/point_lio_ros2` | 493 MB | 只服务 `slam.lio_odometry` |
| `third_party/vins_fusion_ros2` | 188 MB | 只服务 `vio.vins_mono`（该场景当前未通过）|
| `third_party/ego_planner_ros_humble` | 10 MB | 只服务 E7 局部规划 |
| `third_party/XTDrone2` | 121 MB | **必需**（世界/模型/launch）|
| `ros2_ws/build` | 1.2 GB | 可再生成 |
| `ros2_ws/install` | 174 MB | 运行需要 |
| `weights/` | 338 MB | YOLO 权重，只服务视觉场景 |
| `videos/ + screenshots/` | 47 MB | 文档素材 |

**结论**：真正"跑平台 + 基础飞行"需要的只有约 **1.2 GB 源码 + 174 MB install**，
其余都能按场景裁掉。

---

## 二、三条路径对比

| 方案 | 下载量（实测/估算） | 准备时间 | 适合 |
|---|---|---|---|
| **A. 分档安装**（`--profile platform`）| 源码约 **1.3 GB** | 20–30 min（含构建）| 网络还行、想改代码 |
| **B. 预构建包**（`pack_release.sh`）| **429 MB**（实测）+ 构建 10–20 min | 解压 1 min + 构建 | 网络差、不想等 clone |
| **C. Docker 镜像** | 镜像约 **4–5 GB / 导出 tar 2–3 GB**（估算）| `load` 3–5 min | 完全不想装环境、要多台复现 |

> C 的体积看起来大，但它**把 OS 依赖也一起打包了**（ROS2 + Gazebo + 编译好的 PX4），
> 对方机器不需要装任何东西。A/B 仍需对方先装 ROS2 Humble + Gazebo Harmonic（约 1.5 GB apt 包）。

---

## 三、方案 A：分档安装（推荐给测试 agent）

```bash
git clone https://gitee.com/huo-haijie/Drone_ros2.git
cd Drone_ros2

# 只装"平台 + 基础飞行 + 建图导航"需要的
bash scripts/setup_workspace.sh --profile platform
```

| 档位 | 装什么 | 源码体积 |
|---|---|---|
| `full`（默认）| 全量：+ Point-LIO + VINS + Ego-Planner | 4.1 GB |
| **`platform`** | 平台 + 基础飞行 + 建图导航 | **约 1.3 GB**（省 ~690 MB）|
| `minimal` | 仅 L0–L2（起飞/航点/视觉基础）| 更小，但部分场景跑不了 |

档位只影响**克隆哪些第三方 + 构建哪些包**，不影响平台代码本身。
之后想补装，直接重跑 `--profile full` 即可（已存在的目录不会重复克隆）。

---

## 四、方案 B：预构建包（网络最省）

### 打包方（我们）

```bash
bash scripts/pack_release.sh --slim
# 产出: dist/drone_ros2_<日期>.tar.gz   ← 实测 429 MB
```

排除内容：`.git`、`ros2_ws/build`、未用的 PX4 仿真器、weights/videos/screenshots、
Point-LIO/VINS/Ego-Planner。

### 使用方

```bash
mkdir -p ~/Drone_ros2 && tar -xzf drone_ros2_20261207.tar.gz -C ~/Drone_ros2
cd ~/Drone_ros2

# 仍需要系统级依赖（ROS2 Humble + Gazebo Harmonic），一次性:
bash scripts/install_gz_harmonic.sh
#   ROS2 按 docs/WSL_TEST_HANDOFF.md 第三章装

# 编译一次（约 10–20 分钟）
source /opt/ros/humble/setup.bash
cd ros2_ws && colcon build --symlink-install \
  --base-paths src ../third_party/XTDrone2 ../third_party/px4_ros2_interface
cd .. && bash scripts/start_platform.sh
```

想省掉这次编译，用 `bash scripts/pack_release.sh --slim --with-build`（包约 1.7 GB）。

---

## 五、方案 C：Docker 镜像（真正一键）

### 构建（我们，一次）

```bash
bash scripts/docker_build.sh          # 构建 + 导出 dist/drone_ros2_platform_<日期>.tar.gz
```

镜像内已经包含：ROS2 Humble、Gazebo Harmonic、编译好的 PX4 与工作区（`--profile platform`）、
平台 Python 依赖、Xvfb。**运行时不需要挂 X11**（容器内用静默模式）。

### 使用方（WSL）

```bash
gunzip drone_ros2_platform_20261207.tar.gz
docker load -i drone_ros2_platform_20261207.tar

docker run -d --name drone --network host drone_ros2_platform:latest
# 浏览器打开 http://127.0.0.1:8091/
```

常用操作：

```bash
docker logs -f drone                 # 看平台日志
docker exec -it drone bash           # 进容器
docker rm -f drone                   # 停止并删除
```

> `--network host` 让容器直接占用宿主机端口，WSL/Windows 浏览器可直接访问。
> 镜像里 `PORT` 环境变量可改端口：`docker run -e PORT=8092 ...`。

---

## 六、怎么选

| 你的情况 | 选 |
|---|---|
| 只跑测试、不想折腾环境 | **C（Docker）** |
| 网络一般、但能装 apt | **B（预构建包）** |
| 要改代码/调场景 | **A（`--profile platform`）** |
| 要跑 SLAM/VIO/E7 全场景 | `--profile full`（4.1 GB，无法裁） |

---

## 七、已知限制

1. **Docker 方案未在本仓库实测构建**（写好了 Dockerfile 与脚本，但构建需 40–60 分钟 + 网络）；
   首次使用请把构建日志发回，我按实际报错修 Dockerfile。
2. 方案 B 的包**与本机 Ubuntu 版本绑定**（22.04），跨版本使用需重新构建。
3. `--profile platform` 下 **SLAM/VIO/E7 场景不可用**，`platform_smoke.py` 里对应用例会 FAIL——
   这是预期，测试时请跳过：`python3 tools/platform_smoke.py --no-job`（任务类用例依赖全量包）。
4. 所有体积数字中，标注"实测"的为本地 `du`/`ls` 真实值，其余为估算。

---

## 八、磁盘空间（装 Docker 到底要多少）

以下数字里，标**实测**的是本机 `du`/`dpkg` 真实值，标**估算**的是按基础镜像推算。

### 8.1 各组件的实际占用（实测）

| 组件 | 占用 |
|---|---|
| ROS2 Humble 已装包（`ros-humble-*`）| **554 MB** |
| Gazebo 相关（`libgz*`/`gz-sim*`/`sdformat`）| **290 MB** |
| PX4 构建产物（`PX4-Autopilot/build`）| **1.1 GB** |
| `ros2_ws/build` | **1.2 GB** |
| `ros2_ws/install` | **174 MB** |

### 8.2 镜像体积（估算）

| 项 | 估算 |
|---|---|
| `ros:humble-desktop` 基础镜像 | 2.9 GB |
| + Gazebo Harmonic + 依赖 | +0.6 GB |
| + PX4 源码（裁掉未用仿真器）| +1.7 GB |
| + PX4 构建产物 | +1.1 GB |
| + 工作区 build/install | +1.4 GB |
| **镜像最终** | **约 7–8 GB**（若构完就删 build 目录，可降到 5.5 GB）|
| **导出 tar.gz** | **约 2.5–3.5 GB** |

### 8.3 需要的空闲磁盘（建议值）

| 用法 | 建议空闲 | 说明 |
|---|---|---|
| 只 `docker load` 现成镜像并运行 | **20 GB** | 镜像展开 8 GB + 容器层 + 日志余量 |
| **自己构建镜像** | **50 GB** | 构建期中间层 + apt 缓存会额外占 8–12 GB |
| 构建 + 保留导出 tar | **55 GB** | 再加 3–4 GB 的 tar.gz |
| 不用 Docker（源码 + 构建 + 预构建包）| **25 GB** | 全量 4.1 GB + build 1.2 GB + 包 0.43 GB |

### 8.4 Docker 引擎本身的占用

| 方式 | 占用 |
|---|---|
| WSL 里 `apt install docker.io` | 约 500 MB–1 GB（含 containerd）|
| Windows 装 Docker Desktop | 安装约 2–3 GB，另加 WSL2 后端数据盘 |

### 8.5 WSL 特有的坑（**最容易踩**）

1. **ext4.vhdx 只增不减**：删了镜像，Windows 磁盘占用**不会自动下降**。
   回收方式：
   ```powershell
   # Win11 22H2+
   wsl --manage Ubuntu-22.04 --set-sparse true
   # 或关闭 WSL 后用 diskpart 压缩 vhdx（先 wsl --shutdown）
   ```
2. **Docker Desktop 的 `docker-desktop-data` 同样膨胀**，占的是 Windows 盘。
3. 建议把 Docker 数据目录放到空间大的分区：`/etc/docker/daemon.json` 里设 `"data-root": "/data/docker"`。
4. 定期回收：
   ```bash
   docker system df                    # 看占用
   docker system prune -a --volumes -f # 清所有未使用镜像/卷
   docker builder prune -a -f          # 清构建缓存
   ```

### 8.6 结论

- 只想**跑**别人的镜像：留 **20 GB** 就够。
- 要**自己构建**这个镜像：留 **50 GB** 比较稳（构建缓存是主要开销）。
- 空间紧张就别用 Docker：**预构建包 429 MB + 25 GB 磁盘**即可，代价是对方要装一次 ROS2/Gazebo。
