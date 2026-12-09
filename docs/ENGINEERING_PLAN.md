# 工程侧更新计划（给工程 agent）

> 本文件只列**需要改代码/仓库**的事项。课程文档侧的改动（结构、图注、指标措辞）不在本表，
> 由课程 agent 负责。
> 每条都给了「现象证据 → 改哪里 → 验收命令 → 参考链接」，可直接执行。
> 核实时间：2026-12-09，基于当前 main（`74e0fab` 之后）。

## 总览

| ID | 优先级 | 事项 | 预估 | 依赖 |
|---|---|---|---|---|
| E1 | P0 | 修 `gen_params.py` 的 `paths` 伪节点 | 1h | — |
| E2 | P0 | 飞行日志自动清理（8.6 G 隐患） | 1h | — |
| E3 | P0 | 不再拉 point_lio 的 246 M README 动图 | 1h | — |
| E4 | P1 | 新增 custom mode 示例节点 | 1–2d | E1 后顺带更新 params |
| E5 | P1 | 精准降落补 `SEARCH` 搜索状态 | 1d | — |
| E6 | P1 | 新增「TF 相对距离」编队实现 | 1d | — |
| E7 | P1 | 平台补 `?embed=1` 与 `/api/trace` | 半天 | — |
| E8 | P2 | 生成 `THIRD_PARTY.md` + licenses 清单 | 半天 | — |
| E9 | P2 | 分层 Docker + `lab` CLI | 3–5d | E8 |
| E10 | P2 | 接入 livox / realsense Gazebo 插件 | 1–2d | — |

---

## E1 修 `gen_params.py` 的 `paths` 伪节点

**现象（实测）**

```text
$ python3 tools/gen_params.py
✓ 写入 catalog/params.yaml: 16 节点, 93 参数
$ python3 -c "import yaml;d=yaml.safe_load(open('catalog/params.yaml'))['nodes'];print(list(d))"
[..., 'paths', ...]
$ python3 -c "...;print(d['paths'])"
{'params': {'log_file': {'type': 'expr', 'default': "log_path('e10_bt.log'"}}}
```

**根因**：解析器把某节点里的 `log_path('e10_bt.log')` 当成了一次 `declare_parameter`，且截取到的默认值连括号都不完整（`log_path('e10_bt.log'`）。

**改哪里**：`tools/gen_params.py` —— 只匹配真正的 `self.declare_parameter(...)` 调用，排除函数调用实参位置。

**验收**

```bash
python3 tools/gen_params.py
# 期望：15 节点 / 92 参数
python3 -c "import yaml;d=yaml.safe_load(open('catalog/params.yaml'))['nodes'];print('paths' in d)"   # False
```

同时把文档里引用的节点/参数数量改成 15 / 92（`docs/course/16-grading.md` 3.3 节有一处）。

---

## E2 飞行日志自动清理

**现象（实测）**

```text
PX4-Autopilot/build/px4_sitl_default/**/*.ulg     262 个文件 / 8.57 GB
最大单个：997.9 MB（长时运行）
→ 占本地仓库 13 G 的 66%
```

**根因**：PX4 SITL 的 `logger` 默认 `SDLOG_MODE = 0`（解锁即记录、上锁即停），日志写在 `build/px4_sitl_default/log/` 与 `instance_N/log/`。

**改哪里**

1. `scripts/clean_sim.sh`：末尾加清理（默认删全部 `.ulg`，`--keep-logs` 时保留最近 3 个）。
2. `scripts/run_simulation.sh`：启动 PX4 时关掉日志，或启动后执行 `param set SDLOG_MODE -1`（注意该参数 `@reboot_required`，需在 PX4 启动参数里写）。

**验收**

```bash
bash scripts/clean_sim.sh
find PX4-Autopilot/build -name "*.ulg" | wc -l     # 期望 0
du -sh PX4-Autopilot/build                          # 期望 < 1.2G
# 跑一次仿真后再查，若 SDLOG_MODE 生效应仍为 0
```

**参考**

- PX4 源码 `src/modules/logger/logger_params.c`（`SDLOG_MODE`，`@value -1 disabled`）
- <https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/logger/logger_params.c>

---

## E3 不再拉 point_lio 的 README 动图

**现象（实测）**

```text
third_party/point_lio_ros2        493 M
├── image/                        246 M   ← 4 个演示 GIF（90/75/51/22 M）+ 2 个 PNG
├── .git/                         245 M
└── src + include                 0.5 M   ← 真正的源码
```

**改哪里**：`scripts/setup_workspace.sh` 第 184 行附近，把 point_lio 的克隆改成稀疏检出（`gazebo_models` 已经是这种写法，可照抄）：

```bash
git clone --filter=blob:none --sparse --depth 1 <repo> third_party/point_lio_ros2
git -C third_party/point_lio_ros2 sparse-checkout set --no-cone '/*' '!image/'
```

**验收**

```bash
du -sh third_party/point_lio_ros2     # 期望 ≈ 5 M
ls third_party/point_lio_ros2/image   # 期望不存在
# 编译与运行不受影响
```

**参考**：<https://git-scm.com/docs/git-sparse-checkout>

---

## E4 custom mode 示例节点

**为什么做**：课程第 2 章 4.2 节讲了「自定义飞行模式的边界」，但仓库里**没有能跑的实现**。这是三个参考项目里唯一「我们缺、别人完整」的部分。

**前提已核实（不需要升级 PX4）**

```text
PX4 1.15.4:  src/modules/commander/ModeManagement.cpp  → register_ext_component_request
             msg/RegisterExtComponentRequest.msg / Reply.msg
本仓库:      third_party/px4_ros2_interface/px4_ros2_cpp/include/px4_ros2/components/mode.hpp
             third_party/px4_ros2_interface/px4_ros2_cpp/src/components/mode.cpp  (ModeBase::doRegister)
```

**改哪里**：新增节点（Python 无 `px4_ros2_cpp` 绑定，因此需 C++ 包）：
`ros2_ws/src/drone_sim_cpp/`（新包）或 `px4_roscon_workshop` 式独立包，实现一个 `CustomHover` 模式：
注册模式 → 收到激活 → 发位置设定点悬停，`onDeactivate` 时停止。

**验收**

```bash
ros2 run <pkg> custom_hover
ros2 topic echo /x500_0/fmu/out/vehicle_status --once --field nav_state   # 出现自定义模式号
# QGC 模式列表里能看到该模式；切换后飞机悬停
```

**参考（只参考思路，CC BY-SA 4.0 不可抄代码）**

- <https://github.com/Dronecode/roscon-25-workshop/tree/main/px4_roscon_workshop/custom_mode_demo>
- <https://github.com/Dronecode/roscon-25-workshop/tree/main/px4_roscon_workshop/custom_executor_demo>
- <https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/commander/ModeManagement.cpp>
- 本仓库 API 文档：`docs/PLATFORM_API.md`（`PX4Interface` 与 custom mode 边界）

---

## E5 精准降落补 `SEARCH` 搜索状态

**为什么做**：现有 `aruco_precision_landing.py` 假设靶标一直在视野内。丢靶后状态机没有出口，表现为「悬停不动」或「一直下降」。

**改哪里**：`ros2_ws/src/drone_sim/drone_sim/aruco_precision_landing.py`

新增状态机分支：

```text
DETECT → ALIGN → DESCEND
   ↑        ↓
   └──── SEARCH ←──（连续 N 帧无检测 / 靶标出视野）
```

`SEARCH`：绕当前位置做**螺旋上升/外扩**扫描，捕获后回 `DETECT`。

**验收**

```bash
# 飞到靶标上方后，用手遮挡相机或飞离视野
# 期望日志：进入 SEARCH → 螺旋运动 → 重新捕获 → 回 DETECT
# 判分：vision.aruco_precision_landing 仍应 verified
bash scripts/grade.sh --scenario vision.aruco_precision_landing --runs 3
```

**参考**：`PrecisionLand.cpp` 的 Search 实现
<https://github.com/Dronecode/roscon-25-workshop/blob/main/px4_roscon_workshop/precision_land/PrecisionLand.cpp>

---

## E6 新增「TF 相对距离」编队实现

**为什么做**：课程第 12 章用的是「长机位置 + offset」，参考项目用「读邻居 TF 算间距误差」。两种思路并列才能讲清取舍。

**改哪里**：新增 `ros2_ws/src/drone_sim/drone_sim/formation_tf.py`

- 发布 `<ns>/map` 与 `<ns>/base_link`（或复用 `odom_to_tf.py`）
- 订阅邻居 TF，按 `期望间距 − 实测间距` 出速度指令
- 参数：`neighbors`（列表）、`desired_distance`

**验收**

```bash
# 三机三角队形，期望间距 2 m
# 稳态间距误差 < 0.5 m
bash scripts/grade.sh --scenario multi.formation --runs 3
```

**参考**

- <https://github.com/Dronecode/roscon-25-workshop/tree/main/px4_roscon_workshop/formation_control>

---

## E7 平台补 `?embed=1` 与 `/api/trace`

**现状（实测）**

```text
已有：/api/state  /api/sim/start  /api/sim/stop  /api/cmd  /api/camera  /api/job  /api/job/stop
        /api/airframes  /api/models  /api/worlds  /api/selfcheck
缺失：embed 模式（grep embed = 0）  独立 trace 导出（state 里只有 telemetry.data.traj 42 点）
```

**改哪里**

1. `platform/web/index.html` + `app.js`：识别 `?embed=1`，隐藏侧栏/工具栏，只留画面与遥测。
2. `platform/app.py`：新增 `GET /api/trace?ns=...&limit=N` → 返回 `[{t,x,y,z}]` 的 CSV 或 JSON。

**验收**

```bash
curl -s "http://127.0.0.1:8091/api/trace?ns=/x500_0&limit=100" | head
# 期望：≥100 条轨迹点
# 浏览器打开 /?embed=1 无侧栏
```

**用于**：课程第 4、9、16 章「把轨迹画出来」的环节，可直接嵌 iframe 或下载 CSV。

---

## E8 生成 `THIRD_PARTY.md` + licenses 清单

**为什么做**：镜像交付与合同附件都要求「组件 + 版本 + 许可证 + 是否传染」。

**改哪里**：新增 `tools/gen_third_party.py`，扫描：

```text
third_party/*/LICENSE         (point_lio=GPLv2, vins=GPLv3, XTDrone2=MIT,
                               ros_gz=Apache-2.0, px4_ros2_interface=BSD-3,
                               ego_planner=源码头写 LGPL / 上游 LICENSE 为 GPL-3.0 ← 需标注冲突)
PX4-Autopilot/LICENSE         (BSD-3)
Micro-XRCE-DDS-Agent/LICENSE  (Apache-2.0)
ros2_ws/src/px4_msgs          等
weights/                      (YOLO/CLIP 权重的上游许可)
```

输出列：组件 / 上游 URL / 本地版本(commit) / LICENSE / 传染性 / 闭源交付处置建议。

**验收**

```bash
python3 tools/gen_third_party.py
# 生成 docs/THIRD_PARTY.md，至少覆盖 10 个组件；ego_planner 一行标出许可证冲突
```

**注意**：`third_party` 已在 `.gitignore`，生成文件放 `docs/` 下才会入库。

---

## E9 分层 Docker + `lab` CLI

**目标结构**

```text
base-ros2gz    ROS2 Humble + Gazebo Harmonic + CUDA runtime
lab-drone      + PX4 SITL 预编译 + MicroXRCE + 课程节点 + 场景 + weights
lab-robot      + 第二套机器人仿真（预留）
lab-full       两套合一（最终交付）
```

容器内约定：

```text
/opt/lab/{bin/lab, sim/{drone,robot}, data, docs, licenses, VERSION, THIRD_PARTY.md, SOURCES}
/workspace       ← 挂载卷，学生代码
```

`lab` 子命令：`version / doctor / drone start|stop / robot start|stop / task <id> / grade --scenario`

**验收**

```bash
docker build --target lab-full -t lab-full:2026.1 .
docker run --rm -it lab-full:2026.1 lab version     # 打印 image/doc/commit 三行
docker run --rm -it lab-full:2026.1 lab doctor      # 9 项自检
du -sh image.tar                                     # 目标 < 12G
```

**关键约束**

- 镜像内**不要** `PX4-Autopilot/build`（用预编译 SITL），**不要** `.git`，**不要** `*.ulg`
- GPL 组件放可选层；主镜像不含 VINS/point_lio/ultralytics 更省心（法律上，见 `THIRD_PARTY.md`）

**参考**

- <https://github.com/Dronecode/roscon-25-workshop/blob/main/docker/docker_run.sh>
- <https://github.com/Dronecode/roscon-25-workshop/blob/main/docs/setup_docker.md>

---

## E10 接入 livox / realsense Gazebo 插件

**为什么做**：课程第 3、7 章传感器种类少（单目 + 2D 激光 + 3D 激光），缺少深度相机与固态激光的对比。

**改哪里**：`third_party/` 引入 Prometheus 的插件（**Apache-2.0，可直接用，保留声明**）：

```text
Simulator/livox_laser_gazebo_plugins
Simulator/realsense_gazebo_plugin
Simulator/velodyne_gazebo_plugins
```

接入 `third_party/XTDrone2/xtd2_gz_sim/models/` 的机型 SDF，或新建机型。

**验收**

```bash
gz sim <world>   # 启动后
ros2 topic list | grep -E "livox|depth|camera"     # 出现新话题
ros2 topic hz <新话题>                              # 频率符合插件声明
```

**参考**：<https://github.com/amov-lab/Prometheus/tree/master/Simulator>

---

## 不需要工程做的（避免重复劳动）

| 事项 | 已由谁完成 |
|---|---|
| 全站图片 404（docsify 路由前缀） | 课程侧已修：`course/*.md` 统一 `../images/`，`AUTHORING.md` 已记录 |
| 第 17 章缺六段 | **课程侧**待补，不是工程问题 |
| 场景探针缺失 | 无：14 个场景中 13 个 verified，唯一 `unverified` 是 `vio.vins_mono`（第 8 章研究案例，预期如此） |
| `setup_workspace.sh` 浅克隆 | 已有（PX4 与 third_party 均 `--depth 1`）；E3 是进一步的 sparse 优化 |
| 课程章节结构与指标措辞 | 课程侧（`tools/check_course.py` 可自检） |

## 参考链接汇总

| 用途 | 链接 |
|---|---|
| PX4 官方 ROS2 工作坊（CC BY-SA 4.0，只参考思路） | <https://github.com/Dronecode/roscon-25-workshop> |
| custom mode 示例 | <https://github.com/Dronecode/roscon-25-workshop/tree/main/px4_roscon_workshop/custom_mode_demo> |
| 精准降落（含搜索状态） | <https://github.com/Dronecode/roscon-25-workshop/tree/main/px4_roscon_workshop/precision_land> |
| TF 编队 | <https://github.com/Dronecode/roscon-25-workshop/tree/main/px4_roscon_workshop/formation_control> |
| Docker 环境 | <https://github.com/Dronecode/roscon-25-workshop/blob/main/docs/setup_docker.md> |
| Foxglove 布局 | <https://github.com/Dronecode/roscon-25-workshop/tree/main/foxglove> |
| Prometheus 传感器插件（Apache-2.0） | <https://github.com/amov-lab/Prometheus/tree/master/Simulator> |
| PX4 模式注册 | <https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/commander/ModeManagement.cpp> |
| PX4 日志开关 `SDLOG_MODE` | <https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/logger/logger_params.c> |
| XTDrone（本课程上游，MIT） | <https://github.com/robin-shaun/XTDrone> |

## 交付要求

每项完成后：

```bash
python3 tools/check_course.py --quiet     # 课程侧不能因为工程改动变红
bash scripts/grade.sh --list              # 场景状态不倒退
```

并在 PR 描述里写清：改了哪些文件、验收命令的实际输出、是否引入新的第三方依赖（含许可证）。
