# 图片来源与许可（CREDITS）

本目录图片分三类，**使用前请确认来源类型**。

## 1. 官方文档图（`external/`）

来自公开的权威技术文档/仓库，已下载到本地（不热链），按原许可使用并署名。

| 文件 | 出处 | 许可 | 用在 |
|---|---|---|---|
| `external/px4-uxrce-dds-ros2-arch.svg` | PX4 User Guide · [uXRCE-DDS (PX4-ROS 2 Bridge)](https://docs.px4.io/main/en/middleware/uxrce_dds.html) | CC BY 4.0 | 第 1 章 图 1.3 |
| `external/px4-mc-control-arch.jpg` | PX4 User Guide · [Controller Diagrams](https://docs.px4.io/main/en/flight_stack/controller_diagrams.html) | CC BY 4.0 | 第 00 章 图 0.3 |
| `external/px4-enu-ned.png` | PX4-Autopilot 仓库 · `docs/assets/advanced/ENU-NED.png` | CC BY 4.0 | 第 2 章 图 2.3 |
| `external/px4-frame-quadrotorx.svg` | PX4-Autopilot 仓库 · `docs/assets/airframes/types/QuadRotorX.svg` | CC BY 4.0 | 第 00 章 图 0.1 |
| `external/px4-frame-plane.svg` | PX4-Autopilot 仓库 · `docs/assets/airframes/types/Plane.svg` | CC BY 4.0 | 第 00 章 图 0.1 |
| `external/px4-frame-vtolplane.svg` | PX4-Autopilot 仓库 · `docs/assets/airframes/types/VTOLPlane.svg` | CC BY 4.0 | 第 00 章 图 0.1 |

**署名要求**：CC BY 4.0 允许修改与商用，但必须注明来源与许可。正文图注下方已在斜体行标注出处；新增官方图时请照此办理，并更新本表。

## 2. 本仓库实测截图（`images/*.png`）

我们自己跑仿真截的图（Gazebo 画面、RViz、终端输出、判分报告），版权归本仓库，随仓库许可发布。

占位文件以 `PLACEHOLDER-` 开头，表示**待补**：

- `PLACEHOLDER-fig-*`：待生图的概念示意图（提示词写在正文 `IMAGE_PLACEHOLDER` 块里）
- `PLACEHOLDER-shot-*`：待实际运行截图（命令写在正文 `SCREENSHOT_PLACEHOLDER` 块里）

## 3. 待生成的概念图（占位）

目前仅剩：

| 图 | 为什么没有官方版 |
|---|---|
| ~~图 0.2 姿态三轴（Roll/Pitch/Yaw）~~ **已解决** | 官方无多旋翼三轴示意图。改为**手写 SVG + 生图加材质**，见 4.1 节 |
| 图 1.4 首飞四阶段 | 绑定本课程日志与状态位，官方不可能有 |
| 图 2.2 Offboard 闭环 | 绑定本课程话题名（`/x500_0/fmu/in|out/...`） |
| 图 2.4 offboard_demo 状态机 | 本课程代码的状态机，官方不可能有 |


## 4. AI 生成示意图（`images/ai-*.jpg`）

用图生图服务生成，**仅用于"建立直观印象"**，不作为测量或判据依据。

| 文件 | 用在哪 | prompt 要点 | seed | 生成时间 |
|---|---|---|---|---|
| `ai-ch03-camera-fov.jpg` | 第 3 章 图 3.1 | 四旋翼腹部相机向下投射半透明视锥，落在地面成矩形光斑 | 101 | 2026-11-30 |
| `ai-ch04-three-paths.jpg` | 第 4 章 图 4.2 | 草地俯视，三条发光航线：方形、圆形、螺旋 | 505 | 2026-11-30 |
| `ai-ch08-vio-features.jpg` | 第 8 章 图 8.1 | 混凝土墙角实拍感，叠加青/黄特征点 | 202 | 2026-11-30 |
| `ai-ch11-geofence.jpg` | 第 11 章 图 11.1 | 无人机悬停于半透明蓝色圆柱内，底部红色警戒环 | 303 | 2026-11-30 |
| `ai-ch15-sim-vs-real.jpg` | 第 15 章 图 15.1 | 左右分屏：左低多边形仿真、右真实户外实拍 | 404 | 2026-11-30 |

**生成参数（固定）**：`steps=6`、`cfg=1.0`，无负向提示词，分辨率 1536×1024，后处理缩到 1400 宽、JPEG q86。

**使用约束**：

1. 图内**不写文字标注**——文字语义一律写在图注里。原因：模型画文字准、画**拓扑**不准（见 `Diffusion Model /orb1/docs/12-IMAGE-API.md` §7）。
2. 图注必须声明"AI 生成示意图，不是仿真截图"，避免读者误认为实测。
3. **不用于**任何需要精确几何关系的图（坐标轴、状态机、时间线、信号流）；那类图用 SVG 或真实截图。

### 4.1 混合来源：SVG 定几何 + 生图加材质

图 0.2 采用**两段式**：先手写 SVG 保证几何与标注 100% 正确，再把 SVG 渲染图作为参考图交给生图模型，只让它加材质与光影。

| 文件 | 角色 |
|---|---|
| `src/fig00-attitude-axes.svg` | **真值源**：三轴垂直、偏航轴 ⊙、M1–M4、三张小图与中文；改坐标只需改这个 |
| `fig-00-attitude-axes.jpg` | 课程实际展示的版本（SVG 渲染 → 生图重绘） |
| `fig-00-attitude-axes-flat.png` | 纯 SVG 渲染版，无 AI 成分；需要"绝对精确"时可替换使用 |

**为什么这样做**：纯生图会把偏航轴画成与横滚轴共线（实测两次均如此，即使明确禁止）；纯 SVG 几何正确但观感扁平。混合流程两者兼得——**几何来自 SVG，质感来自生图**。

**约束**：生图重绘后**必须逐字核对标注**，因为模型仍可能微调字体或增加装饰；本图核对通过（文字与布局均未变）。

## 使用规则

1. **优先官方图**：PX4 / Gazebo / ROS 2 / ArUco 官方文档或仓库里有的，不要再生成。
2. **必须署名**：官方图在图注下方给出处与许可，并登记到本表。
3. **不热链**：一律下载到 `external/`，避免上游改版或断链导致课程挂图。
4. **不要用来源不明的图**：博客、公众号、二手教程的图，未经确认许可不得使用。
5. 官方图标（SVG）尺寸不一，正文用 `<img width="…">` 控制，别直接铺满。
