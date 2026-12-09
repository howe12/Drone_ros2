# drone_sim_cpp

C++ 节点集。目前只有一个示例：`custom_hover`。

## 为什么需要 C++

PX4 的**外部自定义飞行模式**（external mode）通过 uORB 消息
`RegisterExtComponentRequest/Reply` 注册，目前只有 `px4_ros2_cpp`
（PX4 官方 BSD-3 库，已 vendor 在 `third_party/px4_ros2_interface/`）
做了封装，Python 侧没有绑定。

## custom_hover

注册一个名为 `Custom Hover` 的外部模式：激活瞬间记录当前位置，
之后持续下发该位置（`GotoSetpointType`）+ 固定航向。

```bash
# 只注册（然后在 QGC 的模式列表里选）
ros2 run drone_sim_cpp custom_hover

# 注册后自动切过去（自动化演示/验收用）
ros2 run drone_sim_cpp custom_hover --ros-args -p auto_activate:=true

# 多机/换机型时指定 PX4 话题命名空间（默认 /x500_mono_cam_0/）
ros2 run drone_sim_cpp custom_hover --ros-args -p px4_ns:=/x500_mono_cam_1/
```

参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `px4_ns` | `/x500_mono_cam_0/` | PX4 话题命名空间（`<model>_<id>`）|
| `auto_activate` | `false` | 注册后自动下发 `VEHICLE_CMD_SET_NAV_STATE` 切换 |
| `mode_id` | `-1` | 只读回显：PX4 分配的 nav_state（`ros2 param get /custom_hover mode_id`）|

## 实测（PX4 v1.15.4 + Gazebo Harmonic）

```text
[INFO] 已向 PX4 注册外部模式「Custom Hover」；auto_activate=true
[INFO] PX4 分配 nav_state = 23            # NAVIGATION_STATE_EXTERNAL1
[INFO] 已下发切换指令（VEHICLE_CMD_SET_NAV_STATE=100001，nav_state=23）
[INFO] CustomHover 激活：锁定位置 (-0.02, -0.18, 0.53) NED
```

`ros2 topic echo /x500_mono_cam_0/fmu/out/vehicle_status --once --field nav_state` → `23`

## 踩过的坑

1. **话题命名空间**：PX4 把 `fmu/in|out` 挂在 `<model>_<id>` 下。节点的发布器若用相对名
   `fmu/in/vehicle_command`，会解析到全局 `/fmu/in/...`，PX4 收不到 →
   表现为"注册成功但切换模式毫无反应"。
2. **消息兼容性检查**：本仓库用 `px4_msgs` release/1.15，而 `px4_ros2_cpp` 来自
   px4_ros2_interface release/1.16，其内置检查会因 1.16 新增字段失败。
   注册真正依赖的消息在 1.15.4 里已存在，故在模式构造里跳过检查。
3. **conda 的 libstdc++**：若构建时 PATH 里有 conda，RUNPATH 会带上
   `~/miniconda3/lib`，运行时 `GLIBCXX_3.4.30 not found`。
   构建前 `PATH` 去掉 conda 即可（本仓库已验证）。
