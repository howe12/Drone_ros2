#!/usr/bin/env bash
# ============================================================
# 一键复现 Drone_ros2 工作区 (Ubuntu 22.04 + ROS2 Humble)
# 用法: bash scripts/setup_workspace.sh [--profile full|platform|minimal] [--fresh-build]
# 说明: 第三方仓库不入库, 由本脚本按锁定版本克隆;
#       本地适配修改以 patches/ 形式保存并自动应用。
# ============================================================
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

# ---------------------------------------------------------------- 部署档位
#   full     : 全量（默认，行为与以前完全一致）
#   platform : 只装"网页平台 + 基础飞行 + 建图导航"需要的东西
#              跳过 Point-LIO / VINS-Fusion / Ego-Planner（约省 690 MB 源码 + 大量构建时间）
#   minimal  : 只装能跑通 L0–L2（起飞/航点/视觉基础）的最小集合
PROFILE="${PROFILE:-full}"
FRESH_BUILD="${FRESH_BUILD:-0}"
while [ $# -gt 0 ]; do
    case "$1" in
        --fresh-build) FRESH_BUILD=1; shift ;;
        --profile)   PROFILE="$2"; shift 2 ;;
        --profile=*) PROFILE="${1#*=}"; shift ;;
        *)           shift ;;
    esac
done
case "$PROFILE" in
    full|platform|minimal) ;;
    *) echo "未知档位: $PROFILE（可选 full / platform / minimal）"; exit 1 ;;
esac
echo "[profile] $PROFILE"
NEED_LIO=0; NEED_VIO=0; NEED_EGO=0
[ "$PROFILE" = "full" ] && { NEED_LIO=1; NEED_VIO=1; NEED_EGO=1; }
cd "$ROOT"
NPROC=$(nproc)

echo "[1/6] 克隆 PX4 v1.15.4 (浅克隆 + 子模块)..."
if [ ! -d PX4-Autopilot ]; then
    git clone -b v1.15.4 --depth 1 --recurse-submodules --shallow-submodules --jobs 8 \
        https://github.com/PX4/PX4-Autopilot.git
fi
# 提示: 若 GitHub 直连慢/断连, sitl_gazebo-classic 大仓库可走镜像 (git SHA 校验保证完整性):
#   cd PX4-Autopilot
#   git config submodule.Tools/simulation/gazebo-classic/sitl_gazebo-classic.url \
#       https://ghfast.top/https://github.com/PX4/PX4-SITL_gazebo-classic.git
#   git submodule update --depth 1 -- Tools/simulation/gazebo-classic/sitl_gazebo-classic
#   git -C Tools/simulation/gazebo-classic/sitl_gazebo-classic rev-parse HEAD
#   # 必须等于 da7206e057703cc645770f02437013358b71e1c0, 然后把 url 改回 github

echo "[2/6] 克隆 ROS2 依赖包 (与 PX4 1.15 配套分支)..."
mkdir -p ros2_ws/src
[ -d ros2_ws/src/px4_msgs ]     || git clone -b release/1.15 --depth 1 https://github.com/PX4/px4_msgs.git ros2_ws/src/px4_msgs
[ -d ros2_ws/src/px4_ros_com ]  || git clone -b release/1.15 --depth 1 https://github.com/PX4/px4_ros_com.git ros2_ws/src/px4_ros_com
[ -d ros2_ws/src/px4-offboard ] || git clone --depth 1 https://github.com/Jaeyoung-Lim/px4-offboard.git ros2_ws/src/px4-offboard
# 本地适配: 修复 px4-offboard 误注册 visualize.rviz 包标记 (会炸 ros_gz humble 的 gz_sim.launch)
git -C ros2_ws/src/px4-offboard apply "$ROOT/patches/0005-px4-offboard-fix-rviz-marker.patch" 2>/dev/null || echo "  补丁5已应用, 跳过"

echo "[2.5/6] 克隆 XTDrone2 (可选仿真平台, 锁定 commit 15b2ef6)..."
mkdir -p third_party
if [ ! -d third_party/XTDrone2 ]; then
    git clone --depth 1 https://github.com/zuiyue52/XTDrone2.git third_party/XTDrone2 \
    || git clone --depth 1 https://gitee.com/andy_zhuo/XTDrone2.git third_party/XTDrone2
    # 锁定到已验证的 commit (GitHub 允许按 SHA 浅 fetch)
    git -C third_party/XTDrone2 fetch --depth 1 origin 15b2ef6eb9fd8c2631f931a27064f323d26a9ed3 \
        && git -C third_party/XTDrone2 checkout 15b2ef6eb9fd8c2631f931a27064f323d26a9ed3
fi
# 防止其自带的 px4_msgs 子模块与 ros2_ws/src/px4_msgs 重复 (colcon 重复包报错)
mkdir -p third_party/XTDrone2/xtd2_third_party_pkgs/px4_msgs
touch third_party/XTDrone2/xtd2_third_party_pkgs/px4_msgs/COLCON_IGNORE
# 本地适配: 暴露 px4_dir / model_name launch 参数 (指向本工作区的 PX4)
git -C third_party/XTDrone2 apply "$ROOT/patches/0003-xtd2-px4-dir-and-model-args.patch" 2>/dev/null || echo "  补丁3已应用, 跳过"
# 本地适配: 移除未使用的 RosGzBridge 导入 (Humble 二进制包无该 Python 模块, 会炸 launch 加载)
git -C third_party/XTDrone2 apply "$ROOT/patches/0004-xtd2-remove-unused-rosgzbridge-import.patch" 2>/dev/null || echo "  补丁4已应用, 跳过"
# 本地适配: Humble 无 ros_gz_bridge.launch.py, 桥接改调 parameter_bridge
git -C third_party/XTDrone2 apply "$ROOT/patches/0006-xtd2-bridge-parameter-bridge.patch" 2>/dev/null || echo "  补丁6已应用, 跳过"
# E1: 传感器桥接 yaml 扩展 + 全部 gz 机架 autostart 映射
git -C third_party/XTDrone2 apply "$ROOT/patches/0007-xtd2-sensor-bridge-and-autostart.patch" 2>/dev/null || echo "  补丁7已应用, 跳过"
# E13: 桥接世界名参数化 (传感器路径 /world/<name>/)
git -C third_party/XTDrone2 apply "$ROOT/patches/0009-xtd2-world-parameterization.patch" 2>/dev/null || echo "  补丁9已应用, 跳过"
# E3: 多实例独立工作目录 (防 parameters.bson 冲突)
git -C third_party/XTDrone2 apply "$ROOT/patches/0010-xtd2-per-instance-workdir.patch" 2>/dev/null || echo "  补丁10已应用, 跳过"
# E4: /clock 桥接 (use_sim_time 节点必需)
git -C third_party/XTDrone2 apply "$ROOT/patches/0011-xtd2-clock-bridge.patch" 2>/dev/null || echo "  补丁11已应用, 跳过"
# E4: x500_base 里程计发布插件 (SLAM TF 链路必需)
git -C third_party/XTDrone2 apply "$ROOT/patches/0012-xtd2-x500-odometry-plugin.patch" 2>/dev/null || echo "  补丁12已应用, 跳过"
# E8: 下视相机机架 autostart + ArUco 标准靶标纹理
git -C third_party/XTDrone2 apply "$ROOT/patches/0013-xtd2-downcam-autostart.patch" 2>/dev/null || echo "  补丁13已应用, 跳过"
# E5: 16线3D激光模型 + 点云桥接 + autostart
git -C third_party/XTDrone2 apply "$ROOT/patches/0015-xtd2-3d-lidar-model-bridge.patch" 2>/dev/null || echo "  补丁15已应用, 跳过"
# E7: 避障世界
git -C third_party/XTDrone2 apply "$ROOT/patches/0016-xtd2-e7-obstacle-world.patch" 2>/dev/null || echo "  补丁16已应用, 跳过"
git -C third_party/XTDrone2 apply "$ROOT/patches/0020-xtd2-indoor-hall-world.patch" 2>/dev/null || echo "  补丁20已应用, 跳过"
git -C third_party/XTDrone2 apply "$ROOT/patches/0021-xtd2-headless-gazebo.patch" 2>/dev/null || echo "  补丁21已应用, 跳过"
git -C third_party/XTDrone2 apply "$ROOT/patches/0022-xtd2-platform-mode.patch" 2>/dev/null || echo "  补丁22已应用, 跳过"

# E13: indoor1 场景所需旧 Fuel 模型 (稀疏克隆, 实体复制——os.walk 不跟随符号链接)
if [ ! -d third_party/gazebo_models ]; then
    git clone --filter=blob:none --sparse --depth 1 https://github.com/osrf/gazebo_models.git third_party/gazebo_models \
    || git clone --filter=blob:none --sparse --depth 1 https://ghfast.top/https://github.com/osrf/gazebo_models.git third_party/gazebo_models
    git -C third_party/gazebo_models sparse-checkout set cafe cafe_table cinder_block_wide coke_can grey_tote
fi
for m in cafe cafe_table cinder_block_wide coke_can grey_tote; do
    [ -d "third_party/XTDrone2/xtd2_gz_sim/models/$m" ] || cp -r "third_party/gazebo_models/$m" "third_party/XTDrone2/xtd2_gz_sim/models/$m"
done
# B12: indoor_hall 依赖 7 个 Fuel 模型。以前它们只存在于开发机的 Fuel 缓存里，
#      干净克隆必然报 "Unable to find uri[model://Desk]"。
#      现在仓库自带一份（assets/models_indoor，约 5 MB），直接拷进模型目录。
echo "[2.5/6] 安装室内场景自带的 Fuel 模型..."
for m in cardboard_box Desk euro_pallet Fridge pallet_rack_section SquareShelf VisitorChair; do
    if [ -d "assets/models_indoor/$m" ] && [ ! -d "third_party/XTDrone2/xtd2_gz_sim/models/$m" ]; then
        cp -r "assets/models_indoor/$m" "third_party/XTDrone2/xtd2_gz_sim/models/$m"
        echo "  + $m"
    fi
done

# E8: 上游 arucotag 纹理为非标准图案(无法检测), 替换为标准 ArUco DICT_4X4_50 ID42
python3 - <<'PYEOF'
# 只在 OpenCV >= 4.7 时能重新生成（generateImageMarker 是 4.7 新增的）。
# 4.5.x（Ubuntu 22.04 默认）没有这个函数，直接跳过并提示，不要让脚本崩。
# 仓库里已带正确的纹理，跳过不影响功能。
import os
try:
    import cv2, numpy as np
    p = 'third_party/XTDrone2/xtd2_gz_sim/models/arucotag/arucotag.png'
    if not hasattr(cv2.aruco, 'generateImageMarker'):
        print(f'  跳过 ArUco 重新生成: OpenCV {cv2.__version__} < 4.7（仓库自带纹理已可用）')
    else:
        if os.path.exists(p) and not os.path.exists(p.replace('.png', '_original.png')):
            import shutil; shutil.copy(p, p.replace('.png', '_original.png'))
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        m = cv2.aruco.generateImageMarker(d, 42, 500, borderBits=1)
        img = np.full((700, 700), 255, dtype=np.uint8); img[100:600, 100:600] = m
        cv2.imwrite(p, img)
        print('  arucotag texture: DICT_4X4_50 ID42')
except Exception as e:
    print(f'  跳过 ArUco 重新生成（{type(e).__name__}: {e}），仓库自带纹理已可用')
PYEOF

echo "[3/6] 应用本地适配补丁 (无 sudo 环境)..."
git -C PX4-Autopilot apply "$ROOT/patches/0001-px4-sitl-gazebo-classic-gstreamer-off.patch" 2>/dev/null || echo "  补丁1已应用, 跳过"
# E1: 新增 gz_x500_lidar_2d 机架 (4012, ROMFS 显式列表注册)
git -C PX4-Autopilot apply "$ROOT/patches/0008-px4-gz-lidar-airframe.patch" 2>/dev/null || echo "  补丁8已应用, 跳过"
# E2: 关闭 SITL 飞行日志（SDLOG_MODE=-1）；长时测试实测会堆到 8.57 GB
git -C PX4-Autopilot apply "$ROOT/patches/0024-px4-disable-ulog-sitl.patch" 2>/dev/null || echo "  补丁24已应用, 跳过"
SGC=PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic
git -C "$SGC" apply "$ROOT/patches/0002-sitl-gazebo-classic-qt5-fix.patch" 2>/dev/null || echo "  补丁2已应用, 跳过"
# SITL 不需要 NuttX。**必须移除它的 .git**：
# 浅克隆没有 tag 时，PX4 的 px_update_git_header.py 会对空 tag 列表取 [-1] 越界，
# 直接中断编译（干净机器上 100% 复现）。文件或目录形态都要处理。
NUTTX=PX4-Autopilot/platforms/nuttx/NuttX/nuttx
if [ -e "$NUTTX/.git" ]; then
    rm -rf "$NUTTX/.git"
    echo "  已移除 NuttX 的 .git（避免浅克隆无 tag 导致编译中断）"
fi

echo "[4/6] Python 编译依赖 (装到当前 python3 环境)..."
python3 -m pip install --quiet empy==3.3.4 jinja2 jsonschema kconfiglib "numpy<1.25" packaging \
    pyros-genmsg pyserial pyyaml toml future
# C2: 平台靠 python-xlib 定位 Gazebo 窗口；缺它会导致推流 0 帧（且不报错）
/usr/bin/python3 -m pip install --user --quiet python-xlib 2>/dev/null || true

echo "[5/6] 编译 Micro-XRCE-DDS-Agent (main 分支, 装到 ~/.local)..."
# 注意: v2.4.2 不可用 (其依赖的 FastDDS 2.12.x 分支已被上游删除)
[ -d Micro-XRCE-DDS-Agent ] || git clone --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
# 用干净 PATH 避免 conda 头文件污染; fmt_DIR 指向系统 fmt (与系统 spdlog 配套)
CLEAN_PATH=/usr/bin:/bin:$HOME/.local/bin
( cd Micro-XRCE-DDS-Agent \
  && env PATH=$CLEAN_PATH cmake -B build -DCMAKE_BUILD_TYPE=Release \
       -DCMAKE_INSTALL_PREFIX=$HOME/.local -DUAGENT_BUILD_TESTS=OFF \
       -Dfmt_DIR=/usr/lib/x86_64-linux-gnu/cmake/fmt \
  && env PATH=$CLEAN_PATH cmake --build build -j"$NPROC" \
  && env PATH=$CLEAN_PATH cmake --install build )

echo "[6/6] 编译 PX4 SITL + Gazebo 插件 + ROS2 工作区..."
( cd PX4-Autopilot \
  && { DONT_RUN=1 make px4_sitl -j"$NPROC" || ninja -C build/px4_sitl_default -j"$NPROC"; } )
# B4: 只有用 Gazebo Classic 时才需要这个目标；Harmonic 环境下它不存在，
#     硬编码会让整条构建链失败（干净机器上会直接中止 PX4 编译）。
if ninja -C PX4-Autopilot/build/px4_sitl_default -t targets 2>/dev/null | grep -q "^sitl_gazebo-classic"; then
    ninja -C PX4-Autopilot/build/px4_sitl_default sitl_gazebo-classic
else
    echo "  跳过 sitl_gazebo-classic 目标（当前为 Gazebo Harmonic 环境）"
fi
# 注: make 的 jobserver 在部分环境报 fd 错误, 上面已自动回退为 ninja 直调

if [ "$NEED_LIO" = "1" ]; then
    echo "[6.4/6] Point-LIO ROS2 (E5 3D激光惯性里程计, 锁定 commit 59d327bf)..."
    # E3: 稀疏检出。该仓库 493 MB，其中 image/ 246 MB 是 README 里的 4 个演示 GIF
    #     (90/75/51/22 MB) + 2 个 PNG，真正的源码只有 0.5 MB。
    #     用 --filter=blob:none --sparse 跳过这些二进制，克隆体积降到约 5 MB。
    if [ ! -d third_party/point_lio_ros2 ]; then
        git clone --filter=blob:none --sparse --depth 1 https://github.com/thamyis100/point_lio_ros2.git third_party/point_lio_ros2 \
        || git clone --filter=blob:none --sparse --depth 1 https://ghfast.top/https://github.com/thamyis100/point_lio_ros2.git third_party/point_lio_ros2
        git -C third_party/point_lio_ros2 sparse-checkout set --no-cone '/*' '!image/'
    fi
    # livox_ros_driver2 消息桩包已入库 (ros2_ws/src/livox_ros_driver2_stub), 无需 Livox SDK
fi

if [ "$NEED_EGO" = "1" ]; then
    echo "[6.45/6] ego-planner (E7 局部规划, 锁定 commit 6aa3eb9d)..."
    if [ ! -d third_party/ego_planner_ros_humble ]; then
        git clone --depth 1 https://github.com/Kaede-Rukawa/ego_planner_ros_humble.git third_party/ego_planner_ros_humble \
        || git clone --depth 1 https://ghfast.top/https://github.com/Kaede-Rukawa/ego_planner_ros_humble.git third_party/ego_planner_ros_humble
    fi
fi

echo "[6.46/6] py_trees (E10 行为树, 纯 Python)..."
/usr/bin/python3 -m pip install --user --quiet py_trees 2>/dev/null || python3 -m pip install --quiet py_trees

if [ "$NEED_VIO" = "1" ]; then
    echo "[6.47/6] VINS-Fusion ROS2 (E6 VIO, 锁定 commit 8993f559)..."
    if [ ! -d third_party/vins_fusion_ros2 ]; then
        git clone --depth 1 https://github.com/fanhong-li/VINS-Fusion-ROS2-Humble.git third_party/vins_fusion_ros2 \
        || git clone --depth 1 https://ghfast.top/https://github.com/fanhong-li/VINS-Fusion-ROS2-Humble.git third_party/vins_fusion_ros2
    fi
    # 系统 Ceres 无 CUDA 后端 → 补丁 0017 固定 DENSE_SCHUR
    git -C third_party/vins_fusion_ros2 apply "$ROOT/patches/0017-vins-ceres-cpu-only.patch" 2>/dev/null || echo "  补丁17已应用, 跳过"
# B9/B10: odom_visualization 硬编码 ROS1 时代 .so + 缺 package.xml 依赖
if [ -d third_party/ego_planner_ros_humble ]; then
    git -C third_party/ego_planner_ros_humble apply "$ROOT/patches/0023-ego-odom-visualization-clean-build.patch" 2>/dev/null || echo "  补丁23已应用, 跳过"
fi
fi

echo "[6.48/6] px4-ros2-interface-lib (E11, 锁定 release/1.16 b87cc26)..."
if [ ! -d third_party/px4_ros2_interface ]; then
    git clone --depth 1 --branch release/1.16 https://github.com/Auterion/px4-ros2-interface-lib.git third_party/px4_ros2_interface \
    || git clone --depth 1 --branch release/1.16 https://ghfast.top/https://github.com/Auterion/px4-ros2-interface-lib.git third_party/px4_ros2_interface
fi
# px4_msgs 1.15 缺 lat_lon_valid/alt_valid -> 补丁 0018
git -C third_party/px4_ros2_interface apply "$ROOT/patches/0018-px4-ros2-iface-msgs115.patch" 2>/dev/null || echo "  补丁18已应用, 跳过"

# B5–B11: 这些是 ros_gz_bridge / camera_models / point_lio 的构建依赖，
# Ubuntu 22.04 + Humble 的默认安装里没有，缺一个就会 CMake 失败。
# 脚本不代替你装系统包（需要 sudo），这里明确列出：
cat <<'DEPS'
------------------------------------------------------------------
如果下面这些包没装，构建会分别报 CMake 找不到：
  ros-humble-actuator-msgs ros-humble-gps-msgs ros-humble-vision-msgs
  ros-humble-pcl-ros ros-humble-tf2-geometry-msgs
  libceres-dev libeigen3-dev
一条命令装齐：
  sudo apt install -y ros-humble-actuator-msgs ros-humble-gps-msgs \
       ros-humble-vision-msgs ros-humble-pcl-ros ros-humble-tf2-geometry-msgs \
       libceres-dev libeigen3-dev
（C3：窗口操作与录屏还需要 xdotool wmctrl imagemagick）
------------------------------------------------------------------
DEPS

echo "[6.5/6] ros_gz 源码 (仅 xtd2 平台需要; 二进制包只支持 Fortress, Harmonic 需源码编译)..."
if [ ! -d third_party/ros_gz ]; then
    git clone --depth 1 -b humble https://github.com/gazebosim/ros_gz.git third_party/ros_gz \
    || git clone --depth 1 -b humble https://ghfast.top/https://github.com/gazebosim/ros_gz.git third_party/ros_gz
fi
# 若已装 gz-harmonic (bash scripts/install_gz_harmonic.sh), 按 Harmonic 编译桥接:
if gz sim --version 2>/dev/null | grep -q "Gazebo Sim"; then
    ( source /opt/ros/humble/setup.bash && cd ros2_ws \
      && GZ_VERSION=harmonic colcon build --symlink-install \
           --base-paths src ../third_party/XTDrone2 ../third_party/ros_gz \
           --packages-up-to ros_gz_bridge ros_gz_sim ros_gz_image )
    # PX4 需重配置以编译 gz_bridge 模块 (依赖 gz-transport13)
    ( cd PX4-Autopilot && cmake -B build/px4_sitl_default && ninja -C build/px4_sitl_default -j"$NPROC" )
fi

# 清理"包搬过家"留下的失效缓存。
#   现象：CMake Error: The source ".../src/livox_ros_driver2_stub/CMakeLists.txt"
#         does not match the source ".../third_party/livox_ros_driver2_stub/..." used to generate cache
#   原因：包目录移动过，ros2_ws/build/<pkg>/CMakeCache.txt 仍记着旧路径，
#        CMake 拒绝在同一 build 目录里换源 → 该包失败 → 其余包被 colcon 中止(SIGINT)。
echo "[6.1/6] 检查失效的构建缓存（包目录搬家/被删）..."
for d in ros2_ws/build/*/; do
    [ -f "$d/CMakeCache.txt" ] || continue
    _src=$(grep -m1 '^CMAKE_HOME_DIRECTORY:INTERNAL=' "$d/CMakeCache.txt" 2>/dev/null | cut -d= -f2-)
    if [ -n "$_src" ] && [ ! -d "$_src" ]; then
        _pkg=$(basename "$d")
        echo "  - $_pkg: 缓存指向已不存在的 $_src，删除后重建"
        rm -rf "$d" "ros2_ws/install/$_pkg"
    fi
done

if [ "$FRESH_BUILD" = "1" ]; then
    echo "[6.2/6] --fresh-build: 清空 ros2_ws/build 与 install 后重编"
    rm -rf ros2_ws/build ros2_ws/install ros2_ws/log
fi

# 按档位拼装 base-paths：只构建已安装的部分（缺目录时 colcon 会报错）
BASE_PATHS=(src ../third_party/XTDrone2 ../third_party/px4_ros2_interface)
[ "$NEED_LIO" = "1" ] && BASE_PATHS+=(../third_party/point_lio_ros2)
[ "$NEED_EGO" = "1" ] && BASE_PATHS+=(
    ../third_party/ego_planner_ros_humble/src/planner
    ../third_party/ego_planner_ros_humble/src/uav_simulator/Utils)
[ "$NEED_VIO" = "1" ] && BASE_PATHS+=(../third_party/vins_fusion_ros2)

( source /opt/ros/humble/setup.bash \
  && cd ros2_ws && colcon build --symlink-install \
       --base-paths "${BASE_PATHS[@]}" \
       --cmake-args -DCMAKE_EXE_LINKER_FLAGS="-fuse-ld=gold" )

echo ""
echo "================ 复现完成（profile=$PROFILE）================"
echo "启动仿真: bash scripts/run_simulation.sh"
echo "手动启动 Agent 需要: export LD_LIBRARY_PATH=\$HOME/.local/lib:\$LD_LIBRARY_PATH"
