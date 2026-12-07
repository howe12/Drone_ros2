#!/usr/bin/env bash
# 打一个"预构建工作区"压缩包：解压即用，不需要重新编译、不需要联网装依赖
#
#   bash scripts/pack_release.sh                # 默认：去掉构建中间产物与文档素材
#   bash scripts/pack_release.sh --with-build   # 含 ros2_ws/build（包更大，但秒级可跑）
#   bash scripts/pack_release.sh --slim         # 最小：不含 weights/videos/screenshots
#
# 产物: dist/drone_ros2_<日期>.tar.gz
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

WITH_BUILD=0
SLIM=0
for a in "$@"; do
    case "$a" in
        --with-build) WITH_BUILD=1 ;;
        --slim) SLIM=1 ;;
    esac
done

OUT_DIR="$ROOT/dist"
mkdir -p "$OUT_DIR"
STAMP=$(date +%Y%m%d)
OUT="$OUT_DIR/drone_ros2_${STAMP}.tar.gz"

# ---- 排除清单：只排"可再生成 / 与本机绑定"的东西 ----
EXCLUDES=(
    --exclude=./.git
    --exclude=./dist
    --exclude=./logs
    --exclude=./ros2_ws/log
    --exclude=./third_party/*/.git
    --exclude=./PX4-Autopilot/.git
    --exclude=./PX4-Autopilot/build
    --exclude=./PX4-Autopilot/Tools/simulation/gazebo-classic
    --exclude=./PX4-Autopilot/Tools/simulation/jmavsim
    --exclude=./PX4-Autopilot/Tools/simulation/flightgear
    --exclude=./PX4-Autopilot/Tools/simulation/jsbsim
)
[ "$WITH_BUILD" -eq 0 ] && EXCLUDES+=(--exclude=./ros2_ws/build)
[ "$SLIM" -eq 1 ] && EXCLUDES+=(
    --exclude=./weights --exclude=./videos --exclude=./screenshots
    --exclude=./third_party/point_lio_ros2
    --exclude=./third_party/vins_fusion_ros2
    --exclude=./third_party/ego_planner_ros_humble
)

echo "== 打包（排除 .git / 构建中间产物 / 未使用的 PX4 仿真器）..."
tar -czf "$OUT" "${EXCLUDES[@]}" -C "$ROOT" . 2>/dev/null || {
    echo "打包失败"; exit 1;
}

SIZE=$(du -h "$OUT" | cut -f1)
echo "== 完成: $OUT ($SIZE)"
echo
echo "对方机器上:"
echo "  mkdir -p ~/Drone_ros2 && tar -xzf $(basename "$OUT") -C ~/Drone_ros2"
echo "  cd ~/Drone_ros2"
if [ "$WITH_BUILD" -eq 0 ]; then
    echo "  # 没有带 build，需要重新编译一次（约 10–20 分钟）"
    echo "  source /opt/ros/humble/setup.bash && cd ros2_ws && colcon build --symlink-install --base-paths src ../third_party/XTDrone2 ../third_party/px4_ros2_interface"
fi
echo "  bash scripts/start_platform.sh"
