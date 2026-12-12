#!/usr/bin/env bash
# 构建失败诊断：把 colcon 的"一堆 aborted"还原成"真正第一个错误"
#
#   bash scripts/diagnose_build.sh
#
# 背景：colcon 的汇总信息形如
#   7 packages aborted: camera_models plan_env px4_msgs ...
#   5 packages had stderr output: ...
#   31 packages not processed
# 其中 "aborted" 表示"依赖的包失败了、于是没继续"，**不是 7 个独立错误**。
# 真正要看的只有第一处 Failed <<< 的 stderr.log。
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT" || exit 1
LOG="$ROOT/ros2_ws/log"

echo "================ 1. 资源（最常见原因） ================"
echo "-- 磁盘："
df -h / "$ROOT" 2>/dev/null | awk 'NR==1 || !seen[$0]++'
echo "-- 内存："
free -h 2>/dev/null | head -3
echo "-- OOM 击杀记录（看有没有 Killed process）："
( dmesg 2>/dev/null || sudo -n dmesg 2>/dev/null ) | grep -iE "killed process|out of memory" | tail -5 || echo "   (读不到 dmesg 或没有 OOM 记录)"
echo "-- 并行度：CPU=$(nproc) 核"
echo

echo "================ 2. 最近的构建目录 ================"
LATEST="$(ls -dt "$LOG"/build_* 2>/dev/null | head -1)"
[ -z "${LATEST:-}" ] && [ -d "$LOG/latest_build" ] && LATEST="$LOG/latest_build"
echo "  最新: ${LATEST:-（无）}"
[ -z "${LATEST:-}" ] && { echo "还没构建过？先跑 bash scripts/setup_workspace.sh"; exit 0; }

echo
echo "================ 3. 失败包清单 ================"
FAILED=()
for d in "$LATEST"/*/; do
    pkg="$(basename "$d")"
    # colcon 在失败的包目录里留 stderr.log；成功的包 stderr 为空或只有警告
    if grep -qE "CMake Error|error:|Error [0-9]+|fatal error|No such file|cannot find" \
            "$d/stderr.log" 2>/dev/null; then
        FAILED+=("$pkg")
    fi
done
if [ ${#FAILED[@]} -eq 0 ]; then
    echo "  没有找到含报错的 stderr.log（可能失败发生在更早的构建轮次）"
    echo "  可用: ls -t $LOG/latest_build | head"
else
    printf '  失败包: %s\n' "${FAILED[*]}"
fi

echo
echo "================ 4. 每个失败包的前几行错误 ================"
for pkg in "${FAILED[@]:-}"; do
    echo "-------------------------------------------- $pkg"
    grep -nE "CMake Error|error:|Error [0-9]+|fatal error|No such file|Could not find|not found" \
        "$LATEST/$pkg/stderr.log" 2>/dev/null | head -6
done

echo
echo "================ 5. 常见缺依赖对照 ================"
check_pkg() {
    if dpkg -s "$1" >/dev/null 2>&1; then echo "  ✓ $1"; else echo "  ✗ $1   ← 缺失，会直接导致对应包 CMake 失败"; fi
}
for p in libceres-dev ros-humble-pcl-ros ros-humble-actuator-msgs \
         ros-humble-gps-msgs ros-humble-vision-msgs ros-humble-ros-gz-sim \
         ros-humble-rosidl-default-generators; do
    check_pkg "$p"
done
echo
echo "一条命令补齐："
echo "  sudo apt install -y libceres-dev ros-humble-pcl-ros ros-humble-actuator-msgs \\"
echo "       ros-humble-gps-msgs ros-humble-vision-msgs ros-humble-ros-gz-sim \\"
echo "       ros-humble-rosidl-default-generators"
echo

echo "================ 6. 建议的下一步 ================"
cat <<'TIP'
如果第 1 节显示内存不足/有 OOM 记录：
  # 降低并行度重编（最省事）
  source /opt/ros/humble/setup.bash
  cd ros2_ws && colcon build --symlink-install \
      --base-paths src ../third_party/XTDrone2 ../third_party/px4_ros2_interface \
      --parallel-workers 2 --executor sequential

如果某个包单独报"缺 xxx"：
  # 先只编它，看完整错误
  colcon build --packages-select <包名> --event-handlers console_direct+

如果磁盘满了：
  bash scripts/clean_sim.sh        # 同时清 .ulg 飞行日志
  docker system prune -af          # 若用过 docker
TIP
