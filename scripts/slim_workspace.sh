#!/usr/bin/env bash
# 工作区瘦身：清掉"不是项目必需"的空间
#
#   bash scripts/slim_workspace.sh --dry-run     # 只报告能省多少，不动手
#   bash scripts/slim_workspace.sh               # 执行安全项（apt 缓存/journal/build）
#   bash scripts/slim_workspace.sh --aggressive  # 额外删 .git、未用第三方、权重/视频
#
# 设计原则：默认只删"可再生成"或"与运行无关"的东西；
#           --aggressive 才动 .git 和未被 platform 档使用的第三方。
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

DRY=0
AGGRESSIVE=0
for a in "$@"; do
    case "$a" in
        --dry-run) DRY=1 ;;
        --aggressive) AGGRESSIVE=1 ;;
    esac
done

before=$(df -B1M --output=avail / | tail -1 | tr -d ' ')
report() { echo "  - $1  ($2)"; }

echo "== 当前可回收项"

# 1) apt 缓存
apt_cache=$({ du -sm /var/cache/apt/archives 2>/dev/null || true; } | awk '{s+=$1} END{print s+0}')
if [ "${apt_cache:-0}" -gt 10 ]; then report "apt 缓存" "${apt_cache} MB"; fi
# 2) journal
journal=$(journalctl --disk-usage 2>/dev/null | grep -oE '[0-9.]+[GM]' | sed -n '1p' || true)
if [ -n "${journal:-}" ]; then report "systemd journal（可压到 100M）" "$journal"; fi
# 3) 构建中间产物
build=$({ du -sm ros2_ws/build 2>/dev/null || true; } | awk '{s+=$1} END{print s+0}')
if [ "${build:-0}" -gt 50 ]; then report "ros2_ws/build（可重建）" "${build} MB"; fi
px4build=$({ du -sm PX4-Autopilot/build 2>/dev/null || true; } | awk '{s+=$1} END{print s+0}')
if [ "${px4build:-0}" -gt 50 ]; then report "PX4 build（可重建，但重建很慢）" "${px4build} MB"; fi
# 4) 未使用的第三方（platform 档用不到）
for d in third_party/point_lio_ros2 third_party/vins_fusion_ros2 third_party/ego_planner_ros_humble; do
    if [ -d "$d" ]; then report "$d（仅 SLAM/VIO/E7 用）" "$(du -sh "$d" | cut -f1)"; fi
done
# 5) 文档素材与权重
for d in weights videos screenshots; do
    if [ -d "$d" ]; then report "$d（文档/视觉场景用）" "$(du -sh "$d" | cut -f1)"; fi
done
# 6) git 历史
if [ -d .git ]; then report ".git 历史（测试机可删）" "$(du -sh .git | cut -f1)"; fi

if [ "$DRY" -eq 1 ]; then
    echo "== --dry-run：未做任何修改"
    exit 0
fi

echo "== 开始清理"
if [ "${apt_cache:-0}" -gt 10 ]; then sudo apt clean || true; echo "  ✓ apt 缓存已清"; fi
if command -v journalctl >/dev/null 2>&1; then
    sudo journalctl --vacuum-size=100M >/dev/null 2>&1 && echo "  ✓ journal 压到 100M"
fi

if [ "${build:-0}" -gt 50 ]; then
    echo "  注意：--symlink-install 构建时 install/ 链接到 build/，删 build 会让工作区失效"
    echo "        要安全删除，请先用非 symlink 方式重建："
    echo "        cd ros2_ws && colcon build --base-paths src ../third_party/XTDrone2 ../third_party/px4_ros2_interface"
    echo "        然后: rm -rf ros2_ws/build"
fi

if [ "$AGGRESSIVE" -eq 1 ]; then
    rm -rf .git && echo "  ✓ 已删 .git（不再有版本历史）"
    for d in third_party/point_lio_ros2 third_party/vins_fusion_ros2 third_party/ego_planner_ros_humble; do
        [ -d "$d" ] && { rm -rf "$d"; echo "  ✓ 已删 $d"; }
    done
    for d in weights videos screenshots; do
        [ -d "$d" ] && { rm -rf "$d"; echo "  ✓ 已删 $d"; }
    done
fi

after=$(df -B1M --output=avail / | tail -1 | tr -d ' ')
echo "== 释放: $((after - before)) MB（剩余可用 ${after} MB）"
echo
echo "提示：WSL 的 vhdx 不会自动缩小，真正回收 Windows 磁盘要："
echo "  wsl --shutdown"
echo "  wsl --manage Ubuntu-22.04 --set-sparse true    # Win11 22H2+"
