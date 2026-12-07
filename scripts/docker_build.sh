#!/usr/bin/env bash
# 构建 Drone_ros2 平台镜像，并导出成 tar（给没有网络的机器/测试机用）
#
#   bash scripts/docker_build.sh              # 构建 + 导出 tar
#   bash scripts/docker_build.sh --no-save    # 只构建，不导出
#
# 产物: dist/drone_ros2_platform_<日期>.tar
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

SAVE=1
[ "${1:-}" = "--no-save" ] && SAVE=0

if ! command -v docker >/dev/null 2>&1; then
    echo "✗ 没装 docker。Ubuntu: sudo apt install docker.io；Windows 侧装 Docker Desktop + WSL2 集成"
    exit 1
fi

IMG="drone_ros2_platform:$(date +%Y%m%d)"
echo "== 构建镜像 $IMG（首次约 40–60 分钟，需要能访问 apt/ROS/GitHub）"
docker build -t "$IMG" -t drone_ros2_platform:latest -f Dockerfile .

SIZE=$(docker image inspect "$IMG" --format '{{.Size}}' | awk '{printf "%.1f", $1/1024/1024/1024}')
echo "== 镜像大小: ${SIZE} GB"

if [ "$SAVE" -eq 1 ]; then
    mkdir -p dist
    OUT="dist/drone_ros2_platform_$(date +%Y%m%d).tar"
    echo "== 导出到 $OUT（压缩后通常 2–3 GB，导出需要几分钟）"
    docker save "$IMG" -o "$OUT"
    gzip -1 "$OUT" &
    wait
    echo "== 完成: ${OUT}.gz  ($(du -h "${OUT}.gz" | cut -f1))"
    echo
    echo "对方机器上执行:"
    echo "  gunzip ${OUT}.gz && docker load -i ${OUT%.gz}"
    echo "  docker run -d --name drone --network host drone_ros2_platform:latest"
    echo "  浏览器打开 http://127.0.0.1:8091/"
fi
