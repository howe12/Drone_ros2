#!/usr/bin/env bash
# 启动 Drone_ros2 Web 平台
#
#   bash scripts/start_platform.sh              # 默认 8091 端口, 自动选空闲端口
#   bash scripts/start_platform.sh 8123         # 指定端口
#   PORT=8123 NO_BROWSER=1 bash scripts/start_platform.sh
#
# 做的事:
#   1. source ROS2 + 工作空间（遥测/指令都走 ROS2）
#   2. 确认 DISPLAY（平台要把仿真作为子进程拉起；无桌面时可加 HEADLESS=1）
#   3. 端口被占用时自动往后找空闲端口
#   4. 起服务并等到 /api/state 可访问, 打印地址（默认自动打开浏览器）
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

PORT_ARG="${1:-${PORT:-8091}}"
NO_BROWSER="${NO_BROWSER:-0}"
export DISPLAY="${DISPLAY:-:0}"

# ---- 环境 ----
set +u
source /opt/ros/humble/setup.bash || { echo "✗ 找不到 /opt/ros/humble/setup.bash"; exit 1; }
[ -f "$ROOT/ros2_ws/install/setup.bash" ] && source "$ROOT/ros2_ws/install/setup.bash"
set -u

if ! /usr/bin/python3 -c "import aiohttp" 2>/dev/null; then
  echo "✗ 缺少 python3-aiohttp: /usr/bin/python3 -m pip install --user aiohttp"; exit 1
fi

# ---- 选端口 ----
port="$PORT_ARG"
for _ in $(seq 1 20); do
  (ss -ltn 2>/dev/null | grep -q ":$port ") || break
  port=$((port + 1))
done
if ss -ltn 2>/dev/null | grep -q ":$port "; then
  echo "✗ 找不到空闲端口（从 $PORT_ARG 往后试了 20 个）"; exit 1
fi

# ---- 起服务 ----
mkdir -p logs
LOG="$ROOT/logs/platform_app.log"
: > "$LOG"
echo "== 启动平台: 端口 $port, DISPLAY=$DISPLAY"
nohup /usr/bin/python3 -u platform/app.py --port "$port" >> "$LOG" 2>&1 &
PID=$!

ready=0
for _ in $(seq 1 30); do
  sleep 1
  if curl -s -m 2 "http://127.0.0.1:$port/api/state" >/dev/null 2>&1; then ready=1; break; fi
  kill -0 "$PID" 2>/dev/null || break
done

if [ "$ready" -ne 1 ]; then
  echo "✗ 启动失败, 日志尾部:"
  tail -20 "$LOG"
  exit 1
fi

URL="http://127.0.0.1:$port/"
echo "✓ 平台已就绪: $URL   (pid $PID)"
echo
echo "  界面里可以直接:"
echo "    · 选世界 -> 启动世界   启动仿真（勾无头则不开 Gazebo 窗口）"
echo "    · 点任务卡片          跑一次判定（约 3-5 分钟）"
echo "    · 右上角              显示遥测频率与视频流 fps/KB/s"
echo
echo "  停止: kill $PID    或   bash scripts/clean_sim.sh"
echo "  日志: tail -f logs/platform_app.log"

if [ "$NO_BROWSER" != "1" ] && command -v xdg-open >/dev/null 2>&1; then
  (DISPLAY="$DISPLAY" xdg-open "$URL" >/dev/null 2>&1 &) || true
fi
