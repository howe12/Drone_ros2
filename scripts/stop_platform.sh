#!/usr/bin/env bash
# 关闭 Drone_ros2 Web 平台
#
#   bash scripts/stop_platform.sh            # 关平台 + 停它启动的仿真（不动命令行仿真）
#   bash scripts/stop_platform.sh 8093       # 指定端口
#   bash scripts/stop_platform.sh --all      # 额外做一次全局清理（会停掉命令行起的仿真，谨慎）
#
# 顺序很重要：
#   1. 先通过 API 停仿真（平台会 kill 自己的进程组 + 清遗留遥控节点）
#   2. 再停平台进程
#   3. 最后（仅 --all）才调 clean_sim.sh 做全局清理
# 这样默认行为不会碰到你在命令行启动的仿真。
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

PORT=""
DO_ALL=0
for a in "$@"; do
  case "$a" in
    --all) DO_ALL=1 ;;
    [0-9]*) PORT="$a" ;;
  esac
done

# ---- 找平台进程 ----
pids=""
if [ -n "$PORT" ]; then
  pids=$(ss -ltnp 2>/dev/null | grep ":$PORT " | grep -oE 'pid=[0-9]+' | cut -d= -f2 | sort -u)
fi
if [ -z "$pids" ]; then
  pids=$(pgrep -f "platform/ap[p].py" | tr '\n' ' ')
fi

if [ -z "$pids" ]; then
  echo "没有发现运行中的平台进程"
  [ "$DO_ALL" -eq 0 ] && exit 0
else
  # ---- 1. 先停仿真（通过 API，失败也无所谓）----
  for p in $pids; do
    port=$(ss -ltnp 2>/dev/null | grep "pid=$p," | grep -oE ':(80|81|82|83|84)[0-9]{2} ' | tr -d ': ' | head -1)
    [ -z "$port" ] && continue
    echo "== 停止平台 $p 上的仿真 (端口 $port)"
    curl -s -m 25 -X POST "http://127.0.0.1:$port/api/sim/stop" >/dev/null 2>&1
  done

  # ---- 2. 停平台进程 ----
  for p in $pids; do
    echo "== 停止平台进程 pid=$p"
    kill "$p" 2>/dev/null || true
  done
  for _ in $(seq 1 10); do
    alive=0
    for p in $pids; do kill -0 "$p" 2>/dev/null && alive=1; done
    [ "$alive" -eq 0 ] && break
    sleep 0.5
  done
  for p in $pids; do
    kill -0 "$p" 2>/dev/null && { echo "   强制结束 pid=$p"; kill -9 "$p" 2>/dev/null || true; }
  done
fi

# ---- 3. 清理平台自己留下的东西（Xvfb :99 / 标记过的进程）----
xvfb=$(pgrep -f "Xvf[b] :99" | head -1)
if [ -n "$xvfb" ]; then
  kill -9 "$xvfb" 2>/dev/null && echo "== 已停 Xvfb :99 (pid=$xvfb)"
fi

# 清理带 DRONE_PLATFORM=1 标记的残留仿真/遥控进程（不认识命令行起的）
stale=0
for pid in /proc/[0-9]*; do
  p=${pid#/proc/}
  grep -qa "DRONE_PLATFORM=1" "/proc/$p/environ" 2>/dev/null || continue
  cmd=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null)
  case "$cmd" in
    *run_simulation.sh*|*px4_sitl_default*|*"gz sim"*|*MicroXRCEAgent*|*web_teleop*)
      kill -9 "$p" 2>/dev/null && stale=$((stale+1)) ;;
  esac
done
[ "$stale" -gt 0 ] && echo "== 清理了 $stale 个平台遗留进程"

# ---- 4. 可选：全局清理 ----
if [ "$DO_ALL" -eq 1 ]; then
  echo "== --all: 执行全局清理（会停掉命令行启动的仿真）"
  bash "$ROOT/scripts/clean_sim.sh" --quiet || true
fi

echo
echo "== 检查残留:"
left_plat=$(pgrep -cf "platform/ap[p].py" || true)
left_gz=$(pgrep -cf "rub[y].*gz sim" || true)
left_px4=$(pgrep -cf "px4_sitl_default/bin/px4" || true)
left_xvfb=$(pgrep -cf "Xvf[b] :99" || true)
echo "   平台进程: ${left_plat:-0}   Xvfb:99: ${left_xvfb:-0}"
echo "   gz 进程: ${left_gz:-0}     px4 进程: ${left_px4:-0}"
# 80xx 端口里可能还有别的服务（本机 8090/8098/8099 就不是本平台的），单独列出
others=$(ss -ltnp 2>/dev/null | grep -E ':(809[0-9]) ' | grep -oE 'pid=[0-9]+' | cut -d= -f2 | sort -u \
         | while read -r q; do cmd=$(tr '\0' ' ' < "/proc/$q/cmdline" 2>/dev/null); \
             case "$cmd" in *platform/ap[p].py*) ;; *) echo "     pid=$q ${cmd:0:60}" ;; esac; done)
[ -n "$others" ] && echo "   注意: 以下 80xx 端口不是本平台（未处理）:" && echo "$others"
if [ "${left_plat:-0}" = "0" ] && [ "${left_gz:-0}" = "0" ] && [ "${left_px4:-0}" = "0" ]; then
  echo "✓ 平台与仿真都已关闭"
else
  echo "提示: 仍有进程在跑，若确认不需要可执行: bash scripts/stop_platform.sh --all"
fi
