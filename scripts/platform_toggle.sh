#!/usr/bin/env bash
# 一键切换：没跑就启动，在跑就关闭（给桌面图标用）
#
#   bash scripts/platform_toggle.sh
#
# 不弹终端：结果用桌面通知显示，启动成功后自动打开浏览器。
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

notify() {  # notify 标题 内容
  if command -v notify-send >/dev/null 2>&1; then
    notify-send -a "Drone_ros2" -i video-display "$1" "$2" >/dev/null 2>&1 || true
  fi
}

PID=$(pgrep -f "platform/ap[p].py" | head -1)

if [ -n "$PID" ]; then
  # ---------- 关闭 ----------
  notify "正在关闭仿真平台…" "请稍候"
  bash "$ROOT/scripts/stop_platform.sh" >/dev/null 2>&1
  if pgrep -f "platform/ap[p].py" >/dev/null 2>&1; then
    notify "关闭失败" "请查看 logs/platform_app.log"
    exit 1
  fi
  notify "仿真平台已关闭" "端口与仿真进程均已清理"
  exit 0
fi

# ---------- 启动 ----------
notify "正在启动仿真平台…" "约 10 秒后自动打开浏览器"
OUT=$(NO_BROWSER=1 bash "$ROOT/scripts/start_platform.sh" 2>&1)
URL=$(cat "$ROOT/logs/platform_url.txt" 2>/dev/null)

if pgrep -f "platform/ap[p].py" >/dev/null 2>&1 && [ -n "$URL" ]; then
  notify "仿真平台已就绪" "$URL"
  command -v xdg-open >/dev/null 2>&1 && (xdg-open "$URL" >/dev/null 2>&1 &)
else
  msg=$(echo "$OUT" | tail -3 | tr '\n' ' ')
  notify "启动失败" "${msg:-请查看 logs/platform_app.log}"
  exit 1
fi
