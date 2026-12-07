#!/usr/bin/env bash
# 容器入口：拉起 Xvfb（静默模式的虚拟显示）→ 启动平台
set -u
cd /opt/drone_ros2

# 静默模式需要 :99；容器里没有真实显示器，必须自备 Xvfb
if ! pgrep -f "Xvfb :99" >/dev/null 2>&1; then
    Xvfb :99 -screen 0 1280x1024x24 >/tmp/xvfb.log 2>&1 &
    sleep 1
fi

set +u
source /opt/ros/humble/setup.bash
[ -f ros2_ws/install/setup.bash ] && source ros2_ws/install/setup.bash
set -u

export DISPLAY=:99
exec /usr/bin/python3 -u platform/app.py --port "${PORT:-8091}"
