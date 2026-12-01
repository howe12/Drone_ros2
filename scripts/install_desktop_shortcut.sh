#!/usr/bin/env bash
# 把「Drone_ros2 仿真平台」装到桌面和应用菜单（双击即可启停）
#
#   bash scripts/install_desktop_shortcut.sh            # 安装
#   bash scripts/install_desktop_shortcut.sh --remove   # 卸载
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/packaging/drone_ros2_platform.desktop"
DESK_DIR="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
APP_DIR="$HOME/.local/share/applications"

if [ ! -f "$SRC" ]; then
  echo "✗ 找不到 $SRC"; exit 1
fi

if [ "${1:-}" = "--remove" ]; then
  rm -f "$DESK_DIR/drone_ros2_platform.desktop" "$APP_DIR/drone_ros2_platform.desktop"
  command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database "$APP_DIR" >/dev/null 2>&1
  echo "✓ 已移除桌面与应用菜单里的快捷方式"
  exit 0
fi

chmod +x "$ROOT/scripts/platform_toggle.sh" "$ROOT/scripts/start_platform.sh" "$ROOT/scripts/stop_platform.sh"
mkdir -p "$APP_DIR" "$DESK_DIR"
install -m 755 "$SRC" "$APP_DIR/drone_ros2_platform.desktop"
install -m 755 "$SRC" "$DESK_DIR/drone_ros2_platform.desktop"

# GNOME 需要标记为"可信"才能双击直接运行（没有 gio 元数据时 chmod +x 通常也够）
command -v gio >/dev/null 2>&1 && gio set "$DESK_DIR/drone_ros2_platform.desktop" metadata::trusted true >/dev/null 2>&1 || true
command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database "$APP_DIR" >/dev/null 2>&1

echo "✓ 已安装："
echo "   桌面:     $DESK_DIR/drone_ros2_platform.desktop"
echo "   应用菜单: $APP_DIR/drone_ros2_platform.desktop"
echo
echo "  双击桌面图标即可：未运行 -> 启动并打开浏览器；已运行 -> 关闭"
echo "  卸载: bash scripts/install_desktop_shortcut.sh --remove"
