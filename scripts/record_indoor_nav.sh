#!/usr/bin/env bash
# 录制室内自主导航视频（带目标点自检）
#
#   bash scripts/record_indoor_nav.sh [世界] [机型]
#   环境变量:
#     TARGET_X / TARGET_Y / TARGET_Z   目标点（默认 5.0 / 4.0 / 1.5，大厅空地）
#     HALL_HALF                        大厅半边长（默认 10.0）
#     CEIL                             天花板高度（默认 4.6）
#     REC_SECONDS                      录制时长（默认 85）
#
# 产出: videos/indoor_hall.navigation.mp4 + .gif
#
# 自检（不通过就拒绝起飞，退出码 3）:
#   - 目标点必须在大厅内部，且离墙 ≥ 1.5 m
#   - 目标高度必须低于天花板 ≥ 0.6 m
# 教训:
#   1. 目标点压在家具上时"障碍最小距离"会接近 0（第一次把终点设在托盘上）
#   2. 起飞高度超过天花板会被顶住不动
#   3. 不录 Gazebo 窗口会录到浏览器；不跟随镜头则看不到飞机
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
WORLD="${1:-indoor_hall}"
MODEL="${2:-gz_x500_depth}"
TX="${TARGET_X:-5.0}"; TY="${TARGET_Y:-4.0}"; TZ="${TARGET_Z:-1.5}"
HALL_HALF="${HALL_HALF:-10.0}"; CEIL="${CEIL:-4.6}"
SECS="${REC_SECONDS:-85}"
WALL_T=0.3
export DISPLAY="${DISPLAY:-:0}"
mkdir -p videos logs/grade

/usr/bin/python3 - "$TX" "$TY" "$TZ" "$HALL_HALF" "$CEIL" "$WALL_T" <<'PY'
import sys
tx, ty, tz, half, ceil, wall = (float(x) for x in sys.argv[1:7])
inner = half - wall/2.0
ok = True
print(f'大厅内表面 ±{inner:.2f} m，天花板 {ceil:.2f} m')
print(f'目标点 ({tx}, {ty}, {tz})')
if abs(tx) > inner - 1.5 or abs(ty) > inner - 1.5:
    print(f'✗ 目标离墙不足 1.5 m（|x|={abs(tx):.2f}, |y|={abs(ty):.2f}）'); ok = False
if tz > ceil - 0.6:
    print(f'✗ 目标高度距天花板不足 0.6 m（余 {ceil-tz:.2f}）'); ok = False
if ok:
    print(f'✓ 目标自检通过（离墙 {inner-abs(tx):.2f}/{inner-abs(ty):.2f} m）')
sys.exit(0 if ok else 3)
PY
[ $? -ne 0 ] && { echo; echo "✗ 目标点自检未通过，拒绝起飞。"; exit 3; }

set +u
source /opt/ros/humble/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u
export PATH="$HOME/.local/bin:/usr/bin:$PATH"
export LD_LIBRARY_PATH="$HOME/.local/lib:${LD_LIBRARY_PATH:-}"

bash scripts/clean_sim.sh --quiet

echo "== 启动仿真栈 ($MODEL / $WORLD)"
env DISPLAY="$DISPLAY" SPAWN_X=0 SPAWN_Y=0 SPAWN_Z=0.3 \
  bash scripts/run_simulation.sh xtd2 "$MODEL" "$WORLD" > logs/grade/indoor_nav_stack.log 2>&1 &
for _ in $(seq 1 40); do
  sleep 5
  timeout 5 ros2 topic list 2>/dev/null | grep -q "fmu/out/vehicle_status" && break
done
timeout 5 ros2 topic list 2>/dev/null | grep -q "fmu/out/vehicle_status" || {
  echo "  ✗ 仿真栈未就绪"; bash scripts/clean_sim.sh --quiet; exit 1; }
echo "  PX4 就绪"

WID=$(/usr/bin/python3 tools/raise_gz_window.py --wait 40 2>/dev/null | awk '{print $1}')
[ -z "${WID:-}" ] && { echo "  ✗ 未找到 Gazebo 窗口"; bash scripts/clean_sim.sh --quiet; exit 1; }

echo "== 启动反应式规划器（目标 $TX,$TY,$TZ）"
NS="/${MODEL#gz_}_0"
ros2 run drone_sim planner_reactive --ros-args -p px4_ns:="$NS" \
  -p target_x:="$TX" -p target_y:="$TY" -p target_z:="$TZ" \
  > logs/grade/indoor_nav_node.log 2>&1 &
NAV=$!

# 等真正升空再开录（否则录到地面静止画面）
echo "== 等待升空 ..."
airborne=0
for _ in $(seq 1 40); do
  sleep 2
  z=$(timeout 6 ros2 topic echo "$NS/fmu/out/vehicle_local_position" --once 2>/dev/null | awk '/^z:/{print $2;exit}')
  arm=$(timeout 6 ros2 topic echo "$NS/fmu/out/vehicle_status" --once 2>/dev/null | awk '/^arming_state:/{print $2;exit}')
  if [ -n "${z:-}" ] && [ "${arm:-}" = "2" ]; then
    alt=$(awk -v z="$z" 'BEGIN{printf "%.2f", -z}')
    awk -v a="$alt" 'BEGIN{exit !(a>0.8)}' && { echo "  ✓ 已升空 ${alt}m"; airborne=1; break; }
  fi
done
[ "$airborne" -ne 1 ] && {
  echo "  ✗ 未升空, 放弃录制"; kill -INT "$NAV" 2>/dev/null || true
  bash scripts/clean_sim.sh --quiet; exit 2; }

for _ in $(seq 1 8); do
  if timeout 5 gz service -s /gui/follow --reqtype gz.msgs.StringMsg \
       --reptype gz.msgs.Boolean --timeout 2000 --req "data: \"${NS#/}\"" >/dev/null 2>&1; then
    echo "  镜头跟随: ${NS#/}"; break
  fi
  sleep 2
done

echo "== 录制（窗口 $WID, ${SECS}s）"
ffmpeg -loglevel error -nostdin -y -f x11grab -window_id "$WID" -framerate 12 \
  -i "$DISPLAY" -pix_fmt yuv420p -c:v libx264 -preset ultrafast -crf 28 \
  "$ROOT/videos/indoor_hall.navigation.mp4" > /dev/null 2>&1 &
FF=$!
sleep "$SECS"
kill -INT "$FF" 2>/dev/null || true
wait "$FF" 2>/dev/null || true
kill -INT "$NAV" 2>/dev/null || true
bash scripts/clean_sim.sh --quiet

if [ -s videos/indoor_hall.navigation.mp4 ]; then
  # README 内联要求体积小: 360 宽 / 6 fps / 48 色, 时间压缩
  ffmpeg -loglevel error -y -i videos/indoor_hall.navigation.mp4 \
    -vf "setpts=PTS/3.4,fps=6,scale=360:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors=48[p];[b][p]paletteuse=dither=bayer" \
    -loop 0 videos/indoor_hall.navigation.gif > /dev/null 2>&1
  ls -lh videos/indoor_hall.navigation.* | awk '{print "  " $9, $5}'
else
  echo "  ✗ 未生成视频"; exit 1
fi
