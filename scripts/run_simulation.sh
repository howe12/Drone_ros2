#!/usr/bin/env bash
# ============================================================
# 一键启动仿真 (双平台切换 + 世界选择)
# 用法:
#   bash scripts/run_simulation.sh                          # classic + iris + 默认世界 + 自动演示
#   bash scripts/run_simulation.sh classic typhoon_h480     # classic 换机型
#   bash scripts/run_simulation.sh classic iris warehouse   # classic 换世界 (仓库场景)
#   bash scripts/run_simulation.sh xtd2                     # XTDrone2 (gz_x500, aruco 世界)
#   bash scripts/run_simulation.sh xtd2 gz_x500_depth indoor1  # 深度机型 + 室内场景
#   bash scripts/run_simulation.sh xtd2 gz_x500_lidar_2d walls # 激光机型 + 障碍墙场景
# 世界列表: xtd2 → third_party/XTDrone2/xtd2_gz_sim/worlds/
#           classic → PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/
# 说明: 机型/世界都是运行时参数, 不需要 git 分支; 两平台共用同一份 PX4 编译产物。
# ============================================================
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PLATFORM="${1:-classic}"
MODEL="${2:-}"
WORLD="${3:-}"
# ============================================================
# ★ 单实例守卫: 已有仿真在跑时拒绝再起一个
#
# 为什么需要: 实测踩过 —— 残留的 gz 实例(进程名其实是 `ruby .../gz sim ...`,
# 用 `pkill -x gz` 杀不掉)会和新实例抢同名话题, 导致新测试连到旧世界,
# 录出来的画面是上一次的场景。宁可报错, 也不要静默起第二个。
#
# 覆盖: FORCE=1 bash scripts/run_simulation.sh ...   (强制启动, 危险)
# ============================================================
if [ "${FORCE:-0}" != "1" ]; then
    # 注意: pgrep 无匹配时返回 1, 本脚本是 set -e, 不加 `|| true` 会静默退出
    _gz=$(pgrep -cf "gz si[m]" 2>/dev/null || true); _gz=${_gz:-0}
    _px4=$(pgrep -cf "px4_sitl_default/bin/p[x]4" 2>/dev/null || true); _px4=${_px4:-0}
    _agt=$(pgrep -xc MicroXRCEAgent 2>/dev/null || true); _agt=${_agt:-0}
    if [ "$_gz" -gt 0 ] || [ "$_px4" -gt 0 ] || [ "$_agt" -gt 0 ]; then
        echo "✗ 检测到已有仿真在运行 (gz=$_gz px4=$_px4 agent=$_agt)，拒绝启动新实例。" >&2
        echo "" >&2
        echo "  这会造成两个仿真抢同名话题，测试结果不可信（曾因此录到错误世界的画面）。" >&2
        echo "" >&2
        echo "  处理:" >&2
        echo "    1) 先清理:   bash scripts/clean_sim.sh" >&2
        echo "    2) 再启动:   bash scripts/run_simulation.sh ..." >&2
        echo "  确实要强制并行(不建议): FORCE=1 bash scripts/run_simulation.sh ..." >&2
        exit 3
    fi
fi

export PATH=/usr/bin:$HOME/.local/bin:$PATH
export LD_LIBRARY_PATH=$HOME/.local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
source /opt/ros/humble/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"

case "$PLATFORM" in
classic)
    MODEL="${MODEL:-iris}"
    # ★ 磁盘安全: 禁用 px4 交互控制台 (px4 -d)。无 TTY 时 pxh> 会重绘死循环,
    #   曾把根分区 /tmp 写满 62G。NO_PXH 由 sitl_run.sh 转为 -d 参数, GUI 不受影响。
    export NO_PXH=1
    # ★ 日志全部写 /develop 大盘的 logs/, 且带大小上限
    LOGDIR="$ROOT/logs"; mkdir -p "$LOGDIR"
    CAP="$ROOT/scripts/capped_log.sh"
    echo "[classic] 机型: $MODEL  日志(带上限): $LOGDIR/"
    echo "[1/3] 启动 MicroXRCEAgent (UDP 8888)..."
    MicroXRCEAgent udp4 -p 8888 2>&1 | bash "$CAP" "$LOGDIR/xrce_agent.log" 20 &
    sleep 1

    echo "[2/3] 启动 PX4 SITL + Gazebo Classic (首次会自动编译)..."
    cd "$ROOT/PX4-Autopilot"
    # 用 cmake 直调 ninja, 绕开 make jobserver 在部分环境的 fd 错误
    if [ -n "$WORLD" ]; then
        TARGET="gazebo-classic_${MODEL}__${WORLD}"
    else
        TARGET="gazebo-classic_${MODEL}"
    fi
    cmake --build build/px4_sitl_default --target "$TARGET" 2>&1 | bash "$CAP" "$LOGDIR/px4_sitl.log" 50 &

    echo "等待 PX4 就绪 (30s)..."
    sleep 30

    echo "[3/3] 启动 drone_sim offboard 演示 (起飞->画圆->降落)..."
    ros2 launch drone_sim demo.launch.py 2>&1 | bash "$CAP" "$LOGDIR/drone_demo.log" 20 &

    cleanup() {
        pkill -x MicroXRCEAgent 2>/dev/null || true
        pkill -f "px4_sitl_default/bin/px4" 2>/dev/null || true
        pkill -x gzserver 2>/dev/null || true
        pkill -x gzclient 2>/dev/null || true
        pkill -f "ros2 launch drone_sim" 2>/dev/null || true
    }
    trap cleanup EXIT
    wait
    ;;

xtd2)
    MODEL="${MODEL:-gz_x500}"
    # XTDrone2 需要 Gazebo Harmonic (gz sim 8.x); 本机 /usr/bin/gz 可能是 Classic 的包装器
    if ! gz sim --version 2>/dev/null | grep -q "Gazebo Sim"; then
        echo "错误: 未检测到 Gazebo Harmonic (gz sim)。"
        echo "请先执行: bash scripts/install_gz_harmonic.sh  (需 sudo)"
        echo "装好后重跑本命令。classic 平台不受影响: bash scripts/run_simulation.sh classic"
        exit 1
    fi
    # E2: 飞行日志开关（.ulg 会按 GB 级增长，实测曾堆到 4 GB+）
    #   SDLOG_MODE 是 @reboot_required 参数（PX4 src/modules/logger/params.c:68：
    #   -1=disabled, 0=解锁即记录, 1=开机到首次上锁...），运行中改无效，
    #   只能在 PX4 启动脚本里设。
    #   ⚠ 坑：SITL 的 instance_N/etc 是**指向源码 ROMFS 的符号链接**，
    #        改 build/.../etc 下的副本不会生效，必须改 ROMFS 源文件。
    #   补丁 0024 默认写 -1；这里按 DRONE_KEEP_ULOG=1 覆盖成 0（让"看飞行日志"的实验可复现）。
    RC_PARAMS="$ROOT/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/px4-rc.params"
    if [ -f "$RC_PARAMS" ]; then
        sed -i '/^# >>> DRONE_SIM ULOG/,/^# <<< DRONE_SIM ULOG/d' "$RC_PARAMS"
        if [ "${DRONE_KEEP_ULOG:-0}" = "1" ]; then
            printf '%s\n' '# >>> DRONE_SIM ULOG' 'param set SDLOG_MODE 0' '# <<< DRONE_SIM ULOG' >> "$RC_PARAMS"
            echo "[xtd2] 飞行日志: 开启（DRONE_KEEP_ULOG=1，解锁后写入 .ulg）"
        else
            printf '%s\n' '# >>> DRONE_SIM ULOG' 'param set SDLOG_MODE -1' '# <<< DRONE_SIM ULOG' >> "$RC_PARAMS"
            echo "[xtd2] 飞行日志: 关闭（需要时设 DRONE_KEEP_ULOG=1）"
        fi
    fi
    echo "[xtd2] 模型: $MODEL  世界: ${WORLD:-aruco}  PX4: $ROOT/PX4-Autopilot"
    # 命名空间与 PX4 实际模型名一致: {model去掉gz_前缀}_{id} (如 x500_mono_cam_0)
    NS="${MODEL#gz_}_0"
    echo "[xtd2] 命名空间: $NS"
    echo "XTDrone2 的 launch 会自行启动 MicroXRCEAgent / gz sim / PX4 SITL / 通信节点"
    LOGDIR="$ROOT/logs"; mkdir -p "$LOGDIR"
    # 关闭 Gazebo 窗口会触发 on_exit_shutdown 整栈停机, 但上游 shell=True 启动的
    # 孙进程(Agent/PX4/通信节点)会变孤儿残留 —— 这里兜底清理
    cleanup_xtd2() {
        pkill -x MicroXRCEAgent 2>/dev/null || true
        pkill -f "px4_sitl_default/bin/px4" 2>/dev/null || true
        pkill -f "multirotor_communication" 2>/dev/null || true
        pkill -f "parameter_bridge" 2>/dev/null || true
        pkill -f "gz sim" 2>/dev/null || true
        sleep 2
        # SIGKILL 兜底: 防止孤儿 px4 占用实例锁导致下次启动失败
        pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
        pkill -9 -x MicroXRCEAgent 2>/dev/null || true
        pkill -9 -f "gz sim" 2>/dev/null || true
        echo "[xtd2] 已清理全部仿真进程"
    }
    trap cleanup_xtd2 EXIT
    # 日志写 /develop 大盘并限幅 (磁盘安全, 见 README)
    # 出生点可由 env 覆盖: SPAWN_X / SPAWN_Y / SPAWN_Z (室内场景常用, 避免生成在墙里)
    SPAWN_ARGS=()
    [ -n "${SPAWN_X:-}" ] && SPAWN_ARGS+=(x:="$SPAWN_X")
    [ -n "${SPAWN_Y:-}" ] && SPAWN_ARGS+=(y:="$SPAWN_Y")
    [ -n "${SPAWN_Z:-}" ] && SPAWN_ARGS+=(z:="$SPAWN_Z")
    ros2 launch xtd2_launch ros2_single_vehicle_demo_launch.py \
        px4_dir:="$ROOT/PX4-Autopilot" \
        model_name:="$MODEL" \
        namespace:="$NS" \
        world_name:="${WORLD:-aruco}" \
        platform_mode:="${DRONE_PLATFORM_MODE:-false}" \
        "${SPAWN_ARGS[@]}" 2>&1 | bash "$ROOT/scripts/capped_log.sh" "$LOGDIR/xtd2_sim.log" 50
    ;;

*)
    echo "未知平台: $PLATFORM (可选: classic | xtd2)"
    exit 1
    ;;
esac
