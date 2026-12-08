#!/usr/bin/env python3
"""
Drone_ros2 平台服务端
=====================
一个轻量的本地 Web 平台, 把"仿真画面 + 实时遥测 + 任务梯度 + 环境模型"放在同一个页面里。

启动:
    source /opt/ros/humble/setup.bash
    source ros2_ws/install/setup.bash
    python3 platform/app.py --port 8090

提供:
    GET  /                      前端页面
    GET  /api/state             一次性状态快照 (遥测 + 任务 + 世界/模型清单)
    WS   /ws                    5 Hz 推送状态
    GET  /stream/gz             Gazebo 窗口的 MJPEG 推流
    GET  /stream/cam?topic=...  ROS 图像话题的 MJPEG 推流
    POST /api/job               启动一个任务 {"scenario": "ctrl.takeoff_hover_land"}
    POST /api/job/stop          停止当前任务
    GET  /api/models            本地/Fuel 模型清单
    GET  /api/worlds            可用世界清单

设计取舍（重要）:
  * **仿真画面**用"Gazebo 窗口抓帧(MJPEG)"而不是 Three.js 重绘 —— Three.js 没有物理世界与
    Gazebo 材质, 重绘出来是"另一个世界", 会误导学生。Three.js 负责**数据的三维视图**
    (机体位姿、轨迹、目标点), 两者是互补关系, 不是替代关系。
  * 一次只允许一个任务: 与 scripts/run_simulation.sh 的单实例守卫保持一致。
"""
import argparse
import asyncio
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

from aiohttp import web

ROOT = Path(__file__).resolve().parent.parent
WEB = Path(__file__).resolve().parent / 'web'
CATALOG = ROOT / 'catalog' / 'scenarios.yaml'

# 允许的命名空间（仿真里常见的几种机型）
NAMESPACES = ['/x500_0', '/x500_mono_cam_0', '/x500_mono_cam_down_0',
              '/x500_lidar_2d_0', '/x500_lidar_3d_0', '/x500_depth_0']


# --------------------------------------------------------------------------
# ROS 桥接：订阅 PX4 遥测，保存最新值
# --------------------------------------------------------------------------
class RosBridge:
    def __init__(self):
        self.ok = False
        self.err = ''
        self.lock = threading.Lock()
        self.snaps = {}                 # ns -> dict
        self.traj = {}                  # ns -> deque[(x,y,z)]
        self.hz = {}                    # ns -> 最近 1s 收到次数
        self._count = {}
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from px4_msgs.msg import (VehicleStatus, VehicleLocalPosition,
                                      VehicleAttitude)
            from drone_sim.px4_interface import QOS_SUB
        except Exception as e:                       # 没 source ROS 时降级运行
            self.err = f'ROS 不可用: {e}'
            print('[ros] ' + self.err)
            return

        rclpy.init()
        node = Node('drone_platform_bridge')

        def mk_status(ns):
            def cb(m):
                with self.lock:
                    s = self.snaps.setdefault(ns, {})
                    s.update(ns=ns, armed=m.arming_state, nav_state=m.nav_state,
                             failsafe=m.failsafe, t=time.time())
                    self._count[ns] = self._count.get(ns, 0) + 1
            return cb

        def mk_pos(ns):
            def cb(m):
                with self.lock:
                    s = self.snaps.setdefault(ns, {})
                    s.update(x=m.x, y=m.y, z=-m.z, vx=m.vx, vy=m.vy, vz=m.vz,
                             xy_valid=m.xy_valid, z_valid=m.z_valid,
                             eph=m.eph, epv=m.epv, heading=m.heading,
                             t=time.time())
                    tr = self.traj.setdefault(ns, deque(maxlen=600))
                    if not tr:
                        tr.append((m.x, m.y, -m.z))
                    else:
                        dx = abs(tr[-1][0] - m.x) + abs(tr[-1][1] - m.y)
                        dz = abs(tr[-1][2] + m.z)
                        # >0.05m 才记（去抖），>2m 视为跳变（重启/切场景的脏点）直接跳过
                        if 0.05 < dx + dz < 2.0:
                            tr.append((m.x, m.y, -m.z))
                    self._count[ns] = self._count.get(ns, 0) + 1
            return cb

        def mk_att(ns):
            def cb(m):
                # 四元数 -> 欧拉角（简化, 只用于显示）
                import math
                q = m.q
                w, x, y, z = q[0], q[1], q[2], q[3]
                roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
                sinp = max(-1.0, min(1.0, 2 * (w * y - z * x)))
                pitch = math.asin(sinp)
                yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                with self.lock:
                    s = self.snaps.setdefault(ns, {})
                    s.update(roll=roll, pitch=pitch, yaw=yaw)
            return cb

        for ns in NAMESPACES:
            node.create_subscription(VehicleStatus, f'{ns}/fmu/out/vehicle_status',
                                     mk_status(ns), QOS_SUB)
            node.create_subscription(VehicleLocalPosition,
                                     f'{ns}/fmu/out/vehicle_local_position',
                                     mk_pos(ns), QOS_SUB)
            node.create_subscription(VehicleAttitude, f'{ns}/fmu/out/vehicle_attitude',
                                     mk_att(ns), qos_profile_sensor_data)

        # 网页遥控指令发布器（懒创建：每个 ns 一个）
        from std_msgs.msg import String as RosString
        self._pub = {}
        self._node = node
        self._String = RosString

        self.ok = True
        print('[ros] 桥接已启动, 监听', ', '.join(NAMESPACES))

        def tick():
            while True:
                time.sleep(1.0)
                with self.lock:
                    for ns, n in list(self._count.items()):
                        self.hz[ns] = n
                        self._count[ns] = 0

        threading.Thread(target=tick, daemon=True).start()
        while True:
            try:
                rclpy.spin_once(node, timeout_sec=0.2)
            except Exception as e:
                self.err = f'spin 异常: {e}'
                time.sleep(0.5)

    def send_cmd(self, ns, payload):
        """把网页指令投递到 <ns>/web_teleop/cmd（JSON 字符串）"""
        if not self.ok:
            return False, 'ROS 未就绪'
        try:
            pub = self._pub.get(ns)
            if pub is None:
                pub = self._node.create_publisher(self._String,
                                                 f'{ns}/web_teleop/cmd', 10)
                self._pub[ns] = pub
            msg = self._String()
            msg.data = json.dumps(payload, ensure_ascii=False)
            pub.publish(msg)
            return True, 'ok'
        except Exception as e:
            return False, f'发布失败: {e}'

    def setpoint_publishers(self, ns):
        """统计 /fmu/in/trajectory_setpoint 的发布者数量。

        正常应为 1（只有 web_teleop）。>1 说明有别的节点在抢写
        （例如 XTDrone2 通信节点被唤醒），此时飞行指令不可靠，必须拒绝。
        """
        try:
            return int(self._node.count_publishers(f'{ns}/fmu/in/trajectory_setpoint'))
        except Exception:
            return -1

    def snapshot(self):
        """选最近有数据的命名空间作为当前机体"""
        with self.lock:
            if not self.snaps:
                return {'ok': self.ok, 'err': self.err, 'ns': None}
            # 优先用**当前仿真**的命名空间，而不是"时间戳最新"的那个。
            # 否则残留的 PX4 实例（如上一次仿真的 /x500_0）会抢走"当前机体"，
            # 界面显示的是另一架飞机的数据（曾导致误判"飞机没起飞"）。
            cur = (getattr(sim, 'ns', '') or '') if 'sim' in globals() else ''
            fresh = lambda k: time.time() - self.snaps[k].get('t', 0) < 3
            if cur and cur in self.snaps and fresh(cur):
                ns = cur
            else:
                ns = max(self.snaps, key=lambda k: self.snaps[k].get('t', 0))
            s = dict(self.snaps[ns])
            tr = list(self.traj.get(ns, []))
            hz = self.hz.get(ns, 0)
        age = time.time() - s.get('t', 0)
        s['age'] = round(age, 2)
        s['hz'] = hz
        s['traj'] = tr[-200:]
        s['setpoint_pubs'] = self.setpoint_publishers(ns)
        return {'ok': self.ok, 'err': self.err, 'ns': ns, 'data': s}


# --------------------------------------------------------------------------
# 任务：按难度梯度分组（数据来自 catalog/scenarios.yaml）
# --------------------------------------------------------------------------
def load_tiers():
    """读取场景目录，按 level 分组；yaml 不保证可用，失败则回退到极简清单"""
    try:
        import yaml
        data = yaml.safe_load(CATALOG.read_text())['scenarios']
    except Exception as e:
        return {'error': f'catalog 读取失败: {e}', 'tiers': []}

    order = ['L0', 'L1', 'L2', 'L3', 'L4', 'L5', 'L6']
    groups = {}
    for sc in data:
        lv = str(sc.get('level', 'L?'))
        groups.setdefault(lv, []).append({
            'id': sc['id'],
            'title': sc.get('title', sc['id']),
            'desc': sc.get('desc', ''),
            'world': sc.get('world', ''),
            'model': sc.get('model', ''),
            'status': sc.get('status', ''),
            'metrics': [f"{m['name']} {m['threshold']} {m.get('unit','')}".strip()
                        for m in sc.get('metrics', [])],
        })
    tiers = [{'level': lv, 'items': groups[lv]} for lv in order if lv in groups]
    return {'tiers': tiers, 'count': len(data)}


# --------------------------------------------------------------------------
# 环境：世界与模型清单
# --------------------------------------------------------------------------
def list_airframes():
    """可选的仿真机型（gz_* 机架）。从 worlds/models 目录与 PX4 机架名推断。"""
    names = set()
    mdir = ROOT / 'third_party/XTDrone2/xtd2_gz_sim/models'
    if mdir.is_dir():
        for d in mdir.iterdir():
            if d.is_dir() and d.name.startswith('x500'):
                names.add('gz_' + d.name)
    # 已知可用的常见机型（模型目录不一定齐全时也能选）
    for extra in ('gz_x500', 'gz_x500_mono_cam', 'gz_x500_mono_cam_down',
                  'gz_x500_depth', 'gz_x500_lidar_2d', 'gz_x500_lidar_3d',
                  'gz_standard_vtol', 'gz_rc_cessna', 'gz_r1_rover'):
        names.add(extra)
    return sorted(names)


def _run(cmd, timeout=10):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout or '') + (r.stderr or '')
    except Exception as e:
        return 1, str(e)


def selfcheck():
    """组件自检：把"能不能用"变成一份可读的清单"""
    checks = []

    def add(name, ok, detail='', hint=''):
        checks.append({'name': name, 'ok': bool(ok), 'detail': detail, 'hint': hint})

    # ROS
    snap = bridge.snapshot()
    add('ROS2 桥接', bridge.ok, bridge.err or '已订阅 PX4 遥测',
        '需 source /opt/ros/humble/setup.bash 后启动平台')
    add('PX4 遥测数据', bool(snap.get('data')),
        (snap.get('ns') or '无') + (f" · {snap['data'].get('hz', 0)} Hz" if snap.get('data') else ''),
        '先启动一个仿真（左上角「启动世界」）')

    # Gazebo
    rc, out = _run(['bash', '-lc', 'command -v gz && gz sim --version 2>/dev/null | head -1'])
    add('Gazebo (gz)', rc == 0 and 'gz' in out, out.strip().splitlines()[-1] if out.strip() else '未找到',
        '安装 Gazebo Harmonic；见 docs/ENVIRONMENTS.md')

    # 补丁 0021（无头）
    gl = ROOT / 'third_party/XTDrone2/xtd2_launch/xtd2_launch/utils/gazebo_launch.py'
    has_headless = gl.exists() and 'DRONE_HEADLESS' in gl.read_text(errors='ignore')
    add('无头模式支持(补丁 0021)', has_headless,
        '已应用' if has_headless else '未应用',
        'bash scripts/setup_workspace.sh 或手动 git apply patches/0021-*.patch')

    # web_teleop
    rc, out = _run(['bash', '-lc',
                    'source /opt/ros/humble/setup.bash 2>/dev/null; '
                    'source ros2_ws/install/setup.bash 2>/dev/null; '
                    'ros2 pkg executables drone_sim 2>/dev/null | grep -c web_teleop'])
    add('网页遥控节点 web_teleop', rc == 0 and out.strip().endswith('1'), out.strip()[-40:],
        'colcon build --packages-select drone_sim')

    # 前端资源
    three = WEB / 'vendor/three.min.js'
    add('前端 Three.js', three.exists(),
        f'{round(three.stat().st_size/1024)} KB' if three.exists() else '缺失',
        '重新拉取仓库或执行 scripts/fetch_three.sh')

    # 世界与模型
    worlds = list_worlds()
    add('可用世界', len(worlds) > 0, f'{len(worlds)} 个', '检查 third_party/XTDrone2 是否已克隆')
    models = list_models()
    add('本地模型', models['local_count'] > 0, f"{models['local_count']} 个", '见 docs/ENVIRONMENTS.md')
    add('Fuel 缓存', models['fuel']['count'] > 0,
        f"{models['fuel']['count']} 个 / {models['fuel']['size_mb']} MB",
        'baylands 等世界需要 Fuel 模型；scripts/fetch_fuel_models.sh')

    # 显示与静默
    xvfb = shutil.which('Xvfb') is not None
    add('静默运行 (Xvfb)', xvfb, '已安装' if xvfb else '未安装',
        '无桌面/需要静默时安装 Xvfb：sudo apt install xvfb')
    add('显示 (DISPLAY)', bool(os.environ.get('DISPLAY')), os.environ.get('DISPLAY', '未设置'),
        '本机桌面环境为 :0')

    # 与命令行互不干扰
    f = foreign_sim_count()
    add('与命令行隔离', True,
        (f'{f} 个外部仿真在跑（平台不会去动它们）' if f else '无外部仿真进程'),
        '平台只管理自己启动的进程，停止时不会执行全局清理')

    # 磁盘
    st = shutil.disk_usage(str(ROOT))
    free_gb = st.free / 1024**3
    add('磁盘剩余', free_gb > 5, f'{free_gb:.0f} GB', '仿真与日志较占空间，建议留 20 GB')

    return {'checks': checks, 'ok': all(c['ok'] for c in checks),
            'passed': sum(1 for c in checks if c['ok']), 'total': len(checks)}


def list_worlds():
    out = []
    for d in (ROOT / 'third_party/XTDrone2/xtd2_gz_sim/worlds',
              ROOT / 'PX4-Autopilot/Tools/simulation/gz/worlds'):
        if not d.is_dir():
            continue
        for f in sorted(d.glob('*.sdf')):
            out.append({'name': f.stem, 'origin': 'xtd2' if 'XTDrone2' in str(d) else 'px4',
                        'size_kb': round(f.stat().st_size / 1024, 1)})
    # 去重（同名以 xtd2 优先）
    seen, uniq = set(), []
    for w in out:
        if w['name'] in seen:
            continue
        seen.add(w['name'])
        uniq.append(w)
    return uniq


def list_models():
    """本地模型 + Fuel 缓存统计"""
    local, fuel = [], {'count': 0, 'size_mb': 0}
    d = ROOT / 'third_party/XTDrone2/xtd2_gz_sim/models'
    if d.is_dir():
        for m in sorted(d.iterdir()):
            if m.is_dir() and (m / 'model.sdf').exists():
                local.append(m.name)
    # Fuel 缓存: 按 model 目录统计（只看 model.sdf 会严重低估体积, baylands 有 393MB 资源）
    fu = Path.home() / '.gz/fuel'
    if fu.is_dir():
        models = [d for d in fu.rglob('model.sdf')]
        fuel['count'] = len(models)
        total = 0
        for mf in models:
            root = mf.parent
            for f in root.rglob('*'):
                try:
                    if f.is_file():
                        total += f.stat().st_size
                except OSError:
                    pass
        fuel['size_mb'] = round(total / 1048576, 1)
    return {'local': local, 'local_count': len(local), 'fuel': fuel}


# --------------------------------------------------------------------------
# 任务执行（同一时刻只允许一个）
# --------------------------------------------------------------------------
class Job:
    def __init__(self):
        self.proc = None
        self.id = None
        self.log_path = None
        self.started = 0
        self.state = 'idle'
        self.lock = threading.Lock()

    def status(self):
        with self.lock:
            tail = ''
            if self.log_path and Path(self.log_path).exists():
                with open(self.log_path, 'rb') as f:
                    f.seek(max(0, os.path.getsize(self.log_path) - 2000))
                    tail = f.read().decode('utf-8', 'ignore')
            alive = self.proc is not None and self.proc.poll() is None
            el = int(time.time() - self.started) if self.started else 0
            return {'id': self.id, 'cmd': ' '.join(getattr(self, 'cmd', [])),
                    'state': self.state if alive else
                    ('running' if alive else ('idle' if not self.id else 'finished')),
                    'alive': alive, 'elapsed': el,
                    'tail': tail.splitlines()[-14:]}

    def start(self, scenario):
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                return False, '已有任务在运行，请先停止'
            f = foreign_sim_count()
            if f:
                return False, (f'检测到 {f} 个非本平台启动的仿真进程（可能是你在命令行起的）。'
                               f'本平台不会去杀它们，请先在命令行停止后再运行任务。')
            log = ROOT / 'logs/platform' / f'{scenario.replace(".", "_")}.log'
            log.parent.mkdir(parents=True, exist_ok=True)
            cmd = ['bash', str(ROOT / 'scripts/grade.sh'),
                   '--scenario', scenario, '--runs', '1']
            self.cmd = cmd
            self.proc = subprocess.Popen(cmd, cwd=str(ROOT), env=CHILD_ENV,
                                         stdout=open(log, 'wb'),
                                         stderr=subprocess.STDOUT,
                                         start_new_session=True)
            _mark_owned(self.proc)
            self.id = scenario
            self.log_path = str(log)
            self.started = time.time()
            self.state = 'running'
            return True, f'已启动 {scenario}'

    def stop(self):
        with self.lock:
            if self.proc is None or self.proc.poll() is not None:
                self.proc = None
                return False, '没有正在运行的任务'
            _kill_owned(self.proc)
            self.proc = None
            # 注意: 这里**不**调用 scripts/clean_sim.sh —— 那是全局清理,
            # 会连用户自己在命令行起的仿真一起杀掉。只停自己的进程组。
            return True, '已停止任务（未触碰其它进程）'


# --------------------------------------------------------------------------
# 进程归属：平台只管理**自己启动**的进程
# --------------------------------------------------------------------------
# 设计要求（用户明确提出的）：平台不得影响命令行启动的功能。
# 所以：
#   * 平台从不调用 scripts/clean_sim.sh（那是全局清理，会杀掉别人起的仿真）
#   * 只对自己启动的进程组发信号（killpg 自己的孩子）
#   * 启动前先检测"是否有非本平台的仿真在跑"，有就拒绝启动并说明原因
OWNED_PIDS = set()


def _mark_owned(proc):
    if proc is not None:
        OWNED_PIDS.add(proc.pid)


def _kill_owned(proc, sig=15):
    """只杀平台自己起的进程组"""
    if proc is None:
        return False
    try:
        os.killpg(os.getpgid(proc.pid), sig)
        OWNED_PIDS.discard(proc.pid)
        return True
    except Exception:
        try:
            proc.terminate()
        except Exception:
            pass
        return False


_foreign_cache = {'v': 0, 't': 0.0}


def kill_stale_sim():
    """清理本平台遗留的仿真进程（PX4 / gz / DDS agent）。

    为什么必须有：崩溃或强杀的仿真会留下 PX4 进程，它仍在用**同一个命名空间**
    发布 /fmu/out/*，平台桥接就会同时收到新旧两架飞机的数据 ——
    表现为"界面显示的位置和真实位置不一致"（实测：真实 x=4.08，
    界面显示 0.03），进而误判"飞机没起飞"。
    只结束带 DRONE_PLATFORM=1 标记的进程，命令行启动的不受影响。
    """
    killed = 0
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().decode('utf-8', 'ignore').replace('\x00', ' ')
            with open(f'/proc/{pid}/environ', 'rb') as f:
                envraw = f.read().decode('utf-8', 'ignore')
        except Exception:
            continue
        if 'DRONE_PLATFORM=1' not in envraw:
            continue
        if not re.search(r'(px4_sitl_default/bin/px4|gz sim|MicroXRCEAgent|gz-sim)', cmd):
            continue
        try:
            os.kill(int(pid), 9)
            killed += 1
        except Exception:
            pass
    if killed:
        print(f'[sim] 清理了 {killed} 个遗留仿真进程')
    return killed


def kill_stale_teleop():
    """清理**本平台遗留**的遥控节点进程。

    为什么必须有：每次重启仿真都会新起一个遥控节点，如果旧的没被回收，
    多个节点会同时向同一设定点话题发布，PX4 收到互相矛盾的速度指令
    （实测症状：已解锁、已进 OFFBOARD，但飞机几乎不爬升）。
    只结束带 DRONE_PLATFORM=1 标记的，命令行启动的不受影响。
    """
    killed = 0
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().decode('utf-8', 'ignore').replace('\x00', ' ')
            with open(f'/proc/{pid}/environ', 'rb') as f:
                envraw = f.read().decode('utf-8', 'ignore')
        except Exception:
            continue
        if 'web_teleop' not in cmd or 'DRONE_PLATFORM=1' not in envraw:
            continue
        try:
            os.kill(int(pid), 15)
            killed += 1
        except Exception:
            pass
    if killed:
        print(f'[sim] 清理了 {killed} 个遗留遥控进程')
    return killed


def foreign_sim_count(max_age=5.0):
    now = time.time()
    if now - _foreign_cache['t'] < max_age:
        return _foreign_cache['v']
    v = _foreign_sim_count_raw()
    _foreign_cache.update(v=v, t=now)
    return v


def _foreign_sim_count_raw():
    """统计**非本平台**的仿真进程数。
    通过 /proc/<pid>/environ 读 DRONE_PLATFORM 标记，能精确区分：
      - 平台起的：带 DRONE_PLATFORM=1
      - 命令行起的：不带（用户自己跑的，平台一律不碰）
    """
    n = 0
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().decode('utf-8', 'ignore').replace('\x00', ' ')
        except Exception:
            continue
        if not re.search(r'(gz sim|px4_sitl_default/bin/px4|MicroXRCEAgent)', cmd):
            continue
        marked = False
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                marked = b'DRONE_PLATFORM=1' in f.read()
        except Exception:
            marked = False
        if not marked:
            n += 1
    return n


job = Job()

# 子进程必须拿到 DISPLAY, 否则 Gazebo 以无窗口方式起来 -> 平台抓不到画面
DISPLAY = os.environ.get('DISPLAY') or ':0'
CHILD_ENV = dict(os.environ, DISPLAY=DISPLAY, DRONE_PLATFORM='1')


# --------------------------------------------------------------------------
# MJPEG 推流
# --------------------------------------------------------------------------
async def mjpeg_stream(request, generator):
    resp = web.StreamResponse(headers={
        'Content-Type': 'multipart/x-mixed-replace; boundary=frame',
        'Cache-Control': 'no-store, no-cache, must-revalidate',
        'Pragma': 'no-cache',
    })
    await resp.prepare(request)
    try:
        async for jpg in generator():
            await resp.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                             b'Content-Length: ' + str(len(jpg)).encode() + b'\r\n\r\n'
                             + jpg + b'\r\n')
    except (asyncio.CancelledError, ConnectionResetError):
        pass
    return resp


_wid_cache = {'wid': '', 't': 0.0, 'disp': ''}
_disp_state = {'good': '', 'bad': {}}      # 可用 display / 失败显示 -> 过期时间


async def _find_window_any(preferred):
    """依次在 preferred / :99 / :0 上找 Gazebo 窗口，返回 (wid, display)。
    为什么要探测多个：平台重启后并不知道之前的仿真跑在哪个 display 上
    （静默模式在 :99，普通模式在 :0），只认一个就会"平台在跑但画面全黑"。
    """
    now = time.time()
    if _disp_state['good']:
        preferred = _disp_state['good']
    cands = []
    for d in (preferred, ':99', ':0'):
        if d and d not in cands and _disp_state['bad'].get(d, 0) < now:
            cands.append(d)
    for d in cands:
        env = dict(os.environ, DISPLAY=d)
        wid = await _find_gz_window(env)
        if wid:
            _disp_state['good'] = d
            _disp_state['bad'].pop(d, None)
            return wid, d
        # 失败显示 20s 内不再尝试，避免每轮都空等
        _disp_state['bad'][d] = time.time() + 20
    return '', preferred


async def _find_gz_window(env):
    """异步查找 Gazebo 窗口（带 8s 缓存）。
    坑: 早先这里用同步 subprocess.run(timeout=25), 在 async 生成器里会把**整个事件循环**
    堵死 —— 浏览器一打开页面就请求 /stream/gz, 结果所有 HTTP 请求全部挂起。
    """
    now = time.time()
    disp = env.get('DISPLAY', '')
    # 缓存必须按 DISPLAY 区分：静默模式跑在 :99，与桌面 :0 的窗口 id 无关
    if (_wid_cache['wid'] and _wid_cache['disp'] == disp
            and now - _wid_cache['t'] < 8):
        return _wid_cache['wid']
    try:
        proc = await asyncio.create_subprocess_exec(
            sys.executable, str(ROOT / 'tools/raise_gz_window.py'),
            '--wait', os.environ.get('PLATFORM_WIN_WAIT', '3'), '--quiet',
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL, env=env)
        out, _ = await asyncio.wait_for(proc.communicate(), timeout=15)
        wid = (out or b'').decode().split()[0] if out.strip() else ''
    except Exception:
        wid = ''
    if wid:
        _wid_cache.update(wid=wid, t=now, disp=disp)
    return wid


CAM = {'yaw': 0.0, 'pitch': 22.0, 'dist': 7.0,
       'focus': (0.0, 0.0, 0.0), 'follow': False}

# 距离按"室内 20×20 m"标定：太远会跑到墙外，看到的是墙背面
CAM_PRESETS = {
    'top':   dict(yaw=0, pitch=78, dist=12),
    'side':  dict(yaw=90, pitch=16, dist=7),
    'front': dict(yaw=0, pitch=15, dist=7),
    'reset': dict(yaw=0, pitch=20, dist=7),
}


async def _gz_camera(args):
    """调用 tools/gz_camera.py（内部用 gz service 改 GUI 相机）"""
    env = dict(os.environ, DISPLAY=sim.display or DISPLAY)
    proc = await asyncio.create_subprocess_exec(
        sys.executable, str(ROOT / 'tools/gz_camera.py'), *args,
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT, env=env)
    out, _ = await asyncio.wait_for(proc.communicate(), timeout=12)
    return proc.returncode == 0, (out or b'').decode()[-200:]


def _apply_focus():
    """跟随模式下：焦点落在无人机当前位置"""
    if CAM['follow']:
        snap = bridge.snapshot().get('data') or {}
        if snap.get('x') is not None:
            CAM['focus'] = (snap['x'], snap['y'], snap['z'])


async def api_camera(request):
    """网页拖拽/按钮 -> Gazebo 相机"""
    d = await request.json()
    action = d.get('action', 'orbit')
    _apply_focus()
    if action == 'preset':
        p = CAM_PRESETS.get(d.get('preset', 'reset'), CAM_PRESETS['reset'])
        CAM.update(p)
        CAM['follow'] = False
        snap = bridge.snapshot().get('data') or {}
        if snap.get('x') is not None:
            CAM['focus'] = (snap['x'], snap['y'], max(0.5, snap['z']))
    elif action == 'follow':
        CAM['follow'] = bool(d.get('on', True))
        _apply_focus()
        name = (sim.ns or '/x500_0').lstrip('/')
        if CAM['follow']:
            # 跟随 + 偏移一步到位：(0,-6,3) 是室内实测能看清机体的 3/4 视角
            ok, out = await _gz_camera(['setup', f'--name={name}'])
        else:
            # 解除跟随：否则 GUI 会持续覆盖我们的 move_to/pose
            ok, out = await _gz_camera(['unfollow'])
        return web.json_response({'ok': ok, 'msg': out, 'cam': CAM})
    else:                                   # orbit: 相对拖动
        if CAM['follow']:
            # 必须先解除 GUI 跟随，否则 move_to/pose 会被跟随逻辑覆盖，拖拽看起来"没反应"
            await _gz_camera(['unfollow'])
        CAM['follow'] = False
        fp = d.get('focus')
        if isinstance(fp, (list, tuple)) and len(fp) == 3:
            CAM['focus'] = tuple(float(v) for v in fp)
        CAM['yaw'] = (CAM['yaw'] + float(d.get('dyaw', 0))) % 360
        CAM['pitch'] = max(-85.0, min(85.0, CAM['pitch'] + float(d.get('dpitch', 0))))
        CAM['dist'] = max(2.0, min(80.0, CAM['dist'] * float(d.get('dscale', 1.0))))
    fx, fy, fz = CAM['focus']
    # 注意：用 --opt=value 形式。焦点/角度可能是负数（如 -0.05），
    # 空格分隔的话 argparse 会把它当成另一个选项，报 "expected one argument"。
    ok, out = await _gz_camera(['orbit', f'--yaw={CAM["yaw"]}',
                                f'--pitch={CAM["pitch"]}',
                                f'--dist={CAM["dist"]}',
                                f'--focus={fx},{fy},{fz}'])
    return web.json_response({'ok': ok, 'msg': out, 'cam': CAM})


async def cam_frames(topic):
    """抓 ROS 图像话题：由 cam_worker.py 输出 JPEG 帧流，这里按边界切帧"""
    script = str(Path(__file__).resolve().parent / 'cam_worker.py')
    proc = await asyncio.create_subprocess_exec(
        sys.executable, script, topic,
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
    buf = b''
    try:
        while True:
            chunk = await proc.stdout.read(65536)
            if not chunk:
                break
            buf += chunk
            while True:
                a = buf.find(b'\xff\xd8')
                if a < 0:
                    break
                b = buf.find(b'\xff\xd9', a + 2)
                if b < 0:
                    buf = buf[a:]
                    break
                yield buf[a:b + 2]
                buf = buf[b + 2:]
    finally:
        try:
            proc.kill()
        except Exception:
            pass


class FrameHub:
    """单生产者 + 多订阅者 + **单槽（mailbox）**。

    借鉴自另一套视频管线的经验（grab/encode/serve 三级 + 单槽）：
      * 预览只关心**最新一帧**，排队会让延迟越堆越大 —— 所以每个订阅者只有一个槽，
        新帧**覆盖**旧帧，而不是进队列。
      * 慢客户端拿不到就跳过（宁丢帧不积压），绝不拖累其他客户端。
      * 单生产者：一个 ffmpeg 抓窗口，所有客户端共享（早期版本每请求起一个 ffmpeg，
        一旦某客户端卡住会把别人挡住，实测表现为后续请求全部 0 字节）。
    """

    def __init__(self):
        self.slots = {}          # id -> [frame, event]
        self.task = None
        self.frames = 0
        self.bytes = 0
        self.t0 = time.time()
        self.fps = 0.0
        self.kbps = 0.0
        self._last_stat = time.time()

    # ---------- 统计 ----------
    def _stat(self):
        now = time.time()
        dt = now - self._last_stat
        if dt >= 1.0:
            self.fps = round((self.frames - getattr(self, '_f0', 0)) / dt, 1)
            self.kbps = round((self.bytes - getattr(self, '_b0', 0)) / 1024 / dt, 0)
            self._f0, self._b0 = self.frames, self.bytes
            self._last_stat = now

    def stats(self):
        return {'fps': self.fps, 'kbps': self.kbps,
                'frames': self.frames, 'clients': len(self.slots)}

    # ---------- 订阅 ----------
    async def subscribe(self):
        import itertools
        key = next(itertools.count()) if not hasattr(self, '_c') else None
        if not hasattr(self, '_c'):
            self._c = itertools.count()
        key = next(self._c)
        slot = [None, asyncio.Event()]
        self.slots[key] = slot
        if self.task is None or self.task.done():
            self.task = asyncio.create_task(self._producer())
        try:
            while True:
                await slot[1].wait()
                jpg = slot[0]
                slot[0] = None
                slot[1].clear()
                if jpg is not None:
                    yield jpg
        finally:
            self.slots.pop(key, None)

    # ---------- 生产 ----------
    async def _producer(self):
        while True:
            if not self.slots:
                await asyncio.sleep(0.5)
                continue
            # 每轮都重新取一次 DISPLAY：静默模式下平台会把仿真放到 :99，
            # 而任务可能在仿真启动**之前**就创建了，固定住旧 DISPLAY 会永远抓不到窗口。
            pref = (sim.display if 'sim' in globals() else DISPLAY) or DISPLAY
            wid, disp = await _find_window_any(pref)
            if not wid:
                await asyncio.sleep(3)
                continue
            env = dict(os.environ, DISPLAY=disp)
            cmd = ['ffmpeg', '-loglevel', 'error', '-nostdin', '-y',
                   '-f', 'x11grab', '-window_id', wid, '-framerate', '10',
                   '-i', disp,
                   # 缩到 960 宽：单帧 107KB -> 72KB，细节仍够看清机体
                   '-vf', 'scale=960:-2',
                   '-f', 'mjpeg', '-q:v', '6', '-']
            proc = await asyncio.create_subprocess_exec(
                *cmd, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.DEVNULL, env=env)
            buf = b''
            try:
                while self.slots:
                    chunk = await proc.stdout.read(65536)
                    if not chunk:
                        break
                    buf += chunk
                    while True:
                        a = buf.find(b'\xff\xd8')
                        if a < 0:
                            break
                        b = buf.find(b'\xff\xd9', a + 2)
                        if b < 0:
                            buf = buf[a:]
                            break
                        jpg = buf[a:b + 2]
                        buf = buf[b + 2:]
                        self.frames += 1
                        self.bytes += len(jpg)
                        self._stat()
                        _wid_cache['t'] = time.time()
                        # 单槽：覆盖旧帧（慢客户端自动丢帧, 不积压）
                        for slot in self.slots.values():
                            slot[0] = jpg
                            slot[1].set()
            finally:
                try:
                    proc.kill()
                except Exception:
                    pass
            await asyncio.sleep(1)


hub = FrameHub()


async def gz_frames():
    async for jpg in hub.subscribe():
        yield jpg


# --------------------------------------------------------------------------
# 路由
# --------------------------------------------------------------------------
@web.middleware
async def no_cache_static(request, handler):
    """静态资源禁缓存。

    没有这条时，浏览器会拿旧 app.js 继续跑（实测后果：服务器代码已更新，
    用户点按钮却毫无反应，因为跑的是上一版 JS）。开发期宁可不缓存。
    """
    resp = await handler(request)
    if request.path.startswith('/static') or request.path == '/':
        resp.headers['Cache-Control'] = 'no-store, no-cache, must-revalidate'
        resp.headers['Pragma'] = 'no-cache'
    return resp


async def index(request):
    return web.FileResponse(WEB / 'index.html')


_cache = {'tiers': None, 'tiers_t': 0.0, 'models': None, 'models_t': 0.0,
          'worlds': None, 'worlds_t': 0.0}


def _cached(key, fn, ttl=30):
    now = time.time()
    if _cache.get(key) is None or now - _cache.get(key + '_t', 0) > ttl:
        _cache[key] = fn()
        _cache[key + '_t'] = now
    return _cache[key]


async def maybe_auto_follow():
    """仿真已在跑（含平台重启后"认领"的情况）时，自动把 GUI 相机设为跟随机体。

    只做一次：设置成功后 cam_auto_done=True。用户手动拖拽会解除跟随并把
    CAM['follow'] 置 False，此时不再强行抢回来。
    """
    if not getattr(sim, 'alive', False) or getattr(sim, 'cam_auto_done', False):
        return
    if CAM.get('follow'):
        sim.cam_auto_done = True
        return
    sim.cam_auto_done = True
    name = (sim.ns or '/x500_0').lstrip('/')
    ok, out = await _gz_camera(['setup', f'--name={name}'])
    CAM['follow'] = ok
    print(f'[cam] 自动跟随 {"成功" if ok else "失败"}: {out[-80:]}')


async def api_state(request):
    await maybe_auto_follow()
    tiers = _cached('tiers', load_tiers, 15)
    return web.json_response({
        'telemetry': bridge.snapshot(),
        'job': job.status(),
        'sim': sim.status(),
        'stream': hub.stats(),
        'setpoint_pubs': bridge.setpoint_publishers((bridge.snapshot().get('ns') or '/x500_0')),
        'foreign_sims': foreign_sim_count(),
        'owned': len(OWNED_PIDS),
        'display': DISPLAY,
        'tiers': tiers,
        'airframes': _cached('airframes', list_airframes, 120),
        'worlds': _cached('worlds', list_worlds, 60),
        'models': _cached('models', list_models, 60),
    })


async def ws_handler(request):
    ws = web.WebSocketResponse(heartbeat=20)
    await ws.prepare(request)
    try:
        # 连上先发一次静态配置（世界/机型清单），之后只推动态数据
        await ws.send_str(json.dumps({
            'worlds': _cached('worlds', list_worlds, 60),
            'airframes': _cached('airframes', list_airframes, 120),
            'models': _cached('models', list_models, 60),
        }, ensure_ascii=False))
        while not ws.closed:
            await ws.send_str(json.dumps({
                'telemetry': bridge.snapshot(),
                'job': job.status(),
                'sim': sim.status(),
        'stream': hub.stats(),
        'setpoint_pubs': bridge.setpoint_publishers((bridge.snapshot().get('ns') or '/x500_0')),
        'foreign_sims': foreign_sim_count(),
        'owned': len(OWNED_PIDS),
            }, ensure_ascii=False))
            await asyncio.sleep(0.2)
    except (asyncio.CancelledError, ConnectionResetError):
        pass
    return ws


async def api_job_start(request):
    data = await request.json()
    sc = data.get('scenario', '').strip()
    if not sc or not re.fullmatch(r'[A-Za-z0-9_.\-]+', sc):
        return web.json_response({'ok': False, 'msg': '场景 id 非法'}, status=400)
    ok, msg = job.start(sc)
    return web.json_response({'ok': ok, 'msg': msg}, status=200 if ok else 409)


async def api_job_stop(request):
    ok, msg = job.stop()
    return web.json_response({'ok': ok, 'msg': msg})


class Sim:
    """交互式仿真（只起仿真栈, 不跑判定）—— 平台的"打开世界"按钮"""

    def __init__(self):
        self.proc = None
        self.teleop = None
        self.world = ''
        self.model = ''
        self.log = ''
        self.headless = False
        self.ns = ''
        self.display = DISPLAY
        self.xvfb = None
        self.cam = None
        self.cmd = []          # 实际执行的命令（界面上要能看到）
        self.exit_code = None
        self.started_at = 0.0
        self.adopted_pid = 0
        self.cam_auto_done = False          # 平台重启后"认领"的、之前由平台启动的仿真

    def adopt_existing(self):
        """平台重启后，认领之前由**本平台**启动、仍在运行的仿真。
        只认领带 DRONE_PLATFORM=1 标记的进程 —— 命令行起的不会被碰。
        """
        if self.proc is not None:
            return
        for pid in os.listdir('/proc'):
            if not pid.isdigit():
                continue
            try:
                with open(f'/proc/{pid}/cmdline', 'rb') as f:
                    cmd = f.read().decode('utf-8', 'ignore').replace('\x00', ' ')
                with open(f'/proc/{pid}/environ', 'rb') as f:
                    envraw = f.read().decode('utf-8', 'ignore')
            except Exception:
                continue
            if 'DRONE_PLATFORM=1' not in envraw or 'run_simulation.sh' not in cmd:
                continue
            parts = cmd.split()
            world = parts[-1] if parts else ''
            model = parts[-2] if len(parts) > 1 else ''
            disp = ':0'
            for kv in envraw.split('\x00'):
                if kv.startswith('DISPLAY='):
                    disp = kv.split('=', 1)[1]
            self.adopted_pid = int(pid)
            self.world, self.model = world, model
            self.display = disp
            self.headless = False
            self.ns = '/' + (model[3:] if model.startswith('gz_') else model) + '_0'
            self.cmd = ['bash', 'scripts/run_simulation.sh', 'xtd2', model, world]
            print(f'[sim] 已认领平台此前启动的仿真 pid={pid} world={world} display={disp}')
            self.ensure_teleop()
            return

    @property
    def alive(self):
        """仿真进程是否在跑（含"认领"来的进程）"""
        if self.proc is not None and self.proc.poll() is None:
            return True
        if self.adopted_pid:
            try:
                os.kill(self.adopted_pid, 0)
                return True
            except OSError:
                self.adopted_pid = 0
        return False

    def status(self):
        alive = self.proc is not None and self.proc.poll() is None
        if not alive and self.adopted_pid:
            try:
                os.kill(self.adopted_pid, 0)
                alive = True
            except OSError:
                alive = False
                self.adopted_pid = 0
        tz = self.teleop is not None and self.teleop.poll() is None
        if self.proc is not None:
            self.exit_code = self.proc.poll()
        return {'alive': alive, 'world': self.world, 'model': self.model,
                'cmd': ' '.join(self.cmd),
                'log': self.log,
                'exit_code': self.exit_code,
                'elapsed': round(time.time() - self.started_at, 1) if self.started_at else 0,
                'log_tail': self._tail(),
                'headless': self.headless, 'ns': self.ns, 'teleop': tz,
                'display': getattr(self, 'display', DISPLAY),
                'silent': getattr(self, 'display', DISPLAY) != DISPLAY,
                'cam': CAM, 'phase': self._phase(alive, tz)}

    def ensure_teleop(self):
        """确保遥控节点在运行。

        平台重启后会"认领"已在跑的仿真，但认领不会自动拉起遥控节点 ——
        此时点「起飞」指令没人接收，界面表现为"点了没反应"。
        这里做自愈：缺了就补一个。
        """
        if self.teleop is not None and self.teleop.poll() is None:
            return True
        if not self.ns:
            return False
        try:
            tlog = ROOT / 'logs/platform' / f'teleop_{self.world or "sim"}.log'
            tlog.parent.mkdir(parents=True, exist_ok=True)
            env = dict(CHILD_ENV)
            env['DRONE_PLATFORM_MODE'] = '1'
            if self.display and self.display != DISPLAY:
                env['DISPLAY'] = self.display
            self.teleop = subprocess.Popen(
                ['ros2', 'run', 'drone_sim', 'web_teleop',
                 '--ros-args', '-p', f'px4_ns:={self.ns}'],
                cwd=str(ROOT), env=env,
                stdout=open(tlog, 'wb'), stderr=subprocess.STDOUT,
                start_new_session=True)
            _mark_owned(self.teleop)
            print(f'[sim] 已补起遥控节点 ns={self.ns}')
            return True
        except Exception as e:
            print(f'[sim] 遥控节点启动失败: {e}')
            return False

    def _phase(self, alive, teleop_alive):
        """真实阶段：进程活着不等于在正常工作，遥测长时间不动要标出来。"""
        if not alive:
            return 'stopped'
        if not teleop_alive:
            return 'starting'
        try:
            snap = bridge.snapshot()
            data = snap.get('data') or {}
            age = data.get('age', 0)
            if data and age > 60:
                return 'unresponsive'      # 进程在，但已经 60s 没有新遥测
        except Exception:
            pass
        return 'running'

    def _tail(self, n=12):
        """读子进程日志尾部（启动失败时这就是唯一线索）"""
        try:
            if not self.log or not Path(self.log).exists():
                return []
            with open(self.log, 'rb') as f:
                f.seek(max(0, os.path.getsize(self.log) - 6000))
                txt = f.read().decode('utf-8', 'ignore')
            return [ln for ln in txt.splitlines() if ln.strip()][-n:]
        except Exception:
            return []

    def start(self, world, model, headless=False, teleop=True, silent=False):
        if self.proc is not None and self.proc.poll() is None:
            return False, f'仿真已在运行（{self.world}），先停止'
        if not re.fullmatch(r'[A-Za-z0-9_]+', world) or not re.fullmatch(r'[A-Za-z0-9_]+', model):
            return False, '世界/机型名非法'
        # 不干扰命令行：若有非平台启动的仿真在跑，直接拒绝，而不是去清理它
        f = foreign_sim_count()
        if f:
            return False, (f'检测到 {f} 个非本平台启动的仿真进程（可能是你在命令行起的）。'
                           f'平台不会去动它们；请先在命令行停止，再从这里启动。')
        log = ROOT / 'logs/platform' / f'sim_{world}.log'
        log.parent.mkdir(parents=True, exist_ok=True)
        env = dict(CHILD_ENV)
        # 平台模式：launch 层据此跳过 XTDrone2 通信节点，
        # 保证 /fmu/in/trajectory_setpoint 只有 web_teleop 一个写入者。
        env['DRONE_PLATFORM_MODE'] = '1'
        self.display = DISPLAY
        # 静默模式：把 Gazebo GUI 跑在 Xvfb 虚拟屏上 —— 桌面不弹窗，
        # 但 GUI 与 /gui/* 服务都在，视角控制与抓帧照常工作。
        if silent and not headless:
            if shutil.which('Xvfb') is None:
                return False, '静默模式需要 Xvfb，但系统未安装'
            disp = ':99'
            try:
                # 必须判断**Xvfb 进程是否真的在跑**。
                # 只看 /tmp/.X11-unix/X99 会踩坑：进程被 kill 后 socket 文件仍残留，
                # 于是误判"已有显示"，gz 连不上 :99 直接退出（日志里只有
                # "已清理全部仿真进程" 一行，非常难查）。
                alive = False
                try:
                    r = subprocess.run(['pgrep', '-f', f'Xvfb {disp}'],
                                       capture_output=True, text=True, timeout=5)
                    alive = bool(r.stdout.strip())
                except Exception:
                    alive = False
                # C1: WSL 的 /tmp/.X11-unix 被 WSLg 挂成只读（且 mode 777 而非 1777），
                # Xvfb 无法在那里创建套接字 -> 启动失败。检测不可写时改用 TCP 显示。
                use_tcp = False
                x11dir = Path('/tmp/.X11-unix')
                try:
                    if x11dir.exists():
                        probe = x11dir / '.drone_write_test'
                        probe.write_text('x')
                        probe.unlink()
                    else:
                        x11dir.mkdir(parents=True, exist_ok=True)
                except OSError:
                    use_tcp = True
                    print('[cam] /tmp/.X11-unix 不可写（WSL 常见），Xvfb 改用 TCP 显示')

                if not alive:
                    # 清理**残留 socket 与锁文件**。
                    # X 启动失败最常见的原因就是 /tmp/.X99-lock 残留：
                    # Xvfb 会报 "Server is already active for display 99" 然后立刻退出，
                    # 上层只看到"启动失败"，很难查。
                    for stale in (f'/tmp/.X11-unix/X{disp[1:]}', f'/tmp/.X{disp[1:]}-lock'):
                        try:
                            Path(stale).unlink()
                        except OSError:
                            pass
                    xlog = ROOT / 'logs/platform/xvfb.log'
                    xlog.parent.mkdir(parents=True, exist_ok=True)
                    xvfb_args = ['Xvfb', disp, '-screen', '0', '1280x1024x24']
                    if use_tcp:
                        # 不建 unix socket，改走 TCP（:99 对应 6099 端口）
                        xvfb_args += ['-nolisten', 'unix', '-listen', 'tcp']
                    self.xvfb = subprocess.Popen(
                        xvfb_args,
                        stdout=open(xlog, 'wb'), stderr=subprocess.STDOUT,
                        start_new_session=True)
                    await_ok = False
                    for _ in range(20):
                        time.sleep(0.3)
                        if Path(f'/tmp/.X11-unix/X{disp[1:]}').exists():
                            await_ok = True
                            break
                    if not await_ok:
                        detail = ''
                        try:
                            detail = (ROOT / 'logs/platform/xvfb.log').read_text()[-300:]
                        except Exception:
                            pass
                        return False, f'Xvfb 启动失败：{detail.strip() or "无输出（见 logs/platform/xvfb.log）"}'
                # TCP 模式：DISPLAY 要写成 127.0.0.1:99，且就绪判断不能用 socket 文件
                if use_tcp:
                    disp = f'127.0.0.1:{disp.lstrip(":")}'
                    for _ in range(30):
                        time.sleep(0.3)
                        rc, _out = _run(['bash', '-lc',
                                         f'xdpyinfo -display {disp} >/dev/null 2>&1'])
                        if rc == 0:
                            break
                self.display = disp
                env['DISPLAY'] = disp
            except Exception as e:
                return False, f'Xvfb 启动异常: {e}'
        if headless:
            env['DRONE_HEADLESS'] = '1'        # 补丁 0021: gz sim -s（只跑物理, 不开 GUI）
        self.cmd = ['bash', 'scripts/run_simulation.sh', 'xtd2', model, world]
        if silent:
            self.cmd = ['DRONE_HEADLESS=0 DISPLAY=' + self.display] + self.cmd
        self.started_at = time.time()
        self.exit_code = None
        self.proc = subprocess.Popen(
            ['bash', str(ROOT / 'scripts/run_simulation.sh'), 'xtd2', model, world],
            cwd=str(ROOT), env=env,
            stdout=open(log, 'wb'), stderr=subprocess.STDOUT,
            start_new_session=True)
        _mark_owned(self.proc)
        self.world, self.model, self.log = world, model, str(log)
        self.headless = headless
        self.ns = '/' + (model[3:] if model.startswith('gz_') else model) + '_0'

        # 自动起网页遥控节点（无头时没有键盘/手柄, 控制全靠网页）
        kill_stale_sim()
        if teleop:
            kill_stale_teleop()
            tlog = ROOT / 'logs/platform' / f'teleop_{world}.log'
            self.teleop = subprocess.Popen(
                ['ros2', 'run', 'drone_sim', 'web_teleop',
                 '--ros-args', '-p', f'px4_ns:={self.ns}'],
                cwd=str(ROOT), env=env,
                stdout=open(tlog, 'wb'), stderr=subprocess.STDOUT,
                start_new_session=True)
            _mark_owned(self.teleop)
        # 启动后自动把 GUI 相机设为"跟随机体"，用户一打开就能看到飞机
        # （不阻塞启动流程：后台等几秒再设，避免和 GUI 初始化抢）
        async def _auto_follow():
            await asyncio.sleep(12)
            name = (self.ns or '/x500_0').lstrip('/')
            ok, out = await _gz_camera(['setup', f'--name={name}'])
            CAM['follow'] = ok
            print(f'[cam] 自动跟随 {"成功" if ok else "失败"}: {out[-80:]}')
        try:
            asyncio.create_task(_auto_follow())
        except Exception:
            pass

        mode = '无头' if headless else ('静默' if silent else '窗口')
        return True, f'已启动仿真：{world} / {model}（{mode}），遥控节点 {self.ns}'

    def stop(self):
        if (self.proc is None or self.proc.poll() is not None) and not self.adopted_pid:
            self.proc = None
            return False, '没有正在运行的仿真'
        if self.adopted_pid:
            try:
                os.killpg(os.getpgid(self.adopted_pid), 15)
            except Exception:
                pass
            self.adopted_pid = 0
            self.display = DISPLAY
            return True, '已停止（认领的）仿真'
        _kill_owned(self.proc)
        self.proc = None
        if self.teleop is not None and self.teleop.poll() is None:
            _kill_owned(self.teleop)
        self.teleop = None
        kill_stale_teleop()
        kill_stale_sim()
        self.exit_code = -15
        if getattr(self, 'xvfb', None) is not None:
            try:
                os.killpg(os.getpgid(self.xvfb.pid), 15)
            except Exception:
                pass
            self.xvfb = None
        self.display = DISPLAY
        # 不调用 clean_sim.sh：只停自己的进程组，保持与命令行互不干扰
        return True, '已停止仿真（未触碰其它进程）'


sim = Sim()


async def api_sim_start(request):
    data = await request.json()
    ok, msg = sim.start(data.get('world', 'aruco'), data.get('model', 'gz_x500_mono_cam'),
                        headless=bool(data.get('headless', False)),
                        teleop=bool(data.get('teleop', True)),
                        silent=bool(data.get('silent', True)))
    return web.json_response({'ok': ok, 'msg': msg}, status=200 if ok else 409)


async def api_sim_stop(request):
    ok, msg = sim.stop()
    return web.json_response({'ok': ok, 'msg': msg})


async def api_cmd(request):
    """网页控制指令 -> <ns>/web_teleop/cmd"""
    data = await request.json()
    ns = data.get('ns') or (sim.ns if sim.ns else '/x500_0')
    payload = data.get('cmd') or {}
    if not isinstance(payload, dict) or 'cmd' not in payload:
        return web.json_response({'ok': False, 'msg': '缺少 cmd 字段'}, status=400)
    # 指令发出前先确保遥控节点在跑（认领场景下它可能没起来）
    if sim.alive:
        sim.ensure_teleop()
    pubs = bridge.setpoint_publishers(ns)
    if pubs > 1:
        return web.json_response({
            'ok': False,
            'msg': (f'检测到 {pubs} 个节点在写 PX4 设定点（应为 1）。'
                    f'多写入者会让飞机不动；请用平台模式重启仿真（DRONE_PLATFORM_MODE=1）。'),
            'ns': ns, 'setpoint_pubs': pubs}, status=409)
    ok, msg = bridge.send_cmd(ns, payload)
    return web.json_response({'ok': ok, 'msg': msg, 'ns': ns},
                             status=200 if ok else 503)


async def api_models_airframe(request):
    return web.json_response({'models': list_airframes()})


async def api_selfcheck(request):
    return web.json_response(selfcheck())


async def api_worlds(request):
    return web.json_response(list_worlds())


async def api_models(request):
    return web.json_response(list_models())


async def stream_gz(request):
    return await mjpeg_stream(request, gz_frames)


async def stream_cam(request):
    topic = request.query.get('topic', '')
    if not topic.startswith('/'):
        return web.json_response({'ok': False, 'msg': 'topic 非法'}, status=400)
    return await mjpeg_stream(request, lambda: cam_frames(topic))


def _boot_adopt():
    try:
        kill_stale_teleop()
        sim.adopt_existing()
    except Exception as e:
        print(f'[sim] 认领失败: {e}')


def main():
    global bridge
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--host', default='127.0.0.1')
    args = ap.parse_args()

    bridge = RosBridge()
    bridge.start()
    _boot_adopt()

    app = web.Application(middlewares=[no_cache_static])
    app.add_routes([
        web.get('/', index),
        web.get('/api/state', api_state),
        web.get('/api/worlds', api_worlds),
        web.get('/api/models', api_models),
        web.post('/api/job', api_job_start),
        web.post('/api/job/stop', api_job_stop),
        web.post('/api/sim/start', api_sim_start),
        web.post('/api/sim/stop', api_sim_stop),
        web.post('/api/cmd', api_cmd),
        web.post('/api/camera', api_camera),
        web.get('/api/selfcheck', api_selfcheck),
        web.get('/api/airframes', api_models_airframe),
        web.get('/ws', ws_handler),
        web.get('/stream/gz', stream_gz),
        web.get('/stream/cam', stream_cam),
        web.static('/static', str(WEB)),
    ])
    print(f'Drone_ros2 平台: http://{args.host}:{args.port}/  (DISPLAY={DISPLAY})')
    web.run_app(app, host=args.host, port=args.port, print=None)


if __name__ == '__main__':
    main()
