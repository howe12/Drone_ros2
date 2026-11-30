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
                    if not tr or abs(tr[-1][0] - m.x) + abs(tr[-1][1] - m.y) > 0.05:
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

    def snapshot(self):
        """选最近有数据的命名空间作为当前机体"""
        with self.lock:
            if not self.snaps:
                return {'ok': self.ok, 'err': self.err, 'ns': None}
            ns = max(self.snaps, key=lambda k: self.snaps[k].get('t', 0))
            s = dict(self.snaps[ns])
            tr = list(self.traj.get(ns, []))
            hz = self.hz.get(ns, 0)
        age = time.time() - s.get('t', 0)
        s['age'] = round(age, 2)
        s['hz'] = hz
        s['traj'] = tr[-200:]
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
            return {'id': self.id, 'state': self.state if alive else
                    ('running' if alive else ('idle' if not self.id else 'finished')),
                    'alive': alive, 'elapsed': el,
                    'tail': tail.splitlines()[-14:]}

    def start(self, scenario):
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                return False, '已有任务在运行，请先停止'
            log = ROOT / 'logs/platform' / f'{scenario.replace(".", "_")}.log'
            log.parent.mkdir(parents=True, exist_ok=True)
            cmd = ['bash', str(ROOT / 'scripts/grade.sh'),
                   '--scenario', scenario, '--runs', '1']
            self.proc = subprocess.Popen(cmd, cwd=str(ROOT), env=CHILD_ENV,
                                         stdout=open(log, 'wb'),
                                         stderr=subprocess.STDOUT,
                                         start_new_session=True)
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
            try:
                os.killpg(os.getpgid(self.proc.pid), 15)
            except Exception:
                try:
                    self.proc.terminate()
                except Exception:
                    pass
            self.proc = None
            # 清理残留仿真进程
            subprocess.run(['bash', str(ROOT / 'scripts/clean_sim.sh'), '--quiet'],
                           cwd=str(ROOT), capture_output=True)
            return True, '已停止并清理'


job = Job()

# 子进程必须拿到 DISPLAY, 否则 Gazebo 以无窗口方式起来 -> 平台抓不到画面
DISPLAY = os.environ.get('DISPLAY') or ':0'
CHILD_ENV = dict(os.environ, DISPLAY=DISPLAY)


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


_wid_cache = {'wid': '', 't': 0.0}


async def _find_gz_window(env):
    """异步查找 Gazebo 窗口（带 8s 缓存）。
    坑: 早先这里用同步 subprocess.run(timeout=25), 在 async 生成器里会把**整个事件循环**
    堵死 —— 浏览器一打开页面就请求 /stream/gz, 结果所有 HTTP 请求全部挂起。
    """
    now = time.time()
    if _wid_cache['wid'] and now - _wid_cache['t'] < 8:
        return _wid_cache['wid']
    try:
        proc = await asyncio.create_subprocess_exec(
            sys.executable, str(ROOT / 'tools/raise_gz_window.py'),
            '--wait', '10', '--quiet',
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL, env=env)
        out, _ = await asyncio.wait_for(proc.communicate(), timeout=15)
        wid = (out or b'').decode().split()[0] if out.strip() else ''
    except Exception:
        wid = ''
    if wid:
        _wid_cache.update(wid=wid, t=now)
    return wid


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
        env = dict(os.environ, DISPLAY=DISPLAY)
        while True:
            if not self.slots:
                await asyncio.sleep(0.5)
                continue
            wid = await _find_gz_window(env)
            if not wid:
                await asyncio.sleep(3)
                continue
            cmd = ['ffmpeg', '-loglevel', 'error', '-nostdin', '-y',
                   '-f', 'x11grab', '-window_id', wid, '-framerate', '10',
                   '-i', DISPLAY,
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


async def api_state(request):
    tiers = _cached('tiers', load_tiers, 15)
    return web.json_response({
        'telemetry': bridge.snapshot(),
        'job': job.status(),
        'sim': sim.status(),
        'stream': hub.stats(),
        'display': DISPLAY,
        'tiers': tiers,
        'worlds': _cached('worlds', list_worlds, 60),
        'models': _cached('models', list_models, 60),
    })


async def ws_handler(request):
    ws = web.WebSocketResponse(heartbeat=20)
    await ws.prepare(request)
    try:
        while not ws.closed:
            await ws.send_str(json.dumps({
                'telemetry': bridge.snapshot(),
                'job': job.status(),
                'sim': sim.status(),
        'stream': hub.stats(),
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

    def status(self):
        alive = self.proc is not None and self.proc.poll() is None
        tz = self.teleop is not None and self.teleop.poll() is None
        return {'alive': alive, 'world': self.world, 'model': self.model,
                'headless': self.headless, 'ns': self.ns, 'teleop': tz}

    def start(self, world, model, headless=False, teleop=True):
        if self.proc is not None and self.proc.poll() is None:
            return False, f'仿真已在运行（{self.world}），先停止'
        if not re.fullmatch(r'[A-Za-z0-9_]+', world) or not re.fullmatch(r'[A-Za-z0-9_]+', model):
            return False, '世界/机型名非法'
        log = ROOT / 'logs/platform' / f'sim_{world}.log'
        log.parent.mkdir(parents=True, exist_ok=True)
        env = dict(CHILD_ENV)
        if headless:
            env['DRONE_HEADLESS'] = '1'        # 补丁 0021: gz sim -s（只跑物理, 不开 GUI）
        self.proc = subprocess.Popen(
            ['bash', str(ROOT / 'scripts/run_simulation.sh'), 'xtd2', model, world],
            cwd=str(ROOT), env=env,
            stdout=open(log, 'wb'), stderr=subprocess.STDOUT,
            start_new_session=True)
        self.world, self.model, self.log = world, model, str(log)
        self.headless = headless
        self.ns = '/' + (model[3:] if model.startswith('gz_') else model) + '_0'

        # 自动起网页遥控节点（无头时没有键盘/手柄, 控制全靠网页）
        if teleop:
            tlog = ROOT / 'logs/platform' / f'teleop_{world}.log'
            self.teleop = subprocess.Popen(
                ['ros2', 'run', 'drone_sim', 'web_teleop',
                 '--ros-args', '-p', f'px4_ns:={self.ns}'],
                cwd=str(ROOT), env=env,
                stdout=open(tlog, 'wb'), stderr=subprocess.STDOUT,
                start_new_session=True)
        return True, (f'已启动仿真：{world} / {model}'
                      + ('（无头）' if headless else '') + f'，遥控节点 {self.ns}')

    def stop(self):
        if self.proc is None or self.proc.poll() is not None:
            self.proc = None
            subprocess.run(['bash', str(ROOT / 'scripts/clean_sim.sh'), '--quiet'],
                           cwd=str(ROOT), capture_output=True, env=CHILD_ENV)
            return False, '没有正在运行的仿真（已清理残留）'
        try:
            os.killpg(os.getpgid(self.proc.pid), 15)
        except Exception:
            pass
        self.proc = None
        if self.teleop is not None and self.teleop.poll() is None:
            try:
                os.killpg(os.getpgid(self.teleop.pid), 15)
            except Exception:
                pass
        self.teleop = None
        subprocess.run(['bash', str(ROOT / 'scripts/clean_sim.sh'), '--quiet'],
                       cwd=str(ROOT), capture_output=True, env=CHILD_ENV)
        return True, '已停止仿真并清理'


sim = Sim()


async def api_sim_start(request):
    data = await request.json()
    ok, msg = sim.start(data.get('world', 'aruco'), data.get('model', 'gz_x500_mono_cam'),
                        headless=bool(data.get('headless', False)),
                        teleop=bool(data.get('teleop', True)))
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
    ok, msg = bridge.send_cmd(ns, payload)
    return web.json_response({'ok': ok, 'msg': msg, 'ns': ns},
                             status=200 if ok else 503)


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


def main():
    global bridge
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--host', default='127.0.0.1')
    args = ap.parse_args()

    bridge = RosBridge()
    bridge.start()

    app = web.Application()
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
        web.get('/ws', ws_handler),
        web.get('/stream/gz', stream_gz),
        web.get('/stream/cam', stream_cam),
        web.static('/static', str(WEB)),
    ])
    print(f'Drone_ros2 平台: http://{args.host}:{args.port}/  (DISPLAY={DISPLAY})')
    web.run_app(app, host=args.host, port=args.port, print=None)


if __name__ == '__main__':
    main()
