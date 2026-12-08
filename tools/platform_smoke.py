#!/usr/bin/env python3
"""
平台冒烟测试（可重复执行）
==========================
按产品验收方式覆盖：启动/停止仿真、相机、手动控制、任务、遥测、自检、推流、3D。

用法:
    python3 tools/platform_smoke.py [--base http://127.0.0.1:8092] [--no-flight]

退出码: 0 全部通过, 1 有失败项

设计原则:
  * 每项都能独立判定 PASS/FAIL，失败打印实际值（不掩盖）
  * 需要飞行的用例（takeoff/move/land）用 --no-flight 可跳过（不想动仿真时）
  * 只读用例不改变仿真状态；破坏性用例放在最后并恢复现场
"""
import argparse
import json
import sys
import time
import urllib.error
import urllib.request

BASE = 'http://127.0.0.1:8092'
RESULTS = []


def http(path, method='GET', body=None, timeout=30):
    url = BASE + path
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode() or '{}')
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.loads(e.read().decode() or '{}')
        except Exception:
            return e.code, {}
    except Exception as e:
        return 0, {'error': str(e)}


def check(name, cond, detail=''):
    RESULTS.append({'name': name, 'ok': bool(cond), 'detail': detail})
    print(f'  {"✓ PASS" if cond else "✗ FAIL"}  {name}' + (f'  [{detail}]' if detail else ''))
    return cond


def wait_until(fn, timeout, interval=2.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            if fn():
                return True, time.time() - t0
        except Exception:
            pass
        time.sleep(interval)
    return False, time.time() - t0


# ----------------------------------------------------------------- 测试分组
def t_basic():
    print('\n[1] 基础接口')
    st, d = http('/api/state')
    check('GET /api/state 返回 200', st == 200, f'status={st}')
    for k in ('telemetry', 'tiers', 'worlds', 'models', 'sim', 'stream', 'job'):
        check(f'state 含字段 {k}', k in d, list(d.keys()) and '')
    check('场景目录 14 个', len((d.get('tiers') or {}).get('tiers', [])) and
          sum(len(t['items']) for t in d['tiers']['tiers']) == 14,
          str(sum(len(t['items']) for t in (d.get('tiers') or {}).get('tiers', []))))
    check('世界列表非空', len(d.get('worlds', [])) > 0, str(len(d.get('worlds', []))))
    check('机型列表非空', len(d.get('airframes', [])) > 0, str(len(d.get('airframes', []))))
    check('每个场景都有 desc', all(it.get('desc') for t in d['tiers']['tiers'] for it in t['items']),
          '缺 desc 的: ' + str([it['id'] for t in d['tiers']['tiers'] for it in t['items'] if not it.get('desc')]))
    return d


def t_selfcheck():
    print('\n[2] 组件自检')
    st, d = http('/api/selfcheck', timeout=60)
    check('自检接口 200', st == 200)
    checks = d.get('checks', [])
    check('自检项 >= 10', len(checks) >= 10, str(len(checks)))
    bad = [c['name'] for c in checks if not c['ok']]
    check('无失败项（仿真未起时允许 PX4 遥测失败）', all(b == 'PX4 遥测数据' for b in bad), str(bad))
    return d


def t_sim_start(world='indoor_hall', model='gz_x500_mono_cam', silent=True):
    print('\n[3] 启动仿真')
    http('/api/sim/stop', 'POST')
    time.sleep(3)
    st, d = http('/api/sim/start', 'POST',
                 {'world': world, 'model': model, 'silent': silent}, timeout=60)
    check('启动接口返回 ok', d.get('ok'), d.get('msg', '')[:80])
    ok, dt = wait_until(lambda: (http('/api/state')[1].get('sim') or {}).get('alive'), 40)
    check('仿真进程存活', ok, f'{dt:.0f}s')
    st2, s = http('/api/state')
    sim = s.get('sim') or {}
    check('状态含执行命令', bool(sim.get('cmd')), sim.get('cmd', '')[:70])
    check('静默模式 display=:99', sim.get('display') == ':99', str(sim.get('display')))
    # 阈值取 5Hz：机器负载高时 gz 会降到 RTF<1，PX4 的 100Hz 按比例下降。
    # 真正要看的是"有没有数据 + 是否在更新"，绝对频率单列出来作参考。
    ok, dt = wait_until(lambda: ((http('/api/state')[1].get('telemetry') or {}).get('data') or {}).get('hz', 0) > 5, 150)
    hz = ((http('/api/state')[1].get('telemetry') or {}).get('data') or {}).get('hz', 0)
    check('遥测在持续更新(>5Hz)', ok, f'{hz} Hz, {dt:.0f}s')
    return sim


def t_camera():
    print('\n[4] 相机控制')
    for preset in ('front', 'side', 'top', 'reset'):
        st, d = http('/api/camera', 'POST', {'action': 'preset', 'preset': preset})
        check(f'预设 {preset} 成功', d.get('ok'), str(d.get('msg', ''))[:60])
    st, d = http('/api/camera', 'POST', {'action': 'orbit', 'dyaw': 40, 'dpitch': 10})
    check('拖拽(dyaw/dpitch)成功', d.get('ok'), str(d.get('msg', ''))[:60])
    st, d = http('/api/camera', 'POST', {'action': 'orbit', 'dscale': 1.2})
    check('缩放成功', d.get('ok'))
    check('相机状态可读(yaw/pitch/dist)', all(k in (d.get('cam') or {}) for k in ('yaw', 'pitch', 'dist')))


def t_stream():
    print('\n[5] 视频流')
    import subprocess
    for path, name in (('/stream/gz', 'Gazebo 窗口流'), ):
        p = subprocess.run(['timeout', '6', 'curl', '-s', '-N', BASE + path],
                           capture_output=True)
        data = p.stdout or b''
        n = data.count(b'\xff\xd8')
        check(f'{name}有帧', n >= 3, f'{n} 帧 / 6s, {len(data)//1024} KB')


def t_flight(alt=2.0):
    print('\n[6] 手动控制（真飞）')
    def tele():
        return (http('/api/state')[1].get('telemetry') or {}).get('data') or {}

    d0 = tele()
    check('起飞前未解锁', d0.get('armed') != 2, f"armed={d0.get('armed')}")

    st, r = http('/api/cmd', 'POST', {'cmd': {'cmd': 'takeoff', 'alt': alt}})
    check('takeoff 指令已投递', r.get('ok'), str(r.get('msg'))[:60])
    ok, dt = wait_until(lambda: tele().get('z', 0) > alt * 0.6, 60)
    z = tele().get('z')
    check(f'起飞到 {alt*0.6:.1f}m 以上', ok, f'z={z:.2f}m ({dt:.0f}s)')

    ok2, _ = wait_until(lambda: tele().get('armed') == 2, 20)
    check('已解锁', ok2, f"armed={tele().get('armed')}")

    # 前进：模拟**真实按键**（网页端按住方向键每 200ms 发一次），
    # 然后**等它真的动起来**（最多 45s）。仿真在负载高时 RTF 可能只有 0.25，
    # 固定等 4 秒测出的位移不代表控制失效，所以这里用"最终是否达到"判定，
    # 而不是放宽阈值。
    p0 = tele()
    stop_at = time.time() + 45
    moved = False
    while time.time() < stop_at:
        http('/api/cmd', 'POST', {'cmd': {'cmd': 'vel', 'vx': 0.8, 'vy': 0, 'vz': 0, 'yaw_rate': 0}})
        time.sleep(0.25)
        p1 = tele()
        dist = ((p1.get('x', 0) - p0.get('x', 0)) ** 2 + (p1.get('y', 0) - p0.get('y', 0)) ** 2) ** 0.5
        if dist > 0.5:
            moved = True
            break
    http('/api/cmd', 'POST', {'cmd': {'cmd': 'vel', 'vx': 0, 'vy': 0, 'vz': 0}})
    check('前进指令产生位移', moved, f'位移 {dist:.2f} m')

    # 悬停：停止指令后应在**有限时间内**自行停住。
    # 注意 RTF 可能只有 0.25，2.5s 墙钟只有 0.6s 仿真时间，PX4 还没刹完车，
    # 所以这里"等到停住"（最多 25s），而不是放宽速度阈值。
    v0 = abs(tele().get('vx', 0)) + abs(tele().get('vy', 0))
    ok_h, dt_h = wait_until(lambda: (abs(tele().get('vx', 0)) + abs(tele().get('vy', 0))) < 0.4, 25, interval=1.0)
    v1 = abs(tele().get('vx', 0)) + abs(tele().get('vy', 0))
    check('无指令后自行悬停', ok_h, f'速度 {v0:.2f} -> {v1:.2f} m/s, {dt_h:.0f}s')

    http('/api/cmd', 'POST', {'cmd': {'cmd': 'land'}})
    ok3, dt = wait_until(lambda: tele().get('z', 9) < 0.4, 60)
    check('降落回地面', ok3, f"z={tele().get('z'):.2f}m (脱离高度)")


def t_job():
    print('\n[7] 任务判定（启动/停止）')
    st, d = http('/api/job', 'POST', {'scenario': 'ctrl.takeoff_hover_land'})
    check('任务启动成功', d.get('ok'), str(d.get('msg'))[:60])
    time.sleep(6)
    st2, s = http('/api/state')
    job = s.get('job') or {}
    check('任务在运行', job.get('alive') or job.get('id'), f"id={job.get('id')} alive={job.get('alive')}")
    check('任务显示执行命令', bool(job.get('cmd')), str(job.get('cmd'))[:70])
    st3, d3 = http('/api/job/stop', 'POST')
    check('停止任务成功', d3.get('ok'), str(d3.get('msg'))[:60])
    time.sleep(3)
    st4, s4 = http('/api/state')
    check('任务已停止', not (s4.get('job') or {}).get('alive'), str((s4.get('job') or {}).get('state')))


def t_guards():
    print('\n[8] 边界与防护')
    st, d = http('/api/sim/start', 'POST', {'world': '../etc', 'model': 'gz_x500'})
    check('非法世界名被拒', not d.get('ok'), str(d.get('msg'))[:50])
    # 注意顺序：仿真此时应仍在跑（前面的 job 会 kill 掉它，所以这里先确保有活着的仿真）
    st0, s0 = http('/api/state')
    if not (s0.get('sim') or {}).get('alive'):
        http('/api/sim/start', 'POST', {'world': 'indoor_hall', 'model': 'gz_x500_mono_cam', 'silent': True})
        wait_until(lambda: (http('/api/state')[1].get('sim') or {}).get('alive'), 30)
    st, d = http('/api/sim/start', 'POST', {'world': 'indoor_hall', 'model': 'gz_x500', 'silent': True})
    check('仿真在运行时重复启动被拒', not d.get('ok'), str(d.get('msg'))[:60])
    st, d = http('/api/cmd', 'POST', {})
    check('缺 cmd 字段被拒(400)', st == 400, f'status={st}')
    st, d = http('/api/camera', 'POST', {'action': 'nonsense'})
    check('未知相机动作不崩', st == 200, f'status={st}')


def t_shutdown():
    print('\n[9] 停止仿真')
    st, d = http('/api/sim/stop', 'POST')
    check('停止接口 ok', d.get('ok') or '没有正在运行' in str(d.get('msg')), str(d.get('msg'))[:60])
    ok, dt = wait_until(lambda: not (http('/api/state')[1].get('sim') or {}).get('alive'), 30)
    check('仿真已停止', ok, f'{dt:.0f}s')
    # 遥测要等桥接不再收到新消息才会变旧，给 8 秒余量
    ok2, dt2 = wait_until(lambda: (((http('/api/state')[1].get('telemetry') or {}).get('data') or {})
                                   .get('age', 99) > 2), 8, interval=1.0)
    st2, s = http('/api/state')
    check('停止后遥测数据变旧', ok2,
          'age=' + str(((s.get('telemetry') or {}).get('data') or {}).get('age')))


def main():
    global BASE
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', default=BASE)
    ap.add_argument('--no-flight', action='store_true')
    ap.add_argument('--no-job', action='store_true')
    ap.add_argument('--keep-running', action='store_true', help='结束时不停仿真')
    ap.add_argument('--windowed', action='store_true',
                    help='用窗口模式启动仿真（WSL 的 Xvfb 不可用时用这个）')
    ap.add_argument('--silent', action='store_true', default=True,
                    help='静默模式（默认）；与 --windowed 互斥')
    a = ap.parse_args()
    BASE = a.base.rstrip('/')

    t0 = time.time()
    print(f'平台冒烟测试 -> {BASE}')
    try:
        t_basic()
        t_selfcheck()
        t_sim_start(silent=not a.windowed)
        t_camera()
        t_stream()
        if not a.no_flight:
            t_flight()
        if not a.no_job:
            t_job()
        t_guards()
        if not a.keep_running:
            t_shutdown()
    finally:
        ok = sum(1 for r in RESULTS if r['ok'])
        total = len(RESULTS)
        print('\n' + '=' * 58)
        print(f'结果: {ok}/{total} 通过，耗时 {time.time()-t0:.0f}s')
        fails = [r for r in RESULTS if not r['ok']]
        if fails:
            print('失败项:')
            for f in fails:
                print(f'  ✗ {f["name"]}  [{f["detail"]}]')
        print('=' * 58)
    return 0 if not [r for r in RESULTS if not r['ok']] else 1


if __name__ == '__main__':
    sys.exit(main())
