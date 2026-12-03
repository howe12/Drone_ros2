#!/usr/bin/env python3
"""
画面级测试（断言用户真正看到的东西）
====================================
补的是之前最大的缺口：旧的推流测试只数 JPEG 头，画面是黑屏/冻结/没有飞机都能 PASS。

覆盖:
  V1  帧可解码、不是纯色
  V2  画面未冻结（两帧有差异）
  V3  焦点与机体位置一致（相机真的对着飞机）
  V4  飞机在画面内（按相机参数投影到像素）
  V5  高度不穿地（双边断言，避免"z=-0.31 也算降落成功"）
  V6  预设视角数值回读（yaw/pitch/dist 真的改了）
  V7  orbit 会解除 follow（状态不说谎）

用法:
    python3 tools/visual_check.py --base http://127.0.0.1:8091
退出码: 0 全通过 / 1 有失败
"""
import argparse
import io
import json
import math
import sys
import time
import urllib.request

RESULTS = []


def http(path, method='GET', body=None, timeout=25):
    req = urllib.request.Request(
        BASE + path,
        data=json.dumps(body).encode() if body is not None else None,
        method=method, headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode() or '{}')
    except Exception as e:
        return 0, {'error': str(e)}


def check(name, ok, detail=''):
    RESULTS.append({'name': name, 'ok': bool(ok), 'detail': str(detail)[:140]})
    print(f'  {"✓ PASS" if ok else "✗ FAIL"}  {name}' + (f'  [{detail}]' if detail else ''))


def grab_frame(seconds=3.0):
    """从 MJPEG 流抓最后一帧完整 JPEG"""
    req = urllib.request.Request(BASE + '/stream/gz')
    end = time.time() + seconds
    buf = b''
    try:
        with urllib.request.urlopen(req, timeout=seconds + 3) as r:
            while time.time() < end:
                chunk = r.read(8192)
                if not chunk:
                    break
                buf += chunk
    except Exception:
        pass
    i, last = 0, b''
    while True:
        s = buf.find(b'\xff\xd8', i)
        if s < 0:
            break
        e = buf.find(b'\xff\xd9', s + 2)
        if e < 0:
            break
        last = buf[s:e + 2]
        i = e + 2
    return last


def decode(jpg):
    try:
        from PIL import Image
        import numpy as np
        im = Image.open(io.BytesIO(jpg)).convert('L')
        return np.asarray(im, dtype=np.int16), im.size
    except Exception as e:
        print(f'  (解码失败: {e})')
        return None, (0, 0)


def project(cam, pos, fov_h=60.0):
    """把机体位置投影成像素坐标（近似针孔模型，用于判断"在不在画面里"）。

    相机朝向按 gz_camera.py 的约定：yaw 绕 Z、pitch 向下倾。
    """
    fx, fy, fz = cam.get('focus', [0, 0, 0])
    yaw = math.radians(cam.get('yaw', 0))
    pitch = math.radians(cam.get('pitch', 0))
    dist = cam.get('dist', 10)
    cx = fx + dist * math.sin(yaw) * math.cos(pitch)
    cy = fy - dist * math.cos(yaw) * math.cos(pitch)
    cz = fz + dist * math.sin(pitch)
    # 机体相对相机
    dx, dy, dz = pos[0] - cx, pos[1] - cy, pos[2] - cz
    # 相机前向（水平朝向 focus，且带俯角）
    fwd = (-math.sin(yaw) * math.cos(pitch), math.cos(yaw) * math.cos(pitch), -math.sin(pitch))
    right = (math.cos(yaw), math.sin(yaw), 0.0)
    up = (fwd[1] * right[2] - fwd[2] * right[1],
          fwd[2] * right[0] - fwd[0] * right[2],
          fwd[0] * right[1] - fwd[1] * right[0])
    depth = dx * fwd[0] + dy * fwd[1] + dz * fwd[2]
    if depth <= 0.05:
        return None, depth
    rx = dx * right[0] + dy * right[1] + dz * right[2]
    ry = dx * up[0] + dy * up[1] + dz * up[2]
    tan_h = math.tan(math.radians(fov_h / 2))
    nx = rx / (depth * tan_h)
    ny = ry / (depth * tan_h * 0.8)      # 画面 4:5，纵向视野略窄
    return (0.5 + nx / 2, 0.5 - ny / 2), depth


def main():
    global BASE
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', default='http://127.0.0.1:8091')
    a = ap.parse_args()
    BASE = a.base.rstrip('/')

    print(f'画面级测试 -> {BASE}')
    _, st = http('/api/state')
    sim = st.get('sim') or {}
    tele = (st.get('telemetry') or {}).get('data') or {}
    if not sim.get('alive'):
        print('  ✗ 仿真没在跑，无法测试画面（先启动仿真）')
        return 1

    # ---------------- V1 帧质量 ----------------
    f1 = grab_frame(3)
    check('画面有帧', len(f1) > 5000, f'{len(f1)//1024} KB')
    g1, size = decode(f1)
    if g1 is None:
        check('画面可解码', False, 'PIL 解码失败')
        return 1
    check('画面可解码', True, f'{size[0]}x{size[1]}')
    check('非纯色/非黑屏', float(g1.std()) > 12, f'std={g1.std():.1f}')

    # ---------------- V2 未冻结 ----------------
    # 注意：静止场景里悬停的飞机只占很少像素，纯靠帧差分容易误判。
    # 这里用两个互补证据：服务端生产帧率 + 帧内容确实变化。
    time.sleep(1.5)
    f2 = grab_frame(3)
    g2, _ = decode(f2)
    diff = int((abs(g1 - g2) > 20).sum()) if g2 is not None and g2.shape == g1.shape else -1
    _, st_now = http('/api/state')
    fps = ((st_now.get('stream') or {}).get('fps') or 0)
    check('画面未冻结(生产帧率>=3 或 像素有变化)', fps >= 3 or diff > 50,
          f'fps={fps}, 变化像素 {diff}')

    # ---------------- V3 焦点与机体一致 ----------------
    _, st = http('/api/state')
    cam = (st.get('sim') or {}).get('cam') or {}
    tele = (st.get('telemetry') or {}).get('data') or {}
    pos = [tele.get('x', 0) or 0, tele.get('y', 0) or 0, tele.get('z', 0) or 0]
    foc = cam.get('focus') or [0, 0, 0]
    d_focus = math.dist(pos[:2], foc[:2])
    check('相机焦点对准机体(水平)', d_focus < 1.0, f'偏差 {d_focus:.2f} m')

    # ---------------- V4 机体在画面内 ----------------
    px, depth = project(cam, pos)
    inside = px is not None and 0.05 <= px[0] <= 0.95 and 0.05 <= px[1] <= 0.95
    check('机体落在画面内', inside,
          f'投影 {None if px is None else (round(px[0],2), round(px[1],2))}, 深度 {depth:.1f} m')

    # ---------------- V5 高度不穿地 ----------------
    z = tele.get('z')
    check('高度在合理范围(不穿地)', z is not None and -0.15 <= z <= 3.0, f'z={z}')

    # ---------------- V6 预设数值回读 ----------------
    http('/api/camera', 'POST', {'action': 'preset', 'preset': 'side'})
    time.sleep(1.5)
    _, st = http('/api/state')
    cam2 = (st.get('sim') or {}).get('cam') or {}
    ok_side = abs(cam2.get('yaw', 0) - 90) < 3 and abs(cam2.get('dist', 0) - 7) < 0.6
    check('预设 side 生效(90°/7m)', ok_side, f"yaw={cam2.get('yaw')}, dist={cam2.get('dist')}")

    # ---------------- V7 orbit 解除 follow ----------------
    http('/api/camera', 'POST', {'action': 'follow', 'on': True})
    time.sleep(1.0)
    _, st = http('/api/state')
    follow_on = ((st.get('sim') or {}).get('cam') or {}).get('follow')
    http('/api/camera', 'POST', {'action': 'orbit', 'dyaw': 10})
    time.sleep(1.0)
    _, st = http('/api/state')
    follow_after = ((st.get('sim') or {}).get('cam') or {}).get('follow')
    check('follow 可开启', bool(follow_on), str(follow_on))
    check('手动转视角后 follow 置 false(状态不撒谎)', follow_after is False, str(follow_after))

    # 恢复跟随，方便用户继续用
    http('/api/camera', 'POST', {'action': 'follow', 'on': True})

    ok = sum(1 for r in RESULTS if r['ok'])
    print(f'\n结果: {ok}/{len(RESULTS)} 通过')
    for r in RESULTS:
        if not r['ok']:
            print(f'  ✗ {r["name"]}  [{r["detail"]}]')
    return 0 if ok == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())
