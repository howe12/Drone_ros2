#!/usr/bin/env python3
"""
Gazebo GUI 相机控制（供网页拖拽视角用）
=======================================
用法:
    python3 tools/gz_camera.py orbit --yaw 0 --pitch 25 --dist 16 --focus 0,0,0
    python3 tools/gz_camera.py follow --name x500_0
    python3 tools/gz_camera.py preset top|side|front|reset

坐标约定（实测标定，不是猜的）:
    * 相机默认朝向 **+Y**，上方 **+Z**（ENU）
    * 位置 = focus + dist*(sin(yaw)cos(pitch), -cos(yaw)cos(pitch), sin(pitch))
    * 姿态欧拉 = (roll=0, pitch, yaw)
  标定依据: 世界文件里 `<camera_pose>0 -14 7 0 0.42 0</camera_pose>` 能得到很好的斜视图，
  代入上式反推即可（yaw=0, pitch=0.42 rad → 位置 ≈ (0,-14.3,6.4)）。

服务:
    /gui/move_to/pose  请求类型 gz.msgs.GUICamera（**不是** gz.msgs.Pose，传错会超时）
    /gui/follow        请求类型 gz.msgs.StringMsg
"""
import argparse
import math
import subprocess
import sys


def euler_to_quat(pitch, yaw):
    """roll=0 的欧拉角 -> 四元数（yaw 绕 Z，pitch 绕 Y）"""
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sp * sy, sp * cy, cp * sy, cp * cy)      # x, y, z, w


def call(service, reqtype, req):
    cmd = ['gz', 'service', '-s', service, '--reqtype', reqtype,
           '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=8)
        return 'data: true' in (r.stdout or '')
    except Exception as e:
        print(f'gz service 调用失败: {e}', file=sys.stderr)
        return False


def orbit(focus, dist, yaw_deg, pitch_deg):
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg)
    fx, fy, fz = focus
    px = fx + dist * math.sin(yaw) * math.cos(pitch)
    py = fy - dist * math.cos(yaw) * math.cos(pitch)
    pz = fz + dist * math.sin(pitch)
    qx, qy, qz, qw = euler_to_quat(pitch, yaw)
    req = (f'pose: {{position: {{x: {px:.3f}, y: {py:.3f}, z: {pz:.3f}}}, '
           f'orientation: {{x: {qx:.5f}, y: {qy:.5f}, z: {qz:.5f}, w: {qw:.5f}}}}}')
    ok = call('/gui/move_to/pose', 'gz.msgs.GUICamera', req)
    print(f'{"✓" if ok else "✗"} orbit yaw={yaw_deg} pitch={pitch_deg} dist={dist} '
          f'pos=({px:.1f},{py:.1f},{pz:.1f})')
    return ok


def follow(name):
    ok = call('/gui/follow', 'gz.msgs.StringMsg', f'data: "{name}"')
    print(f'{"✓" if ok else "✗"} follow {name}')
    return ok


PRESETS = {
    'top':   dict(focus=(0, 0, 0), dist=22, yaw=0, pitch=85),
    'side':  dict(focus=(0, 0, 1), dist=16, yaw=90, pitch=20),
    'front': dict(focus=(0, 0, 1), dist=16, yaw=0, pitch=18),
    'reset': dict(focus=(0, 0, 0), dist=14, yaw=0, pitch=26),
}


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='mode', required=True)

    o = sub.add_parser('orbit')
    o.add_argument('--focus', default='0,0,0')
    o.add_argument('--dist', type=float, default=16)
    o.add_argument('--yaw', type=float, default=0)
    o.add_argument('--pitch', type=float, default=25)

    f = sub.add_parser('follow')
    f.add_argument('--name', required=True)

    p = sub.add_parser('preset')
    p.add_argument('name', choices=list(PRESETS))

    a = ap.parse_args()
    if a.mode == 'orbit':
        focus = tuple(float(x) for x in a.focus.split(','))
        sys.exit(0 if orbit(focus, a.dist, a.yaw, a.pitch) else 1)
    if a.mode == 'follow':
        sys.exit(0 if follow(a.name) else 1)
    cfg = PRESETS[a.name]
    sys.exit(0 if orbit(cfg['focus'], cfg['dist'], cfg['yaw'], cfg['pitch']) else 1)


if __name__ == '__main__':
    main()
