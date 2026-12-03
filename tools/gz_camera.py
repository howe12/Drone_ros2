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


def unfollow():
    """停止跟随。

    为什么重要：Gazebo GUI 一旦进入跟随模式，会**持续覆盖** /gui/move_to/pose，
    我们算好的机位根本不会生效（表现为"按钮点了、画面不动"）。
    空字符串即可解除。
    """
    ok = call('/gui/follow', 'gz.msgs.StringMsg', 'data: ""')
    print(f'{"✓" if ok else "✗"} unfollow')
    return ok


def set_offset(x, y, z):
    """设置跟随偏移：相机相对机体的位置。

    (0, -6, 3) = 机体后方 6 m、上方 3 m 的 3/4 视角，室内 20 m 场景实测机体清晰可见。
    """
    ok = call('/gui/follow/offset', 'gz.msgs.Vector3d', f'x: {x}, y: {y}, z: {z}')
    print(f'{"✓" if ok else "✗"} follow offset ({x}, {y}, {z})')
    return ok


def setup_follow(name, offset=(0.0, -6.0, 3.0)):
    """跟随 + 偏移一步到位（平台启动仿真后自动调用）"""
    ok1 = follow(name)
    ok2 = set_offset(*offset)
    return ok1 and ok2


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

    u = sub.add_parser('unfollow')

    o = sub.add_parser('offset')
    o.add_argument('--x', type=float, default=0.0)
    o.add_argument('--y', type=float, default=-6.0)
    o.add_argument('--z', type=float, default=3.0)

    sf = sub.add_parser('setup')
    sf.add_argument('--name', required=True)
    sf.add_argument('--x', type=float, default=0.0)
    sf.add_argument('--y', type=float, default=-6.0)
    sf.add_argument('--z', type=float, default=3.0)

    p = sub.add_parser('preset')
    p.add_argument('name', choices=list(PRESETS))

    a = ap.parse_args()
    if a.mode == 'orbit':
        focus = tuple(float(x) for x in a.focus.split(','))
        sys.exit(0 if orbit(focus, a.dist, a.yaw, a.pitch) else 1)
    if a.mode == 'follow':
        sys.exit(0 if follow(a.name) else 1)
    if a.mode == 'unfollow':
        sys.exit(0 if unfollow() else 1)
    if a.mode == 'offset':
        sys.exit(0 if set_offset(a.x, a.y, a.z) else 1)
    if a.mode == 'setup':
        sys.exit(0 if setup_follow(a.name, (a.x, a.y, a.z)) else 1)
    cfg = PRESETS[a.name]
    sys.exit(0 if orbit(cfg['focus'], cfg['dist'], cfg['yaw'], cfg['pitch']) else 1)


if __name__ == '__main__':
    main()
