#!/usr/bin/env python3
"""
把 ROS 的 /map (nav_msgs/OccupancyGrid) 存成图片
================================================
用法:
    python3 tools/save_map.py                       # 默认 /map -> screenshots/22_indoor_slam_map.png
    python3 tools/save_map.py --topic /map --out x.png --timeout 60

为什么要这个工具:
  slam_toolbox 的地图只存在于 RViz 里, 截图只能截到 RViz 窗口; 直接把 OccupancyGrid
  渲染成 PNG 更清晰、可复现, 也方便放进文档/课程材料。
  颜色约定与 RViz 一致: 白=空闲, 黑=占据, 灰=未知。
"""
import argparse
import os
import sys
import time

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/map')
    ap.add_argument('--out', default='screenshots/22_indoor_slam_map.png')
    ap.add_argument('--timeout', type=float, default=60.0)
    ap.add_argument('--title', default='indoor_hall 2D 栅格地图 (slam_toolbox)')
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import OccupancyGrid

    rclpy.init()
    node = Node('save_map')
    got = {}

    def cb(m):
        got['m'] = m

    node.create_subscription(OccupancyGrid, args.topic, cb, 10)
    t0 = time.time()
    while 'm' not in got and time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    if 'm' not in got:
        print(f'✗ {args.timeout:.0f}s 内没收到 {args.topic}', file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    m = got['m']
    w, h, res = m.info.width, m.info.height, m.info.resolution
    data = np.array(m.data, dtype=np.int8).reshape(h, w)

    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[data == 0] = (255, 255, 255)          # 空闲
    img[data > 50] = (0, 0, 0)                # 占据
    img[(data > 0) & (data <= 50)] = (190, 190, 190)
    img[data < 0] = (128, 128, 128)           # 未知
    img = np.flipud(img)                      # OccupancyGrid 原点在左下

    os.makedirs(os.path.dirname(os.path.abspath(args.out)) or '.', exist_ok=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for f in ('Noto Sans CJK SC', 'WenQuanYi Zen Hei', 'Source Han Sans SC', 'SimHei'):
        if any(f == x.name for x in font_manager.fontManager.ttflist):
            plt.rcParams['font.sans-serif'] = [f]
            break
    plt.rcParams['axes.unicode_minus'] = False

    occ = int((data > 50).sum())
    free = int((data == 0).sum())
    area = (occ + free) * res * res

    fig, ax = plt.subplots(figsize=(8, 8 * h / max(w, 1)), dpi=140)
    ax.imshow(img)
    ax.set_title(f'{args.title}\n{area:.1f} m²（占据 {occ} 格 / 空闲 {free} 格，分辨率 {res:.2f} m）',
                 fontsize=11)
    ax.set_xlabel('x 栅格'); ax.set_ylabel('y 栅格')
    ax.grid(alpha=0.15, ls=':', color='#888')
    fig.tight_layout()
    fig.savefig(args.out, dpi=140)
    plt.close(fig)

    print(f'✓ 已保存 {args.out}')
    print(f'  尺寸 {w}×{h} 格，分辨率 {res:.3f} m → {area:.1f} m²')
    print(f'  占据 {occ} 格，空闲 {free} 格，未知 {int((data < 0).sum())} 格')

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
