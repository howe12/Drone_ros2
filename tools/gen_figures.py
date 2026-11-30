#!/usr/bin/env python3
"""
生成课程插图（可复现，不依赖第三方图片版权）
=============================================
用法:
    python3 tools/gen_figures.py            # 生成全部到 docs/images/
    python3 tools/gen_figures.py lift       # 只生成升力曲线

为什么用脚本生成而不是找网图:
  1. 版权: 课程是公开发布的, 网图多半不可直接商用/再分发; 自己生成的没有这个问题
  2. 正确性: 教学插图必须几何/数值准确, 且中文标注统一; 网图很难同时满足
  3. 可复现: 图与文字一起改版本, 别人能重新生成, 不会出现"图从哪来的"问题

已生成:
  fig-00-lift-curve.png   升力 ∝ ω², 标出悬停平衡点与两个灵敏度区间
"""
import sys
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                   'docs', 'images')

# 中文字体回退链（不同机器装的中文字体不同）
for _f in ('Noto Sans CJK SC', 'WenQuanYi Zen Hei', 'Source Han Sans SC',
           'SimHei', 'AR PL UMing CN'):
    if any(_f == f.name for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.sans-serif'] = [_f]
        break
plt.rcParams['axes.unicode_minus'] = False


def lift_curve():
    """升力随转速平方增长：低速区迟钝、高速区敏感（课本 0.4）"""
    w = np.linspace(0, 1, 200)
    lift = w ** 2          # 升力 ∝ ω²
    g = 0.42               # 悬停平衡点（归一化示意值）
    fig, ax = plt.subplots(figsize=(8, 5), dpi=160)
    ax.plot(w * 100, lift, color='#2c5f8a', lw=2.5)
    ax.axhline(g, color='#8a8a8a', ls='--', lw=1.3)
    ax.text(2, g + 0.025, '重力 = 总升力', color='#555', fontsize=10)

    wx = np.sqrt(g)
    ax.plot([wx * 100], [g], 'o', ms=9, color='#c0392b', zorder=5)
    ax.annotate('悬停平衡点', xy=(wx * 100, g), xytext=(wx * 100 + 14, 0.30),
                fontsize=11, color='#c0392b',
                arrowprops=dict(arrowstyle='->', color='#c0392b', lw=1.2))
    ax.annotate('低速区：斜率小\n油门不敏感', xy=(15, 0.02), xytext=(4, 0.62),
                fontsize=10, color='#2c5f8a',
                arrowprops=dict(arrowstyle='->', color='#2c5f8a', lw=1.1))
    ax.annotate('高速区：斜率大\n油门敏感', xy=(93, 0.86), xytext=(52, 0.90),
                fontsize=10, color='#2c5f8a',
                arrowprops=dict(arrowstyle='->', color='#2c5f8a', lw=1.1))

    ax.set_xlim(0, 100); ax.set_ylim(0, 1.08)
    ax.set_xlabel('转速 ω (%)', fontsize=11)
    ax.set_ylabel('升力 (归一化)', fontsize=11)
    ax.set_title('升力随转速平方增长：工作点不同，油门灵敏度不同', fontsize=12)
    ax.grid(alpha=0.25, ls=':')
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    fig.tight_layout()
    out = os.path.join(OUT, 'fig-00-lift-curve.png')
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print('✓', out)


FIGS = {'lift': lift_curve}

if __name__ == '__main__':
    want = sys.argv[1:] or list(FIGS)
    for k in want:
        if k not in FIGS:
            print(f'未知图: {k}（可用: {", ".join(FIGS)}）'); sys.exit(1)
        FIGS[k]()
