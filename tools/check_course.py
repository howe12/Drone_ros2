#!/usr/bin/env python3
"""课程章节自检：结构 / 任务卡 / 图片 / 图注 / 篇幅 / 指标对齐。

用法（在仓库根目录执行）：
    python3 tools/check_course.py          # 检查全部章节
    python3 tools/check_course.py 17       # 只检查第 17 章
    python3 tools/check_course.py --quiet  # 只输出结论

退出码：0 全通过；1 有问题。
"""

import re
import sys
import pathlib

ROOT = pathlib.Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs"
COURSE = DOCS / "course"
SCENARIOS = ROOT / "catalog" / "scenarios.yaml"

MIN_LINES = 900
# 开头允许两种写法：四段式（旧）或一段"开课前"（新，2026-12 起推荐）
OPENING_ANY = ["开课前", "课前描述", "导语", "本章问题"]
TAIL_ORDER = ["你可能卡在这里", "任务卡", "检查清单", "分层练习", "自查", "小结"]


def load_scenarios():
    """读取场景指标；缺 pyyaml 时跳过该项检查。"""
    try:
        import yaml
    except ImportError:
        return None
    if not SCENARIOS.exists():
        return None
    data = yaml.safe_load(SCENARIOS.read_text(encoding="utf-8"))
    data = data.get("scenarios", data) if isinstance(data, dict) else data
    return {s["id"]: [m["name"] for m in (s.get("metrics") or [])] for s in data}



# ---------- 文风与引用检查（R4/R12/R14） ----------
FORWARD_OK = ("下一章", "小结", "全书地图")
META_PATTERNS = ["但要知道", "先问", "记住这", "注意："]
PERSON_EXCEPT = ("你可能卡在这里",)


def style_checks(num, lines):
    """只扫正文：跳过代码块、行内代码、表格。"""
    problems, in_fence = [], False
    for i, line in enumerate(lines, 1):
        if line.lstrip().startswith("```"):
            in_fence = not in_fence
            continue
        if in_fence or line.lstrip().startswith("|"):
            continue
        plain = re.sub(r"`[^`]*`", "", line)
        if any(k in line for k in PERSON_EXCEPT):
            continue
        # 前向引用：第 N 章，N 大于本章号
        for m in re.finditer(r"第\s*(\d{1,2})\s*章", plain):
            n = int(m.group(1))
            if n > int(num) + 1 and not any(k in line for k in FORWARD_OK):
                problems.append(f"第{i}行 前向引用第 {n} 章")
        # 指挥读者
        for k in META_PATTERNS:
            if k in plain:
                problems.append(f"第{i}行 指挥读者句式「{k}」")
        # 人称
        if "你" in plain:
            problems.append(f"第{i}行 使用了「你」")
    return problems

def check_chapter(path, scenarios):
    """返回 (问题列表, 统计信息)。"""
    text = path.read_text(encoding="utf-8")
    lines = text.splitlines()
    num = path.name.split("-")[0]
    problems = []

    # 1) 开头（任一种）+ 章尾六段，且顺序正确
    h2 = [l for l in lines if l.startswith("## ")]
    if not any(k in h for h in h2 for k in OPENING_ANY):
        problems.append(f"缺开头段：需要 {'/'.join(OPENING_ANY[:3])} 之一")
    idx = [next((i for i, h in enumerate(h2) if key in h), None) for key in TAIL_ORDER]
    missing = [k for k, i in zip(TAIL_ORDER, idx) if i is None]
    if missing:
        problems.append(f"缺段：{'、'.join(missing)}")
    elif not all(a < b for a, b in zip(idx, idx[1:])):
        problems.append("章尾段落顺序不对")

    # 1.5) 文风与引用（R4/R12/R14）
    problems += style_checks(num, lines)

    # 2) 末张任务卡必须是无 AI 区
    cards = [i for i, l in enumerate(lines) if l.startswith("### 任务卡")]
    if not cards:
        problems.append("没有任务卡")
    else:
        tail = "\n".join(lines[cards[-1]: cards[-1] + 8])
        if "无 AI 区" not in tail:
            problems.append("末张任务卡不是无 AI 区")

    # 3~5) 图片：路径前缀、存在性、图注
    for m in re.finditer(r"!\[[^\]]*\]\(([^)]+)\)", text):
        src = m.group(1)
        if src.startswith("http"):
            continue
        if num != "17" and not src.startswith("../images/"):
            # 根级章节允许 images/，course/ 下必须 ../images/
            problems.append(f"图片路径未用 ../images/：{src}")
        target = (COURSE / src).resolve()
        if not target.exists():
            problems.append(f"图片不存在：{src}")
    for i, l in enumerate(lines):
        if l.startswith("!["):
            nxt = next((lines[j].strip() for j in range(i + 1, min(i + 4, len(lines)))
                        if lines[j].strip()), "")
            if not nxt.startswith("**"):
                problems.append(f"第 {i + 1} 行图片缺加粗图注")

    # 6) 篇幅：只提示，不作为失败条件（章节可持续删减冗余）
    if len(lines) < MIN_LINES:
        stats_hint = True

    # 7) 指标名与 scenarios.yaml 对齐（仅当本章声明了场景 id）
    if scenarios:
        ids = set(re.findall(r"(?:--scenario|场景)\s*`?([a-z]+\.[a-z_0-9]+)`?", text))
        for sid in ids:
            if sid not in scenarios:
                continue
            for name in scenarios[sid]:
                if name not in text:
                    problems.append(f"缺指标名「{name}」（场景 {sid}）")

    stats = {
        "num": num,
        "thin": len(lines) < MIN_LINES,
        "lines": len(lines),
        "cards": len(cards),
        "figs": len(re.findall(r"!\[", text)),
    }
    return problems, stats


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    quiet = "--quiet" in sys.argv
    only = set(args)

    files = sorted(p for p in COURSE.glob("*.md") if not p.name.startswith("_"))
    if only:
        files = [p for p in files if p.name.split("-")[0] in only]
    if not files:
        print("没有匹配的章节")
        return 1

    scenarios = load_scenarios()
    if scenarios is None and not quiet:
        print("提示：未安装 pyyaml 或缺少 scenarios.yaml，跳过指标对齐检查\n")

    total_bad = 0
    if not quiet:
        print(f"{'章':<4}{'行数':>6}{'卡':>4}{'图':>4}  结果")
    for f in files:
        problems, st = check_chapter(f, scenarios)
        total_bad += len(problems)
        flag = "OK" if not problems else f"{len(problems)} 项问题"
        if st.get("thin"):
            flag += "（篇幅偏薄，提示）"
        if not quiet:
            print(f"{st['num']:<4}{st['lines']:>6}{st['cards']:>4}{st['figs']:>4}  {flag}")
        for p in problems:
            print(f"      ✗ {p}")

    print(f"\n{'全部通过' if total_bad == 0 else f'共 {total_bad} 项问题'}"
          f"（检查 {len(files)} 章）")
    return 0 if total_bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
