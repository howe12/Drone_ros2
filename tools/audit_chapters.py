#!/usr/bin/env python3
"""章节机械审查：F 事实 / T 可操作 / C 结构 / G 图示 / X 术语。

只做**可判定**的检查，不做需要判断力的表达审查（S）。
目标：把人工审阅里"翻源码核对"的部分全部自动化。

用法：
    python3 tools/audit_chapters.py            # 全部章节
    python3 tools/audit_chapters.py 02 14      # 指定章
    python3 tools/audit_chapters.py --summary  # 只看统计
"""

import re
import sys
import pathlib
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs"
COURSE = DOCS / "course"
PX4 = ROOT / "PX4-Autopilot"

# ---------- 索引：把仓库里"真实存在的东西"先收集起来 ----------

def load_scenarios():
    p = ROOT / "catalog" / "scenarios.yaml"
    if not p.exists():
        return {}, set()
    data = yaml.safe_load(p.read_text(encoding="utf-8"))
    data = data.get("scenarios", data) if isinstance(data, dict) else data
    ids = {s["id"] for s in data}
    metrics = {s["id"]: [m["name"] for m in (s.get("metrics") or [])] for s in data}
    return metrics, ids


def load_launch_files():
    names = set()
    for p in (ROOT / "ros2_ws" / "src").rglob("*.launch.py"):
        names.add(p.name)
    return names


def load_workspace_pkgs():
    pkgs = set()
    for px in (ROOT / "ros2_ws" / "src").rglob("package.xml"):
        txt = px.read_text(encoding="utf-8", errors="ignore")
        m = re.search(r"<name>([a-z0-9_]+)</name>", txt)
        if m:
            pkgs.add(m.group(1))
    return pkgs


def load_run_targets():
    """从 package.xml/setup.py 收集 console_scripts 名字。"""
    names = set()
    for sp in (ROOT / "ros2_ws" / "src").rglob("setup.py"):
        txt = sp.read_text(encoding="utf-8", errors="ignore")
        names.update(re.findall(r"['\"]([a-z0-9_]+)\s*=\s*[a-z0-9_.]+:main['\"]", txt))
    for cm in (ROOT / "ros2_ws" / "src").rglob("CMakeLists.txt"):
        txt = cm.read_text(encoding="utf-8", errors="ignore")
        names.update(re.findall(r"add_executable\(\s*([a-zA-Z0-9_]+)", txt))
    return names


def load_px4_params():
    """PX4 参数名集合（从源码 PARAM_DEFINE_*）。"""
    names = set()
    if not PX4.exists():
        return names
    for p in PX4.rglob("*params*.c"):
        try:
            txt = p.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        names.update(re.findall(r"PARAM_DEFINE_(?:FLOAT|INT32|INT64)\(\s*([A-Z][A-Z0-9_]+)", txt))
    # PX4 1.15 起大量参数改用 module.yaml 声明
    for p in PX4.rglob("module.yaml"):
        try:
            txt = p.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        names.update(re.findall(r"^    ([A-Z][A-Z0-9_]{2,}):\s*$", txt, re.M))
    return names


def load_glossary_terms():
    """解析术语表表格的第一列（兼容 **加粗** 与 `代码` 写法）。"""
    p = DOCS / "GLOSSARY.md"
    if not p.exists():
        return set()
    terms = set()
    for line in p.read_text(encoding="utf-8").splitlines():
        if not line.startswith("|"):
            continue
        cells = [c.strip() for c in line.strip("|").split("|")]
        if not cells:
            continue
        name = cells[0].strip("*` ").upper()
        if name and name not in {"术语", "TERM"} and not set(name) <= set("-: "):
            terms.add(name)
    return terms


def load_credits():
    p = DOCS / "images" / "CREDITS.md"
    return p.read_text(encoding="utf-8") if p.exists() else ""


# ---------- 检查项 ----------

# 文档要求"由读者新建"的目标，不算缺失
READER_CREATES = {"hover_node", "hover_node.py", "tools/yolo_stats.py", "tools/check_mission.py",
                  "ctrl.my_new_scenario", "ctrl.triangle_mission"}


def check_commands(text, launch, targets, scenario_ids, ws_pkgs):
    """T：命令里的脚本/launch/可执行/场景是否真实存在。"""
    problems = []
    for m in re.finditer(r"bash\s+(scripts/[A-Za-z0-9_./-]+\.sh)", text):
        if not (ROOT / m.group(1)).exists() and m.group(1) not in READER_CREATES:
            problems.append(f"T 脚本不存在：{m.group(1)}")
    for m in re.finditer(r"python3\s+(tools/[A-Za-z0-9_./-]+\.py)", text):
        if not (ROOT / m.group(1)).exists() and m.group(1) not in READER_CREATES:
            problems.append(f"T 脚本不存在：{m.group(1)}")
    for m in re.finditer(r"ros2\s+launch\s+([a-z0-9_]+)\s+([A-Za-z0-9_.]+\.launch\.py)", text):
        if m.group(2) not in launch:
            problems.append(f"T launch 不存在：{m.group(2)}")
    for m in re.finditer(r"ros2\s+run\s+([a-z0-9_]+)\s+([a-z0-9_]+)", text):
        pkg, exe = m.group(1), m.group(2)
        if pkg not in ws_pkgs:            # 系统包（rviz2/nav2/tf2 等）不在此校验
            continue
        if exe not in targets and exe not in READER_CREATES:
            problems.append(f"T 可执行不存在：{pkg} {exe}")
    for m in re.finditer(r"--scenario\s+([a-z0-9_.]+)", text):
        if m.group(1) not in scenario_ids and m.group(1) not in READER_CREATES:
            problems.append(f"T 场景 id 不存在：{m.group(1)}")
    for m in re.finditer(r"(ros2_ws/[A-Za-z0-9_./-]+\.(?:py|yaml|xml|sdf|md))", text):
        if not (ROOT / m.group(1)).exists() and m.group(1) not in READER_CREATES:
            problems.append(f"T 文件不存在：{m.group(1)}")
    return problems


def check_facts(text, px4_params):
    """F：PX4 参数名是否存在。"""
    problems = []
    if not px4_params:
        return problems
    for m in re.finditer(r"\b((?:VT|GF|COM|EKF2|MPC|SDLOG|NAV|SYS|CBRK)_[A-Z0-9_]{2,})\b", text):
        name = m.group(1)
        if name not in px4_params:
            problems.append(f"F PX4 参数不存在：{name}")
    return problems


IGNORE_ABBR = {"JSON", "YAML", "API", "PDF", "PPT", "AI", "OK", "TODO", "MIT", "BSD", "GPL",
               "HTTP", "URL", "CPU", "GPU", "ID", "XML", "CSV", "MD5", "UI", "GUI", "PASS",
               "FAIL", "SKIP", "KB", "MB", "GB", "NOT", "SOP", "CAD", "CI", "SD", "UDP"}


def check_glossary(text, terms):
    """X：正文里的大写缩写是否登记在术语表（排除代码块）。"""
    if not terms:
        return []
    prose = re.sub(r"```.*?```", "", text, flags=re.S)      # 代码块不算正文
    prose = re.sub(r"`[^`]*`", "", prose)                    # 行内代码也不算
    problems, seen = [], set()
    for m in re.finditer(r"\b([A-Z]{2,6})\b", prose):
        t = m.group(1)
        if t in seen or t in IGNORE_ABBR:
            continue
        seen.add(t)
        if t not in terms and t.upper() not in terms:
            problems.append(f"X 缩写未登记术语表：{t}")
    return problems


def check_credits(text, credits):
    """G：引用 external/ 图时 CREDITS 是否登记。"""
    problems = []
    for m in re.finditer(r"images/external/([A-Za-z0-9_.-]+\.(?:png|svg|jpg))", text):
        if m.group(1) not in credits:
            problems.append(f"G 官方图未登记 CREDITS：{m.group(1)}")
    return problems


# ---------- 主流程 ----------

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    summary_only = "--summary" in sys.argv

    metrics, scenario_ids = load_scenarios()
    launch = load_launch_files()
    targets = load_run_targets()
    px4_params = load_px4_params()
    ws_pkgs = load_workspace_pkgs()
    terms = load_glossary_terms()
    credits = load_credits()

    if not summary_only:
        print(f"索引：launch {len(launch)} · 可执行 {len(targets)} · PX4 参数 {len(px4_params)}"
              f" · 场景 {len(scenario_ids)} · 术语 {len(terms)}")

    files = sorted(p for p in COURSE.glob("*.md") if not p.name.startswith("_"))
    if args:
        files = [p for p in files if p.name.split("-")[0] in args]

    total = 0
    by_kind = {}
    for f in files:
        text = f.read_text(encoding="utf-8")
        probs = []
        probs += check_commands(text, launch, targets, scenario_ids, ws_pkgs)
        probs += check_facts(text, px4_params)
        probs += check_glossary(text, terms)
        probs += check_credits(text, credits)
        total += len(probs)
        for p in probs:
            by_kind[p[0]] = by_kind.get(p[0], 0) + 1
        if probs and not summary_only:
            print(f"\n== {f.stem}：{len(probs)} 项")
            for p in probs:
                print(f"   ✗ {p}")
        elif not summary_only:
            print(f"== {f.stem}：OK")

    print(f"\n合计 {total} 项；按类：{by_kind or '无'}")
    return 0 if total == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
