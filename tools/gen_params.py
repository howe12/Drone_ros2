#!/usr/bin/env python3
"""
从源码自动生成参数注册表 catalog/params.yaml
=============================================
课程作者需要知道"有哪些可调参数、默认值、属于哪个节点、怎么用"。
手写会失真, 所以从 declare_parameter 调用直接抽取。

用法:
    python3 tools/gen_params.py            # 生成 catalog/params.yaml
    python3 tools/gen_params.py --check    # 只校验是否与实际代码一致(CI 用)

实现要点（踩过的坑）:
    早期用正则匹配 ``declare_parameter\\(``，会把**文档字符串里的示例代码**
    当成真实调用 —— `paths.py` 的说明里写了
    ``self.declare_parameter('log_file', log_path('e10_bt.log'))``，
    于是生成了一个假的 `paths` 节点，且默认值在第一个 `)` 处被截断成
    ``log_path('e10_bt.log'``（缺右括号）。
    改用 AST：只有语法树里真实的 Call 节点才算，字符串/注释天然被排除；
    默认值用源码片段还原，多行表达式也不会被截断。

输出格式:
    nodes:
      planner_reactive:
        params:
          max_speed: {type: float, default: 1.2}
"""
import argparse
import ast
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(ROOT, 'ros2_ws/src/drone_sim/drone_sim')
OUT = os.path.join(ROOT, 'catalog/params.yaml')

# 不是飞行节点的辅助模块（没有 Node 子类，或只是工具函数）
SKIP = {'__init__.py', 'px4_interface.py', 'paths.py'}


def _const_type(node):
    """把 AST 常量节点映射成类型名；非常量（表达式）返回 expr。"""
    if isinstance(node, ast.Constant):
        v = node.value
        if isinstance(v, bool):
            return 'bool'
        if isinstance(v, int):
            return 'int'
        if isinstance(v, float):
            return 'float'
        if isinstance(v, str):
            return 'str'
    return 'expr'


def _call_args(node):
    """取出 declare_parameter 的 (name, default_node)。支持位置参数与 value= 关键字。"""
    name_node = None
    default_node = None
    if node.args:
        name_node = node.args[0]
        if len(node.args) >= 2:
            default_node = node.args[1]
    for kw in node.keywords:
        if kw.arg in ('value', 'default_value'):
            default_node = kw.value
    return name_node, default_node


def collect_file(path, src):
    try:
        tree = ast.parse(src)
    except SyntaxError as e:
        print(f'  ! 跳过无法解析的文件 {path}: {e}')
        return {}

    params = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        f = node.func
        # 只认 xxx.declare_parameter(...) / declare_parameter(...)
        is_decl = (isinstance(f, ast.Attribute) and f.attr == 'declare_parameter') or \
                  (isinstance(f, ast.Name) and f.id == 'declare_parameter')
        if not is_decl:
            continue

        name_node, default_node = _call_args(node)
        if not (isinstance(name_node, ast.Constant) and isinstance(name_node.value, str)):
            continue

        default_src = None
        ptype = 'unknown'
        if default_node is not None:
            default_src = ast.get_source_segment(src, default_node) or None
            ptype = _const_type(default_node)

        params[name_node.value] = {
            'type': ptype,
            'default': default_src.strip() if default_src else None,
        }
    return params


def collect():
    result = {}
    for fn in sorted(os.listdir(PKG)):
        if not fn.endswith('.py') or fn in SKIP:
            continue
        path = os.path.join(PKG, fn)
        with open(path) as f:
            src = f.read()
        params = collect_file(path, src)
        if params:
            result[fn[:-3]] = {'params': params}
    return result


def to_yaml(data):
    lines = ['# 自动生成, 请勿手改 —— 运行 python3 tools/gen_params.py 重新生成',
             '# 用途: 课程作者据此生成"调参练习", 无需读源码',
             'nodes:']
    for node in sorted(data):
        lines.append(f'  {node}:')
        lines.append('    params:')
        for name in sorted(data[node]['params']):
            p = data[node]['params'][name]
            default = p['default'] if p['default'] is not None else 'null'
            # 表达式默认值里可能带冒号/逗号，统一加引号，避免 YAML 解析歧义
            if p['type'] == 'expr' and default != 'null':
                default = f'"{default}"'
            lines.append(f"      {name}: {{type: {p['type']}, default: {default}}}")
    lines.append('')
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='仅校验, 不写文件')
    args = ap.parse_args()

    data = collect()
    text = to_yaml(data)
    total = sum(len(v['params']) for v in data.values())

    if args.check:
        if not os.path.exists(OUT):
            print(f'✗ 缺少 {OUT}')
            return 1
        old = open(OUT).read()
        if old != text:
            print('✗ catalog/params.yaml 与代码不一致, 请重新生成')
            return 1
        print(f'✓ 一致 ({len(data)} 节点, {total} 参数)')
        return 0

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w') as f:
        f.write(text)
    print(f'✓ 写入 {OUT}: {len(data)} 节点, {total} 参数')
    for node in sorted(data):
        print(f"  - {node}: {', '.join(sorted(data[node]['params']))}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
