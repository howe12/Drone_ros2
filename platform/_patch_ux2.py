p = 'platform/web/app.js'
lines = open(p).read().split('\n')


def find(pred, start=0, what=''):
    for k in range(start, len(lines)):
        if pred(lines[k]):
            return k
    raise SystemExit(f'未找到: {what}')


# ---- 1) 变量：lastTeleAt / takeoffAt ----
if not any('lastTeleAt' in l for l in lines):
    k = find(lambda l: l.strip().startswith('let lastTele = null'), 0, 'lastTele 声明')
    lines[k] = 'let lastTele = null;'
    lines.insert(k + 1, 'let lastTeleAt = 0;        // 最近一次收到遥测的时间')
    lines.insert(k + 2, 'let takeoffAt = 0;        // 点「起飞」的时间（用于显示"起飞中"）')
    print('✓ 加 lastTeleAt / takeoffAt')

# ---- 2) renderTelemetry 里记录时间戳 ----
k = find(lambda l: l.strip() == 'lastTele = d;', 0, 'lastTele = d;')
if 'lastTeleAt =' not in lines[k + 1]:
    lines.insert(k + 1, '  lastTeleAt = Date.now();')
    print('✓ 记录遥测时间戳')

# ---- 3) 起飞按钮处理器（整段替换）----
k = find(lambda l: "$('#btn-takeoff').onclick" in l, 0, 'takeoff 按钮')
end = k
while lines[end].strip() != '};':
    end += 1
new_takeoff = """  $('#btn-takeoff').onclick = () => {
    const alt = parseFloat($('#alt').value || '2');
    takeoffAt = Date.now();
    postCmd({ cmd: 'takeoff', alt });
    toast(`已发送起飞指令（目标 ${alt} m），解锁通常需要 10–50 秒，请等高度开始上升`);
  };""".split('\n')
lines[k:end + 1] = new_takeoff
print('✓ 起飞按钮改为记录时间 + 明确提示')

# ---- 4) 未解锁提示分情况 ----
k = find(lambda l: "if (dir !== 'stop' && (!lastTele || lastTele.armed !== 2))" in l, 0, '未解锁判断')
end = k
while 'return;' not in lines[end]:
    end += 1
# 结束于 return; 之后的 }
end += 1
new_guard = """    if (dir !== 'stop') {
      const age = Date.now() - lastTeleAt;
      if (!lastTele || age > 3000) {
        toast(`遥测已中断 ${Math.round(age / 1000)}s，请刷新页面或重启仿真`);
        return;
      }
      if (lastTele.armed !== 2) {
        const secs = takeoffAt ? Math.round((Date.now() - takeoffAt) / 1000) : 0;
        if (secs > 0 && secs < 90) {
          toast(`起飞进行中（${secs}s）… 请等右下角「状态」变成已解锁再操作`);
        } else {
          toast('飞机尚未解锁：请点「起飞」，并查看「运行日志」里是否出现"已解锁，切 OFFBOARD"');
        }
        return;
      }
    }""".split('\n')
lines[k:end] = new_guard
print('✓ 未解锁提示改为三种情况')

# ---- 5) 解锁后清除标记 + 按钮进度 ----
k = find(lambda l: "'#v-armed').textContent = d.armed === 2" in l, 0, 'v-armed 更新')
add = """  if (d.armed === 2 && takeoffAt) takeoffAt = 0;      // 起飞完成，清掉"起飞中"
  const tb = $('#btn-takeoff');
  if (tb) {
    const secs = takeoffAt ? Math.round((Date.now() - takeoffAt) / 1000) : 0;
    if (secs > 0 && secs < 90 && d.armed !== 2) { tb.textContent = `起飞中… ${secs}s`; tb.disabled = true; }
    else { tb.textContent = '起飞'; tb.disabled = false; }
  }"""
if 'takeoffAt = 0' not in lines[k + 1]:
    lines.insert(k + 1, add)
    print('✓ 加解锁后清标记 + 起飞中进度')

open(p, 'w').write('\n'.join(lines))
print('完成')
