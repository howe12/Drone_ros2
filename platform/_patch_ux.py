p = 'platform/web/app.js'
s = open(p).read()

# 1) 记录遥测时间戳与起飞时间
old = 'let lastTele = null;'
new = ('let lastTele = null;\n'
       'let lastTeleAt = 0;        // 最近一次收到遥测的时间\n'
       'let takeoffAt = 0;        // 点「起飞」的时间（用于显示"起飞中"）')
assert old in s and 'lastTeleAt' not in s
s = s.replace(old, new, 1)

old = '  lastTele = d;'
new = '  lastTele = d;\n  lastTeleAt = Date.now();'
assert old in s
s = s.replace(old, new, 1)

# 2) 起飞按钮：记录时间并提示解锁需要等待
old = """  $('#btn-takeoff').onclick = () => {
    const alt = parseFloat($('#alt').value || '2');
    postCmd({ cmd: 'takeoff', alt });
    toast(`起飞到 ${alt} m（约 10–20 秒，请稍候）`);
  };"""
new = """  $('#btn-takeoff').onclick = () => {
    const alt = parseFloat($('#alt').value || '2');
    takeoffAt = Date.now();
    postCmd({ cmd: 'takeoff', alt });
    toast(`已发送起飞指令（目标 ${alt} m），解锁通常需要 10–50 秒，请等高度开始上升`);
  };"""
assert old in s
s = s.replace(old, new, 1)

# 3) 未解锁提示分三种情况
old = """    if (dir !== 'stop' && (!lastTele || lastTele.armed !== 2)) {
      toast('请先点「起飞」解锁后再操作方向键');
      return;
    }"""
new = """    if (dir !== 'stop') {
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
    }"""
assert old in s
s = s.replace(old, new, 1)

# 4) 解锁成功后清除标记；按钮显示"起飞中… Ns"
old = "  $('#v-armed').textContent = d.armed === 2 ? '已解锁' : (d.armed === 1 ? '未解锁' : '-');"
new = """  $('#v-armed').textContent = d.armed === 2 ? '已解锁' : (d.armed === 1 ? '未解锁' : '-');
  if (d.armed === 2 && takeoffAt) takeoffAt = 0;      // 起飞完成，清掉"起飞中"
  const tb = $('#btn-takeoff');
  if (tb) {
    const secs = takeoffAt ? Math.round((Date.now() - takeoffAt) / 1000) : 0;
    if (secs > 0 && secs < 90 && d.armed !== 2) { tb.textContent = `起飞中… ${secs}s`; tb.disabled = true; }
    else { tb.textContent = '起飞'; tb.disabled = false; }
  }"""
assert old in s
s = s.replace(old, new, 1)

open(p, 'w').write(s)
print('已改: 遥测过期检测 / 起飞中进度 / 更准确的提示')
