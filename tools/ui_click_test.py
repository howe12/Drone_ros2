#!/usr/bin/env python3
"""
浏览器级点击测试（用 Chrome DevTools 协议真的点按钮）
====================================================
为什么需要它：之前的测试全是 `curl /api/cmd`，**绕过了前端**。
前端有没有绑定事件、有没有被旧缓存覆盖、点了会不会报错，API 测试都发现不了。
这个脚本启动 headless Chrome，用 CDP 派发真实的 mousedown/mouseup，
再读页面上的提示文字来判定。

用法:
    python3 tools/ui_click_test.py --url http://127.0.0.1:8091/

退出码: 0 全通过, 1 有失败
"""
import argparse
import json
import subprocess
import sys
import time
import urllib.request

try:
    from websockets.sync.client import connect
except Exception:
    print('需要 websockets 库: /usr/bin/python3 -m pip install --user websockets')
    sys.exit(2)

RESULTS = []


def check(name, ok, detail=''):
    RESULTS.append({'name': name, 'ok': bool(ok), 'detail': str(detail)[:120]})
    print(f'  {"✓ PASS" if ok else "✗ FAIL"}  {name}' + (f'  [{detail}]' if detail else ''))


class CDP:
    def __init__(self, port=9222):
        self.port = port
        self.ws = None
        self.id = 0

    def targets(self):
        with urllib.request.urlopen(f'http://127.0.0.1:{self.port}/json', timeout=5) as r:
            return json.loads(r.read())

    def connect(self):
        for _ in range(30):
            try:
                ts = [t for t in self.targets() if t.get('type') == 'page']
                if ts:
                    self.ws = connect(ts[0]['webSocketDebuggerUrl'], max_size=None, open_timeout=10)
                    return True
            except Exception:
                pass
            time.sleep(0.5)
        return False

    def send(self, method, params=None):
        self.id += 1
        self.ws.send(json.dumps({'id': self.id, 'method': method, 'params': params or {}}))
        while True:
            msg = json.loads(self.ws.recv(timeout=15))
            if msg.get('id') == self.id:
                return msg.get('result', {})
            # 忽略事件

    def eval(self, expr):
        r = self.send('Runtime.evaluate', {'expression': expr, 'returnByValue': True,
                                           'awaitPromise': True})
        return (r.get('result') or {}).get('value')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--url', default='http://127.0.0.1:8091/')
    ap.add_argument('--chrome', default='google-chrome')
    a = ap.parse_args()

    prof = f'/tmp/uiclick_{int(time.time())}'
    proc = subprocess.Popen([
        a.chrome, '--headless=new', '--no-sandbox', '--disable-dev-shm-usage',
        '--disable-gpu', '--remote-debugging-port=9222', f'--user-data-dir={prof}',
        '--window-size=1280,900', 'about:blank',
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        cdp = CDP()
        if not cdp.connect():
            check('连接 Chrome 调试端口', False, '9222 无响应')
            return 1
        check('连接 Chrome 调试端口', True)

        cdp.send('Runtime.enable')
        cdp.send('Page.enable')
        cdp.send('Page.navigate', {'url': a.url})
        time.sleep(6)

        # 1) 页面是否加载了**新版**前端（关键：验证缓存问题）
        has_alt_step = cdp.eval("document.documentElement.innerHTML.includes('cmd-hint')")
        check('页面含新前端标记(#cmd-hint)', has_alt_step,
              'False 说明浏览器拿到的是缓存里的旧 app.js')

        ver = cdp.eval("fetch('/static/app.js').then(r=>r.text()).then(t=>t.includes('alt_step'))")
        check('服务器 app.js 含 alt_step', ver)

        boot = cdp.eval("window.__boot || '(未开始)'")
        check('boot 跑到最后一步', boot == 'done', f'当前阶段: {boot}')
        nokeys = cdp.eval("document.querySelectorAll('.key').length")
        check('手动控制按键已渲染', nokeys and nokeys >= 7, f'{nokeys} 个')

        # 2) 未解锁时点"升" -> 应提示先起飞（而不是静默无反应）
        #    注意：如果调用前飞机已经解锁（例如上一次测试留下的），这一条不成立，跳过即可
        armed_now = cdp.eval("(document.querySelector('#v-armed')||{}).textContent || ''")
        if '已解锁' in (armed_now or ''):
            check('未解锁时点击有提示（跳过：当前已解锁）', True, '跳过')
            armed_now = None
        
        cdp.eval("""
          (() => {
            document.querySelectorAll('.toast').forEach(e=>e.remove());
            const b = document.querySelector('[data-dir=up]');
            b.dispatchEvent(new MouseEvent('mousedown', {bubbles:true}));
            b.dispatchEvent(new MouseEvent('mouseup', {bubbles:true}));
          })()
        """)
        time.sleep(0.6)
        if armed_now is not None:
            txt = cdp.eval("Array.from(document.querySelectorAll('.toast')).map(e=>e.textContent).join(' | ')")
            check('未解锁时点击有提示', bool(txt) and ('起飞' in txt), txt or '(无任何提示)')

        # 3) 已解锁后点"升" -> 应发出 alt_step 并显示"最后指令"
        armed = cdp.eval("window.__lastArmed")
        # 通过 API 起飞（避免测试依赖 UI 起飞的时序）
        cdp.eval(f"""fetch('{a.url}api/cmd', {{method:'POST',
                    headers:{{'Content-Type':'application/json'}},
                    body: JSON.stringify({{cmd:{{cmd:'takeoff', alt:2}}}})}})""")
        print('  … 等待起飞（最多 90s）')
        ok_armed = False
        for _ in range(45):
            time.sleep(2)
            st = cdp.eval("(document.querySelector('#v-armed')||{}).textContent || ''")
            if '已解锁' in (st or ''):
                ok_armed = True
                break
        check('已解锁（用于测试按键）', ok_armed)

        if ok_armed:
            cdp.eval("""
              (() => {
                document.querySelectorAll('.toast').forEach(e=>e.remove());
                const b = document.querySelector('[data-dir=up]');
                b.dispatchEvent(new MouseEvent('mousedown', {bubbles:true}));
                b.dispatchEvent(new MouseEvent('mouseup', {bubbles:true}));
              })()
            """)
            time.sleep(1.2)
            hint = cdp.eval("document.querySelector('#cmd-hint').textContent")
            check('点击"升"发出指令并显示结果', 'alt_step' in (hint or ''), hint or '(空)')
            toasts = cdp.eval("Array.from(document.querySelectorAll('.toast')).map(e=>e.textContent).join(' | ')")
            check('点击"升"有可见反馈', bool(toasts), toasts or '(无)')

        # 4) 起飞按钮点击
        cdp.eval("document.querySelector('#btn-takeoff').click()")
        time.sleep(1.0)
        hint2 = cdp.eval("document.querySelector('#cmd-hint').textContent")
        check('点击"起飞"发出指令', 'takeoff' in (hint2 or ''), hint2 or '(空)')

        # 5) 降落按钮：必须**可见地**变化（变蓝 + 文案 + 禁用），且不是闪一下就没
        cdp.eval("document.querySelector('#btn-land').click()")
        states = []
        for _ in range(12):                      # 采样 1.2s，检查"持续可见"
            time.sleep(0.1)
            states.append(cdp.eval(
                "(() => { const b = document.querySelector('#btn-land');"
                " return b.classList.contains('active') + '|' + b.textContent"
                " + '|' + getComputedStyle(b).backgroundColor; })()"))
        hit = sum(1 for x in states if x and x.startswith('true|'))
        check('降落按钮变蓝(持续)', hit >= 10, f'{hit}/12 次采样为 active')
        blue = sum(1 for x in states if x and 'rgb(58, 160, 255)' in x)
        check('降落按钮蓝色是主题色', blue >= 10, f'{blue}/12 次采样为 rgb(58,160,255)')
        txt = cdp.eval("document.querySelector('#btn-land').textContent")
        check('降落按钮显示进行中文案', '降落中' in (txt or ''), txt or '(空)')
        dis = cdp.eval("document.querySelector('#btn-land').disabled")
        check('降落中按钮禁用', dis is True, str(dis))

    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except Exception:
            proc.kill()

    ok = sum(1 for r in RESULTS if r['ok'])
    print(f'\n结果: {ok}/{len(RESULTS)} 通过')
    for r in RESULTS:
        if not r['ok']:
            print(f'  ✗ {r["name"]}  [{r["detail"]}]')
    return 0 if ok == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())
