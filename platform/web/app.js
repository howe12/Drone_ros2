/* Drone_ros2 平台前端
 * 职责分工（重要）：
 *   - 仿真画面 = Gazebo 窗口的 MJPEG（真实世界，由 Gazebo 渲染）
 *   - 三维视图 = Three.js 渲染的**数据**（位姿/轨迹/目标），不是世界的替身
 * 把两者混为一谈会误导使用者：Three.js 没有物理与 Gazebo 材质。
 */
'use strict';

const $ = (s) => document.querySelector(s);
const f2 = (v, n = 2) => (v === undefined || v === null || Number.isNaN(v))
  ? '-' : Number(v).toFixed(n);

let followDrone = true;
let currentTier = null;
let lastTrajLen = 0;

/* ------------------------------------------------------------------ 视频 */
function bindFeed() {
  const feed = $('#feed'), hint = $('#feed-hint');
  // 没有帧时浏览器会显示"破图"图标: 先隐藏 img, 收到第一帧再显示
  feed.style.visibility = 'hidden';
  feed.onload = () => {
    if (feed.naturalWidth > 0) { feed.style.visibility = 'visible'; hint.style.display = 'none'; }
  };
  feed.onerror = () => { feed.style.visibility = 'hidden'; hint.style.display = 'block'; };
  // MJPEG 断流时浏览器不会触发 error，用定时器探测
  setInterval(() => {
    if (!feed.src) { hint.style.display = 'block'; }
  }, 3000);
  feed.src = '/stream/gz';
  document.querySelectorAll('.tab[data-src]').forEach((btn) => {
    btn.onclick = () => {
      document.querySelectorAll('.tab[data-src]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      hint.style.display = 'block';
      feed.style.visibility = 'hidden';
      feed.src = btn.dataset.src + (btn.dataset.src.includes('?') ? '&' : '?') + 't=' + Date.now();
    };
  });
  $('#btn-shot').onclick = () => {
    const a = document.createElement('a');
    a.href = feed.src;
    a.download = 'drone_snapshot.jpg';
    a.click();
  };
}

/* --------------------------------------------------------------- Three.js */
const three = (() => {
  let renderer, scene, camera, drone, trail, goal, grid;
  let target = new THREE.Vector3(0, 0, 0);
  let cam = { dist: 14, theta: -Math.PI / 3, phi: Math.PI / 3.2 };
  const pts = [];

  function init(el) {
    renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.setSize(el.clientWidth, el.clientHeight);
    el.appendChild(renderer.domElement);

    scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0a0d11);

    camera = new THREE.PerspectiveCamera(55, el.clientWidth / el.clientHeight, 0.1, 500);

    grid = new THREE.GridHelper(40, 40, 0x2a333d, 0x1b2229);
    scene.add(grid);
    scene.add(new THREE.AxesHelper(3));

    // 无人机：机体 + 四个旋翼
    drone = new THREE.Group();
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.16, 0.5),
      new THREE.MeshBasicMaterial({ color: 0x3aa0ff }));
    drone.add(body);
    const discGeo = new THREE.CircleGeometry(0.18, 16);
    const discMat = new THREE.MeshBasicMaterial({ color: 0x9fd0ff, transparent: true, opacity: 0.55 });
    [[0.35, 0.35], [0.35, -0.35], [-0.35, 0.35], [-0.35, -0.35]].forEach(([x, z]) => {
      const d = new THREE.Mesh(discGeo, discMat);
      d.rotation.x = -Math.PI / 2;
      d.position.set(x, 0.06, z);
      drone.add(d);
    });
    scene.add(drone);

    // 轨迹
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(600 * 3), 3));
    trail = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0x37c26a }));
    scene.add(trail);

    // 目标点
    goal = new THREE.Mesh(new THREE.SphereGeometry(0.22, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xe0a72a }));
    goal.visible = false;
    scene.add(goal);

    // 交互：拖拽旋转、滚轮缩放
    let drag = false, px = 0, py = 0;
    renderer.domElement.addEventListener('mousedown', (e) => { drag = true; px = e.clientX; py = e.clientY; });
    addEventListener('mouseup', () => { drag = false; });
    addEventListener('mousemove', (e) => {
      if (!drag) return;
      cam.theta -= (e.clientX - px) * 0.006;
      cam.phi = Math.max(0.15, Math.min(Math.PI - 0.15, cam.phi - (e.clientY - py) * 0.006));
      px = e.clientX; py = e.clientY;
    });
    renderer.domElement.addEventListener('wheel', (e) => {
      e.preventDefault();
      cam.dist = Math.max(3, Math.min(80, cam.dist * (e.deltaY > 0 ? 1.1 : 0.9)));
    }, { passive: false });

    addEventListener('resize', () => {
      renderer.setSize(el.clientWidth, el.clientHeight);
      camera.aspect = el.clientWidth / el.clientHeight;
      camera.updateProjectionMatrix();
    });

    animate();
  }

  function animate() {
    requestAnimationFrame(animate);
    camera.position.set(
      target.x + cam.dist * Math.sin(cam.phi) * Math.cos(cam.theta),
      target.y + cam.dist * Math.cos(cam.phi),
      target.z + cam.dist * Math.sin(cam.phi) * Math.sin(cam.theta));
    camera.lookAt(target);
    renderer.render(scene, camera);
  }

  // ROS(x,y,z=up) -> Three(x, y=up, z=-y)
  const toThree = (x, y, z) => new THREE.Vector3(x, z, -y);

  function update(d) {
    if (!d || d.x === undefined) return;
    const p = toThree(d.x, d.y, d.z);
    drone.position.copy(p);
    drone.rotation.set(0, -d.heading || 0, 0);

    if (followDrone) target.lerp(p, 0.08);

    const arr = trail.geometry.attributes.position.array;
    if (d.traj && d.traj.length) {
      const n = Math.min(d.traj.length, arr.length / 3);
      for (let i = 0; i < n; i++) {
        const q = toThree(d.traj[i][0], d.traj[i][1], d.traj[i][2]);
        arr[i * 3] = q.x; arr[i * 3 + 1] = q.y; arr[i * 3 + 2] = q.z;
      }
      trail.geometry.setDrawRange(0, n);
      trail.geometry.attributes.position.needsUpdate = true;
    }
  }

  function setGoal(x, y, z) {
    if (x === undefined) { goal.visible = false; return; }
    goal.position.copy(toThree(x, y, z));
    goal.visible = true;
  }

  function reset() { target.set(0, 0, 0); cam = { dist: 14, theta: -Math.PI / 3, phi: Math.PI / 3.2 }; }

  return { init, update, setGoal, reset, setFollow: (v) => { followDrone = v; } };
})();

/* ---------------------------------------------------------------- 遥测渲染 */
const NAV = { 14: 'OFFBOARD', 18: 'OFFBOARD', 4: 'AUTO_LOITER', 5: 'AUTO_RTL',
  17: 'AUTO_TAKEOFF', 18: 'OFFBOARD', 21: 'AUTO_LAND', 22: 'AUTO_PRECLAND' };

function renderTelemetry(t) {
  const conn = $('#conn');
  const d = t && t.data;
  if (!t || !t.ok) {
    conn.textContent = 'ROS 未连接'; conn.className = 'pill pill-off';
    return;
  }
  if (!d) { conn.textContent = '等待数据'; conn.className = 'pill pill-off'; return; }
  const fresh = (d.age !== undefined && d.age < 2);
  conn.textContent = fresh ? '已连接' : `陈旧 ${f2(d.age, 1)}s`;
  conn.className = 'pill ' + (fresh ? 'pill-on' : 'pill-off');
  $('#ns').textContent = t.ns || '-';
  $('#hz').textContent = (d.hz || 0) + ' Hz';

  $('#v-armed').textContent = d.armed === 2 ? '已解锁' : (d.armed === 1 ? '未解锁' : '-');
  $('#v-nav').textContent = NAV[d.nav_state] || ('nav=' + (d.nav_state ?? '-'));
  $('#v-alt').textContent = f2(d.z) + ' m';
  const vxy = Math.hypot(d.vx || 0, d.vy || 0);
  $('#v-vxy').textContent = f2(vxy) + ' m/s';
  $('#v-vz').textContent = f2(d.vz) + ' m/s';
  const deg = (r) => (r === undefined ? '-' : (r * 180 / Math.PI).toFixed(0) + '°');
  $('#v-att').textContent = `${deg(d.roll)} / ${deg(d.pitch)} / ${deg(d.yaw)}`;
  $('#v-ekf').textContent = (d.xy_valid && d.z_valid) ? 'xy✓ z✓' : `xy${d.xy_valid ? '✓' : '✗'} z${d.z_valid ? '✓' : '✗'}`;
  $('#v-pos').textContent = `${f2(d.x, 1)}, ${f2(d.y, 1)}, ${f2(d.z, 1)}`;

  three.update(d);
}

/* ------------------------------------------------------------------ 任务区 */
function renderTiers(data) {
  const tabs = $('#tiers'), list = $('#task-list');
  if (!data.tiers || !data.tiers.length) {
    list.innerHTML = `<div class="muted small">场景目录读取失败：${data.error || '未知'}</div>`;
    return;
  }
  tabs.innerHTML = '';
  data.tiers.forEach((tier, i) => {
    const b = document.createElement('button');
    b.className = 'tab' + (i === 0 ? ' active' : '');
    b.textContent = `${tier.level} · ${tier.items.length}`;
    b.onclick = () => {
      document.querySelectorAll('#tiers .tab').forEach((x) => x.classList.remove('active'));
      b.classList.add('active');
      renderTasks(tier);
    };
    tabs.appendChild(b);
  });
  currentTier = data.tiers[0];
  renderTasks(currentTier);
}

function renderTasks(tier) {
  const list = $('#task-list');
  list.innerHTML = '';
  tier.items.forEach((it) => {
    const el = document.createElement('div');
    el.className = 'task';
    el.innerHTML = `<div class="t">${it.title}</div>
      <div class="m">${it.world} · ${it.model}</div>
      <div class="s s-${it.status}">${it.status} · ${it.metrics.slice(0, 2).join(' / ')}</div>`;
    el.onclick = () => runTask(it);
    list.appendChild(el);
  });
}

async function runTask(it) {
  const ok = confirm(`启动任务：${it.title}\n场景：${it.id}\n\n会启动仿真并执行一次判定，约 3–5 分钟。继续？`);
  if (!ok) return;
  const r = await fetch('/api/job', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ scenario: it.id }),
  }).then((x) => x.json()).catch((e) => ({ ok: false, msg: String(e) }));
  if (!r.ok) alert(r.msg);
}

/* ------------------------------------------------------------------ 状态 */
function renderJob(j) {
  const el = $('#job-state');
  el.textContent = j.alive ? `运行中 ${j.id} (${j.elapsed}s)` : (j.id ? `已结束 ${j.id}` : '空闲');
  el.className = 'pill ' + (j.alive ? 'pill-run' : 'pill-off');
  $('#job-log').textContent = (j.tail || []).join('\n');
}

function renderSim(sim) {
  const el = $('#conn');
  if (!sim) return;
  // sim 状态仅在空闲时提示，不影响遥测连接状态显示
  if (sim.alive) document.body.dataset.sim = sim.world || '';
  else delete document.body.dataset.sim;
}

function renderStream(st) {
  const el = $('#stream');
  if (!el || !st) return;
  el.textContent = `流 ${st.fps ?? 0} fps · ${Math.round(st.kbps ?? 0)} KB/s`;
  el.className = 'pill ' + ((st.fps || 0) > 3 ? 'pill-on' : 'pill-off');
}

function renderEnv(s) {
  const worlds = s.worlds || [];
  $('#v-worlds').textContent = worlds.length + ' 个';
  const box = $('#world-list');
  box.innerHTML = '';
  worlds.slice(0, 14).forEach((w) => {
    const c = document.createElement('span');
    c.className = 'chip';
    c.textContent = w.name;
    c.title = `${w.origin} · ${w.size_kb}KB\n点击复制启动命令`;
    c.onclick = () => {
      const cmd = `bash scripts/run_simulation.sh xtd2 gz_x500 ${w.name}`;
      navigator.clipboard?.writeText(cmd);
      c.textContent = '已复制 ✓';
      setTimeout(() => { c.textContent = w.name; }, 1200);
    };
    box.appendChild(c);
  });
  const m = s.models || {};
  const sel = $('#sel-world');
  if (sel && !sel.dataset.filled) {
    sel.innerHTML = worlds.map((w) => `<option value="${w.name}">${w.name}</option>`).join('');
    sel.dataset.filled = '1';
    const pref = worlds.find((w) => w.name === 'indoor_hall');
    if (pref) sel.value = 'indoor_hall';
  }
  $('#v-models').textContent = (m.local_count || 0) + ' 个';
  $('#v-fuel').textContent = m.fuel ? `${m.fuel.count} 个 / ${m.fuel.size_mb} MB` : '-';
}

/* ------------------------------------------------------------------ 启动 */
async function boot() {
  bindFeed();
  three.init($('#three'));
  $('#btn-follow').onclick = (e) => {
    followDrone = !followDrone;
    e.target.classList.toggle('active', followDrone);
  };
  $('#btn-reset').onclick = () => three.reset();
  // 世界选择 + 启停交互式仿真
  const sel = $('#sel-world');
  $('#btn-sim').onclick = async () => {
    const world = sel.value;
    if (!world) return alert('先选一个世界');
    const r = await fetch('/api/sim/start', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ world, model: 'gz_x500_mono_cam' }),
    }).then((x) => x.json());
    alert(r.msg);
    if (r.ok) setTimeout(() => { $('#feed').src = '/stream/gz?t=' + Date.now(); }, 4000);
  };
  $('#btn-sim-stop').onclick = async () => {
    const r = await fetch('/api/sim/stop', { method: 'POST' }).then((x) => x.json());
    alert(r.msg);
  };

  $('#btn-stop').onclick = async () => {
    const r = await fetch('/api/job/stop', { method: 'POST' }).then((x) => x.json());
    alert(r.msg);
  };

  const now = await fetch('/api/state').then((r) => r.json()).catch(() => null);
  if (now) {
    renderTiers(now.tiers || {});
    renderEnv(now);
    renderTelemetry(now.telemetry);
    renderJob(now.job || {});
    renderSim(now.sim);
    renderStream(now.stream);
  }

  // WebSocket 实时更新（断开自动重连）
  let ws;
  const connect = () => {
    ws = new WebSocket(`ws://${location.host}/ws`);
    ws.onmessage = (e) => {
      const m = JSON.parse(e.data);
      renderTelemetry(m.telemetry);
      renderJob(m.job);
      renderSim(m.sim);
      renderStream(m.stream);
    };
    ws.onclose = () => setTimeout(connect, 1500);
    ws.onerror = () => ws.close();
  };
  connect();
}

boot();
