/* Drone_ros2 平台前端
 * 职责分工（重要）：
 *   - 仿真画面 = Gazebo 窗口的 MJPEG（真实世界，由 Gazebo 渲染）
 *   - 三维视图 = Three.js 渲染的**数据**（位姿/轨迹/目标），不是世界的替身
 *   - 视角控制 = 拖拽/滚轮 -> /api/camera -> gz 相机服务（真正转动 Gazebo 的相机）
 * 把"数据视图"当成世界的替身会误导使用者：Three.js 没有物理与 Gazebo 材质。
 */
'use strict';

// 把脚本错误显示在页面上（否则前端出错时页面只是"没数据"，很难排查）
const IGNORE_ERRORS = [
  'ResizeObserver loop',            // 浏览器已知误报，不影响功能
];
window.addEventListener('unhandledrejection', (e) => {
  const d = document.createElement('div');
  d.className = 'toast';
  d.style.background = '#5c2b30';
  d.textContent = 'Promise 未处理: ' + (e.reason && (e.reason.message || e.reason));
  document.body.appendChild(d);
});
window.addEventListener('error', (e) => {
  const msg = String(e.message || e.error || '');
  if (IGNORE_ERRORS.some((k) => msg.includes(k))) return;   // 过滤无害告警
  const d = document.createElement('div');
  d.className = 'toast';
  d.style.background = '#5c2b30';
  d.textContent = 'JS 错误: ' + (e.message || e.error) + ' @' + (e.filename || '').split('/').pop() + ':' + e.lineno;
  document.body.appendChild(d);
});

const $ = (s) => document.querySelector(s);
// 启动阶段标记：出错时能在控制台/测试里看出卡在哪一步
const bootStep = (n) => { window.__boot = n; };
const f2 = (v, n = 2) => (v === undefined || v === null || Number.isNaN(v))
  ? '-' : Number(v).toFixed(n);

let followDrone = true;
let simState = { alive: false };
let lockDrone = true;
let camDragging = false;   // 用户正在拖拽视角时暂停自动跟随
let autoCentered = false;   // 是否已经自动把镜头对到机体过一次              // 锁定机体：焦点始终跟着无人机（否则容易把飞机转出画面）
let lastTele = null;
let lastTeleAt = 0;        // 最近一次收到遥测的时间
let takeoffAt = 0;        // 点「起飞」的时间（用于显示"起飞中"）
let landingAt = 0;        // 点「降落」的时间（用于显示"降落中"）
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
  // ---- 视角交互 ----
  // 关键修复：直接拖 <img> 会触发浏览器**原生图片拖拽**（拖出半透明缩略图），
  // 用户看到的是"拖动整个 Gazebo 画面"而不是转相机。
  // 解决：禁用 draggable + 阻止 dragstart，并改用 Pointer Events + setPointerCapture，
  // 这样鼠标移出画面也能持续拖动、松开一定结束（不会"在别处动鼠标也影响"）。
  const stage = $('#stage');
  const feedEl = $('#feed');
  let drag = false, lastX = 0, lastY = 0;
  let acc = { dyaw: 0, dpitch: 0 }, flush = null;

  const flushCam = () => {
    if (!acc.dyaw && !acc.dpitch) return;
    postCam({ dyaw: acc.dyaw, dpitch: acc.dpitch });
    acc = { dyaw: 0, dpitch: 0 };
  };

  feedEl.addEventListener('dragstart', (e) => e.preventDefault());
  // 直接拖图片时也走同一套逻辑（stage 上的监听已经能冒泡上来，这里再加一层兜底）
  feedEl.style.touchAction = 'none';
  stage.addEventListener('pointerdown', (e) => {
    if (e.button !== 0) return;
    drag = true; camDragging = true; lastX = e.clientX; lastY = e.clientY;
    stage.classList.add('grabbing');
    try { stage.setPointerCapture(e.pointerId); } catch (_) {}
    e.preventDefault();
    if (!flush) flush = setInterval(flushCam, 60);   // 60ms 一批，减少 gz service 往返延迟
  });
  stage.addEventListener('pointermove', (e) => {
    if (!drag) return;
    // 灵敏度提高（原来 0.30/0.22 太肉）：水平 1 像素 ≈ 0.55°，垂直 ≈ 0.40°
    acc.dyaw += (e.clientX - lastX) * 0.55;
    acc.dpitch += (e.clientY - lastY) * 0.40;
    lastX = e.clientX; lastY = e.clientY;
  });
  const endDrag = (e) => {
    if (!drag) return;
    drag = false; camDragging = false;
    stage.classList.remove('grabbing');
    if (flush) { clearInterval(flush); flush = null; }
    flushCam();
    try { stage.releasePointerCapture(e.pointerId); } catch (_) {}
  };
  stage.addEventListener('pointerup', endDrag);
  stage.addEventListener('pointercancel', endDrag);
  stage.addEventListener('lostpointercapture', endDrag);
  stage.addEventListener('wheel', (e) => {
    if (e.target.tagName !== 'IMG') return;
    e.preventDefault();
    postCam({ dscale: e.deltaY > 0 ? 1.10 : 0.91 });
  }, { passive: false });
  stage.addEventListener('dblclick', () => postCam({ action: 'preset', preset: 'reset' }));


  document.querySelectorAll('.tab.cam').forEach((b) => {
    b.onclick = () => postCam({ action: 'preset', preset: b.dataset.preset });
  });
  const lock = $('#btn-lock');
  if (lock) lock.onclick = async () => {
    lockDrone = !lockDrone;
    lock.classList.toggle('active', lockDrone);
    // 同步给后端：让 Gazebo 的 GUI 跟随也一起开关（否则 move_to 会被跟随覆盖）
    try {
      await fetch('/api/camera', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: 'follow', on: lockDrone }),
      });
      toast(lockDrone ? '已锁定机体：镜头持续跟随飞机' : '已解除锁定：镜头保持当前位置');
    } catch (e) { /* 仿真未起时忽略 */ }
  };

  $('#btn-shot').onclick = () => {
    const a = document.createElement('a');
    a.href = feed.src;
    a.download = 'drone_snapshot.jpg';
    a.click();
  };
}

let autoTimer = null;
function autoCenterOnDrone() {
  // 等遥测里出现位置再对焦；对上一次就停
  if (autoTimer || autoCentered) return;
  autoTimer = setInterval(() => {
    if (lastTele && lastTele.x !== undefined) {
      clearInterval(autoTimer); autoTimer = null; autoCentered = true;
      postCam({ action: 'preset', preset: 'front' });
    }
  }, 500);
  setTimeout(() => { if (autoTimer) { clearInterval(autoTimer); autoTimer = null; } }, 40000);
}

let followTimer = null;
/** 持续跟随：定期把相机焦点对到机上，否则飞机一动就飞出画面。
 *  - 锁定机体关闭 / 用户正在拖拽 / 遥测陈旧 时暂停
 *  - 800ms 一次，对 gz service 压力很小
 */
function startFollowCam() {
  if (followTimer) return;
  followTimer = setInterval(() => {
    if (!lockDrone || camDragging) return;
    if (!lastTele || lastTele.x === undefined) return;
    if (Date.now() - lastTeleAt > 3000) return;
    postCam({ dyaw: 0, dpitch: 0, dscale: 1,
              focus: [lastTele.x, lastTele.y, Math.max(0.4, lastTele.z)] });
  }, 800);
}

async function postCam(body) {
  if (lockDrone && lastTele && lastTele.x !== undefined && !body.preset) {
    body.focus = [lastTele.x, lastTele.y, Math.max(0.4, lastTele.z)];
  }
  try {
    await fetch('/api/camera', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ action: 'orbit', ...body }),
    });
  } catch (e) { /* 仿真未启动时忽略 */ }
}

/* --------------------------------------------------------------- Three.js */
const three = (() => {
  let renderer, scene, camera, drone, trail, goal, grid;
  let target = new THREE.Vector3(0, 0, 0);
  let cam = { dist: 2.6, theta: -Math.PI / 4, phi: Math.PI / 2.9 };
  const pts = [];

  function init(el) {
    renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.setSize(el.clientWidth, el.clientHeight);
    el.appendChild(renderer.domElement);

    scene = new THREE.Scene();
    scene.background = new THREE.Color(0xf2f5f8);

    camera = new THREE.PerspectiveCamera(55, el.clientWidth / el.clientHeight, 0.1, 500);
    // 浅色背景 + 网格 + 光照（Lambert 材质没有光就是全黑，必须显式加灯）
    const grid = new THREE.GridHelper(40, 40, 0x9aa8b6, 0xd5dde5);
    grid.material.opacity = 0.85; grid.material.transparent = true;
    scene.add(grid);
    scene.add(new THREE.AmbientLight(0xffffff, 0.9));
    const key = new THREE.DirectionalLight(0xffffff, 0.75);
    key.position.set(6, 12, 8); scene.add(key);
    const fill = new THREE.DirectionalLight(0x9fb8d0, 0.35);
    fill.position.set(-8, 6, -6); scene.add(fill);
    scene.add(new THREE.AxesHelper(0.8));

    // 无人机：机体 + 四个旋翼
    // ---- 更接近真实的 X 型四旋翼（程序化建模，无需外部模型文件）----
    // 尺寸参考 X500：轴距约 0.5 m，桨径约 0.25 m
    drone = new THREE.Group();
    const matBody = new THREE.MeshLambertMaterial({ color: 0x3d4854 });
    const matArm = new THREE.MeshLambertMaterial({ color: 0x2b333c });
    const matMotor = new THREE.MeshLambertMaterial({ color: 0x6b7480 });
    const matProp = new THREE.MeshBasicMaterial({ color: 0x546e88, transparent: true, opacity: 0.62 });
    const matAccent = new THREE.MeshLambertMaterial({ color: 0x1976d2 });

    // 机身：两层板 + 电池
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.20, 0.055, 0.20), matBody);
    drone.add(body);
    const topPlate = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.012, 0.16), matAccent);
    topPlate.position.y = 0.033; drone.add(topPlate);
    const batt = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.045, 0.07), matArm);
    batt.position.set(-0.02, 0.055, 0); drone.add(batt);

    // 四支臂 + 电机 + 桨（X 布局）
    const props = [];
    const armLen = 0.175, armPos = 0.125;
    [[1, 1], [1, -1], [-1, 1], [-1, -1]].forEach(([sx, sz]) => {
      const arm = new THREE.Mesh(new THREE.BoxGeometry(armLen, 0.018, 0.032), matArm);
      arm.position.set(sx * armPos, 0, sz * armPos);
      arm.rotation.y = -sx * sz * Math.PI / 4;
      drone.add(arm);

      const mx = sx * armLen * 0.72, mz = sz * armLen * 0.72;
      const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.035, 12), matMotor);
      motor.position.set(mx, 0.022, mz); drone.add(motor);

      const hub = new THREE.Group();
      hub.position.set(mx, 0.042, mz);
      const prop = new THREE.Group();
      for (let k = 0; k < 2; k++) {
        const blade = new THREE.Mesh(new THREE.BoxGeometry(0.115, 0.003, 0.016), matProp);
        blade.position.x = k ? -0.055 : 0.055;   // 两片桨叶
        prop.add(blade);
      }
      hub.add(prop); drone.add(hub);
      props.push(prop);
    });

    // 起落架（两片滑橇 + 立柱）
    [-1, 1].forEach((sz) => {
      const skid = new THREE.Mesh(new THREE.BoxGeometry(0.26, 0.012, 0.016), matArm);
      skid.position.set(0, -0.085, sz * 0.085); drone.add(skid);
      [-0.09, 0.09].forEach((x) => {
        const leg = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.07, 0.012), matArm);
        leg.position.set(x, -0.05, sz * 0.085); drone.add(leg);
      });
    });

    // 前置云台相机
    const gimbal = new THREE.Mesh(new THREE.SphereGeometry(0.026, 12, 10), matMotor);
    gimbal.position.set(0.10, -0.03, 0); drone.add(gimbal);
    const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.02, 12),
      new THREE.MeshBasicMaterial({ color: 0x101820 }));
    lens.rotation.z = Math.PI / 2;
    lens.position.set(0.125, -0.03, 0); drone.add(lens);

    // 四个 LED（前两绿后两红）
    [[0.10, 0.10, 0x37c26a], [0.10, -0.10, 0x37c26a],
     [-0.10, 0.10, 0xe05555], [-0.10, -0.10, 0xe05555]].forEach(([x, z, c]) => {
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.008, 8, 6),
        new THREE.MeshBasicMaterial({ color: c }));
      led.position.set(x, 0.02, z); drone.add(led);
    });

    drone.userData.props = props;
    drone.scale.setScalar(1.8);     // 真实尺寸只有 0.5 m，放大 1.8 倍便于在 3D 视图观察
    scene.add(drone);

    // 轨迹
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(600 * 3), 3));
    trail = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0x0f9d58 }));
    scene.add(trail);

    // 目标点
    goal = new THREE.Mesh(new THREE.SphereGeometry(0.22, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xd9820b }));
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
      cam.dist = Math.max(0.8, Math.min(60, cam.dist * (e.deltaY > 0 ? 1.12 : 0.89)));
    }, { passive: false });

    const fit = () => {
      const w = el.clientWidth, h = el.clientHeight;
      if (!w || !h) return;
      const cv = renderer.domElement;
      // 尺寸没变就别动，避免无谓的布局抖动
      if (cv.width === Math.round(w * renderer.getPixelRatio()) &&
          cv.height === Math.round(h * renderer.getPixelRatio())) return;
      renderer.setSize(w, h, false);
      cv.style.width = '100%';
      cv.style.height = '100%';
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    };
    // 观察器回调里**同步**改尺寸会再次触发布局，浏览器会报
    // "ResizeObserver loop completed with undelivered notifications"；
    // 放到下一帧执行即可解除循环。
    let pending = false;
    const scheduleFit = () => {
      if (pending) return;
      pending = true;
      requestAnimationFrame(() => { pending = false; fit(); });
    };
    addEventListener('resize', scheduleFit);
    if (window.ResizeObserver) new ResizeObserver(scheduleFit).observe(el);
    setTimeout(scheduleFit, 50);

    animate();
  }

  let propSpin = 0;
  function animate() {
    requestAnimationFrame(animate);
    // 桨叶旋转：解锁后更快
    propSpin += drone && drone.userData.armed ? 0.9 : 0.25;
    if (drone && drone.userData.props) {
      drone.userData.props.forEach((p, i) => {
        p.rotation.y = propSpin * (i % 2 ? 1 : -1);
      });
    }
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

  function reset() { target.set(0, 0, 0); cam = { dist: 2.6, theta: -Math.PI / 4, phi: Math.PI / 2.9 }; }

  return { init, update, setGoal, reset, setFollow: (v) => { followDrone = v; } };
})();

/* ---------------------------------------------------------------- 遥测渲染 */
// 严格按本仓库 PX4-Autopilot/msg/VehicleStatus.msg 的枚举，不要凭印象写
// （之前 18 被写成 OFFBOARD，实际 18 = AUTO_LAND，导致界面显示的飞行模式是错的）
const NAV = {
  0: 'MANUAL', 1: 'ALTCTL', 2: 'POSCTL', 3: 'AUTO_MISSION', 4: 'AUTO_LOITER',
  5: 'AUTO_RTL', 6: 'POSITION_SLOW', 10: 'ACRO', 12: 'DESCEND', 13: 'TERMINATION',
  14: 'OFFBOARD', 15: 'STAB', 17: 'AUTO_TAKEOFF', 18: 'AUTO_LAND',
  19: 'AUTO_FOLLOW', 20: 'AUTO_PRECLAND', 21: 'ORBIT', 22: 'AUTO_VTOL_TAKEOFF',
};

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
  if (d.armed === 2 && takeoffAt) takeoffAt = 0;      // 起飞完成，清掉"起飞中"
  // 降落状态：落地后恢复按钮
  const lb = $('#btn-land');
  if (lb && landingAt) {
    const secs = Math.round((Date.now() - landingAt) / 1000);
    // 完成条件：不再解锁；或超过 90s 兜底。
    // 不要用 |z|<0.25 判断 —— 飞机本来就停在地面时，那一帧就会复位，蓝色只闪一下。
    if (d.armed !== 2 || secs > 90) {
      landingAt = 0;
      lb.classList.remove('active');
      lb.textContent = '降落';
      lb.disabled = false;
    } else {
      lb.textContent = `降落中… ${secs}s`;
    }
  }

  const tb = $('#btn-takeoff');
  if (tb) {
    const secs = takeoffAt ? Math.round((Date.now() - takeoffAt) / 1000) : 0;
    if (secs > 0 && secs < 90 && d.armed !== 2) { tb.textContent = `起飞中… ${secs}s`; tb.disabled = true; }
    else { tb.textContent = '起飞'; tb.disabled = false; }
  }
  $('#v-nav').textContent = NAV[d.nav_state] || ('nav=' + (d.nav_state ?? '-'));
  $('#v-alt').textContent = f2(d.z) + ' m';
  const vxy = Math.hypot(d.vx || 0, d.vy || 0);
  $('#v-vxy').textContent = f2(vxy) + ' m/s';
  $('#v-vz').textContent = f2(d.vz) + ' m/s';
  const deg = (r) => (r === undefined ? '-' : (r * 180 / Math.PI).toFixed(0) + '°');
  $('#v-att').textContent = `${deg(d.roll)} / ${deg(d.pitch)} / ${deg(d.yaw)}`;
  $('#v-ekf').textContent = (d.xy_valid && d.z_valid) ? 'xy✓ z✓' : `xy${d.xy_valid ? '✓' : '✗'} z${d.z_valid ? '✓' : '✗'}`;
  $('#v-pos').textContent = `${f2(d.x, 1)}, ${f2(d.y, 1)}, ${f2(d.z, 1)}`;
  lastTele = d;
  lastTeleAt = Date.now();

  three.update(d);
  // 相机状态显示（让用户知道当前 yaw/pitch/dist）
  const ci = $('#cam-info'), cam = simState && simState.cam;
  if (ci && cam) {
    ci.textContent = `yaw ${Math.round(cam.yaw)}° · pitch ${Math.round(cam.pitch)}° · dist ${cam.dist.toFixed(1)}`;
  }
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
      <div class="d">${it.desc || ''}</div>
      <div class="m">${it.world} · ${it.model}</div>
      <div class="s s-${it.status}">${it.status} · ${it.metrics.slice(0, 2).join(' / ')}</div>`;
    el.onclick = () => runTask(it);
    list.appendChild(el);
  });
}

async function runTask(it) {
  const ok = confirm(`运行判定：${it.title}\n\n${it.desc || ''}\n\n场景 ${it.id}，约 3–5 分钟。继续？`);
  if (!ok) return;
  const r = await fetch('/api/job', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ scenario: it.id }),
  }).then((x) => x.json()).catch((e) => ({ ok: false, msg: String(e) }));
  if (!r.ok) alert(r.msg);
}

/* ------------------------------------------------------------ 手动控制 */
const DIRS = { fwd: [1, 0, 0], back: [-1, 0, 0], left: [0, 1, 0], right: [0, -1, 0],
               up: [0, 0, -1], down: [0, 0, 1], stop: [0, 0, 0] };
let held = null, holdTimer = null;

async function postCmd(payload) {
  const hint = $('#cmd-hint');
  try {
    const r = await fetch('/api/cmd', { method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ cmd: payload }) });
    const d = await r.json().catch(() => ({}));
    const name = payload.cmd + (payload.dz !== undefined ? ` ${payload.dz > 0 ? '+' : ''}${payload.dz}m` : '');
    if (r.ok && d.ok) {
      if (hint) { hint.textContent = `最后指令：${name} ✓`; hint.className = 'ok'; }
      return true;
    }
    const msg = d.msg || `HTTP ${r.status}`;       // 409 双写入者 / 503 ROS 未就绪都会走到这里
    if (hint) { hint.textContent = `指令失败：${msg}`; hint.className = 'bad'; }
    toast(`指令失败：${msg}`);
    return false;
  } catch (e) {
    if (hint) { hint.textContent = `发送失败：${e.message}`; hint.className = 'bad'; }
    toast(`发送失败：${e.message}`);
    return false;
  }
}

function sendVel(dir) {
  const d = DIRS[dir] || DIRS.stop;
  const speed = parseFloat($('#speed').value || '0.8');
  const yaw = (lastTele && lastTele.yaw) || 0;
  const fx = Math.cos(yaw), fy = Math.sin(yaw);
  const rx = -Math.sin(yaw), ry = Math.cos(yaw);
  let vx = d[0] * fx + d[1] * rx, vy = d[0] * fy + d[1] * ry, vz = d[2];
  const n = Math.hypot(vx, vy);
  if (n > 1e-6) { vx = vx / n * speed; vy = vy / n * speed; }
  if (dir === 'up' || dir === 'down') { vx = 0; vy = 0; vz = d[2] * Math.min(speed, 0.6); }
  postCmd({ cmd: 'vel', vx, vy, vz, yaw_rate: 0 });
}

function bindManual() {
  let pressAt = 0;
  const start = (dir) => {
    // 没解锁/没起飞时飞行指令不生效，直接提示，避免"点了没反应"
    if (dir !== 'stop') {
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
    }
    pressAt = Date.now();
    held = dir;
    document.querySelectorAll(`.key[data-dir="${dir}"]`).forEach((b) => b.classList.add('active'));
    // 键盘/鼠标按下时高亮对应的按钮，让"我按到了"可见
    if (dir !== 'up' && dir !== 'down') sendVel(dir);   // 升降单击不马上发，等松开判定
    if (holdTimer) clearInterval(holdTimer);
    if (dir !== 'stop') holdTimer = setInterval(() => sendVel(dir), 200);
  };
  const end = () => {
    if (holdTimer) { clearInterval(holdTimer); holdTimer = null; }
    const quick = Date.now() - pressAt < 250;
    if ((held === 'up' || held === 'down') && quick) {
      // 单击：目标高度走一步 0.3 m（只发速度指令仅改变 0.03 m，看起来像没反应）
      const dz = held === 'up' ? 0.3 : -0.3;
      postCmd({ cmd: 'alt_step', dz });
      const alt = (lastTele && lastTele.z) || 0;
      toast(`${dz > 0 ? '上升' : '下降'}一步 → 约 ${(alt + dz).toFixed(1)} m`);
    } else if (held) {
      postCmd({ cmd: 'vel', vx: 0, vy: 0, vz: 0 });
    }
    held = null;
    document.querySelectorAll(`.key[data-dir="${held || ''}"]`).forEach((b) => b.classList.remove('active'));
  };
  document.querySelectorAll('.key').forEach((b) => {
    const dir = b.dataset.dir;
    b.addEventListener('mousedown', (e) => { e.preventDefault(); start(dir); });
    b.addEventListener('mouseup', end);
    b.addEventListener('mouseleave', () => { if (held === dir) end(); });
  });
  $('#btn-takeoff').onclick = () => {
    const alt = parseFloat($('#alt').value || '2');
    takeoffAt = Date.now();
    postCmd({ cmd: 'takeoff', alt });
    toast(`已发送起飞指令（目标 ${alt} m），解锁通常需要 10–50 秒，请等高度开始上升`);
  };
  $('#btn-land').onclick = async () => {
    const b = $('#btn-land');
    b.classList.add('active');
    b.textContent = '降落中…';
    b.disabled = true;
    const ok = await postCmd({ cmd: 'land' });   // 指令失败要立刻复位，不能卡在"降落中"
    if (!ok) {
      b.classList.remove('active'); b.textContent = '降落'; b.disabled = false;
      landingAt = 0;
      return;
    }
    landingAt = Date.now();
    toast('已发送降落指令，等待落地（高度会逐渐降到 0）');
  };
  $('#speed').oninput = () => { $('#speed-v').textContent = $('#speed').value; };
  const KMAP = { KeyW: 'fwd', KeyS: 'back', KeyA: 'left', KeyD: 'right',
                 KeyR: 'up', KeyF: 'down', Space: 'stop' };
  addEventListener('keydown', (e) => {
    const d = KMAP[e.code];
    if (!d || e.repeat) return;
    if (['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement.tagName)) return;
    e.preventDefault();
    start(d);
    document.querySelectorAll(`.key[data-dir="${d}"]`).forEach((b) => b.classList.add('active'));
  });
  addEventListener('keyup', (e) => { if (KMAP[e.code]) end(); });
}

/* ---------------------------------------------------------------- 自检 */
async function showSelfcheck() {
  $('#modal').classList.add('show');
  $('#check-list').innerHTML = '<div class="muted">检查中…</div>';
  const d = await fetch('/api/selfcheck').then((r) => r.json()).catch(() => null);
  if (!d || !d.checks) { $('#check-list').innerHTML = '<div class="bad">自检接口失败</div>'; return; }
  const head = `<div class="check-head">${d.passed}/${d.total} 项通过</div>`;
  const rows = d.checks.map((c) => `
    <div class="check-row ${c.ok ? 'ok' : 'bad'}">
      <span class="mark">${c.ok ? '✓' : '✗'}</span>
      <span class="name">${c.name}</span>
      <span class="detail">${c.detail || ''}</span>
      ${c.ok ? '' : `<span class="hint">${c.hint || ''}</span>`}
    </div>`).join('');
  $('#check-list').innerHTML = head + rows;
}

/* ------------------------------------------------------------------ 状态 */
function renderJob(j) {
  if (!j) return;
  const el = $('#job-state');
  el.textContent = j.alive ? `运行中 ${j.id} (${j.elapsed}s)` : (j.id ? `已结束 ${j.id}` : '空闲');
  el.className = 'pill ' + (j.alive ? 'pill-run' : 'pill-off');
  $('#job-log').textContent = (j.tail || []).join('\n');
}

function renderSim(s) {
  const el = $('#conn');
  if (!s) return;
  simState = s;
  const st = $('#sim-state'), btn = $('#btn-sim');
  const running = !!s.alive;
  if (running && s.phase === 'unresponsive') {
    st.textContent = `无响应（${s.world}）· 建议点「停止仿真」后重新启动`;
    st.className = 'bad';
    btn.textContent = '停止仿真'; btn.className = 'tab danger';
  } else if (running) {
    st.textContent = `运行中 · ${s.world} / ${s.model}` + (s.silent ? ' · 静默' : '');
    st.className = 'muted ok';
    btn.textContent = '停止仿真'; btn.className = 'tab danger';
  } else {
    st.textContent = '未启动'; st.className = 'muted';
    btn.textContent = '启动仿真'; btn.className = 'tab primary';
  }
  btn.disabled = false;
  $('#teleop-hint').textContent = (running && s.teleop) ? '可用（WASD / RF / 空格）' : '启动仿真后可用';

  // 运行日志：命令 + 阶段 + 输出尾部
  const ph = $('#sim-phase'), cmd = $('#sim-cmd'), log = $('#sim-log');
  let phase = '未启动', cls = 'muted';
  if (running) { phase = s.teleop ? '运行中' : '启动中（等 PX4/桥接）'; cls = 'ok'; }
  else if (s.exit_code !== null && s.exit_code !== undefined && s.exit_code !== 0) {
    phase = `已退出（退出码 ${s.exit_code}）`; cls = 'bad';
  } else if (s.cmd) { phase = '已停止'; }
  if (ph) { ph.textContent = phase; ph.className = cls; }
  if (cmd) cmd.textContent = s.cmd || '（尚未启动）';
  if (log && s.log_tail && s.log_tail.length) {
    log.textContent = s.log_tail.join('\n');
    log.scrollTop = log.scrollHeight;
  }
}

async function toggleSim() {
  const btn = $('#btn-sim');
  if (simState.alive) {
    btn.disabled = true;
    const r = await fetch('/api/sim/stop', { method: 'POST' }).then((x) => x.json());
    toast(r.msg); btn.disabled = false; return;
  }
  btn.disabled = true; btn.textContent = '启动中…';
  const r = await fetch('/api/sim/start', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ world: $('#sel-world').value, model: $('#sel-model').value,
                           silent: $('#chk-silent').checked }),
  }).then((x) => x.json()).catch((e) => ({ ok: false, msg: String(e) }));
  toast(r.msg);
  if (r.ok) {
    autoCentered = false;          // 新一轮仿真：重新自动对焦
    autoCenterOnDrone();
    // 仿真要 60–90s，期间反复重连画面，连上就自然停
    let n = 0;
    const t = setInterval(() => {
      n++;
      const f = $('#feed');
      if (f && n <= 12) f.src = '/stream/gz?t=' + Date.now();
      if (n > 12) clearInterval(t);
    }, 8000);
  }
  btn.disabled = false;
}

function toast(msg) {
  if (!msg) return;
  const el = document.createElement('div');
  el.className = 'toast'; el.textContent = msg;
  document.body.appendChild(el);
  setTimeout(() => el.remove(), 3200);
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
  bootStep('start');
  bindFeed();
  bootStep('feed');
  bindManual();              // 手动控制（WASD/RF/起飞/降落）—— 漏调用过一次，导致点按钮没反应
  bootStep('manual');
  try { three.init($('#three')); } catch (e) { console.warn('3D 初始化失败（不影响其它功能）', e); }
  bootStep('three');
  $('#btn-follow3d').onclick = (e) => {
    followDrone = !followDrone;
    e.target.classList.toggle('active', followDrone);
  };
  $('#btn-reset3d').onclick = () => three.reset();
  // 世界选择 + 启停交互式仿真
  const sel = $('#sel-world');
  // 启停用同一个按钮：未运行 -> start，运行中 -> stop
  $('#btn-sim').onclick = toggleSim;
  // 以下按钮此前**根本没接线**（点了没反应），这里补上
  const bc = $('#btn-check');   if (bc) bc.onclick = showSelfcheck;
  const mc = $('#modal-close'); if (mc) mc.onclick = () => $('#modal').classList.remove('show');
  const md = $('#modal');       if (md) md.onclick = (e) => { if (e.target.id === 'modal') md.classList.remove('show'); };
  const lr = $('#btn-log-refresh'); if (lr) lr.onclick = async () => {
    const st = await fetch('/api/state').then((r) => r.json()).catch(() => null);
    if (st && st.sim) renderSim(st.sim);
    toast('已刷新运行日志');
  };
  const lc = $('#btn-log-clear'); if (lc) lc.onclick = () => {
    const el = $('#sim-log'); if (el) el.textContent = '（已清空显示，完整日志在 logs/platform/）';
  };
  const bs = $('#btn-shot'); if (bs) bs.onclick = () => {
    const src = $('#feed').src;
    if (!src) return toast('画面还没出来');
    const a = document.createElement('a');
    a.href = src; a.download = `drone_${Date.now()}.jpg`; a.click();
    toast('已保存当前画面');
  };
  $('#btn-stop').onclick = async () => {
    const r = await fetch('/api/job/stop', { method: 'POST' }).then((x) => x.json());
    alert(r.msg);
  };

  bootStep('bind-ui');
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
  // 机型下拉兜底：即使首帧缺失也补上
  if (!$('#sel-model').dataset.filled) {
    fetch('/api/airframes').then((r) => r.json()).then((d) => {
      const sel = $('#sel-model');
      if (sel && !sel.dataset.filled && (d.models || []).length) {
        sel.innerHTML = d.models.map((m) => `<option value="${m}">${m}</option>`).join('');
        sel.dataset.filled = '1';
        if (d.models.includes('gz_x500_mono_cam')) sel.value = 'gz_x500_mono_cam';
      }
    }).catch(() => {});
  }

  let ws;
  const connect = () => {
    ws = new WebSocket(`ws://${location.host}/ws`);
    ws.onmessage = (e) => {
      const m = JSON.parse(e.data);
      if (m.telemetry) renderTelemetry(m.telemetry);
      if (m.job) renderJob(m.job);
      if (m.sim) renderSim(m.sim);
      if (m.stream) renderStream(m.stream);
      // 首帧带静态配置（世界/机型/模型）；/api/state 若因慢未填充，这里补一次
      if (m.worlds || m.airframes || m.models) renderEnv(m);
    };
    ws.onclose = () => setTimeout(connect, 1500);
    ws.onerror = () => ws.close();
  };
  connect();
  startFollowCam();
  bootStep('done');
}

boot();
