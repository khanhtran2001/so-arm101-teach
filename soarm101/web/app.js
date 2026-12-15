// SO-ARM101 teach pendant front-end: 3D view + keyboard / gamepad / on-screen jog.
import * as THREE from './vendor/three.module.js';
import { OrbitControls } from './vendor/OrbitControls.js';

const $ = (s) => document.querySelector(s);
const D2R = Math.PI / 180;

// ------------------------------------------------------------------ state
let S = null;            // latest server state
let G = null;            // geometry from server
let ws = null;
const ui = { hold: [0, 0, 0, 0, 0, 0], keys: new Set(), deadmanRequired: true, pad: null,
             padPrev: [], follow: false, ghost: true, trail: true, selPoint: -1 };

// ------------------------------------------------------------------ connection
async function connect() {
  // No Python server (hosted demo, or ?sim in the URL): run the robot in the browser.
  if (window.SOARM_STANDALONE || new URLSearchParams(location.search).has('sim')) {
    const { LocalRobot } = await import('./sim.js');
    ws = new LocalRobot((m) => onMsg(m));
    badge('#b-conn', 'BROWSER SIM', 'ok');
    return;
  }
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onopen = () => badge('#b-conn', 'CONNECTED', 'ok');
  ws.onclose = () => { badge('#b-conn', 'OFFLINE', 'bad'); setTimeout(connect, 1000); };
  ws.onmessage = (e) => onMsg(JSON.parse(e.data));
}
function onMsg(m) {
  if (m.type === 'hello') { G = m.geometry; buildStatic(m); buildScene(); }
  else if (m.type === 'state') { S = m; renderState(); }
}
const send = (o) => ws && ws.readyState === 1 && ws.send(JSON.stringify(o));
const cmd = (c, extra = {}) => send({ type: 'cmd', cmd: c, ...extra });
function badge(sel, text, cls = '') { const b = $(sel); b.textContent = text; b.className = 'badge ' + cls; }

// ------------------------------------------------------------------ static UI
let built = false;
function buildStatic(hello) {
  if (built) return; built = true;
  const seg = (el, items, fn, fmt = (x) => x) => {
    el.innerHTML = '';
    for (const it of items) {
      const b = document.createElement('button'); b.textContent = fmt(it); b.dataset.v = it;
      b.onclick = () => fn(it); el.appendChild(b);
    }
  };
  seg($('#modes'), hello.modes, (m) => cmd('set_mode', { mode: m }));
  seg($('#ovrs'), hello.overrides, (v) => cmd('override', { value: v }), (v) => v + '%');
  seg($('#steps'), hello.steps, (v) => cmd('set_step', { step: v }), (v) => v === 'CONT' ? 'CONT' : 'STEP ' + v);

  const keys = [['Q', 'A'], ['W', 'S'], ['E', 'D'], ['R', 'F'], ['T', 'G'], ['Y', 'H']];
  const jog = $('#jog'); jog.innerHTML = '';
  for (let i = 0; i < 6; i++) {
    const r = document.createElement('div'); r.className = `jrow ax${i}`; r.id = `jr${i}`;
    r.innerHTML = `<button class="lock" title="Lock axis (${i + 1})">🔒</button>
      <button class="jb" data-dir="-1">−</button>
      <div><div class="name"><kbd class="l">${keys[i][1]}</kbd><span>J${i + 1}</span><kbd class="r">${keys[i][0]}</kbd></div><div class="bar"><i></i></div></div>
      <button class="jb" data-dir="1">+</button><div class="val">0.0</div>`;
    r.querySelector('.lock').onclick = () => cmd('lock', { axis: i });
    for (const b of r.querySelectorAll('.jb')) {
      const dir = +b.dataset.dir;
      const down = (e) => {
        e.preventDefault(); b.setPointerCapture?.(e.pointerId); b.classList.add('held');
        if (S && S.step !== 'CONT') cmd('step', { axis: i, dir }); else ui.hold[i] = dir;
      };
      const up = () => { b.classList.remove('held'); ui.hold[i] = 0; };
      b.addEventListener('pointerdown', down);
      b.addEventListener('pointerup', up); b.addEventListener('pointercancel', up); b.addEventListener('lostpointercapture', up);
    }
    jog.appendChild(r);
  }
  const jt = $('#t-joint tbody'), ct = $('#t-cart tbody');
  jt.innerHTML = ['J1', 'J2', 'J3', 'J4', 'J5', 'GRIP'].map((n, i) => `<tr id="pj${i}"><td>${n}</td><td></td><td class="act"></td></tr>`).join('');
  ct.innerHTML = ['X mm', 'Y mm', 'Z mm', 'P °', 'R °'].map((n, i) => `<tr id="pc${i}"><td>${n}</td><td></td><td class="act"></td></tr>`).join('');
}

function bindButtons() {
  $('#btn-estop').onclick = () => cmd('estop');
  $('#btn-reset').onclick = () => cmd('reset');
  $('#btn-home').onclick = () => cmd('home');
  $('#btn-sethome').onclick = () => cmd('set_home');
  $('#btn-hand').onclick = () => cmd('hand_guide', { on: !(S && S.hand_guide) });
  $('#btn-rec-j').onclick = () => cmd('record', { move: 'J', speed: 50 });
  $('#btn-rec-l').onclick = () => cmd('record', { move: 'L', speed: 50 });
  $('#btn-run').onclick = () => cmd('run');
  $('#btn-stop').onclick = () => cmd('stop');
  $('#btn-clear').onclick = (e) => {   // two-click confirm (dialogs are blocked in embedded pages)
    const b = e.currentTarget;
    if (b.dataset.armed) { cmd('clear'); delete b.dataset.armed; b.textContent = 'CLEAR ALL'; return; }
    b.dataset.armed = 1; b.textContent = 'CLICK AGAIN TO CLEAR';
    setTimeout(() => { delete b.dataset.armed; b.textContent = 'CLEAR ALL'; }, 2500);
  };
  $('#btn-save').onclick = () => cmd('save', { name: $('#prog-name').value });
  $('#sel-load').onchange = (e) => { if (e.target.value) { cmd('load', { name: e.target.value }); $('#prog-name').value = e.target.value; } e.target.value = ''; };
  $('#chk-deadman').onchange = (e) => { ui.deadmanRequired = e.target.checked; };
  $('#btn-help').onclick = () => $('#help').classList.toggle('hidden');
  $('#help-close').onclick = () => $('#help').classList.add('hidden');
  $('#btn-follow').onclick = (e) => { ui.follow = !ui.follow; e.target.classList.toggle('on', ui.follow); };
  $('#btn-ghost').onclick = (e) => { ui.ghost = !ui.ghost; e.target.classList.toggle('on', ui.ghost); };
  $('#btn-trail').onclick = (e) => { ui.trail = !ui.trail; e.target.classList.toggle('on', ui.trail); trail.line.visible = ui.trail; };
  $('#btn-cleartrail').onclick = () => clearTrail();
  for (const b of document.querySelectorAll('[data-view]')) b.onclick = () => setView(b.dataset.view);
}

// ------------------------------------------------------------------ keyboard
const KEYMAP = { KeyQ: [0, 1], KeyA: [0, -1], KeyW: [1, 1], KeyS: [1, -1], KeyE: [2, 1], KeyD: [2, -1],
                 KeyR: [3, 1], KeyF: [3, -1], KeyT: [4, 1], KeyG: [4, -1], KeyY: [5, 1], KeyH: [5, -1] };
const deadmanKey = () => ui.keys.has('ShiftLeft') || ui.keys.has('ShiftRight');

addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' && e.target.type !== 'checkbox') return;
  const c = e.code;
  if (c === 'Tab') { e.preventDefault(); if (!e.repeat) cmd('cycle_mode'); return; }
  if (c === 'Space' || c === 'Enter') e.preventDefault();
  const first = !ui.keys.has(c); ui.keys.add(c);
  if (!first) return;
  if (KEYMAP[c]) {
    if (S && S.step !== 'CONT' && (!ui.deadmanRequired || deadmanKey())) cmd('step', { axis: KEYMAP[c][0], dir: KEYMAP[c][1] });
    return;
  }
  const act = {
    Escape: () => cmd('estop'), KeyX: () => cmd('reset'), Equal: () => cmd('override', { dir: 1 }),
    NumpadAdd: () => cmd('override', { dir: 1 }), Minus: () => cmd('override', { dir: -1 }),
    NumpadSubtract: () => cmd('override', { dir: -1 }), KeyI: () => cmd('cycle_step'),
    KeyP: () => cmd('record', { move: 'J', speed: 50 }), KeyL: () => cmd('record', { move: 'L', speed: 50 }),
    Enter: () => cmd('run'), Space: () => cmd('stop'), KeyO: () => cmd('home'), KeyC: () => clearTrail(),
    Slash: () => $('#help').classList.toggle('hidden'),
  }[c];
  if (act) act();
  const dg = /^Digit([1-6])$/.exec(c);
  if (dg) cmd('lock', { axis: +dg[1] - 1 });
});
addEventListener('keyup', (e) => ui.keys.delete(e.code));
addEventListener('blur', () => { ui.keys.clear(); ui.hold.fill(0); });

// ------------------------------------------------------------------ gamepad
const dz = (v, d = 0.15) => Math.abs(v) < d ? 0 : Math.sign(v) * (Math.abs(v) - d) / (1 - d);
function readPad() {
  const pads = navigator.getGamepads ? [...navigator.getGamepads()].filter(Boolean) : [];
  const p = pads[0];
  if (!p) { if (ui.pad) badge('#b-pad', 'NO GAMEPAD', 'dim'); ui.pad = null; return null; }
  if (!ui.pad) badge('#b-pad', 'PAD: ' + p.id.slice(0, 22), 'ok');
  ui.pad = p;
  const btn = (i) => p.buttons[i] ? p.buttons[i].value : 0;
  const edge = (i) => { const now = btn(i) > 0.5, was = ui.padPrev[i]; ui.padPrev[i] = now; return now && !was; };
  // edge-triggered actions
  if (edge(0)) cmd('record', { move: 'J', speed: 50 });
  if (edge(1)) cmd('stop');
  if (edge(2)) cmd('cycle_mode');
  if (edge(3)) cmd('cycle_step');
  if (edge(8)) cmd('home');
  if (edge(9)) cmd('run');
  if (edge(12)) cmd('override', { dir: 1 });
  if (edge(13)) cmd('override', { dir: -1 });
  const [lx, ly, rx, ry] = [0, 1, 2, 3].map((i) => dz(p.axes[i] || 0));
  const joint = S && S.mode === 'JOINT';
  const a = [joint ? -lx : -ly, joint ? -ly : -lx, -ry, rx, btn(5) - btn(4), btn(15) - btn(14)];
  const precision = btn(7) > 0.5 ? 0.2 : 1;
  for (let i = 0; i < 5; i++) a[i] *= precision;
  return { axes: a, deadman: btn(6) > 0.5 };
}

// ------------------------------------------------------------------ input loop (30 Hz)
let stepLatch = [0, 0, 0, 0, 0, 0];
function inputTick() {
  const kb = [0, 0, 0, 0, 0, 0];
  for (const k of ui.keys) if (KEYMAP[k]) kb[KEYMAP[k][0]] += KEYMAP[k][1];
  const pad = readPad();
  const kbOk = !ui.deadmanRequired || deadmanKey();
  const padOk = pad && (!ui.deadmanRequired || pad.deadman);
  const axes = [0, 0, 0, 0, 0, 0];
  let src = '-';
  for (let i = 0; i < 6; i++) {
    let v = 0;
    if (ui.hold[i]) { v = ui.hold[i]; src = 'SCREEN'; }                 // on-screen buttons: click = intent
    else if (kb[i] && kbOk) { v = kb[i]; src = 'KEYBOARD'; }
    else if (pad && padOk && pad.axes[i]) { v = pad.axes[i]; src = 'GAMEPAD'; }
    axes[i] = Math.max(-1, Math.min(1, v));
  }
  const step = S && S.step !== 'CONT';
  if (step && pad && padOk) {   // gamepad in STEP mode: a flick = one step
    for (let i = 0; i < 6; i++) {
      const s = Math.abs(pad.axes[i]) > 0.6 ? Math.sign(pad.axes[i]) : 0;
      if (s && s !== stepLatch[i]) cmd('step', { axis: i, dir: s });
      stepLatch[i] = s;
    }
  }
  const enabled = kbOk && (kb.some(Boolean)) || (padOk && pad.axes.some(Boolean)) || ui.hold.some(Boolean);
  const dm = deadmanKey() || (pad && pad.deadman);
  const dmb = $('#b-deadman');
  dmb.textContent = ui.deadmanRequired ? (dm ? 'DEADMAN ●' : 'DEADMAN ○') : 'DEADMAN OFF';
  dmb.className = 'badge ' + (ui.deadmanRequired ? (dm ? 'on' : 'dim') : 'dim');
  ui.live = axes;
  send({ type: 'input', axes: step ? [0, 0, 0, 0, 0, 0] : axes, source: src === '-' ? (pad ? 'GAMEPAD' : 'KEYBOARD') : src, enabled });
}

// ------------------------------------------------------------------ state -> UI
const fmt = (v, d = 1) => (v >= 0 ? ' ' : '') + v.toFixed(d);
let lastProg = '';
function renderState() {
  for (const b of $('#modes').children) b.classList.toggle('on', b.dataset.v === S.mode);
  for (const b of $('#ovrs').children) b.classList.toggle('on', +b.dataset.v === S.override);
  for (const b of $('#steps').children) b.classList.toggle('on', b.dataset.v === S.step);
  $('#h-mode').textContent = S.mode; $('#h-step').textContent = S.step === 'CONT' ? 'CONTINUOUS' : 'STEP ' + S.step;
  $('#h-ovr').textContent = S.override;
  badge('#b-backend', S.backend === 'SIM' ? 'SIMULATOR' : 'ARM: ' + S.backend, S.backend === 'SIM' ? '' : 'ok');
  $('#b-input').textContent = 'INPUT: ' + S.input;
  $('#btn-hand').classList.toggle('on', S.hand_guide);

  const modeVals = jogValues();
  for (let i = 0; i < 6; i++) {
    const r = $('#jr' + i); const locked = S.locks.includes(i);
    r.classList.toggle('locked', locked); r.querySelector('.lock').classList.toggle('on', locked);
    r.querySelector('.name span').textContent = S.labels[i];
    r.querySelector('.val').textContent = modeVals[i];
    const v = (ui.live || [])[i] || 0; const bar = r.querySelector('.bar i');
    bar.style.left = (v < 0 ? 50 + v * 50 : 50) + '%'; bar.style.width = Math.abs(v * 50) + '%';
  }
  const lim = G.limits;
  for (let i = 0; i < 6; i++) {
    const tr = $('#pj' + i);
    tr.children[1].textContent = fmt(S.q[i]); tr.children[2].textContent = fmt(S.q_act[i]);
    tr.classList.toggle('lim', S.q[i] <= lim[i][0] + 0.5 || S.q[i] >= lim[i][1] - 0.5);
  }
  for (let i = 0; i < 5; i++) {
    const k = i < 3 ? 1000 : 1, tr = $('#pc' + i);
    tr.children[1].textContent = fmt(S.pose[i] * k); tr.children[2].textContent = fmt(S.pose_act[i] * k);
  }
  const ban = $('#banner');
  if (S.estop) { ban.className = 'banner estop'; ban.textContent = '⛔ E-STOP — press RESET (X)'; }
  else if (S.hand_guide) { ban.className = 'banner info'; ban.textContent = '✋ HAND GUIDE — torque off, move the arm by hand, press P to teach'; }
  else if (S.alarm) { ban.className = 'banner'; ban.textContent = '⚠ ' + S.alarm; }
  else if (S.running) { ban.className = 'banner info'; ban.textContent = `▶ RUNNING ${S.program.points[S.run_index]?.name || ''}`; }
  else ban.className = 'banner hidden';
  $('#msg').textContent = S.message;

  const pj = JSON.stringify([S.program, S.programs]);
  if (pj !== lastProg) { lastProg = pj; renderProgram(); }
  for (const [i, tr] of [...$('#t-pts tbody').children].entries()) tr.classList.toggle('cur', S.running && i === S.run_index);
}

function jogValues() {
  const p = S.pose, q = S.q;
  const r = Math.hypot(p[0], p[1]);
  const mm = (v) => (v * 1000).toFixed(1), dg = (v) => v.toFixed(1) + '°';
  switch (S.mode) {
    case 'JOINT': return q.slice(0, 5).map(dg).concat(q[5].toFixed(0) + '%');
    case 'WORLD': return [mm(p[0]), mm(p[1]), mm(p[2]), dg(p[3]), dg(p[4]), q[5].toFixed(0) + '%'];
    case 'CYL': return [mm(r), dg(q[0]), mm(p[2]), dg(p[3]), dg(p[4]), q[5].toFixed(0) + '%'];
    default: return ['', '', '', dg(p[3]), dg(p[4]), q[5].toFixed(0) + '%'];
  }
}

function renderProgram() {
  const tb = $('#t-pts tbody'); tb.innerHTML = '';
  const pts = S.program.points;
  $('#pts-empty').classList.toggle('hidden', pts.length > 0);
  pts.forEach((p, i) => {
    const tr = document.createElement('tr');
    tr.innerHTML = `<td>${p.name}</td>
      <td><select><option ${p.move === 'J' ? 'selected' : ''}>J</option><option ${p.move === 'L' ? 'selected' : ''}>L</option></select></td>
      <td><input type="number" min="1" max="100" value="${p.speed}"></td>
      <td><input type="number" min="0" step="0.5" value="${p.wait}"></td>
      <td><button data-a="goto" title="Move to point">GO</button> <button data-a="touchup" title="Overwrite with current position">TOUCH</button> <button data-a="delete" title="Delete">✕</button></td>`;
    const [sel, spd, wait] = tr.querySelectorAll('select, input');
    sel.onchange = () => cmd('edit', { index: i, move: sel.value });
    spd.onchange = () => cmd('edit', { index: i, speed: +spd.value });
    wait.onchange = () => cmd('edit', { index: i, wait: +wait.value });
    for (const b of tr.querySelectorAll('button')) b.onclick = () => cmd(b.dataset.a, { index: i });
    tr.onmouseenter = () => { ui.selPoint = i; }; tr.onmouseleave = () => { ui.selPoint = -1; };
    tb.appendChild(tr);
  });
  const sl = $('#sel-load'); sl.innerHTML = '<option value="">Load…</option>' + S.programs.map((n) => `<option>${n}</option>`).join('');
  updatePointMarkers();
}

// ------------------------------------------------------------------ 3D scene
let renderer, scene, camera, controls, armAct, armCmd, jogGizmo, trail, pointGroup;
function buildScene() {
  if (scene) return;
  const canvas = $('#three');
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  scene = new THREE.Scene(); scene.background = new THREE.Color(0x0d1013);
  scene.fog = new THREE.Fog(0x0d1013, 1.2, 3.2);
  camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20); camera.up.set(0, 0, 1);
  controls = new OrbitControls(camera, canvas); controls.enableDamping = true;
  controls.target.set(0.12, 0, 0.12); setView('iso');

  scene.add(new THREE.HemisphereLight(0xdde8ff, 0x202020, 1.1));
  const sun = new THREE.DirectionalLight(0xffffff, 2.0); sun.position.set(0.6, -0.4, 1.2); sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -0.5, right: 0.5, top: 0.5, bottom: -0.5 });
  scene.add(sun);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(4, 4), new THREE.MeshStandardMaterial({ color: 0x1a1f24, roughness: 0.95 }));
  floor.receiveShadow = true; floor.position.z = -0.0005; scene.add(floor);
  const grid = new THREE.GridHelper(1.2, 24, 0x3a4450, 0x262d35); grid.rotation.x = Math.PI / 2; scene.add(grid);
  // max reach ring
  const reach = G.shoulder_offset + G.upper_arm + G.forearm + G.tool;
  const ring = new THREE.Mesh(new THREE.RingGeometry(reach - 0.002, reach, 128), new THREE.MeshBasicMaterial({ color: 0x4a3510, side: THREE.DoubleSide }));
  ring.position.z = 0.0005; scene.add(ring);
  scene.add(axesAt(0.08, 0.004));

  armAct = buildArm(false); scene.add(armAct.root);
  armCmd = buildArm(true); scene.add(armCmd.root);
  jogGizmo = new THREE.Group(); scene.add(jogGizmo);
  pointGroup = new THREE.Group(); scene.add(pointGroup);
  const tg = new THREE.BufferGeometry(); tg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * 2000), 3)); tg.setDrawRange(0, 0);
  trail = { line: new THREE.Line(tg, new THREE.LineBasicMaterial({ color: 0xffb020, transparent: true, opacity: 0.8 })), n: 0, last: null };
  scene.add(trail.line);

  addEventListener('resize', resize); resize();
  requestAnimationFrame(frame);
}

function resize() {
  const el = $('#viewport'); renderer.setSize(el.clientWidth, el.clientHeight, false);
  camera.aspect = el.clientWidth / el.clientHeight; camera.updateProjectionMatrix();
}

function setView(v) {
  const t = controls.target, d = 0.75;
  const pos = { iso: [0.55, -0.55, 0.42], front: [d, 0, 0.18], side: [0.12, -d, 0.18], top: [0.12, -0.0001, d + 0.2] }[v];
  camera.position.set(...pos); t.set(0.12, 0, v === 'top' ? 0 : 0.12); controls.update();
}

// --- arm model built as a kinematic chain matching kinematics.py
function mat(color, ghost, extra = {}) {
  return ghost ? new THREE.MeshBasicMaterial({ color: 0xffb020, transparent: true, opacity: 0.18, depthWrite: false })
               : new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.05, ...extra });
}
function box(w, d, h, m, x = 0, y = 0, z = 0) {
  const o = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), m); o.position.set(x, y, z); o.castShadow = !m.transparent; return o;
}
function cyl(r, h, m, axis = 'z') {
  const o = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 32), m); o.castShadow = !m.transparent;
  if (axis === 'z') o.rotation.x = Math.PI / 2; if (axis === 'x') o.rotation.z = Math.PI / 2; return o;
}
function buildArm(ghost) {
  const white = mat(0xeae6dd, ghost), black = mat(0x1d1f22, ghost), accent = mat(0xffb020, ghost, { emissive: 0x3a2500 });
  const root = new THREE.Group();
  const baseBody = cyl(0.055, 0.03, white); baseBody.position.z = 0.015; root.add(baseBody);
  const j1 = new THREE.Group(); root.add(j1);                                         // pan (about Z)
  j1.add(box(0.05, 0.045, 0.06, black, 0.0, 0, 0.06));                                // pan servo
  const tower = box(0.03, 0.06, G.base_height - 0.06, white, G.shoulder_offset * 0.5, 0, (G.base_height + 0.06) / 2); j1.add(tower);
  const sh = new THREE.Group(); sh.position.set(G.shoulder_offset, 0, G.base_height); j1.add(sh);
  const shServo = box(0.045, 0.035, 0.032, black); sh.add(shServo);
  const j2 = new THREE.Group(); sh.add(j2);                                           // lift (about Y)
  j2.add(box(0.028, 0.05, G.upper_arm, white, 0, 0, G.upper_arm / 2));
  const el = new THREE.Group(); el.position.z = G.upper_arm; j2.add(el);
  el.add(box(0.045, 0.035, 0.032, black));
  const j3 = new THREE.Group(); el.add(j3);                                           // elbow
  j3.add(box(0.026, 0.04, G.forearm, white, 0, 0, G.forearm / 2));
  const wr = new THREE.Group(); wr.position.z = G.forearm; j3.add(wr);
  wr.add(box(0.04, 0.032, 0.03, black));
  const j4 = new THREE.Group(); wr.add(j4);                                           // wrist flex
  j4.add(box(0.03, 0.035, 0.035, white, 0, 0, 0.022));
  const j5 = new THREE.Group(); j5.position.z = 0.04; j4.add(j5);                     // wrist roll (about tool Z)
  j5.add(box(0.035, 0.045, 0.03, black, 0, 0, 0.0));
  const fixedJaw = box(0.008, 0.02, G.tool - 0.035, white, -0.016, 0, (G.tool - 0.035) / 2 + 0.012); j5.add(fixedJaw);
  const jawPivot = new THREE.Group(); jawPivot.position.set(0.012, 0, 0.012); j5.add(jawPivot);
  jawPivot.add(box(0.008, 0.018, G.tool - 0.04, accent, 0.004, 0, (G.tool - 0.04) / 2));
  const tcp = new THREE.Group(); tcp.position.z = G.tool - 0.04; j5.add(tcp);
  if (!ghost) tcp.add(axesAt(0.03, 0.0025));
  root.traverse((o) => { if (o.isMesh && ghost) o.renderOrder = 2; });
  return { root, joints: [j1, j2, j3, j4, j5], jaw: jawPivot, tcp, pivots: [j1, sh, el, wr, j5] };
}
function setArm(a, q) {
  a.joints[0].rotation.z = q[0] * D2R;
  a.joints[1].rotation.y = q[1] * D2R;
  a.joints[2].rotation.y = q[2] * D2R;
  a.joints[3].rotation.y = q[3] * D2R;
  a.joints[4].rotation.z = q[4] * D2R;
  a.jaw.rotation.y = -(q[5] / 100) * 0.9;   // open the moving jaw
}

// --- helpers for gizmos
function arrow(dir, color, len, emphasise) {
  const a = new THREE.ArrowHelper(dir.clone().normalize(), new THREE.Vector3(), len, color, len * 0.28, len * 0.16);
  for (const m of [a.line.material, a.cone.material]) { m.depthTest = false; m.transparent = true; }
  a.renderOrder = 6; a.line.renderOrder = 6; a.cone.renderOrder = 6;
  if (!emphasise) { a.line.material.transparent = true; a.line.material.opacity = 0.35; a.cone.material.transparent = true; a.cone.material.opacity = 0.35; }
  return a;
}
function axesAt(len, r) {
  const g = new THREE.Group();
  [[0xff5a5a, [0, 0, -Math.PI / 2]], [0x4ee07a, [0, 0, 0]], [0x4aa3ff, [Math.PI / 2, 0, 0]]].forEach(([c, rot]) => {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, 8), new THREE.MeshBasicMaterial({ color: c }));
    m.rotation.set(...rot); m.position.copy(new THREE.Vector3(0, len / 2, 0).applyEuler(new THREE.Euler(...rot))); g.add(m);
  });
  return g;
}
function label(text, color = '#ffb020') {
  const c = document.createElement('canvas'); c.width = 256; c.height = 64; const x = c.getContext('2d');
  x.font = 'bold 34px monospace'; x.fillStyle = color; x.textAlign = 'center'; x.textBaseline = 'middle'; x.fillText(text, 128, 32);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false, transparent: true }));
  s.scale.set(0.06, 0.015, 1); s.renderOrder = 10; return s;
}

const AXCOL = [0xff5a5a, 0x4ee07a, 0x4aa3ff, 0xd38cff, 0xffd23f];
let gizmoKey = '';
function updateJogGizmo() {
  const live = ui.live || [];
  const key = S.mode + '|' + S.locks.join(',') + '|' + live.map((v) => Math.sign(v)).join(',');
  const tcp = new THREE.Vector3(); armCmd.tcp.getWorldPosition(tcp);
  if (key !== gizmoKey) {
    gizmoKey = key; jogGizmo.clear();
    const active = (i) => !!live[i];
    if (S.mode === 'JOINT') {
      for (let i = 0; i < 5; i++) {
        const torus = new THREE.Mesh(new THREE.TorusGeometry(0.035, active(i) ? 0.003 : 0.0015, 8, 48),
          new THREE.MeshBasicMaterial({ color: S.locks.includes(i) ? 0x555555 : AXCOL[i], transparent: true, opacity: active(i) ? 1 : 0.35, depthTest: false }));
        torus.userData.joint = i; torus.renderOrder = 5; jogGizmo.add(torus);
      }
    } else {
      const names = S.labels;
      for (let i = 0; i < 3; i++) {
        const g = new THREE.Group(); g.userData.axis = i;
        const locked = S.locks.includes(i);
        const a = arrow(new THREE.Vector3(1, 0, 0), locked ? 0x555555 : AXCOL[i], 0.095, active(i));
        g.add(a); const l = label(locked ? '🔒' + names[i].split(' ')[0] : names[i].split(' ')[0], '#' + (locked ? 0x777777 : AXCOL[i]).toString(16).padStart(6, '0'));
        l.position.set(0.115, 0, 0); g.add(l); jogGizmo.add(g);
      }
    }
  }
  // place gizmo each frame
  if (S.mode === 'JOINT') {
    for (const t of jogGizmo.children) {
      const i = t.userData.joint, piv = armCmd.pivots[i];
      piv.getWorldPosition(t.position);
      const q = new THREE.Quaternion(); piv.getWorldQuaternion(q);
      t.quaternion.copy(q);
      if (i === 1 || i === 2 || i === 3) t.rotateX(Math.PI / 2);     // pitch joints: ring around local Y
    }
  } else {
    const tf = S.tool_frame;   // approach, up, side
    const pan = S.q[0] * D2R;
    const dirs = {
      WORLD: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
      TOOL: [tf[1], tf[2], tf[0]],
      CYL: [[Math.cos(pan), Math.sin(pan), 0], [-Math.sin(pan), Math.cos(pan), 0], [0, 0, 1]],
    }[S.mode];
    for (const g of jogGizmo.children) {
      const d = new THREE.Vector3(...dirs[g.userData.axis]).normalize();
      g.position.copy(tcp); g.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), d);
    }
  }
}

// --- trail of the actual TCP
function clearTrail() { if (trail) { trail.n = 0; trail.line.geometry.setDrawRange(0, 0); } }
function pushTrail(p) {
  if (trail.last && trail.last.distanceTo(p) < 0.0015) return;
  const arr = trail.line.geometry.attributes.position.array;
  if (trail.n >= 2000) { arr.copyWithin(0, 3); trail.n = 1999; }
  arr.set([p.x, p.y, p.z], trail.n * 3); trail.n++; trail.last = p.clone();
  trail.line.geometry.setDrawRange(0, trail.n); trail.line.geometry.attributes.position.needsUpdate = true;
}

// --- taught points: compute TCP by FK (same as kinematics.py)
function fk(q) {
  const t2 = q[1] * D2R, t23 = t2 + q[2] * D2R, t234 = t23 + q[3] * D2R;
  const r = G.shoulder_offset + G.upper_arm * Math.sin(t2) + G.forearm * Math.sin(t23) + G.tool * Math.sin(t234);
  const z = G.base_height + G.upper_arm * Math.cos(t2) + G.forearm * Math.cos(t23) + G.tool * Math.cos(t234);
  const p = q[0] * D2R;
  return { pos: new THREE.Vector3(r * Math.cos(p), r * Math.sin(p), z), dir: new THREE.Vector3(Math.sin(t234) * Math.cos(p), Math.sin(t234) * Math.sin(p), Math.cos(t234)) };
}
function updatePointMarkers() {
  if (!pointGroup) return;
  pointGroup.clear();
  const pts = S.program.points; const path = [];
  pts.forEach((p, i) => {
    const { pos, dir } = fk(p.q);
    const s = new THREE.Mesh(new THREE.SphereGeometry(0.006, 16, 12), new THREE.MeshBasicMaterial({ color: p.move === 'L' ? 0x4aa3ff : 0xffb020 }));
    s.position.copy(pos); s.userData.i = i; pointGroup.add(s);
    const ar = arrow(dir.clone(), 0x888888, 0.03, false);   // gripper approach direction at the point
    ar.position.copy(pos.clone().sub(dir.clone().multiplyScalar(0.03))); pointGroup.add(ar);
    const l = label(p.name); l.position.copy(pos).add(new THREE.Vector3(0, 0, 0.022)); pointGroup.add(l);
    path.push(pos);
  });
  if (path.length > 1) {
    const g = new THREE.BufferGeometry().setFromPoints(path);
    const line = new THREE.Line(g, new THREE.LineDashedMaterial({ color: 0x8899aa, dashSize: 0.008, gapSize: 0.006 }));
    line.computeLineDistances(); pointGroup.add(line);
  }
}

// --- render loop: ease the models toward the latest state for smooth motion
let qa = null, qc = null;
function frame() {
  requestAnimationFrame(frame);
  if (S) {
    const k = 0.35;
    qa = qa ? qa.map((v, i) => v + (S.q_act[i] - v) * k) : [...S.q_act];
    qc = qc ? qc.map((v, i) => v + (S.q[i] - v) * k) : [...S.q];
    setArm(armAct, qa); setArm(armCmd, qc);
    const diff = Math.max(...S.q.map((v, i) => Math.abs(v - S.q_act[i])));
    armCmd.root.visible = ui.ghost && (diff > 0.5 || S.hand_guide === false && S.busy);
    armAct.root.updateMatrixWorld(true); armCmd.root.updateMatrixWorld(true);
    const p = new THREE.Vector3(); armAct.tcp.getWorldPosition(p);
    if (ui.trail) pushTrail(p);
    updateJogGizmo();
    for (const m of pointGroup.children) if (m.isMesh && m.userData.i !== undefined) m.scale.setScalar(m.userData.i === ui.selPoint ? 1.8 : 1);
    if (ui.follow) controls.target.lerp(p, 0.08);
  }
  controls.update();
  renderer.render(scene, camera);
}

bindButtons();
connect();
setInterval(inputTick, 33);
window.__soarm = { get state() { return S; }, ui };
