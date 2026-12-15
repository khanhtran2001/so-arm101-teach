// In-browser simulator: a JavaScript port of kinematics.py + jog.py + server.py.
// It speaks the same messages as the Python server, so app.js can run with no backend
// (e.g. as a hosted demo). Use the Python server for the real arm.
const D2R = Math.PI / 180, R2D = 180 / Math.PI;
const MODES = ['JOINT', 'WORLD', 'TOOL', 'CYL'];
const LABELS = {
  JOINT: ['J1 Pan', 'J2 Lift', 'J3 Elbow', 'J4 Wrist', 'J5 Roll', 'Grip'],
  WORLD: ['X', 'Y', 'Z', 'Pitch', 'Roll', 'Grip'],
  TOOL: ['Tx (up)', 'Ty (side)', 'Tz (approach)', 'Pitch', 'Roll', 'Grip'],
  CYL: ['Radius', 'Theta', 'Z', 'Pitch', 'Roll', 'Grip'],
};
const OVERRIDES = [1, 2, 5, 10, 25, 50, 75, 100];
const STEPS = { CONT: null, FINE: [0.0005, 0.5, 2], MED: [0.002, 2, 5], COARSE: [0.01, 10, 20] };
const G = {
  base_height: 0.119, shoulder_offset: 0.03, upper_arm: 0.116, forearm: 0.135, tool: 0.11, floor_z: 0.005,
  limits: [[-110, 110], [-100, 100], [-20, 165], [-105, 105], [-160, 160], [0, 100]],
};
const L = { joint: 90, linear: 0.15, angular: 90, grip: 150, accel: 0.25 };
class IKError extends Error {}

// ---------------------------------------------------------------- kinematics
function planar(q) {
  const t2 = q[1] * D2R, t23 = t2 + q[2] * D2R, t234 = t23 + q[3] * D2R;
  const s = [G.shoulder_offset, G.base_height];
  const e = [s[0] + G.upper_arm * Math.sin(t2), s[1] + G.upper_arm * Math.cos(t2)];
  const w = [e[0] + G.forearm * Math.sin(t23), e[1] + G.forearm * Math.cos(t23)];
  const t = [w[0] + G.tool * Math.sin(t234), w[1] + G.tool * Math.cos(t234)];
  return { pts: [s, e, w, t], phi: t234 };
}
function fk(q) {
  const { pts, phi } = planar(q), [r, z] = pts[3], p = q[0] * D2R;
  return [r * Math.cos(p), r * Math.sin(p), z, 90 - phi * R2D, q[4]];
}
function toolFrame(q) {
  const { phi } = planar(q), p = q[0] * D2R, c = Math.cos(p), s = Math.sin(p), sp = Math.sin(phi), cp = Math.cos(phi);
  const a = [sp * c, sp * s, cp], u = [-cp * c, -cp * s, sp];
  const side = [u[1] * a[2] - u[2] * a[1], u[2] * a[0] - u[0] * a[2], u[0] * a[1] - u[1] * a[0]];
  return [a, u, side];
}
const wrap180 = (a) => ((a + 180) % 360 + 360) % 360 - 180;
const minHeight = (q) => Math.min(...planar(q).pts.slice(1).map((p) => p[1]));
function belowFloor(qn, qo) {
  const h = minHeight(qn);
  if (h >= G.floor_z) return false;
  return !qo || h < minHeight(qo) - 1e-9;
}
const violations = (q) => q.slice(0, 5).map((v, i) => i).filter((i) => q[i] < G.limits[i][0] - 1e-6 || q[i] > G.limits[i][1] + 1e-6);
function ik(p, qref, check = true) {
  let pan;
  if (Math.hypot(p[0], p[1]) < 1e-6) { if (!qref) throw new IKError('target on base axis'); pan = qref[0] * D2R; }
  else pan = Math.atan2(p[1], p[0]);
  if (qref) {
    const alt = pan > 0 ? pan - Math.PI : pan + Math.PI;
    if (Math.abs(alt * R2D - qref[0]) < Math.abs(pan * R2D - qref[0])) pan = alt;
  }
  const r = p[0] * Math.cos(pan) + p[1] * Math.sin(pan), phi = (90 - p[3]) * D2R;
  const wr = r - G.shoulder_offset - G.tool * Math.sin(phi), wz = p[2] - G.base_height - G.tool * Math.cos(phi);
  const L2 = G.upper_arm, L3 = G.forearm;
  let c3 = (wr * wr + wz * wz - L2 * L2 - L3 * L3) / (2 * L2 * L3);
  if (c3 > 1 + 1e-9 || c3 < -1 - 1e-9) throw new IKError('target out of reach');
  c3 = Math.max(-1, Math.min(1, c3));
  const t3 = Math.acos(c3), t2 = Math.atan2(wr, wz) - Math.atan2(L3 * Math.sin(t3), L2 + L3 * Math.cos(t3));
  const q = [pan * R2D, t2 * R2D, t3 * R2D, wrap180((phi - t2 - t3) * R2D), p[4]];
  if (check) { const b = violations(q); if (b.length) throw new IKError('joint limit: ' + b.map((i) => 'J' + (i + 1)).join(', ')); }
  return q;
}
const clamp = (q) => q.map((v, i) => Math.min(Math.max(v, G.limits[i][0]), G.limits[i][1]));
const smooth = (s) => { s = Math.max(0, Math.min(1, s)); return s * s * s * (s * (s * 6 - 15) + 10); };
const lerp = (a, b, s) => a.map((x, i) => x + (b[i] - x) * s);

// ---------------------------------------------------------------- jog controller
class Jog {
  constructor() {
    this.q = [0, -10, 110, 60, 0, 50]; this.home = [...this.q]; this.mode = 'JOINT'; this.override = 25; this.step = 'CONT';
    this.locks = Object.fromEntries(MODES.map((m) => [m, new Set()])); this.alarm = ''; this.motion = null; this.vel = [0, 0, 0, 0, 0, 0];
  }
  get busy() { return !!this.motion; }
  setMode(m) { this.mode = m; this.vel.fill(0); }
  update(axes, dt) {
    if (this.motion) return this.updateMotion(dt);
    if (this.step !== 'CONT') axes = [0, 0, 0, 0, 0, 0];
    const ovr = this.override / 100, lk = this.locks[this.mode], dv = dt / L.accel;
    for (let i = 0; i < 6; i++) {
      const t = lk.has(i) ? 0 : Math.max(-1, Math.min(1, axes[i])) * ovr;
      this.vel[i] += Math.max(-dv, Math.min(dv, t - this.vel[i]));
      if (Math.abs(this.vel[i]) < 1e-4 && t === 0) this.vel[i] = 0;
    }
    if (this.vel.some(Boolean)) {
      const ok = this.apply(this.vel.map((v, i) => v * this.speedFor(i) * dt));
      ok.forEach((g, i) => { if (!g) this.vel[i] = 0; });
    }
  }
  speedFor(i) {
    if (i === 5) return L.grip;
    if (this.mode === 'JOINT') return L.joint;
    if (i >= 3 || (this.mode === 'CYL' && i === 1)) return L.angular;
    return L.linear;
  }
  stepJog(axis, dir) {
    if (this.motion) return;
    if (this.locks[this.mode].has(axis)) { this.alarm = LABELS[this.mode][axis] + ' is locked'; return; }
    const [lin, ang, grip] = STEPS[this.step] || STEPS.FINE, d = [0, 0, 0, 0, 0, 0];
    d[axis] = (axis === 5 ? grip : (this.mode === 'JOINT' || axis >= 3 || (this.mode === 'CYL' && axis === 1)) ? ang : lin) * dir;
    this.apply(d);
  }
  apply(d) {
    const ok = [true, true, true, true, true, true];
    if (d[5]) {
      const g = this.q[5] + d[5];
      if (g < 0 || g > 100) { ok[5] = false; this.alarm = 'Gripper at limit'; }
      this.q[5] = Math.min(100, Math.max(0, g));
    }
    const arm = d.slice(0, 5);
    if (!arm.some(Boolean)) return ok;
    if (this.mode === 'JOINT') {
      for (let i = 0; i < 5; i++) {
        if (!arm[i]) continue;
        const [lo, hi] = G.limits[i], v = this.q[i] + arm[i];
        if (v < lo || v > hi) { ok[i] = false; this.alarm = `J${i + 1} at joint limit`; }
        const qn = [...this.q]; qn[i] = Math.min(Math.max(v, lo), hi);
        if (belowFloor(qn, this.q)) { ok[i] = false; this.alarm = 'Table limit - arm would hit the floor'; continue; }
        this.q[i] = qn[i];
      }
      return ok;
    }
    let msg;
    try { this.cartesian(arm); this.alarm = ''; return ok; } catch (e) { msg = e.message; }
    for (let i = 0; i < 5; i++) {
      if (!arm[i]) continue;
      const one = [0, 0, 0, 0, 0]; one[i] = arm[i];
      try { this.cartesian(one); } catch (e) { ok[i] = false; msg = e.message; }
    }
    this.alarm = msg; return ok;
  }
  cartesian(d) {
    const p = fk(this.q);
    if (this.mode === 'WORLD') { p[0] += d[0]; p[1] += d[1]; p[2] += d[2]; }
    else if (this.mode === 'TOOL') {
      const [a, u, s] = toolFrame(this.q);
      [u, s, a].forEach((ax, k) => { for (let j = 0; j < 3; j++) p[j] += d[k] * ax[j]; });
    } else {
      let th = this.q[0] * D2R; let r = p[0] * Math.cos(th) + p[1] * Math.sin(th);
      r += d[0]; th += d[1] * D2R; p[0] = r * Math.cos(th); p[1] = r * Math.sin(th); p[2] += d[2];
    }
    p[3] += d[3]; p[4] += d[4];
    const qn = ik(p, this.q);
    if (this.mode === 'CYL' && d[1]) { qn[0] = this.q[0] + d[1]; if (violations(qn).length) throw new IKError('J1 at joint limit'); }
    if (Math.max(...qn.map((v, i) => Math.abs(v - this.q[i]))) > 15) throw new IKError('near singularity - use JOINT mode');
    if (belowFloor(qn, this.q)) throw new IKError('Table limit - arm would hit the floor');
    for (let i = 0; i < 5; i++) this.q[i] = qn[i];
  }
  moveJ(target, spd) {
    const q1 = clamp([...target, ...this.q.slice(target.length)]);
    const dist = Math.max(...q1.map((v, i) => Math.abs(v - this.q[i])));
    const dur = Math.max(0.2, 1.875 * dist / Math.max(L.joint * (spd || this.override) / 100, 1e-3));
    for (let k = 1; k <= 40; k++) if (belowFloor(lerp(this.q, q1, k / 40))) throw new IKError('joint move would hit the floor - add a higher via point');
    this.motion = { kind: 'J', q0: [...this.q], q1, dur, t: 0 }; this.vel.fill(0);
  }
  moveL(target, spd) {
    const q1 = clamp([...target, ...this.q.slice(target.length)]);
    const p0 = fk(this.q), p1 = fk(q1), s = (spd || this.override) / 100;
    const dist = Math.hypot(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
    const rot = Math.max(Math.abs(p1[3] - p0[3]), Math.abs(p1[4] - p0[4]));
    const dur = Math.max(0.2, 1.875 * Math.max(dist / Math.max(L.linear * s, 1e-4), rot / Math.max(L.angular * s, 1e-3)));
    let qr = [...this.q]; const n = Math.max(10, Math.floor(dur * 50));
    for (let k = 1; k <= n; k++) {
      const q = ik(lerp(p0, p1, k / n), qr);
      if (Math.max(...q.map((v, i) => Math.abs(v - qr[i]))) > 20) throw new IKError('linear path crosses a singularity - use MOVE J');
      if (belowFloor(q)) throw new IKError('linear path goes below the floor');
      qr = [...q, qr[5]];
    }
    this.motion = { kind: 'L', q0: [...this.q], q1, dur, t: 0, p0, p1 }; this.vel.fill(0);
  }
  stop() { this.motion = null; this.vel.fill(0); }
  updateMotion(dt) {
    const m = this.motion; m.t += dt; const s = smooth(m.t / m.dur), grip = m.q0[5] + (m.q1[5] - m.q0[5]) * s;
    if (m.kind === 'J') this.q = lerp(m.q0, m.q1, s);
    else {
      try { const q = ik(lerp(m.p0, m.p1, s), this.q); for (let i = 0; i < 5; i++) this.q[i] = q[i]; }
      catch (e) { this.alarm = e.message; this.motion = null; return; }
    }
    this.q[5] = grip;
    if (m.t >= m.dur) { this.q = [...m.q1]; this.motion = null; }
  }
}

// ---------------------------------------------------------------- simulated robot + "server"
export class LocalRobot {
  constructor(onMessage) {
    this.emit = onMessage; this.jog = new Jog(); this.qAct = [...this.jog.q]; this.axes = [0, 0, 0, 0, 0, 0];
    this.lastInput = 0; this.estop = false; this.hand = false; this.running = false; this.runIndex = -1; this.waitUntil = 0;
    this.message = 'Browser simulator - run `soarm101 serve --port ...` to drive the real arm';
    this.input = '-'; this.program = { name: 'main', points: [] }; this.store = {};
    try { this.store = JSON.parse(localStorage.getItem('soarm101-programs') || '{}'); } catch { /* no storage */ }
    this.readyState = 1;
    setTimeout(() => this.emit({ type: 'hello', geometry: G, modes: MODES, overrides: OVERRIDES, steps: Object.keys(STEPS) }), 0);
    let prev = performance.now();
    setInterval(() => { const now = performance.now(); this.tick(Math.min((now - prev) / 1000, 0.1)); prev = now; }, 20);
    setInterval(() => this.emit(this.state()), 33);
  }
  tick(dt) {
    // motors follow the command with lag + speed limit, like SimBackend
    if (!this.hand) {
      const a = 1 - Math.exp(-dt / 0.06);
      this.qAct = this.qAct.map((x, i) => x + Math.max(-240 * dt, Math.min(240 * dt, (this.jog.q[i] - x) * a)));
    } else { this.jog.q = [...this.qAct]; return; }
    if (this.estop) return;
    const fresh = performance.now() - this.lastInput < 300;
    if (this.running && !this.jog.busy) this.advance();
    this.jog.update(fresh && !this.running ? this.axes : [0, 0, 0, 0, 0, 0], dt);
  }
  advance() {
    if (performance.now() < this.waitUntil) return;
    const pts = this.program.points;
    if (++this.runIndex >= pts.length) { this.running = false; this.runIndex = -1; this.message = 'Program finished'; return; }
    this.goto(pts[this.runIndex]);
  }
  goto(p, kind) {
    this.jog.alarm = '';
    try {
      (kind || p.move) === 'L' ? this.jog.moveL(p.q, p.speed) : this.jog.moveJ(p.q, p.speed);
      this.message = `MOVE ${kind || p.move} ${p.name} ${p.speed}%`;
      this.waitUntil = p.wait ? performance.now() + (this.jog.motion.dur + p.wait) * 1000 : 0;
    } catch (e) { this.jog.alarm = `${p.name}: ${e.message}`; this.running = false; }
  }
  send(text) {
    const m = JSON.parse(text);
    try { this.handle(m); } catch (e) { if (e instanceof IKError) this.jog.alarm = e.message; else console.error(e); }
  }
  handle(m) {
    const j = this.jog, pts = this.program.points, i = m.index, valid = i != null && i >= 0 && i < pts.length;
    if (m.type === 'input') { this.axes = (m.axes || []).concat([0, 0, 0, 0, 0, 0]).slice(0, 6); this.input = m.source || '-'; this.lastInput = performance.now(); return; }
    switch (m.cmd) {
      case 'set_mode': j.setMode(m.mode); break;
      case 'cycle_mode': j.setMode(MODES[(MODES.indexOf(j.mode) + 1) % 4]); break;
      case 'override':
        if (m.value != null) j.override = OVERRIDES.reduce((b, o) => Math.abs(o - m.value) < Math.abs(b - m.value) ? o : b);
        else { const k = OVERRIDES.indexOf(j.override); j.override = OVERRIDES[Math.max(0, Math.min(7, k + m.dir))]; }
        break;
      case 'set_step': j.step = m.step in STEPS ? m.step : 'CONT'; break;
      case 'cycle_step': { const k = Object.keys(STEPS); j.step = k[(k.indexOf(j.step) + 1) % k.length]; break; }
      case 'step': if (!this.estop && !this.hand && !this.running) j.stepJog(m.axis, m.dir); break;
      case 'lock': { const s = j.locks[j.mode]; s.has(m.axis) ? s.delete(m.axis) : s.add(m.axis); break; }
      case 'estop': this.estop = true; this.running = false; j.stop(); j.alarm = 'E-STOP pressed - press RESET'; break;
      case 'reset': this.estop = false; j.alarm = ''; this.message = 'Reset'; j.q = [...this.qAct]; break;
      case 'home': if (!this.estop) { this.running = false; j.moveJ(j.home); this.message = 'Going HOME'; } break;
      case 'set_home': j.home = [...j.q]; this.message = 'Home position set'; break;
      case 'record': {
        const n = 1 + Math.max(0, ...pts.map((p) => parseInt(p.name.slice(2))));
        pts.push({ name: `P[${n}]`, q: j.q.map((v) => +v.toFixed(3)), move: m.move || 'J', speed: m.speed || 50, wait: 0 });
        this.message = `Recorded P[${n}]`; break;
      }
      case 'touchup': if (valid) { pts[i].q = j.q.map((v) => +v.toFixed(3)); this.message = `Touched up ${pts[i].name}`; } break;
      case 'delete': if (valid) this.message = `Deleted ${pts.splice(i, 1)[0].name}`; break;
      case 'edit':
        if (valid) {
          if (m.move === 'J' || m.move === 'L') pts[i].move = m.move;
          if (m.speed != null) pts[i].speed = Math.max(1, Math.min(100, m.speed | 0));
          if (m.wait != null) pts[i].wait = Math.max(0, +m.wait || 0);
        }
        break;
      case 'goto': if (valid && !this.estop && !this.hand) { this.running = false; this.goto(pts[i], m.move); } break;
      case 'run': if (pts.length && !this.estop && !this.hand) { this.running = true; this.runIndex = -1; j.stop(); } break;
      case 'stop': this.running = false; j.stop(); this.message = 'Stopped'; break;
      case 'clear': pts.length = 0; break;
      case 'hand_guide':
        this.hand = !!m.on; this.running = false; j.stop();
        this.message = this.hand ? 'Hand-guide ON (simulated: the arm stays where it is)' : 'Hand-guide OFF'; break;
      case 'save': {
        const name = String(m.name || 'main').replace(/[^\w-]/g, '').slice(0, 40) || 'main';
        this.program.name = name; this.store[name] = JSON.parse(JSON.stringify(this.program));
        try { localStorage.setItem('soarm101-programs', JSON.stringify(this.store)); } catch { /* no storage */ }
        this.message = `Saved ${name} in this browser`; break;
      }
      case 'load': if (this.store[m.name]) { this.program = JSON.parse(JSON.stringify(this.store[m.name])); this.message = `Loaded ${m.name}`; } break;
    }
  }
  state() {
    const j = this.jog;
    return {
      type: 'state', q: j.q, q_act: this.qAct, pose: fk(j.q), pose_act: fk(this.qAct), tool_frame: toolFrame(j.q),
      mode: j.mode, labels: LABELS[j.mode], override: j.override, step: j.step, locks: [...j.locks[j.mode]].sort(),
      alarm: j.alarm, message: this.message, estop: this.estop, hand_guide: this.hand, busy: j.busy, running: this.running,
      run_index: this.runIndex, backend: 'SIM', input: this.input, program: this.program, programs: Object.keys(this.store).sort(),
    };
  }
}
