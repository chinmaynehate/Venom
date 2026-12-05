// gait.js -- the Gait generation page: timing and stability, turning, joint angles, Fourier prototype.
// Everything is drawn from constants.js (generated from the robot code) and ik.js (the shared kinematics).
import { C } from "./constants.js";
import { getInverse, legToTrunk } from "./ik.js";
import { jointLimits } from "./widgets.js";
import { $, $$, css, fit, onRedraw, fmt, bindRange, setText, initChrome } from "./ui.js";

const LEGS = ["A", "B", "C", "D"];
const COL = { A: "#ff6a22", B: "#f5b642", C: "#c9c5bc", D: "#6fb1ff" };
const Z_DEF = C.creep.DEFAULT_Z;                 // -17, the same for the trot
const SERVO_MAX = C.model.servoMaxDegPerSec;     // 354 deg/s
const SHIFT_DUR = 0.3;                           // body shift duration: assumed, the code issues it as one write
const BAD = "#ff5c5c";

/* ------------------------------------------------------------------ gait timelines (ports of Creep / Trot) */

/** Records timed foot commands per leg as keyframes {t, y, z} (leg frame, cm). A command takes `d` seconds to reach its target. */
function recorder() {
  const pos = {}, keys = {};
  let active = false;
  return {
    init(y) { for (const n of LEGS) pos[n] = { y: y[n], z: Z_DEF }; },
    start() { active = true; for (const n of LEGS) keys[n] = [{ t: 0, ...pos[n] }]; },
    cmd(t, n, y, z, d) {
      if (active) {
        const k = keys[n], last = k[k.length - 1];
        if (last.t < t - 1e-9) k.push({ t, y: last.y, z: last.z });
        k.push({ t: t + d, y, z });
      }
      pos[n] = { y, z };
    },
    finish(T) { for (const n of LEGS) { const k = keys[n], l = k[k.length - 1]; if (l.t < T) k.push({ t: T, y: l.y, z: l.z }); } },
    keys,
  };
}

// gaits/creep.py creep: swing A, shift, swing C, swing D, shift, swing B. Leg.step = lift, swing, drop (STEP_UP_DELAY each).
// `sc` scales each leg's stride and shift about the stance middle: all 1 is Creep, per-side values are creep_turn.
function creepCycle(rec, st, sc = { A: 1, B: 1, C: 1, D: 1 }) {
  const c = C.creep, d = C.legDefaults.STEP_UP_DELAY, zUp = C.legDefaults.Z_STEP_UP_HEIGHT, shift = c.totalShiftSize;
  const hi = (n) => { const hi = c.Y_MEAN + sc[n] * (c.Y_MAX - c.Y_MEAN), lo = c.Y_MEAN - sc[n] * (c.Y_MEAN - c.Y_MIN); return n === "A" || n === "D" ? hi : -lo; };
  let t = 0;
  const swing = (n) => {
    const a = st[n], b = hi(n);
    rec.cmd(t, n, a, zUp, d); t += d;
    rec.cmd(t, n, b, zUp, d); t += d;
    rec.cmd(t, n, b, Z_DEF, d); t += d;
    st[n] = b;
  };
  const pause = () => { t += 0.1; };
  const shiftAll = () => { for (const n of LEGS) { st[n] -= shift * sc[n]; rec.cmd(t, n, st[n], Z_DEF, SHIFT_DUR); } t += SHIFT_DUR; };
  swing("A"); pause(); shiftAll(); pause(); swing("C"); pause(); swing("D"); pause(); shiftAll(); pause(); swing("B"); pause();
  return t;
}

// Quadruped.Trot: B+D swing while A+C push back, then A+C swing while B+D push back (trotHalf).
function trotCycle(rec) {
  const c = C.trot, dl = c.trotDelay, zUp = c.Z_STEP_UP_HEIGHT;
  let t = 0;
  const half = (swing, push) => {
    for (const [n, a] of swing) rec.cmd(t, n, a, zUp, dl);
    t += dl;
    for (const [n, , b] of swing) rec.cmd(t, n, b, zUp, dl);
    for (const [n, y] of push) rec.cmd(t, n, y, Z_DEF, dl);
    t += dl;
    for (const [n, , b] of swing) rec.cmd(t, n, b, Z_DEF, dl);
    t += dl;
  };
  half([["B", c.Y_MIN, c.Y_MAX], ["D", -c.Y_MAX, -c.Y_MIN]], [["A", c.Y_MIN], ["C", -c.Y_MAX]]);
  half([["A", c.Y_MIN, c.Y_MAX], ["C", -c.Y_MAX, -c.Y_MIN]], [["B", c.Y_MIN], ["D", -c.Y_MAX]]);
  return t;
}

function at(keys, n, t) {
  const k = keys[n];
  if (t <= k[0].t) return k[0];
  for (let i = 1; i < k.length; i++) {
    if (t <= k[i].t) { const a = k[i - 1], b = k[i], u = (t - a.t) / (b.t - a.t || 1); return { y: a.y + (b.y - a.y) * u, z: a.z + (b.z - a.z) * u }; }
  }
  return k[k.length - 1];
}

function convexHull(P) {
  const p = [...P].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], up = [];
  for (const q of p) { while (lo.length > 1 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
  for (const q of [...p].reverse()) { while (up.length > 1 && cr(up[up.length - 2], up[up.length - 1], q) <= 0) up.pop(); up.push(q); }
  return lo.slice(0, -1).concat(up.slice(0, -1));
}

/** Signed distance (cm) from the body centre (the centre of mass) to the support polygon: positive inside; for two feet, minus the distance to their line. */
function margin(P) {
  if (P.length < 2) return -9;
  if (P.length === 2) {
    const [a, b] = P, dx = b[0] - a[0], dy = b[1] - a[1], u = Math.max(0, Math.min(1, -(a[0] * dx + a[1] * dy) / (dx * dx + dy * dy)));
    return -Math.hypot(a[0] + u * dx, a[1] + u * dy);
  }
  const h = convexHull(P);
  let m = Infinity;
  for (let i = 0; i < h.length; i++) {
    const a = h[i], b = h[(i + 1) % h.length];
    m = Math.min(m, ((b[0] - a[0]) * (0 - a[1]) - (b[1] - a[1]) * (0 - a[0])) / Math.hypot(b[0] - a[0], b[1] - a[1]));
  }
  return m;
}

// gaits/quarter_push.py spot_rotate / quarter_push_cycle: each leg in `order` steps to the front of its range (lift, swing, drop),
// then all four feet push back a quarter stride. Left legs (A, B) and right legs (C, D) push in opposite y senses.
const SPOT_SIDE = { A: -1, B: -1, C: 1, D: 1 };
function spotSetup(dir) {
  const c = C.creep, y0 = { A: c.Y_MIN, B: -c.Y_MIN, C: -c.Y_MEAN, D: c.Y_MEAN };       // entered from the creep stance
  const sign = {}, th = {};
  for (const n of LEGS) { sign[n] = SPOT_SIDE[n] * dir; th[n] = sign[n] * y0[n]; }        // theta: offset along the turn
  const ring = dir > 0 ? ["A", "B", "C", "D"] : ["D", "C", "B", "A"];
  const k = ring.indexOf(ring.reduce((a, n) => (th[n] < th[a] ? n : a)));                  // start with the leg furthest behind
  return { sign, th, order: ring.slice(k).concat(ring.slice(0, k)), y: Object.fromEntries(LEGS.map((n) => [n, y0[n]])) };
}
function spotCycle(rec, S) {
  const sr = C.spotRotate, q = (sr.Y_MAX - sr.Y_MIN) / 4, d = C.legDefaults.STEP_UP_DELAY, zUp = C.legDefaults.Z_STEP_UP_HEIGHT;
  let t = 0;
  for (const n of S.order) {
    const a = S.sign[n] * S.th[n], b = S.sign[n] * sr.Y_MAX;
    rec.cmd(t, n, a, zUp, d); t += d;
    rec.cmd(t, n, b, zUp, d); t += d;
    rec.cmd(t, n, b, Z_DEF, d); t += d;
    S.th[n] = sr.Y_MAX; t += 0.1;
    for (const m of LEGS) { S.th[m] -= q; rec.cmd(t, m, S.sign[m] * S.th[m], Z_DEF, SHIFT_DUR); }
    t += SHIFT_DUR + 0.1;
  }
  return t;
}

/** Rigid motion of the planted feet between two states (body frame): p1 = R(dth) p0 + t. The body moves the other way. */
function rigid(a, b) {
  const L = LEGS.filter((n) => !a.f[n].up && !b.f[n].up);
  if (L.length < 2) return null;
  const A = L.map((n) => [a.f[n].x, a.f[n].y]), B = L.map((n) => [b.f[n].x, b.f[n].y]);
  const m = (P) => [P.reduce((s, p) => s + p[0], 0) / P.length, P.reduce((s, p) => s + p[1], 0) / P.length];
  const ca = m(A), cb = m(B); let s = 0, c = 0;
  for (let i = 0; i < L.length; i++) { const u = [A[i][0] - ca[0], A[i][1] - ca[1]], v = [B[i][0] - cb[0], B[i][1] - cb[1]]; s += u[0] * v[1] - u[1] * v[0]; c += u[0] * v[0] + u[1] * v[1]; }
  const dth = Math.atan2(s, c), co = Math.cos(dth), si = Math.sin(dth);
  return { dth, t: [cb[0] - (co * ca[0] - si * ca[1]), cb[1] - (si * ca[0] + co * ca[1])] };
}
/** Body pose [x, y, heading] after the planted feet moved by r. */
function advancePose(P, r) {
  const co = Math.cos(r.dth), si = Math.sin(r.dth), u = [co * r.t[0] + si * r.t[1], -si * r.t[0] + co * r.t[1]], cp = Math.cos(P[2]), sp = Math.sin(P[2]);
  return [P[0] - (cp * u[0] - sp * u[1]), P[1] - (sp * u[0] + cp * u[1]), P[2] - r.dth];
}

const N_S = 400;
function build(gait, sc) {
  const rec = recorder();
  let T, x, order = null;
  if (gait === "creep") {
    const c = C.creep, st = { A: c.Y_MIN, B: -c.Y_MIN, C: -c.Y_MEAN, D: c.Y_MEAN };
    rec.init(st); creepCycle(rec, st, sc); creepCycle(rec, st, sc); rec.start(); T = creepCycle(rec, st, sc); x = c.DEFAULT_X;
  } else if (gait === "spot") {
    const S = spotSetup(sc); rec.init(S.y); spotCycle(rec, S); spotCycle(rec, S); rec.start(); T = spotCycle(rec, S); x = C.creep.DEFAULT_X; order = S.order;
  } else {
    const c = C.trot;
    rec.init({ A: c.Y_MIN, B: c.Y_MIN, C: -c.Y_MAX, D: -c.Y_MAX }); trotCycle(rec); rec.start(); T = trotCycle(rec); x = c.DEFAULT_X;
  }
  rec.finish(T);
  const tl = { gait, T, x, keys: rec.keys, S: [], adv: 0, duty: {}, minFeet: 4, minMargin: Infinity, order, pose: [0, 0, 0] };
  let odo = 0, prev = null;
  const planted = { A: 0, B: 0, C: 0, D: 0 };
  for (let i = 0; i <= N_S; i++) {
    const s = state(tl, (T * i) / N_S);
    if (prev) {
      let sum = 0, k = 0;
      for (const n of LEGS) if (!s.f[n].up && !prev.f[n].up) { sum += s.f[n].x - prev.f[n].x; k++; }
      if (k) odo -= sum / k;
    }
    s.odo = odo;
    if (prev) { const r = rigid(prev, s); if (r) tl.pose = advancePose(tl.pose, r); }
    s.pose = tl.pose;
    if (i < N_S) {
      for (const n of LEGS) if (!s.f[n].up) planted[n]++;
      tl.minFeet = Math.min(tl.minFeet, s.np);
      if (s.np >= 3) tl.minMargin = Math.min(tl.minMargin, s.m);
    }
    tl.S.push(s); prev = s;
  }
  tl.adv = odo; tl.psi = tl.pose[2];
  for (const n of LEGS) tl.duty[n] = planted[n] / N_S;
  return tl;
}

function state(tl, t) {
  const f = {}, P = [];
  for (const n of LEGS) {
    const p = at(tl.keys, n, t), q = legToTrunk(n, tl.x, p.y, p.z);
    f[n] = { x: q[0], y: q[1], yl: p.y, z: p.z, up: p.z > Z_DEF + 0.5 };
    if (!f[n].up) P.push([q[0], q[1]]);
  }
  return { t, f, np: P.length, m: margin(P), P };
}

function odoAt(tl, t) {
  const i = Math.min(N_S - 1, Math.floor((t / tl.T) * N_S)), u = (t / tl.T) * N_S - i;
  return tl.S[i].odo + (tl.S[i + 1].odo - tl.S[i].odo) * u;
}

/* ------------------------------------------------------------------ drawing helpers */

function plot(canvas, o) {
  const { w, h, ctx } = fit(canvas); ctx.clearRect(0, 0, w, h);
  const m = { l: 46, r: 24, t: 24, b: 22 };
  const X = (x) => m.l + ((x - o.xr[0]) / (o.xr[1] - o.xr[0])) * (w - m.l - m.r);
  const Y = (y) => h - m.b - ((y - o.yr[0]) / (o.yr[1] - o.yr[0])) * (h - m.t - m.b);
  ctx.font = "11px system-ui, sans-serif"; ctx.lineWidth = 1;
  const muted = css("--muted"), grid = css("--grid");
  ctx.fillStyle = muted; ctx.strokeStyle = grid; ctx.textAlign = "left";
  let lx = m.l; ctx.fillText(o.title, lx, 12); lx += ctx.measureText(o.title).width + 14;
  for (const s of o.series) if (s.label) { ctx.fillStyle = s.color; ctx.fillText(s.label, lx, 12); lx += ctx.measureText(s.label).width + 12; }
  ctx.fillStyle = muted;
  for (let k = 0; k <= 4; k++) { const v = o.yr[0] + ((o.yr[1] - o.yr[0]) * k) / 4, y = Y(v); ctx.beginPath(); ctx.moveTo(m.l, y); ctx.lineTo(w - m.r, y); ctx.stroke(); ctx.textAlign = "right"; ctx.fillText((o.yfmt || ((q) => fmt(q, Math.abs(o.yr[1] - o.yr[0]) < 8 ? 1 : 0)))(v), m.l - 6, y + 4); }
  ctx.textAlign = "center";
  for (let k = 0; k <= 4; k++) { const v = o.xr[0] + ((o.xr[1] - o.xr[0]) * k) / 4; ctx.fillText((o.xfmt || ((q) => fmt(q, 1)))(v), X(v), h - 6); }
  for (const hl of o.hl || []) {
    if (hl.v < o.yr[0] || hl.v > o.yr[1]) continue;
    ctx.save(); ctx.strokeStyle = hl.color; ctx.setLineDash(hl.dash === false ? [] : [4, 3]); ctx.beginPath(); ctx.moveTo(m.l, Y(hl.v)); ctx.lineTo(w - m.r, Y(hl.v)); ctx.stroke(); ctx.restore();
  }
  ctx.save(); ctx.beginPath(); ctx.rect(m.l, m.t - 4, w - m.l - m.r, h - m.t - m.b + 8); ctx.clip();
  for (const s of o.series) {
    ctx.strokeStyle = s.color; ctx.lineWidth = s.w || 2; ctx.setLineDash(s.dash || []); ctx.beginPath();
    let pen = false;
    for (const p of s.pts) { if (!p || !Number.isFinite(p[1])) { pen = false; continue; } pen ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1])); pen = true; }
    ctx.stroke();
  }
  ctx.restore();
  if (o.cur != null) { ctx.save(); ctx.strokeStyle = css("--fg"); ctx.setLineDash([2, 3]); ctx.beginPath(); ctx.moveTo(X(o.cur), m.t); ctx.lineTo(X(o.cur), h - m.b); ctx.stroke(); ctx.restore(); }
  return { X, Y, w, h, ctx };
}

const series = (fn, a, b, n) => Array.from({ length: n + 1 }, (_, i) => { const x = a + ((b - a) * i) / n; return [x, fn(x)]; });
function hook(canvas, fn) { onRedraw(canvas, fn); }
function paintRanges() { $$("input[type=range]").forEach((el) => { const lo = +el.min || 0, hi = +el.max || 100; el.style.setProperty("--p", `${hi > lo ? ((+el.value - lo) / (hi - lo)) * 100 : 0}%`); }); }

/* ------------------------------------------------------------------ whole-robot 3D view, one per section */

/** Close-up of leg A from the front and a little above, for the one-leg views. */
const LEG_CAM = { camPos: [56, 17, 2], target: [17.6, 16.9, -7], radius: 20 };

/** Starts `fn` the first time `section` comes within 500px of the screen. */
function lazyStart(section, fn) {
  const io = new IntersectionObserver((e) => { if (e[0].isIntersecting) { io.disconnect(); fn(); } }, { rootMargin: "500px" });
  io.observe(section);
}

/** The jointed CAD robot in `el`. Feet are set as leg-frame targets, run through getInverse and the servo mapping, and the joints slew at the servo's top speed. */
async function robotView(el, opts = {}) {
  const THREE = await import("three"), rig = await import("./rig.js"), ik = await import("./ik.js");
  const T = await rig.loadModel();
  const stage = rig.makeStage(el, { camPos: opts.camPos || [46, -60, 42], target: opts.target || [0, 0, -8], size: 600, radius: opts.radius || 40 });
  let gz = Z_DEF + C.model.hipRise_cm - C.model.footRadius_cm;
  stage.grid.position.z = gz;
  const robot = rig.buildRobot(T, LEGS); stage.scene.add(robot.root);
  const cmd = {}, cur = {}, body = { x: 0, y: 0, th: 0 }, v = new THREE.Vector3();
  const mk = (verts) => { const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(verts * 3), 3)); g.setDrawRange(0, 0); return g; };
  const polyGeo = mk(12), poly = new THREE.Mesh(polyGeo, new THREE.MeshBasicMaterial({ color: 0xff8a1f, transparent: true, opacity: 0.35, side: THREE.DoubleSide, depthWrite: false }));
  const edgeGeo = mk(6), edge = new THREE.LineLoop(edgeGeo, new THREE.LineBasicMaterial({ color: 0xff8a1f }));
  [poly, edge].forEach((o) => { o.frustumCulled = false; stage.scene.add(o); });
  const comBall = rig.dot(0xffffff, 0.9, true), comFoot = rig.dot(0xffffff, 0.45, true), comLine = rig.lineObj(2, 0xffffff, { dashed: true, opacity: 0.9 });
  const trail = rig.lineObj(400, 0x6fb1ff);
  [comBall, comFoot, comLine, trail].forEach((o) => stage.scene.add(o));
  const targetMark = rig.dot(0x6fb1ff, 0.7, true); targetMark.visible = false; stage.scene.add(targetMark);
  const MAXT = 4000, traces = [0xff8a1f, 0xf5b642, 0x6fb1ff].map((c) => { const g = mk(MAXT), l = new THREE.Line(g, new THREE.LineBasicMaterial({ color: c })); l.frustumCulled = false; stage.scene.add(l); return { g, n: 0 }; });

  const api = {
    stage, robot, body, THREE, rig, drive: null, slewScale: 1,
    /** Body height above the flat-stance position (cm) and pitch (rad, + = nose up). */
    lift(dz, pitch) { robot.root.position.z = dz; robot.root.rotation.y = -pitch; stage.invalidate(); },
    /** Add a point to ground trace i (0 body centre, 1 left lane, 2 right lane). */
    trace(i, x, y) {
      const t = traces[i], a = t.g.attributes.position;
      if (t.n >= MAXT) { a.array.copyWithin(0, 3); t.n = MAXT - 1; }
      a.setXYZ(t.n++, x, y, gz + 0.2); a.needsUpdate = true; t.g.setDrawRange(0, t.n);
    },
    clearTrace() { traces.forEach((t) => { t.n = 0; t.g.setDrawRange(0, 0); }); stage.invalidate(); },
    ground(z) { gz = z + C.model.hipRise_cm - C.model.footRadius_cm; stage.grid.position.z = gz; },
    /** feet: { A: [x, y, z], ... } leg-frame targets */
    feet(f) {
      LEGS.forEach((n, k) => {
        const r = ik.legCommands(k, ...f[n]);
        if (!r.ok) return;                                       // unreachable: not written, as Leg.setLegPos
        const ph = ik.physicalAngles(k, r.ik); cmd[n] = [ph.yaw, ph.femur, ph.knee];
        if (!cur[n]) { cur[n] = cmd[n].slice(); robot.setAngles(n, ...cur[n], true); }
      });
      stage.invalidate();
    },
    snap() { for (const n of LEGS) if (cmd[n]) { cur[n] = cmd[n].slice(); robot.setAngles(n, ...cur[n], true); } stage.invalidate(); },
    place(x, y, th = 0) {
      const dx = x - body.x, dy = y - body.y; body.x = x; body.y = y; body.th = th;
      robot.root.position.set(x, y, robot.root.position.z); robot.root.rotation.z = th;
      stage.camera.position.x += dx; stage.camera.position.y += dy; stage.controls.target.x += dx; stage.controls.target.y += dy;
      stage.grid.position.set(Math.round(x / 5) * 5, Math.round(y / 5) * 5, gz); stage.invalidate();
    },
    world(q) { const c = Math.cos(body.th), s = Math.sin(body.th); return [body.x + c * q[0] - s * q[1], body.y + s * q[0] + c * q[1]]; },
    /** P: planted feet in the body frame [[x, y], ...]. Draws the support polygon on the ground and the centre of mass above it. */
    support(P) {
      const W = P.map((q) => api.world(q)), z = gz + 0.1, pa = polyGeo.attributes.position, ea = edgeGeo.attributes.position;
      const H = W.length >= 3 ? convexHull(W) : W;
      let tri = 0;
      for (let i = 1; i + 1 < H.length; i++) { pa.setXYZ(tri++, H[0][0], H[0][1], z); pa.setXYZ(tri++, H[i][0], H[i][1], z); pa.setXYZ(tri++, H[i + 1][0], H[i + 1][1], z); }
      polyGeo.setDrawRange(0, tri); pa.needsUpdate = true;
      H.slice(0, 6).forEach((q, i) => ea.setXYZ(i, q[0], q[1], z)); ea.needsUpdate = true; edgeGeo.setDrawRange(0, Math.min(H.length, 6));
      const ok = W.length < 3 || margin(P) >= 0, tone = W.length < 3 ? 0xf5b642 : ok ? 0xff8a1f : 0xff3b3b;
      poly.material.color.setHex(tone); edge.material.color.setHex(tone);
      comFoot.position.set(body.x, body.y, z); comBall.position.set(body.x, body.y, 1.5);
      rig.setLine(comLine, [[body.x, body.y, 1.5], [body.x, body.y, z]]); stage.invalidate();
    },
    showSupport(on) { [poly, edge, comBall, comFoot, comLine].forEach((o) => { o.visible = on; }); stage.invalidate(); },
    highlight(n) {
      LEGS.forEach((m) => robot.legs[m].hip.traverse((o) => { if (o.material?.emissive) o.material.emissive.setHex(m === n ? 0x7a3a10 : 0x000000); }));
      stage.invalidate();
    },
    /** A foot path (body frame, [[x, y, z], ...]) drawn as a line, and a marker at `mark`. */
    path(pts, mark) {
      if (!pts) { trail.visible = false; targetMark.visible = false; return; }
      trail.visible = true; rig.setLine(trail, pts.map((q) => [q[0], q[1], q[2]]));
      if (mark) { targetMark.visible = true; targetMark.position.set(mark[0], mark[1], mark[2]); } else targetMark.visible = false;
      stage.invalidate();
    },
    /** Largest gap (cm) between a commanded foot target and where the jointed foot actually is. */
    lag(f) {
      let m = 0; robot.root.updateMatrixWorld(true);
      LEGS.forEach((n) => { robot.footWorld(n, v); const q = ik.legToTrunk(n, ...f[n]), w = api.world(q); m = Math.max(m, Math.hypot(v.x - w[0], v.y - w[1], v.z - q[2])); });
      return m;
    },
  };
  stage.animate = (dt) => {
    let moving = false;
    if (api.drive) { api.drive(dt); moving = true; }
    const step = SERVO_MAX * dt * api.slewScale;
    for (const n of LEGS) {
      if (!cmd[n]) continue;
      let m = false;
      for (let j = 0; j < 3; j++) { const d = cmd[n][j] - cur[n][j]; if (Math.abs(d) > 1e-6) { cur[n][j] += Math.max(-step, Math.min(step, d)); m = true; } }
      if (m) { robot.setAngles(n, ...cur[n], true); moving = true; }
    }
    return moving;
  };
  return api;
}

/** Whole-robot views fail soft: the 2D charts stay usable without WebGL. */
function startView(sectionId, stageId, onReady, opts) {
  lazyStart($(sectionId), () => robotView($(stageId), opts).then(onReady).catch((e) => {
    console.error("robot view", e);
    const m = $(stageId + " .msg"); if (m) m.textContent = "The 3D view could not start: " + e.message;
  }));
}

/* ------------------------------------------------------------------ 1. which feet are down */

function init1() {
  const tls = { creep: build("creep"), trot: build("trot") };
  let gait = "creep", t = 0, playing = !matchMedia("(prefers-reduced-motion: reduce)").matches, loops = 0, speed = 1, visible = true, last = 0, view = null, curOdo = 0;
  const top = $("#g1-top"), diag = $("#g1-diag"), mar = $("#g1-margin"), btn = $("#g1-play");
  const sT = bindRange($("#g1-t"), $("#g1-t-o"), 2, (v) => { t = v * tls[gait].T; playing = false; sync(); draw(); view?.snap(); });
  const sS = bindRange($("#g1-speed"), $("#g1-speed-o"), 2, (v) => { speed = v; });
  $("#g1-t-o").value = "0.00";
  const tOut = $("#g1-t-o");
  const sync = () => { btn.textContent = playing ? "❚❚ Pause" : "▶ Play"; };
  btn.addEventListener("click", () => { playing = !playing; sync(); });
  $$('input[name="g1gait"]').forEach((r) => r.addEventListener("change", () => { gait = r.value; t = 0; loops = 0; stats(); draw(); view?.snap(); }));
  new IntersectionObserver((e) => { visible = e[0].isIntersecting; }).observe($("#g1"));

  function stats() {
    const tl = tls[gait];
    setText($("#g1-s-cycle"), `${fmt(tl.T, 1)} s`);
    setText($("#g1-s-duty"), "duty " + LEGS.map((n) => `${n} ${fmt(tl.duty[n] * 100, 0)}%`).join(" · "));
    setText($("#g1-s-adv"), `${fmt(tl.adv, 1)} cm`);
    setText($("#g1-s-speed"), `${fmt(tl.adv / tl.T, 1)} cm/s`);
    setText($("#g1-s-min"), String(tl.minFeet));
    setText($("#g1-s-margin"), tl.minFeet >= 3 ? `min margin ${fmt(tl.minMargin, 1)} cm` : "two feet: no support polygon");
  }

  function drawTop(tl, s) {
    const { w, h, ctx } = fit(top); ctx.clearRect(0, 0, w, h);
    const sc = Math.min(w, h) / 62, cx = w / 2, cy = h / 2;
    const P = (x, y) => [cx - y * sc, cy - x * sc];            // body x forward -> up, body y left -> left
    ctx.lineWidth = 1; ctx.strokeStyle = css("--grid");
    const od = curOdo;
    for (let k = -8; k <= 8; k++) {                            // ground lines, 10 cm apart, slide back as the body advances
      const X = k * 10 - (((od % 10) + 10) % 10);
      const [, py] = P(X, 0); ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(w, py); ctx.stroke();
    }
    const hx = C.model.hipX_cm, hy = C.model.hipY_cm;
    ctx.fillStyle = "rgba(255,255,255,.05)"; ctx.strokeStyle = css("--border");
    const [bx, by] = P(hx + 1.5, hy + 1.5); ctx.beginPath(); ctx.roundRect(bx, by, 2 * (hy + 1.5) * sc, 2 * (hx + 1.5) * sc, 14); ctx.fill(); ctx.stroke();
    if (s.np >= 3) {
      const hull = convexHull(s.P); ctx.beginPath();
      hull.forEach((q, i) => { const [px, py] = P(q[0], q[1]); i ? ctx.lineTo(px, py) : ctx.moveTo(px, py); }); ctx.closePath();
      ctx.fillStyle = "rgba(255,106,34,.22)"; ctx.fill(); ctx.strokeStyle = css("--a"); ctx.lineWidth = 2; ctx.stroke();
    } else if (s.np === 2) {
      ctx.strokeStyle = css("--a"); ctx.lineWidth = 3; ctx.beginPath();
      s.P.forEach((q, i) => { const [px, py] = P(q[0], q[1]); i ? ctx.lineTo(px, py) : ctx.moveTo(px, py); }); ctx.stroke();
    }
    for (const n of LEGS) {
      const f = s.f[n], m = C.model.legMount[n], [hx2, hy2] = P(m.hx_cm, m.hy_cm), [fx, fy] = P(f.x, f.y);
      ctx.strokeStyle = COL[n]; ctx.globalAlpha = 0.45; ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(hx2, hy2); ctx.lineTo(fx, fy); ctx.stroke(); ctx.globalAlpha = 1;
      ctx.fillStyle = css("--card"); ctx.beginPath(); ctx.arc(hx2, hy2, 4, 0, 7); ctx.fill();
      const lift = Math.max(0, f.z - Z_DEF), r = sc * (1.5 + lift * 0.3);
      ctx.lineWidth = 2.5; ctx.strokeStyle = COL[n];
      ctx.beginPath(); ctx.arc(fx, fy, r, 0, 7);
      if (f.up) { ctx.fillStyle = "rgba(0,0,0,.25)"; ctx.fill(); ctx.stroke(); } else { ctx.fillStyle = COL[n]; ctx.fill(); }
      ctx.fillStyle = f.up ? COL[n] : "#15110f"; ctx.font = "600 12px system-ui, sans-serif"; ctx.textAlign = "center"; ctx.fillText(n, fx, fy + 4);
    }
    ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(cx, cy, 6, 0, 7); ctx.fill();
    ctx.fillStyle = css("--muted"); ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left"; ctx.fillText("▲ forward", 12, 20);
    ctx.fillText(`ground moved ${fmt(od, 1)} cm`, 12, h - 12);
  }

  function drawDiag(tl, s) {
    const { w, h, ctx } = fit(diag); ctx.clearRect(0, 0, w, h);
    const l = 34, r = 10, tp = 22, rows = 4, rh = (h - tp - 18) / rows;
    ctx.font = "11px system-ui, sans-serif"; ctx.fillStyle = css("--muted"); ctx.textAlign = "left"; ctx.fillText("Gait diagram", l, 12);
    for (let i = 0; i < rows; i++) {
      const n = LEGS[i], y = tp + i * rh;
      ctx.fillStyle = css("--muted"); ctx.textAlign = "right"; ctx.fillText(n, l - 8, y + rh / 2 + 4);
      ctx.fillStyle = "rgba(255,255,255,.05)"; ctx.fillRect(l, y + 3, w - l - r, rh - 6);
      ctx.fillStyle = COL[n];
      let a = null;
      for (let k = 0; k <= N_S; k++) {
        const up = k < N_S && tl.S[k].f[n].up;
        if (up && a === null) a = k;
        if (!up && a !== null) { ctx.fillRect(l + ((w - l - r) * a) / N_S, y + 3, ((w - l - r) * (k - a)) / N_S, rh - 6); a = null; }
      }
    }
    ctx.fillStyle = css("--muted"); ctx.textAlign = "center";
    for (let k = 0; k <= 4; k++) ctx.fillText(fmt((tl.T * k) / 4, 1) + " s", l + ((w - l - r) * k) / 4, h - 4);
    const cxp = l + ((w - l - r) * s.t) / tl.T;
    ctx.strokeStyle = css("--fg"); ctx.setLineDash([2, 3]); ctx.beginPath(); ctx.moveTo(cxp, tp - 2); ctx.lineTo(cxp, h - 16); ctx.stroke(); ctx.setLineDash([]);
  }

  function drawMargin(tl, s) {
    const pts = tl.S.map((q) => [q.t, Math.max(-6, Math.min(6, q.m))]);
    const hi = Math.max(2, ...pts.map((p) => p[1])) + 0.5, lo = Math.min(-1, ...pts.map((p) => p[1])) - 0.5;
    plot(mar, { title: "COM margin (cm, capped at ±6)", xr: [0, tl.T], yr: [lo, hi], xfmt: (v) => fmt(v, 1) + " s", cur: s.t, hl: [{ v: 0, color: css("--axis"), dash: false }], series: [{ pts, color: css("--a"), w: 2.4 }] });
  }

  function draw() {
    const tl = tls[gait], s = state(tl, t);
    curOdo = odoAt(tl, s.t) + loops * tl.adv;
    drawTop(tl, s); drawDiag(tl, s); drawMargin(tl, s);
    if (view) { const f = {}; for (const n of LEGS) f[n] = [tl.x, s.f[n].yl, s.f[n].z]; view.feet(f); view.place(curOdo, 0, 0); view.support(s.P); }
    tOut.textContent = fmt(t / tl.T, 2);
  }

  function frame(ts) {
    const dt = last ? Math.min(0.05, (ts - last) / 1000) : 0; last = ts;
    if (playing && visible) {
      const tl = tls[gait]; t += dt * speed;
      if (t >= tl.T) { t -= tl.T; loops++; }
      sT.set(t / tl.T); tOut.textContent = fmt(t / tl.T, 2);
      draw();
    }
    requestAnimationFrame(frame);
  }
  [top, diag, mar].forEach((c) => hook(c, draw));
  stats(); sync(); draw(); requestAnimationFrame(frame);
  startView("#g1", "#g1-3d", (v) => { view = v; draw(); v.snap(); });
}

/* ------------------------------------------------------------------ 2. turning */

function init2() {
  const path = $("#g2-path"), bars = $("#g2-bars");
  const cr = C.creep, K = Math.abs(legToTrunk("A", cr.DEFAULT_X, 1, Z_DEF)[0] - legToTrunk("A", cr.DEFAULT_X, 0, Z_DEF)[0]);   // body advance per cm of leg-frame y
  const W = legToTrunk("A", cr.DEFAULT_X, 0, Z_DEF)[1] - legToTrunk("D", cr.DEFAULT_X, 0, Z_DEF)[1];                          // lateral spacing of the left and right feet
  const full = 2 * cr.totalShiftSize * K;                                                                                      // advance per cycle, straight
  let turn = -0.4, view = null, tlT = null, rate = 0, spd = 4;
  const walk = { t: 0, loops: 0, odo: 0, x: 0, y: 0, th: 0 };
  const ctl = bindRange($("#g2-turn"), $("#g2-turn-o"), 2, (v) => { turn = v; draw(); });
  bindRange($("#g2-speed"), $("#g2-speed-o"), 1, (v) => { spd = v; if (view) view.slewScale = v; });
  let lastTr = [1e9, 1e9];
  function restart() {
    if (view) view.clearTrace(); lastTr = [1e9, 1e9];
    walk.t = 0; walk.loops = 0; walk.odo = 0; walk.x = 0; walk.y = 0; walk.th = 0;
    if (view) { view.place(0, 0, 0); drive(0); view.snap(); }
  }
  function drive(dt) {                                       // one frame of the walk: the scaled creep timeline, steered by the side advances
    const tl = tlT; walk.t += dt * spd;
    if (walk.t >= tl.T) { walk.t -= tl.T; walk.loops++; }
    const s = state(tl, walk.t), odo = odoAt(tl, walk.t) + walk.loops * tl.adv, d = odo - walk.odo; walk.odo = odo;
    const thMid = walk.th + (d * rate) / 2; walk.x += d * Math.cos(thMid); walk.y += d * Math.sin(thMid); walk.th += d * rate;
    const f = {}; for (const n of LEGS) f[n] = [tl.x, s.f[n].yl, s.f[n].z];
    view.feet(f); view.place(walk.x, walk.y, walk.th); view.support(s.P);
    if (Math.hypot(walk.x - lastTr[0], walk.y - lastTr[1]) > 0.3) {            // ground trail: body centre and the two foot lanes
      lastTr = [walk.x, walk.y]; const c = Math.cos(walk.th), sn = Math.sin(walk.th), o = W / 2;
      view.trace(0, walk.x, walk.y); view.trace(1, walk.x - sn * o, walk.y + c * o); view.trace(2, walk.x + sn * o, walk.y - c * o);
    }
  }

  function draw() {
    const eff = Math.min(Math.abs(turn), cr.MAX_TURN_FACTOR), inner = 1 - eff;
    const sl = turn < 0 ? inner : 1, sr = turn > 0 ? inner : 1;               // creep_turn: scale on the inside legs
    const L = full * sl, R = full * sr, dth = (R - L) / W;                    // turns toward the shorter side (left is +)
    tlT = build("creep", { A: sl, B: sl, C: sr, D: sr }); rate = dth / tlT.adv;
    if (view) restart();
    const body = [{ x: 0, y: 0, th: Math.PI / 2 }];
    for (let i = 0; i < 10; i++) { const p = body[body.length - 1], d = (L + R) / 2, th = p.th + dth / 2; body.push({ x: p.x + d * Math.cos(th), y: p.y + d * Math.sin(th), th: p.th + dth }); }
    const { w, h, ctx } = fit(path); ctx.clearRect(0, 0, w, h);
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (const p of body) { x0 = Math.min(x0, p.x); x1 = Math.max(x1, p.x); y0 = Math.min(y0, p.y); y1 = Math.max(y1, p.y); }
    const pad = 26, span = Math.max(x1 - x0 + 2 * 22, 60), spanY = Math.max(y1 - y0 + 2 * 22, 60);
    const sc = Math.min((w - 2 * pad) / span, (h - 2 * pad) / spanY), mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
    const P = (x, y) => [w / 2 + (x - mx) * sc, h / 2 - (y - my) * sc];
    ctx.strokeStyle = css("--grid"); ctx.lineWidth = 1;
    for (let g = Math.floor((mx - span) / 10) * 10; g < mx + span; g += 10) { const [a] = P(g, 0); ctx.beginPath(); ctx.moveTo(a, 0); ctx.lineTo(a, h); ctx.stroke(); }
    for (let g = Math.floor((my - spanY) / 10) * 10; g < my + spanY; g += 10) { const [, b] = P(0, g); ctx.beginPath(); ctx.moveTo(0, b); ctx.lineTo(w, b); ctx.stroke(); }
    const lane = (off, col) => {
      ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.setLineDash([5, 4]); ctx.beginPath();
      body.forEach((p, i) => { const [a, b] = P(p.x - Math.sin(p.th) * off, p.y + Math.cos(p.th) * off); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }); ctx.stroke(); ctx.setLineDash([]);
    };
    lane(W / 2, COL.B); lane(-W / 2, COL.D);
    ctx.strokeStyle = css("--a"); ctx.lineWidth = 3.5; ctx.beginPath();
    body.forEach((p, i) => { const [a, b] = P(p.x, p.y); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }); ctx.stroke();
    body.forEach((p, i) => { const [a, b] = P(p.x, p.y); ctx.fillStyle = css("--a"); ctx.beginPath(); ctx.arc(a, b, 3, 0, 7); ctx.fill(); });
    const rect = (p, alpha) => {
      const hw = C.model.hipY_cm + 1.5, hl = C.model.hipX_cm + 1.5, c = Math.cos(p.th), s = Math.sin(p.th);
      const pts = [[hl, hw], [hl, -hw], [-hl, -hw], [-hl, hw]].map(([fx, fy]) => P(p.x + fx * c - fy * s, p.y + fx * s + fy * c));
      ctx.globalAlpha = alpha; ctx.fillStyle = "rgba(255,255,255,.12)"; ctx.strokeStyle = css("--fg"); ctx.lineWidth = 1.5;
      ctx.beginPath(); pts.forEach(([a, b], i) => (i ? ctx.lineTo(a, b) : ctx.moveTo(a, b))); ctx.closePath(); ctx.fill(); ctx.stroke(); ctx.globalAlpha = 1;
      const [ax, ay] = P(p.x, p.y), [bx, by] = P(p.x + hl * c, p.y + hl * s);
      ctx.strokeStyle = "#fff"; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
    };
    rect(body[0], 0.45); rect(body[body.length - 1], 1);
    ctx.fillStyle = css("--muted"); ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left";
    ctx.fillText("ten cycles · orange: body centre · dashed: left (amber) and right (blue) foot lanes", 12, h - 12);

    // stride bars
    const b = fit(bars); b.ctx.clearRect(0, 0, b.w, b.h);
    const c2 = b.ctx, l = 70, r = 56, mx2 = full * 1.0;
    c2.font = "11px system-ui, sans-serif"; c2.fillStyle = css("--muted"); c2.textAlign = "left"; c2.fillText("Advance per cycle, by side (cm)", 8, 12);
    [["Left (A, B)", L, COL.B], ["Right (C, D)", R, COL.D]].forEach(([name, v, col], i) => {
      const y = 28 + i * 44;
      c2.fillStyle = css("--muted"); c2.textAlign = "left"; c2.fillText(name, 8, y + 17);
      c2.fillStyle = "rgba(255,255,255,.06)"; c2.fillRect(l + 24, y, b.w - l - 24 - r, 28);
      c2.fillStyle = col; c2.fillRect(l + 24, y, ((b.w - l - 24 - r) * v) / mx2, 28);
      c2.fillStyle = css("--fg"); c2.textAlign = "right"; c2.fillText(fmt(v, 2), b.w - 8, y + 18);
    });
    setText($("#g2-dth"), `${dth >= 0 ? "+" : ""}${fmt(dth * 180 / Math.PI, 1)}°`);
    setText($("#g2-rad"), Math.abs(dth) < 1e-6 ? "straight" : `turn radius ≈ ${fmt(((L + R) / 2) / Math.abs(dth), 0)} cm`);
  }
  [path, bars].forEach((c) => hook(c, draw));
  draw();
  startView("#g2", "#g2-3d", (v) => { view = v; v.drive = drive; v.slewScale = spd; restart(); });
}

/* ------------------------------------------------------------------ 3. joint angles */

const jointAngles = (x, y, z) => { const r = getInverse(x, y, z); return r.ok ? [r.th1, r.th2, r.th3 - 90] : null; };   // yaw, femur, knee bend (as widgets.js)
const NAMES = ["Hip yaw", "Femur", "Knee bend"], IDS = ["yaw", "femur", "knee"];

function init3() {
  const tls = { creep: build("creep"), trot: build("trot") };
  let gait = "creep", leg = 0, tf = 0.3, view = null, playing = !matchMedia("(prefers-reduced-motion: reduce)").matches, spd = 2, vis = true, last = 0, key = "", data = null;
  const pathC = $("#g3-path"), plots = IDS.map((i) => $("#g3-" + i));
  $("#g3-max").textContent = String(Math.round(SERVO_MAX));
  const sT = bindRange($("#g3-t"), $("#g3-t-o"), 2, (v) => { tf = v; playing = false; sync(); draw(); });
  bindRange($("#g3-speed"), $("#g3-speed-o"), 1, (v) => { spd = v; });
  const btn = $("#g3-play"), sync = () => { btn.textContent = playing ? "❚❚ Pause" : "▶ Play"; };
  btn.addEventListener("click", () => { playing = !playing; sync(); });
  new IntersectionObserver((e) => { vis = e[0].isIntersecting; }).observe($("#g3"));
  (function loop(ts) {                                       // loop the cycle
    const dt = last ? Math.min(0.05, (ts - last) / 1000) : 0; last = ts;
    if (playing && vis) { tf = (tf + (dt * spd) / tls[gait].T) % 1; sT.set(tf); draw(); }
    requestAnimationFrame(loop);
  })(0);
  sync();
  $$('input[name="g3gait"]').forEach((r) => r.addEventListener("change", () => { gait = r.value; draw(); }));
  $("#g3-leg").addEventListener("change", (e) => { leg = +e.target.value; draw(); });

  function draw() {
    const tl = tls[gait], n = LEGS[leg], N = 240, T = tl.T;
    if (key !== gait + leg) { key = gait + leg; data = Array.from({ length: N + 1 }, (_, i) => { const t = (T * i) / N, p = at(tl.keys, n, t); return { t, y: p.y, z: p.z, a: jointAngles(tl.x, p.y, p.z) }; }); }
    // foot path, leg frame
    const { w, h, ctx } = fit(pathC); ctx.clearRect(0, 0, w, h);
    const ys = data.map((d) => d.y), zs = data.map((d) => d.z);
    const y0 = Math.min(...ys) - 3, y1 = Math.max(...ys) + 3, z0 = Math.min(...zs) - 2, z1 = Math.max(...zs) + 2;
    const pad = 30, sc = Math.min((w - 2 * pad) / (y1 - y0), (h - 2 * pad) / (z1 - z0));
    const P = (y, z) => [w / 2 + (y - (y0 + y1) / 2) * sc, h / 2 - (z - (z0 + z1) / 2) * sc];
    ctx.strokeStyle = css("--grid"); ctx.lineWidth = 1;
    for (let g = Math.ceil(y0); g <= y1; g++) { const [a] = P(g, 0); ctx.beginPath(); ctx.moveTo(a, 0); ctx.lineTo(a, h); ctx.stroke(); }
    for (let g = Math.ceil(z0); g <= z1; g++) { const [, b] = P(0, g); ctx.beginPath(); ctx.moveTo(0, b); ctx.lineTo(w, b); ctx.stroke(); }
    ctx.save(); ctx.strokeStyle = css("--axis"); ctx.setLineDash([5, 4]); const [, gy] = P(0, Z_DEF); ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke(); ctx.restore();
    ctx.fillStyle = css("--muted"); ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left";
    ctx.fillText(`ground (z = ${Z_DEF})`, 12, gy - 6); ctx.fillText(`leg ${n}, leg frame: forward y (cm) → , height z (cm) ↑`, 12, h - 12);
    ctx.lineWidth = 3; ctx.lineJoin = "round";
    for (let i = 1; i < data.length; i++) {
      const a = P(data[i - 1].y, data[i - 1].z), b = P(data[i].y, data[i].z);
      ctx.strokeStyle = `hsl(${22 + 18 * (i / N)} 100% ${48 + 10 * (i / N)}%)`; ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke();
    }
    const cur = at(tl.keys, n, tf * T), [cx, cy] = P(cur.y, cur.z);
    ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(cx, cy, 7, 0, 7); ctx.fill();
    if (view) {                                           // the same cycle position on the whole robot, with this leg's path drawn in 3D
      const f = {};
      for (const m of LEGS) f[m] = m === n ? [tl.x, cur.y, cur.z] : [tl.x, 0, Z_DEF];     // only this leg moves; the others hold a neutral stance
      view.showSupport(false); view.feet(f); view.snap(); view.highlight(n);
      view.path(data.map((d) => legToTrunk(n, tl.x, d.y, d.z)), legToTrunk(n, tl.x, cur.y, cur.z));
    }

    // joint plots with servo clamp lines
    const rates = [];
    IDS.forEach((id, j) => {
      const pts = data.map((d) => (d.a ? [d.t, d.a[j]] : null));
      const vals = pts.filter(Boolean).map((p) => p[1]);
      const [lo, hi] = jointLimits(leg, j);
      const vmin = Math.min(...vals), vmax = Math.max(...vals), pad2 = Math.max(6, (vmax - vmin) * 0.25);
      plot(plots[j], { title: NAMES[j] + " (°)", xr: [0, T], yr: [vmin - pad2, vmax + pad2], xfmt: (v) => fmt(v, 1) + " s", cur: tf * T,
        hl: [{ v: lo, color: BAD }, { v: hi, color: BAD }], series: [{ pts, color: COL[n], w: 2.4 }] });
      setText($("#g3-s-" + id), `${fmt(vmin, 0)}° … ${fmt(vmax, 0)}°`);
      setText($("#g3-m-" + id), `${fmt(Math.min(vmin - lo, hi - vmax), 0)}° from a servo limit`);
      for (let i = 1; i < data.length; i++) if (data[i].a && data[i - 1].a) rates.push(Math.abs(data[i].a[j] - data[i - 1].a[j]) / (T / N));
    });
    const peak = Math.max(...rates);
    const el = $("#g3-s-rate"); setText(el, `${fmt(peak, 0)}°/s`); el.className = peak > SERVO_MAX ? "bad" : "";
  }
  [pathC, ...plots].forEach((c) => hook(c, draw));
  draw();
  startView("#g3", "#g3-3d", (v) => { view = v; draw(); }, LEG_CAM);
}

/* ------------------------------------------------------------------ 4. Fourier prototype */

const DT = 0.025, X_FOOT = C.creep.DEFAULT_X, Z0 = -18;           // experiments/fourier/trajectory_fourier.py: dt = 0.025, base height -18
function proto(p) {
  const { dc, stroke, ht } = p, T = 1, D = T - dc - 2 * DT;
  const a3 = (-4 * (stroke / 2 + (stroke / dc) * DT) - 2 * (stroke / dc) * D) / D ** 3;
  const a2 = -1.5 * a3 * D, a1 = -stroke / dc, a0 = -(stroke / 2 + (stroke / dc) * DT);
  const fy = (t) => t <= dc + DT ? stroke / 2 - (stroke / dc) * t                                   // stance: linear sweep back
    : t <= T - DT ? a0 + a1 * (t - dc - DT) + a2 * (t - dc - DT) ** 2 + a3 * (t - dc - DT) ** 3     // swing: cubic
    : stroke / 2 + (stroke / dc) * (T - t);                                                         // closing ramp, continuous (see the page note)
  const fz = (t) => { if (t <= dc) return Z0; const s = (t - dc) / (T - dc); return Z0 + 16 * ht * s * s * (1 - s) ** 2; };   // quartic lift
  return { fy, fz };
}

function coeffs(f, Nmax) {
  const M = 1024, a = new Float64Array(Nmax + 1), b = new Float64Array(Nmax + 1), v = Array.from({ length: M }, (_, i) => f((i + 0.5) / M));
  a[0] = v.reduce((s, q) => s + q, 0) / M;
  for (let k = 1; k <= Nmax; k++) {
    let ca = 0, cb = 0;
    for (let i = 0; i < M; i++) { const th = (2 * Math.PI * k * (i + 0.5)) / M; ca += v[i] * Math.cos(th); cb += v[i] * Math.sin(th); }
    a[k] = (2 * ca) / M; b[k] = (2 * cb) / M;
  }
  return (N) => (t) => { let s = a[0]; for (let k = 1; k <= N; k++) s += a[k] * Math.cos(2 * Math.PI * k * t) + b[k] * Math.sin(2 * Math.PI * k * t); return s; };
}

/** The stock step as a function of time: stance, then lift, swing, drop each a third of the swing time. */
function boxPath({ dc, stroke, ht }) {
  const q = (1 - dc) / 3, a = stroke / 2;
  return (t) => t <= dc ? [a - (stroke * t) / dc, Z0]
    : t <= dc + q ? [-a, Z0 + (ht * (t - dc)) / q]
    : t <= dc + 2 * q ? [-a + (stroke * (t - dc - q)) / q, Z0 + ht]
    : [a, Z0 + ht * (1 - (t - dc - 2 * q) / q)];
}

const ellipsePath = ({ dc, stroke, ht }) => (t) => {            // half-ellipse swing: smooth lift, vertical at the ends
  if (t <= dc) return [stroke / 2 - (stroke * t) / dc, Z0];
  const f = (Math.PI * (t - dc)) / (1 - dc);
  return [(-stroke / 2) * Math.cos(f), Z0 + ht * Math.sin(f)];
};
const cycloidPath = ({ dc, stroke, ht }) => (t) => {             // cycloid swing: zero speed at lift-off and touch-down
  if (t <= dc) return [stroke / 2 - (stroke * t) / dc, Z0];
  const u = (t - dc) / (1 - dc), f = 2 * Math.PI * u;
  return [-stroke / 2 + stroke * (u - Math.sin(f) / (2 * Math.PI)), Z0 + (ht * (1 - Math.cos(f))) / 2];
};
const FITS = [["box", "Box step (stock)", "#9a968e"], ["piece", "Piecewise", "#ffffff"], ["fourier", "Fourier series", "#ff6a22"], ["ellipse", "Half-ellipse", "#6fb1ff"], ["cycloid", "Cycloid", "#f5b642"]];

function init4() {
  const el = { path: $("#g4-path"), y: $("#g4-y"), z: $("#g4-z"), rate: $("#g4-rate") };
  $("#g4-max").textContent = String(Math.round(SERVO_MAX));
  const p = { N: 8, dc: 0.8, stroke: 12, ht: 3.5, T: 2 };
  let mode = "fourier", playing = !matchMedia("(prefers-reduced-motion: reduce)").matches, view = null, ph = 0, vis = true, last = 0, maxLag = 0, lagFrom = 0.5, lagN = 0, K = null, cache = { key: "" };
  const upd = () => { compute(); paint(); };
  bindRange($("#g4-n"), $("#g4-n-o"), 0, (v) => { p.N = v; upd(); });
  bindRange($("#g4-dc"), $("#g4-dc-o"), 2, (v) => { p.dc = v; upd(); });
  bindRange($("#g4-stroke"), $("#g4-stroke-o"), 1, (v) => { p.stroke = v; upd(); });
  bindRange($("#g4-ht"), $("#g4-ht-o"), 1, (v) => { p.ht = v; upd(); });
  bindRange($("#g4-T"), $("#g4-T-o"), 1, (v) => { p.T = v; upd(); });
  $$('input[name="g4path"]').forEach((r) => r.addEventListener("change", () => { mode = r.value; upd(); }));
  const btn = $("#g4-play"), sync = () => { btn.textContent = playing ? "❚❚ Pause" : "▶ Play"; };
  btn.addEventListener("click", () => { playing = !playing; sync(); });
  new IntersectionObserver((e) => { vis = e[0].isIntersecting; }).observe($("#g4"));
  const NP = 400, tx = (v) => fmt(v * p.T, 1) + " s", colOf = () => FITS.find((f) => f[0] === mode)[2], nameOf = () => FITS.find((f) => f[0] === mode)[1];

  function peakRate(pts) {
    let peak = 0, spd = 0, bad = 0, prev = null;
    pts.forEach(([y, z], i) => {
      const a = jointAngles(X_FOOT, y, z);
      if (!a) { bad++; prev = null; return; }
      if (prev) { const dt = p.T / NP; for (let j = 0; j < 3; j++) peak = Math.max(peak, Math.abs(a[j] - prev.a[j]) / dt); spd = Math.max(spd, Math.hypot(y - prev.y, z - prev.z) / dt); }
      prev = { a, y, z };
    });
    return { peak, spd, bad };
  }

  function compute() {                                        // everything that depends on the sliders or the chosen fit
    const pr = proto(p), key = `${p.dc}|${p.stroke}|${p.ht}`;
    if (cache.key !== key) cache = { key, fy: coeffs(pr.fy, 40), fz: coeffs(pr.fz, 40) };
    const sy = cache.fy(p.N), sz = cache.fz(p.N);
    const fn = { box: boxPath(p), piece: (t) => [pr.fy(t), pr.fz(t)], fourier: (t) => [sy(t), sz(t)], ellipse: ellipsePath(p), cycloid: cycloidPath(p) };
    const pts = {}; for (const [id] of FITS) pts[id] = Array.from({ length: NP + 1 }, (_, i) => fn[id](i / NP));
    const sel = pts[mode], tgt = pts.piece;
    const rate = [1, 2].map((j) => sel.map(([y, z], i) => { if (i === NP) return null; const a = jointAngles(X_FOOT, y, z), b = jointAngles(X_FOOT, sel[i + 1][0], sel[i + 1][1]); return a && b ? [i / NP, (b[j] - a[j]) / (p.T / NP)] : null; }));
    K = { fn, pts, rate, trunk: sel.map(([y, z]) => legToTrunk("A", X_FOOT, y, z)) };
    let err = 0; sel.forEach((q, i) => { err = Math.max(err, Math.hypot(q[0] - tgt[i][0], q[1] - tgt[i][1])); });
    setText($("#g4-s-err"), fmt(err, 2));
    const rb = peakRate(pts.box), rs = peakRate(sel), bb = $("#g4-s-box"), bf = $("#g4-s-fou");
    setText(bb, `${fmt(rb.peak, 0)}°/s`); bb.className = rb.peak > SERVO_MAX ? "bad" : "";
    setText(bf, `${fmt(rs.peak, 0)}°/s`); bf.className = rs.peak > SERVO_MAX ? "bad" : "";
    setText($("#g4-s-unreach"), rs.bad ? `${rs.bad} of ${NP + 1} targets unreachable` : "all targets reachable");
    setText($("#g4-s-spd"), fmt(rs.spd, 1));
    $("#g4-sel").textContent = nameOf();
    maxLag = 0; lagFrom = ph + 0.5; setText($("#g4-s-lag"), "—");
    if (view) view.path(K.trunk, null);
  }

  function paint() {
    if (!K) return;
    const u = ph % 1, cur = K.fn[mode](u);
    // path view: every fit faint, the chosen one bold with a dot per 1/40 cycle, and the foot now
    const { w, h, ctx } = fit(el.path); ctx.clearRect(0, 0, w, h);
    const y0 = -p.stroke / 2 - 2.5, y1 = p.stroke / 2 + 2.5, z0 = Z0 - 2, z1 = Z0 + p.ht + 2.5, pad = 34;
    const sc = Math.min((w - 2 * pad) / (y1 - y0), (h - 2 * pad) / (z1 - z0));
    const P = (y, z) => [w / 2 + (y - (y0 + y1) / 2) * sc, h / 2 - (z - (z0 + z1) / 2) * sc];
    ctx.strokeStyle = css("--grid"); ctx.lineWidth = 1;
    for (let g = Math.ceil(y0); g <= y1; g++) { const [a] = P(g, 0); ctx.beginPath(); ctx.moveTo(a, 0); ctx.lineTo(a, h); ctx.stroke(); }
    for (let g = Math.ceil(z0); g <= z1; g++) { const [, b] = P(0, g); ctx.beginPath(); ctx.moveTo(0, b); ctx.lineTo(w, b); ctx.stroke(); }
    const line = (pts, col, lw, dash) => { ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath(); pts.forEach(([y, z], i) => { const [a, b] = P(y, z); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }); ctx.stroke(); ctx.setLineDash([]); };
    for (const [id, , col] of FITS) if (id !== mode) { ctx.globalAlpha = 0.45; line(K.pts[id], col, 1.6, id === "box" ? [6, 5] : null); ctx.globalAlpha = 1; }
    line(K.pts[mode], colOf(), 3.8, mode === "box" ? [6, 5] : null);
    ctx.fillStyle = colOf();
    for (let i = 0; i < 40; i++) { const [a, b] = P(...K.fn[mode](i / 40)); ctx.beginPath(); ctx.arc(a, b, 3.4, 0, 7); ctx.fill(); }
    const [fx, fy] = P(cur[0], cur[1]); ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(fx, fy, 7, 0, 7); ctx.fill();
    ctx.fillStyle = css("--muted"); ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left";
    ctx.fillText("leg A, leg frame: forward y (cm) → , height z (cm) ↑ · stance runs right to left", 12, h - 12);
    // time plots
    const ser = (id) => K.pts[id].map(([y, z], i) => [i / NP, y]), serZ = (id) => K.pts[id].map(([y, z], i) => [i / NP, z]);
    plot(el.y, { title: "Forward y (cm)", xr: [0, 1], yr: [-p.stroke / 2 - 3, p.stroke / 2 + 3], xfmt: tx, cur: u, series: [{ pts: ser("piece"), color: css("--fg"), w: 1.4, dash: [4, 3], label: "target" }, { pts: ser(mode), color: colOf(), w: 2.4, label: nameOf() }] });
    plot(el.z, { title: "Height z (cm)", xr: [0, 1], yr: [Z0 - 1.5, Z0 + p.ht + 1.5], xfmt: tx, cur: u, series: [{ pts: serZ("piece"), color: css("--fg"), w: 1.4, dash: [4, 3], label: "target" }, { pts: serZ(mode), color: colOf(), w: 2.4, label: nameOf() }] });
    const peakJ = Math.max(...K.rate.flat().map((q) => (q ? Math.abs(q[1]) : 0))), ext = Math.max(SERVO_MAX * 1.15, peakJ * 1.1);
    plot(el.rate, { title: "Joint rate (°/s)", xr: [0, 1], yr: [-ext, ext], xfmt: tx, yfmt: (v) => fmt(v, 0), cur: u, hl: [{ v: SERVO_MAX, color: BAD }, { v: -SERVO_MAX, color: BAD }, { v: 0, color: css("--axis"), dash: false }],
      series: [{ pts: K.rate[0], color: COL.B, w: 2, label: "femur" }, { pts: K.rate[1], color: COL.D, w: 2, label: "knee" }] });
  }

  function tick(dt) {                                         // one frame: advance the loop and move the one leg
    ph += dt / p.T;
    const u = ph % 1, [y, z] = K.fn[mode](u), f = {};
    for (const n of LEGS) f[n] = n === "A" ? [X_FOOT, y, z] : [X_FOOT, 0, Z0];
    view.feet(f);
    view.path(K.trunk, legToTrunk("A", X_FOOT, y, z));
    if (ph > lagFrom) { maxLag = Math.max(maxLag, view.lag(f)); if (++lagN % 6 === 0) { const e = $("#g4-s-lag"); setText(e, `${fmt(maxLag, 1)} cm`); e.className = maxLag > 1.5 ? "bad" : ""; } }
  }

  (function loop(ts) {
    const dt = last ? Math.min(0.05, (ts - last) / 1000) : 0; last = ts;
    if (playing && vis && K) { if (view) tick(dt); else ph += dt / p.T; paint(); }
    requestAnimationFrame(loop);
  })(0);
  sync(); compute(); paint();
  Object.values(el).forEach((c) => hook(c, paint));
  startView("#g4", "#g4-3d", (v) => { view = v; v.ground(Z0); v.showSupport(false); v.highlight("A"); v.path(K.trunk, null); ph = 0; maxLag = 0; lagFrom = 0.5; tick(0); v.snap(); }, LEG_CAM);
}


/* ------------------------------------------------------------------ 5. spot rotate */

/** Gait diagram: one row per leg, bar = leg in the air. */
function drawDiagram(canvas, tl, tcur) {
  const { w, h, ctx } = fit(canvas); ctx.clearRect(0, 0, w, h);
  const l = 34, r = 10, tp = 22, rh = (h - tp - 18) / 4;
  ctx.font = "11px system-ui, sans-serif"; ctx.fillStyle = css("--muted"); ctx.textAlign = "left"; ctx.fillText("Gait diagram", l, 12);
  LEGS.forEach((n, i) => {
    const y = tp + i * rh;
    ctx.fillStyle = css("--muted"); ctx.textAlign = "right"; ctx.fillText(n, l - 8, y + rh / 2 + 4);
    ctx.fillStyle = "rgba(255,255,255,.05)"; ctx.fillRect(l, y + 3, w - l - r, rh - 6);
    ctx.fillStyle = COL[n]; let a = null;
    for (let k = 0; k <= N_S; k++) {
      const up = k < N_S && tl.S[k].f[n].up;
      if (up && a === null) a = k;
      if (!up && a !== null) { ctx.fillRect(l + ((w - l - r) * a) / N_S, y + 3, ((w - l - r) * (k - a)) / N_S, rh - 6); a = null; }
    }
  });
  ctx.fillStyle = css("--muted"); ctx.textAlign = "center";
  for (let k = 0; k <= 4; k++) ctx.fillText(fmt((tl.T * k) / 4, 1) + " s", l + ((w - l - r) * k) / 4, h - 4);
  const cx = l + ((w - l - r) * tcur) / tl.T;
  ctx.strokeStyle = css("--fg"); ctx.setLineDash([2, 3]); ctx.beginPath(); ctx.moveTo(cx, tp - 2); ctx.lineTo(cx, h - 16); ctx.stroke(); ctx.setLineDash([]);
}

function init5() {
  const tls = { 1: build("spot", 1), "-1": build("spot", -1) };
  let dir = 1, speed = 2, playing = !matchMedia("(prefers-reduced-motion: reduce)").matches, vis = true, last = 0, view = null;
  const walk = { t: 0, loops: 0, pose: [0, 0, 0], prev: null };
  const top = $("#g5-top"), diag = $("#g5-diag"), head = $("#g5-head"), mar = $("#g5-margin"), btn = $("#g5-play");
  bindRange($("#g5-speed"), $("#g5-speed-o"), 1, (v) => { speed = v; if (view) view.slewScale = v; });
  const sync = () => { btn.textContent = playing ? "❚❚ Pause" : "▶ Play"; };
  btn.addEventListener("click", () => { playing = !playing; sync(); });
  $$('input[name="g5dir"]').forEach((r) => r.addEventListener("change", () => { dir = +r.value; reset(); }));
  new IntersectionObserver((e) => { vis = e[0].isIntersecting; }).observe($("#g5"));
  const deg = (r) => (r * 180) / Math.PI;

  function stats() {
    const tl = tls[dir], psi = Math.abs(deg(tl.psi));
    setText($("#g5-s-cycle"), `${fmt(tl.T, 1)} s`);
    setText($("#g5-s-order"), "step order " + tl.order.join(" → "));
    setText($("#g5-s-yaw"), `${fmt(psi, 1)}°`);
    setText($("#g5-s-rate"), `${fmt(psi / tl.T, 1)} °/s`);
    setText($("#g5-s-full"), `${fmt(360 / psi, 0)} cycles`);
    setText($("#g5-s-fulls"), `${fmt((360 / psi) * tl.T, 0)} s for a full turn`);
    setText($("#g5-s-margin"), `${fmt(tl.minMargin, 1)} cm`);
    setText($("#g5-s-feet"), `min ${tl.minFeet} feet down`);
  }

  function reset() {
    const tl = tls[dir]; walk.t = 0; walk.loops = 0; walk.pose = [0, 0, 0]; walk.prev = state(tl, 0);
    stats(); draw();
    if (view) { view.place(0, 0, 0); draw(); view.snap(); }
  }

  function advance(dt) {                                       // integrate the body pose from the planted feet, in small steps
    const tl = tls[dir], n = Math.max(1, Math.ceil((dt * speed) / 0.02)), h = (dt * speed) / n;
    for (let i = 0; i < n; i++) {
      walk.t += h; if (walk.t >= tl.T) { walk.t -= tl.T; walk.loops++; }
      const s = state(tl, walk.t), r = rigid(walk.prev, s);
      if (r) walk.pose = advancePose(walk.pose, r);
      walk.prev = s;
    }
  }

  function drawTop(tl, s) {
    const { w, h, ctx } = fit(top); ctx.clearRect(0, 0, w, h);
    const sc = Math.min(w, h) / 62, cx = w / 2, cy = h / 2, [bx, by, ps] = walk.pose, co = Math.cos(ps), si = Math.sin(ps);
    const P = (x, y) => [cx - y * sc, cy - x * sc];            // world x forward -> up, y left -> left
    const W = (q) => [bx + co * q[0] - si * q[1], by + si * q[0] + co * q[1]];
    ctx.lineWidth = 1; ctx.strokeStyle = css("--grid");
    for (let k = -8; k <= 8; k++) { const [a] = P(0, k * 10), [, b] = P(k * 10, 0); ctx.beginPath(); ctx.moveTo(a, 0); ctx.lineTo(a, h); ctx.stroke(); ctx.beginPath(); ctx.moveTo(0, b); ctx.lineTo(w, b); ctx.stroke(); }
    const R = 24 * sc;                                          // heading dial: start tick and current heading
    ctx.strokeStyle = css("--border"); ctx.setLineDash([3, 4]); ctx.beginPath(); ctx.arc(cx, cy, R, 0, 7); ctx.stroke(); ctx.setLineDash([]);
    ctx.strokeStyle = css("--muted"); ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(cx, cy - R + 6); ctx.lineTo(cx, cy - R - 6); ctx.stroke();
    ctx.strokeStyle = css("--a"); ctx.lineWidth = 3; ctx.beginPath(); ctx.arc(cx, cy, R, -Math.PI / 2, -Math.PI / 2 - ps, ps > 0); ctx.stroke();
    const hx = C.model.hipX_cm + 1.5, hy = C.model.hipY_cm + 1.5;
    const corners = [[hx, hy], [hx, -hy], [-hx, -hy], [-hx, hy]].map((q) => P(...W(q)));
    ctx.fillStyle = "rgba(255,255,255,.07)"; ctx.strokeStyle = css("--border"); ctx.lineWidth = 1.5; ctx.beginPath();
    corners.forEach(([a, b], i) => (i ? ctx.lineTo(a, b) : ctx.moveTo(a, b))); ctx.closePath(); ctx.fill(); ctx.stroke();
    const planted = LEGS.filter((n) => !s.f[n].up);
    if (planted.length >= 3) {
      const hull = convexHull(planted.map((n) => W([s.f[n].x, s.f[n].y])));
      ctx.beginPath(); hull.forEach((q, i) => { const [a, b] = P(q[0], q[1]); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }); ctx.closePath();
      ctx.fillStyle = "rgba(255,106,34,.22)"; ctx.fill(); ctx.strokeStyle = css("--a"); ctx.lineWidth = 2; ctx.stroke();
    }
    for (const n of LEGS) {
      const f = s.f[n], m = C.model.legMount[n], [h2x, h2y] = P(...W([m.hx_cm, m.hy_cm])), [fx, fy] = P(...W([f.x, f.y]));
      ctx.strokeStyle = COL[n]; ctx.globalAlpha = 0.45; ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(h2x, h2y); ctx.lineTo(fx, fy); ctx.stroke(); ctx.globalAlpha = 1;
      ctx.fillStyle = css("--card"); ctx.beginPath(); ctx.arc(h2x, h2y, 4, 0, 7); ctx.fill();
      const lift = Math.max(0, f.z - Z_DEF), r = sc * (1.5 + lift * 0.3);
      ctx.lineWidth = 2.5; ctx.strokeStyle = COL[n]; ctx.beginPath(); ctx.arc(fx, fy, r, 0, 7);
      if (f.up) { ctx.fillStyle = "rgba(0,0,0,.25)"; ctx.fill(); ctx.stroke(); } else { ctx.fillStyle = COL[n]; ctx.fill(); }
      ctx.fillStyle = f.up ? COL[n] : "#15110f"; ctx.font = "600 12px system-ui, sans-serif"; ctx.textAlign = "center"; ctx.fillText(n, fx, fy + 4);
    }
    const [ax, ay] = P(bx, by), [nx, ny] = P(...W([hx + 2, 0]));
    ctx.strokeStyle = "#fff"; ctx.lineWidth = 2.5; ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(nx, ny); ctx.stroke();
    ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(ax, ay, 5, 0, 7); ctx.fill();
    ctx.fillStyle = css("--muted"); ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left";
    ctx.fillText("▲ start heading", 12, 20); ctx.fillText(`heading ${fmt(deg(ps), 0)}° · centre drifted ${fmt(Math.hypot(bx, by), 1)} cm`, 12, h - 12);
  }

  function draw() {
    const tl = tls[dir], s = state(tl, walk.t);
    drawTop(tl, s); drawDiagram(diag, tl, walk.t);
    const k = walk.loops % 4, psi = deg(tl.psi);
    const pts = []; for (let c = 0; c < 4; c++) for (let i = 0; i <= N_S; i += 4) pts.push([c * tl.T + tl.S[i].t, deg(tl.S[i].pose[2]) + c * psi]);
    const ys = pts.map((p) => p[1]);
    plot(head, { title: "Heading (°), four cycles", xr: [0, 4 * tl.T], yr: [Math.min(0, ...ys) - 1, Math.max(0, ...ys) + 1], xfmt: (v) => fmt(v, 0) + " s", cur: k * tl.T + walk.t, hl: [{ v: 0, color: css("--axis"), dash: false }], series: [{ pts, color: css("--a"), w: 2.4 }] });
    const mp = tl.S.map((q) => [q.t, Math.max(-6, Math.min(6, q.m))]);
    plot(mar, { title: "COM margin (cm, capped at ±6)", xr: [0, tl.T], yr: [Math.min(-1, ...mp.map((p) => p[1])) - 0.5, Math.max(2, ...mp.map((p) => p[1])) + 0.5], xfmt: (v) => fmt(v, 1) + " s", cur: walk.t, hl: [{ v: 0, color: css("--axis"), dash: false }], series: [{ pts: mp, color: css("--a"), w: 2.4 }] });
    if (view) { const f = {}; for (const n of LEGS) f[n] = [tl.x, s.f[n].yl, s.f[n].z]; view.feet(f); view.place(walk.pose[0], walk.pose[1], walk.pose[2]); view.support(s.P); }
  }

  [top, diag, head, mar].forEach((c) => hook(c, draw));
  sync(); reset();
  (function loop(ts) {
    const dt = last ? Math.min(0.05, (ts - last) / 1000) : 0; last = ts;
    if (playing && vis) { advance(dt); draw(); }
    requestAnimationFrame(loop);
  })(0);
  startView("#g5", "#g5-3d", (v) => { view = v; v.slewScale = speed; reset(); });
}

/* ------------------------------------------------------------------ 6. dynamic creep */

// Touch-down search and height hold of CREEP_DYN (touchdown.py / gaits/creep.py hold_body_height, constants.py).
const TD = { inc: 0.2, dt: 0.05, settle: 0.15, base: 0.075, start: 0.2, rise: 0.35, confirm: 2, preload: 0.2, gain: 0.5, clear: 1.5, max: -22 };
const DT_S = 0.05, N_CYC = 12;
const TERRAINS = {
  flat: (x) => 0,
  bumps: (x) => (x >= 24 && x < 29 ? 2 : x >= 36 && x < 40 ? 1.5 : 0),
  slope: (x) => Math.max(0, Math.min(4, (x - 24) * 0.14)),
};
const trunkX = (n, y) => legToTrunk(n, C.creep.DEFAULT_X, y, Z_DEF)[0];
function fitLine(P) {                                             // least squares h = H + s x
  const n = P.length, mx = P.reduce((a, p) => a + p[0], 0) / n, mh = P.reduce((a, p) => a + p[1], 0) / n;
  let sxx = 0, sxh = 0; for (const p of P) { sxx += (p[0] - mx) ** 2; sxh += (p[0] - mx) * (p[1] - mh); }
  const s = sxx > 1e-6 ? sxh / sxx : 0; return { H: mh - s * mx, s };
}

/** One walk of N_CYC creep cycles over ground height g(x). feedback=true is CREEP_DYN; false is the stock creep (every foot to the same height). */
function dynSim(g, feedback) {
  const c = C.creep, zUp = C.legDefaults.Z_STEP_UP_HEIGHT, d = C.legDefaults.STEP_UP_DELAY, shift = c.totalShiftSize;
  const y = { A: c.Y_MIN, B: -c.Y_MIN, C: -c.Y_MEAN, D: c.Y_MEAN }, zs = { A: Z_DEF, B: Z_DEF, C: Z_DEF, D: Z_DEF };
  const keys = {}, air = { A: [], B: [], C: [], D: [] }, wx = {}, land = [], stance = [];
  for (const n of LEGS) { keys[n] = [{ t: 0, y: y[n], z: zs[n] }]; wx[n] = trunkX(n, y[n]); }
  const cmd = (t, n, yy, zz, dur) => { const k = keys[n], l = k[k.length - 1]; if (l.t < t - 1e-9) k.push({ t, y: l.y, z: l.z }); k.push({ t: t + dur, y: yy, z: zz }); };
  let t = 0, bodyX = 0;
  const hi = (n) => (n === "A" || n === "D" ? c.Y_MAX : -c.Y_MIN);
  const swing = (n) => {
    const t0 = t, ynew = hi(n);
    cmd(t, n, y[n], zUp, d); t += d; cmd(t, n, ynew, zUp, d); t += d; y[n] = ynew;
    const xb = trunkX(n, ynew), wxn = bodyX + xb;
    const others = LEGS.filter((m) => m !== n), pl = fitLine(others.map((m) => [trunkX(m, y[m]), g(wx[m]) - zs[m]]));
    const zc = g(wxn) - (pl.H + pl.s * xb);                         // foot height at which this foot just meets the ground
    let zf = Z_DEF;
    if (feedback) {
      t += TD.settle + TD.base;                                     // let the body settle, average the IMU reference
      let z = zUp, touch = null, conf = 0, rise = Math.max(0, zc - z); t += TD.dt;
      for (;;) {
        if (rise <= TD.start) touch = null; else if (touch === null) touch = z + TD.inc;
        if (rise > TD.rise) { if (++conf >= TD.confirm) break; } else conf = 0;
        if (z <= TD.max) break;
        z -= TD.inc; cmd(t, n, ynew, z, TD.dt); rise = Math.max(0, zc - z); t += TD.dt;
      }
      zf = touch !== null ? Math.max(z, touch - TD.preload) : z;
      cmd(t, n, ynew, zf, d); t += d;
    } else { cmd(t, n, ynew, Z_DEF, d); t += d; }
    zs[n] = zf; wx[n] = wxn; air[n].push([t0, t]);
    land.push({ t, n, err: zf - zc, x: wxn });
    if (feedback) {                                                  // hold_body_height: all four legs together, mean back to the stance height
      const dz = TD.gain * (Z_DEF - LEGS.reduce((a, m) => a + zs[m], 0) / 4);
      for (const m of LEGS) { zs[m] = Math.max(TD.max, Math.min(zUp - TD.clear, zs[m] + dz)); cmd(t, m, y[m], zs[m], 0.1); }
    }
    stance.push({ t, x: bodyX, z: { ...zs } });
    t += 0.1;
  };
  const shiftAll = () => {
    let dx = 0; for (const m of LEGS) { const yn = y[m] - shift; dx += trunkX(m, y[m]) - trunkX(m, yn); y[m] = yn; cmd(t, m, yn, zs[m], SHIFT_DUR); }
    bodyX += dx / 4; t += SHIFT_DUR + 0.1;
  };
  for (let k = 0; k < N_CYC; k++) { swing("A"); shiftAll(); swing("C"); swing("D"); shiftAll(); swing("B"); }
  const T = t, N = Math.ceil(T / DT_S), S = [];
  let odo = 0, prev = null, H = null, phi = 0;
  for (let i = 0; i <= N; i++) {
    const tt = Math.min(T, i * DT_S), f = {}, P = [];
    for (const n of LEGS) {
      const p = at(keys, n, tt), q = legToTrunk(n, c.DEFAULT_X, p.y, p.z), up = air[n].some(([a, b]) => tt > a && tt < b);
      f[n] = { x: q[0], y: q[1], yl: p.y, z: p.z, up };
    }
    if (prev) { let sum = 0, k = 0; for (const n of LEGS) if (!f[n].up && !prev.f[n].up) { sum += f[n].x - prev.f[n].x; k++; } if (k) odo -= sum / k; }
    const pl = fitLine(LEGS.filter((n) => !f[n].up).map((n) => [f[n].x, g(odo + f[n].x) - f[n].z]));
    const a = 1 - Math.exp(-DT_S / 0.12);                           // the body settles over ~0.1 s rather than jumping
    H = H === null ? pl.H : H + a * (pl.H - H); phi += a * (Math.atan(pl.s) - phi);
    prev = { f }; S.push({ t: tt, f, odo, H, phi });
  }
  return { T, keys, S, land, stance, odo: odo };
}

function init6() {
  const ref = $("#g6"), side = $("#g6-side"), plErr = $("#g6-err"), plPitch = $("#g6-pitch"), plZ = $("#g6-z");
  const sims = {};
  let terrain = "bumps", mode = "dyn", speed = 4, playing = !matchMedia("(prefers-reduced-motion: reduce)").matches, vis = true, last = 0, view = null, t = 0, mesh = null;
  const g = () => TERRAINS[terrain];
  const cur = () => sims[mode];
  function simulate() { sims.stock = dynSim(g(), false); sims.dyn = dynSim(g(), true); t = 0; }
  const sync = () => { $("#g6-play").textContent = playing ? "❚❚ Pause" : "▶ Play"; };
  $("#g6-play").addEventListener("click", () => { playing = !playing; sync(); });
  bindRange($("#g6-speed"), $("#g6-speed-o"), 1, (v) => { speed = v; if (view) view.slewScale = v; });
  $$('input[name="g6ter"]').forEach((r) => r.addEventListener("change", () => { terrain = r.value; simulate(); stats(); terrainMesh(); frame0(); }));
  $$('input[name="g6mode"]').forEach((r) => r.addEventListener("change", () => { mode = r.value; t = 0; frame0(); }));
  new IntersectionObserver((e) => { vis = e[0].isIntersecting; }).observe(ref);
  const deg = (r) => (r * 180) / Math.PI;

  function stats() {
    const worst = (s) => Math.max(...s.land.map((l) => Math.abs(l.err))), pitch = (s) => Math.max(...s.S.map((q) => Math.abs(deg(q.phi))));
    const k = sims.stock, d = sims.dyn;
    setText($("#g6-s-err-stock"), `${fmt(worst(k), 1)} cm`); setText($("#g6-s-err-dyn"), `${fmt(worst(d), 1)} cm`);
    setText($("#g6-s-pitch-stock"), `${fmt(pitch(k), 1)}°`); setText($("#g6-s-pitch-dyn"), `${fmt(pitch(d), 1)}°`);
    const hs = d.S.map((q) => q.H);
    setText($("#g6-s-h"), `${fmt(Math.min(...hs), 1)} – ${fmt(Math.max(...hs), 1)} cm`);
    setText($("#g6-s-cyc"), `${fmt(k.T / N_CYC, 1)} → ${fmt(d.T / N_CYC, 1)} s`);
    $("#g6-s-err-stock").className = worst(k) > 0.8 ? "bad" : "";
  }

  function at6(sim, tt) {
    const i = Math.min(sim.S.length - 2, Math.floor(tt / DT_S)), u = tt / DT_S - i, a = sim.S[i], b = sim.S[i + 1], L = (p, q) => p + (q - p) * u;
    const f = {}; for (const n of LEGS) { const p = at(sim.keys, n, tt); f[n] = { yl: p.y, z: p.z, x: legToTrunk(n, C.creep.DEFAULT_X, p.y, p.z)[0], up: a.f[n].up }; }
    return { f, odo: L(a.odo, b.odo), H: L(a.H, b.H), phi: L(a.phi, b.phi) };
  }

  function drawSide(s) {
    const { w, h, ctx } = fit(side); ctx.clearRect(0, 0, w, h);
    const sc = w / 84, X = (x) => w / 2 + (x - s.odo) * sc, base = h - 40, Y = (z) => base - z * sc, gf = g();
    ctx.lineWidth = 1; ctx.strokeStyle = css("--grid");
    for (let k = Math.floor((s.odo - 45) / 10); k < (s.odo + 45) / 10; k++) { ctx.beginPath(); ctx.moveTo(X(k * 10), 0); ctx.lineTo(X(k * 10), h); ctx.stroke(); }
    ctx.beginPath(); ctx.moveTo(0, h);
    for (let px = 0; px <= w; px += 3) { const x = s.odo + (px - w / 2) / sc; ctx.lineTo(px, Y(gf(x))); }
    ctx.lineTo(w, h); ctx.closePath(); ctx.fillStyle = "rgba(255,255,255,.08)"; ctx.fill();
    ctx.beginPath(); for (let px = 0; px <= w; px += 3) { const x = s.odo + (px - w / 2) / sc; px ? ctx.lineTo(px, Y(gf(x))) : ctx.moveTo(px, Y(gf(x))); }
    ctx.strokeStyle = css("--muted"); ctx.lineWidth = 2; ctx.stroke();
    const co = Math.cos(s.phi), si = Math.sin(s.phi), W = (xb, zb) => [s.odo + xb * co - zb * si, s.H + xb * si + zb * co], hx = C.model.hipX_cm + 3;
    const body = [[-hx, -1.2], [hx, -1.2], [hx, 2.2], [-hx, 2.2]].map(([a, b]) => W(a, b));
    ctx.beginPath(); body.forEach(([a, b], i) => (i ? ctx.lineTo(X(a), Y(b)) : ctx.moveTo(X(a), Y(b)))); ctx.closePath();
    ctx.fillStyle = "rgba(255,255,255,.12)"; ctx.fill(); ctx.strokeStyle = css("--fg"); ctx.lineWidth = 1.5; ctx.stroke();
    const [cx, cy] = W(0, 0); ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(X(cx), Y(cy), 4, 0, 7); ctx.fill();
    for (const n of ["C", "B", "D", "A"]) {                                  // right legs behind, left legs in front
      const f = s.f[n], m = C.model.legMount[n], [hx2, hz2] = W(m.hx_cm, 0), [fx, fz] = W(f.x, f.z);
      ctx.globalAlpha = n === "A" || n === "B" ? 1 : 0.55;
      ctx.strokeStyle = COL[n]; ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(X(hx2), Y(hz2)); ctx.lineTo(X(fx), Y(fz)); ctx.stroke();
      ctx.beginPath(); ctx.arc(X(fx), Y(fz), 1.2 * sc, 0, 7); if (f.up) { ctx.lineWidth = 2; ctx.stroke(); } else { ctx.fillStyle = COL[n]; ctx.fill(); }
      ctx.globalAlpha = 1;
    }
    ctx.fillStyle = css("--muted"); ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left";
    ctx.fillText(mode === "dyn" ? "Dynamic creep: each foot searches for the ground" : "Stock creep: every foot goes to the same height", 12, 20);
  }

  function drawPlots(s) {
    const sk = sims.stock, d = sims.dyn, L = Math.max(sk.S[sk.S.length - 1].odo, d.S[d.S.length - 1].odo), ox = s.odo;
    const ex = Math.max(1, ...d.land.map((l) => Math.abs(l.err)), ...sk.land.map((l) => Math.abs(l.err)));
    const pe = (sim) => { const pts = []; sim.land.forEach((l, i) => { const nxt = sim.land[i + 1]; pts.push([sim.stance[i].x, l.err]); if (nxt) pts.push([sim.stance[i + 1].x, l.err]); }); return pts; };
    plot(plErr, { title: "Touch-down error (cm)", xr: [0, L], yr: [-Math.ceil(ex), Math.ceil(ex)], xfmt: (v) => fmt(v, 0), cur: ox, hl: [{ v: 0, color: css("--axis"), dash: false }], series: [{ pts: pe(sk), color: "#9a968e", w: 1.8, label: "stock" }, { pts: pe(d), color: css("--a"), w: 2.2, label: "dynamic" }] });
    const pt = (sim) => sim.S.filter((_, i) => i % 2 === 0).map((q) => [q.odo, deg(q.phi)]);
    const pm = Math.max(2, ...sk.S.map((q) => Math.abs(deg(q.phi))), ...d.S.map((q) => Math.abs(deg(q.phi))));
    plot(plPitch, { title: "Body pitch (°)", xr: [0, L], yr: [-Math.ceil(pm), Math.ceil(pm)], xfmt: (v) => fmt(v, 0), cur: ox, hl: [{ v: 0, color: css("--axis"), dash: false }], series: [{ pts: pt(sk), color: "#9a968e", w: 1.8, label: "stock" }, { pts: pt(d), color: css("--a"), w: 2.2, label: "dynamic" }] });
    const zser = LEGS.map((n) => { const pts = []; d.stance.forEach((q, i) => { pts.push([q.x, q.z[n]]); if (d.stance[i + 1]) pts.push([d.stance[i + 1].x, q.z[n]]); }); return { pts, color: COL[n], w: 2, label: n }; });
    const zs = d.stance.flatMap((q) => LEGS.map((n) => q.z[n]));
    plot(plZ, { title: "Stance height (cm)", xr: [0, L], yr: [Math.floor(Math.min(...zs, Z_DEF) - 0.5), Math.ceil(Math.max(...zs, Z_DEF) + 0.5)], xfmt: (v) => fmt(v, 0), cur: ox, hl: [{ v: Z_DEF, color: css("--axis"), dash: true }], series: zser });
  }

  function terrainMesh() {
    if (!view) return;
    const { THREE, stage } = view;
    if (mesh) { stage.scene.remove(mesh); mesh.geometry.dispose(); }
    const gz = Z_DEF + C.model.hipRise_cm - C.model.footRadius_cm, sh = new THREE.Shape(), gf = g();
    sh.moveTo(-25, gz - 3); for (let x = -25; x <= 95; x += 0.5) sh.lineTo(x, gz + gf(x) - 0.04); sh.lineTo(95, gz - 3); sh.closePath();
    const geo = new THREE.ExtrudeGeometry(sh, { depth: 46, bevelEnabled: false }); geo.rotateX(Math.PI / 2); geo.translate(0, 23, 0);
    mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: 0x4a443c, roughness: 0.95 })); stage.scene.add(mesh); stage.invalidate();
  }

  function draw() {
    const sim = cur(), s = at6(sim, t);
    drawSide(s); drawPlots(s);
    if (view) { const f = {}; for (const n of LEGS) f[n] = [C.creep.DEFAULT_X, s.f[n].yl, s.f[n].z]; view.feet(f); view.place(s.odo, 0, 0); view.lift(s.H - 17, s.phi); }
  }
  function frame0() { t = 0; draw(); view?.snap(); }

  simulate(); stats(); sync(); frame0();
  [side, plErr, plPitch, plZ].forEach((c) => hook(c, draw));
  (function loop(ts) {
    const dt = last ? Math.min(0.05, (ts - last) / 1000) : 0; last = ts;
    if (playing && vis) { t += dt * speed; if (t >= cur().T) t = 0; draw(); }
    requestAnimationFrame(loop);
  })(0);
  startView("#g6", "#g6-3d", (v) => { view = v; v.slewScale = speed; v.showSupport(false); v.stage.grid.visible = false; terrainMesh(); frame0(); }, { camPos: [6, -78, 26], target: [6, 0, -6], radius: 55 });
}

/* ------------------------------------------------------------------ start */
for (const f of [init1, init2, init3, init4, init5, init6]) { try { f(); } catch (e) { console.error(f.name, e); } }
paintRanges();
addEventListener("load", paintRanges);
initChrome();
