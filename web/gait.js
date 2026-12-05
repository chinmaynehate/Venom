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

// Quadruped.Creep: swing A, shift, swing C, swing D, shift, swing B. Leg.StepInY = lift, swing, drop (STEP_UP_DELAY each).
function creepCycle(rec, st) {
  const c = C.creep, d = C.legDefaults.STEP_UP_DELAY, zUp = C.legDefaults.Z_STEP_UP_HEIGHT, shift = c.totalShiftSize;
  const stride = { A: [c.Y_MIN, c.Y_MAX], D: [c.Y_MIN, c.Y_MAX], B: [-c.Y_MAX, -c.Y_MIN], C: [-c.Y_MAX, -c.Y_MIN] };
  let t = 0;
  const swing = (n) => {
    const [a, b] = stride[n];
    rec.cmd(t, n, a, zUp, d); t += d;
    rec.cmd(t, n, b, zUp, d); t += d;
    rec.cmd(t, n, b, Z_DEF, d); t += d;
    st[n] = b;
  };
  const pause = () => { t += 0.1; };
  const shiftAll = () => { for (const n of LEGS) { st[n] -= shift; rec.cmd(t, n, st[n], Z_DEF, SHIFT_DUR); } t += SHIFT_DUR; };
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

const N_S = 400;
function build(gait) {
  const rec = recorder();
  let T, x;
  if (gait === "creep") {
    const c = C.creep, st = { A: c.Y_MIN, B: -c.Y_MIN, C: -c.Y_MEAN, D: c.Y_MEAN };
    rec.init(st); creepCycle(rec, st); rec.start(); T = creepCycle(rec, st); x = c.DEFAULT_X;
  } else {
    const c = C.trot;
    rec.init({ A: c.Y_MIN, B: c.Y_MIN, C: -c.Y_MAX, D: -c.Y_MAX }); trotCycle(rec); rec.start(); T = trotCycle(rec); x = c.DEFAULT_X;
  }
  rec.finish(T);
  const tl = { gait, T, x, keys: rec.keys, S: [], adv: 0, duty: {}, minFeet: 4, minMargin: Infinity };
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
    if (i < N_S) {
      for (const n of LEGS) if (!s.f[n].up) planted[n]++;
      tl.minFeet = Math.min(tl.minFeet, s.np);
      if (s.np >= 3) tl.minMargin = Math.min(tl.minMargin, s.m);
    }
    tl.S.push(s); prev = s;
  }
  tl.adv = odo;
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

/* ------------------------------------------------------------------ 1. which feet are down */

function init1() {
  const tls = { creep: build("creep"), trot: build("trot") };
  let gait = "creep", t = 0, playing = !matchMedia("(prefers-reduced-motion: reduce)").matches, loops = 0, speed = 1, visible = true, last = 0;
  const top = $("#g1-top"), diag = $("#g1-diag"), mar = $("#g1-margin"), btn = $("#g1-play");
  const sT = bindRange($("#g1-t"), $("#g1-t-o"), 2, (v) => { t = v * tls[gait].T; playing = false; sync(); draw(); });
  const sS = bindRange($("#g1-speed"), $("#g1-speed-o"), 2, (v) => { speed = v; });
  $("#g1-t-o").value = "0.00";
  const tOut = $("#g1-t-o");
  const sync = () => { btn.textContent = playing ? "❚❚ Pause" : "▶ Play"; };
  btn.addEventListener("click", () => { playing = !playing; sync(); });
  $$('input[name="g1gait"]').forEach((r) => r.addEventListener("change", () => { gait = r.value; t = 0; loops = 0; stats(); draw(); }));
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
    const od = odoAt(tl, s.t) + loops * tl.adv;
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
    drawTop(tl, s); drawDiag(tl, s); drawMargin(tl, s);
    const down = LEGS.filter((n) => !s.f[n].up).join(" ");
    const lifted = LEGS.filter((n) => s.f[n].up).join(" ") || "none";
    $("#g1-status").textContent = s.np >= 3
      ? `${s.np} feet down (${down}), centre of mass ${fmt(s.m, 1)} cm ${s.m >= 0 ? "inside" : "outside"} the support polygon. In the air: ${lifted}.`
      : `${s.np} feet down (${down}): the centre of mass sits ${fmt(-s.m, 1)} cm from the line between them, so the gait balances dynamically. In the air: ${lifted}.`;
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
}

/* ------------------------------------------------------------------ 2. turning */

function init2() {
  const path = $("#g2-path"), bars = $("#g2-bars");
  const cr = C.creep, K = Math.abs(legToTrunk("A", cr.DEFAULT_X, 1, Z_DEF)[0] - legToTrunk("A", cr.DEFAULT_X, 0, Z_DEF)[0]);   // body advance per cm of leg-frame y
  const W = legToTrunk("A", cr.DEFAULT_X, 0, Z_DEF)[1] - legToTrunk("D", cr.DEFAULT_X, 0, Z_DEF)[1];                          // lateral spacing of the left and right feet
  const full = 2 * cr.totalShiftSize * K;                                                                                      // advance per cycle, straight
  let turn = -0.4;
  const ctl = bindRange($("#g2-turn"), $("#g2-turn-o"), 2, (v) => { turn = v; draw(); });

  function draw() {
    const eff = Math.min(Math.abs(turn), cr.MAX_TURN_FACTOR), inner = 1 - eff;
    const sl = turn < 0 ? inner : 1, sr = turn > 0 ? inner : 1;               // CreepTurn: scale on the inside legs
    const L = full * sl, R = full * sr, dth = (R - L) / W;                    // turns toward the shorter side (left is +)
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
    const st = $("#g2-status");
    st.className = "status " + (Math.abs(turn) > cr.MAX_TURN_FACTOR ? "warn" : "ok");
    st.textContent = Math.abs(turn) > cr.MAX_TURN_FACTOR
      ? `|turn| above ${cr.MAX_TURN_FACTOR}: CreepTurn caps it at ${cr.MAX_TURN_FACTOR}, so the inside legs still stride ${fmt((1 - cr.MAX_TURN_FACTOR) * 100, 0)}% of full.`
      : turn === 0 ? "Both sides stride the same: straight line." : `${turn < 0 ? "Left" : "Right"} legs stride ${fmt(inner * 100, 0)}% of full; the robot turns ${turn < 0 ? "left" : "right"}.`;
  }
  [path, bars].forEach((c) => hook(c, draw));
  draw();
}

/* ------------------------------------------------------------------ 3. joint angles */

const jointAngles = (x, y, z) => { const r = getInverse(x, y, z); return r.ok ? [r.th1, r.th2, r.th3 - 90] : null; };   // yaw, femur, knee bend (as widgets.js)
const NAMES = ["Hip yaw", "Femur", "Knee bend"], IDS = ["yaw", "femur", "knee"];

function init3() {
  const tls = { creep: build("creep"), trot: build("trot") };
  let gait = "creep", leg = 0, tf = 0.3;
  const pathC = $("#g3-path"), plots = IDS.map((i) => $("#g3-" + i));
  $("#g3-max").textContent = String(Math.round(SERVO_MAX));
  bindRange($("#g3-t"), $("#g3-t-o"), 2, (v) => { tf = v; draw(); });
  $$('input[name="g3gait"]').forEach((r) => r.addEventListener("change", () => { gait = r.value; draw(); }));
  $("#g3-leg").addEventListener("change", (e) => { leg = +e.target.value; draw(); });

  function draw() {
    const tl = tls[gait], n = LEGS[leg], N = 240, T = tl.T;
    const data = Array.from({ length: N + 1 }, (_, i) => { const t = (T * i) / N, p = at(tl.keys, n, t); return { t, y: p.y, z: p.z, a: jointAngles(tl.x, p.y, p.z) }; });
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

function init4() {
  const el = { path: $("#g4-path"), y: $("#g4-y"), z: $("#g4-z"), rate: $("#g4-rate") };
  $("#g4-max").textContent = String(Math.round(SERVO_MAX));
  const p = { N: 8, dc: 0.8, stroke: 12, ht: 3.5, T: 2 };
  bindRange($("#g4-n"), $("#g4-n-o"), 0, (v) => { p.N = v; draw(); });
  bindRange($("#g4-dc"), $("#g4-dc-o"), 2, (v) => { p.dc = v; draw(); });
  bindRange($("#g4-stroke"), $("#g4-stroke-o"), 1, (v) => { p.stroke = v; draw(); });
  bindRange($("#g4-ht"), $("#g4-ht-o"), 1, (v) => { p.ht = v; draw(); });
  bindRange($("#g4-T"), $("#g4-T-o"), 1, (v) => { p.T = v; draw(); });
  let cache = { key: "", fy: null, fz: null };

  function peakRate(pathFn, n) {
    let peak = 0, prev = null, bad = 0, spd = 0, pp = null;
    for (let i = 0; i <= n; i++) {
      const [y, z] = pathFn(i / n), a = jointAngles(X_FOOT, y, z);
      if (!a) { bad++; prev = null; pp = null; continue; }
      if (prev) for (let j = 0; j < 3; j++) peak = Math.max(peak, Math.abs(a[j] - prev[j]) / (p.T / n));
      if (pp) spd = Math.max(spd, Math.hypot(y - pp[0], z - pp[1]) / (p.T / n));
      prev = a; pp = [y, z];
    }
    return { peak, bad, spd };
  }

  function draw() {
    const pr = proto(p), key = `${p.dc}|${p.stroke}|${p.ht}`;
    if (cache.key !== key) cache = { key, fy: coeffs(pr.fy, 40), fz: coeffs(pr.fz, 40) };
    const sy = cache.fy(p.N), sz = cache.fz(p.N), box = boxPath(p);
    const NP = 400;
    // path view
    const { w, h, ctx } = fit(el.path); ctx.clearRect(0, 0, w, h);
    const y0 = -p.stroke / 2 - 2.5, y1 = p.stroke / 2 + 2.5, z0 = Z0 - 2, z1 = Z0 + p.ht + 2.5, pad = 34;
    const sc = Math.min((w - 2 * pad) / (y1 - y0), (h - 2 * pad) / (z1 - z0));
    const P = (y, z) => [w / 2 + (y - (y0 + y1) / 2) * sc, h / 2 - (z - (z0 + z1) / 2) * sc];
    ctx.strokeStyle = css("--grid"); ctx.lineWidth = 1;
    for (let g = Math.ceil(y0); g <= y1; g++) { const [a] = P(g, 0); ctx.beginPath(); ctx.moveTo(a, 0); ctx.lineTo(a, h); ctx.stroke(); }
    for (let g = Math.ceil(z0); g <= z1; g++) { const [, b] = P(0, g); ctx.beginPath(); ctx.moveTo(0, b); ctx.lineTo(w, b); ctx.stroke(); }
    const line = (fn, col, lw, dash) => { ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath(); for (let i = 0; i <= NP; i++) { const [y, z] = fn(i / NP); const [a, b] = P(y, z); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); } ctx.stroke(); ctx.setLineDash([]); };
    line(box, css("--muted"), 2.5, [6, 5]);
    line((t) => [pr.fy(t), pr.fz(t)], css("--fg"), 1.5);
    line((t) => [sy(t), sz(t)], css("--a"), 3.5);
    ctx.fillStyle = css("--a");
    for (let i = 0; i < 40; i++) { const t = i / 40, [a, b] = P(sy(t), sz(t)); ctx.beginPath(); ctx.arc(a, b, 3.6, 0, 7); ctx.fill(); }
    ctx.fillStyle = css("--muted"); ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left";
    ctx.fillText("leg A, leg frame: forward y (cm) → , height z (cm) ↑ · stance runs right to left", 12, h - 12);

    // time plots
    const tgY = series(pr.fy, 0, 1, NP), seY = series(sy, 0, 1, NP), tgZ = series(pr.fz, 0, 1, NP), seZ = series(sz, 0, 1, NP);
    const tf = (v) => fmt(v * p.T, 1) + " s";
    plot(el.y, { title: "Forward y (cm)", xr: [0, 1], yr: [-p.stroke / 2 - 3, p.stroke / 2 + 3], xfmt: tf, series: [{ pts: tgY, color: css("--fg"), w: 1.4, dash: [4, 3], label: "target" }, { pts: seY, color: css("--a"), w: 2.4, label: `${p.N} harmonics` }] });
    plot(el.z, { title: "Height z (cm)", xr: [0, 1], yr: [Z0 - 1.5, Z0 + p.ht + 1.5], xfmt: tf, series: [{ pts: tgZ, color: css("--fg"), w: 1.4, dash: [4, 3], label: "target" }, { pts: seZ, color: css("--a"), w: 2.4, label: `${p.N} harmonics` }] });
    const jr = [1, 2].map((j) => series((t) => { const a = jointAngles(X_FOOT, sy(t), sz(t)), b = jointAngles(X_FOOT, sy(t + 1e-3), sz(t + 1e-3)); return a && b ? ((b[j] - a[j]) / (1e-3 * p.T)) : NaN; }, 0, 0.999, NP));
    const lim = SERVO_MAX, peakJ = Math.max(...jr.flat().map((q) => (Number.isFinite(q[1]) ? Math.abs(q[1]) : 0)));
    const ext = Math.max(lim * 1.15, peakJ * 1.1);
    plot(el.rate, { title: "Joint rate (°/s)", xr: [0, 1], yr: [-ext, ext], xfmt: tf, yfmt: (v) => fmt(v, 0), hl: [{ v: lim, color: BAD }, { v: -lim, color: BAD }, { v: 0, color: css("--axis"), dash: false }],
      series: [{ pts: jr[0], color: COL.B, w: 2, label: "femur" }, { pts: jr[1], color: COL.D, w: 2, label: "knee" }] });

    // numbers
    let err = 0;
    for (let i = 0; i <= 1000; i++) { const t = i / 1000; err = Math.max(err, Math.hypot(sy(t) - pr.fy(t), sz(t) - pr.fz(t))); }
    setText($("#g4-s-err"), fmt(err, 2));
    const rb = peakRate((t) => box(t), 600), rf = peakRate((t) => [sy(t), sz(t)], 600);
    const bb = $("#g4-s-box"), bf = $("#g4-s-fou");
    setText(bb, `${fmt(rb.peak, 0)}°/s`); bb.className = rb.peak > SERVO_MAX ? "bad" : "";
    setText(bf, `${fmt(rf.peak, 0)}°/s`); bf.className = rf.peak > SERVO_MAX ? "bad" : "";
    setText($("#g4-s-unreach"), rf.bad ? `${rf.bad} of 601 targets unreachable` : "all targets reachable");
    setText($("#g4-s-spd"), fmt(rf.spd, 1));
  }
  Object.values(el).forEach((c) => hook(c, draw));
  draw();
}

/* ------------------------------------------------------------------ start */
for (const f of [init1, init2, init3, init4]) { try { f(); } catch (e) { console.error(f.name, e); } }
paintRanges();
addEventListener("load", paintRanges);
initChrome();
