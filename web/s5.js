// Section 5: the CREEP gait replayed as a list of foot targets, with a slew-limited servo model.
import * as THREE from "three";
import { C } from "./constants.js";
import { legToTrunk, legCommands, physicalAngles, getInverse } from "./ik.js";
import { loadModel, buildRobot, makeStage, dot, label, lineObj, setLine } from "./rig.js";
import { creepStart } from "./s4.js";
import { $, bindRange, setText, fmt, fit, onRedraw } from "./ui.js";
import { jointLimits } from "./widgets.js";

const NAMES = C.legNames;

/** Quadruped.Creep(): the exact order of setLegPos calls and pauses, from the constants.  Returns timed events. */
function creepEvents(cycles) {
  const cr = C.creep, X = cr.DEFAULT_X, Z = cr.DEFAULT_Z, zl = C.legDefaults.Z_STEP_UP_HEIGHT, d = C.legDefaults.STEP_UP_DELAY;
  const start = creepStart(), cur = { A: start[0][1], B: start[1][1], C: start[2][1], D: start[3][1] };
  const stride = { A: [cr.Y_MIN, cr.Y_MAX], D: [cr.Y_MIN, cr.Y_MAX], B: [-cr.Y_MAX, -cr.Y_MIN], C: [-cr.Y_MAX, -cr.Y_MIN] };
  const ev = []; let t = 0;
  const set = (leg, y, z, label) => ev.push({ t, leg, target: [X, y, z], label });
  NAMES.forEach((n) => set(n, cur[n], Z, "start pose"));
  const swing = (n) => {
    const [from, to] = stride[n];
    set(n, from, zl, `leg ${n}: lift`); t += d;
    set(n, to, zl, `leg ${n}: swing forward`); t += d;
    set(n, to, Z, `leg ${n}: lower`); t += d;
    cur[n] = to;
  };
  const shift = () => { NAMES.forEach((n) => (cur[n] -= cr.totalShiftSize)); NAMES.forEach((n) => set(n, cur[n], Z, "shift: body moves forward over the planted feet")); };
  const gap = () => { t += 0.1; };
  for (let k = 0; k < cycles; k++) { swing("A"); gap(); shift(); gap(); swing("C"); gap(); swing("D"); gap(); shift(); gap(); swing("B"); gap(); }
  return { events: ev, duration: t };
}

/** Trot: diagonal pairs (A+C, then B+D) lift and swing together while the other pair pushes the body forward. */
function trotEvents(cycles) {
  const cr = C.creep, X = cr.DEFAULT_X, Z = cr.DEFAULT_Z, zl = C.legDefaults.Z_STEP_UP_HEIGHT, d = 0.12;
  const range = { A: [cr.Y_MIN, cr.Y_MAX], D: [cr.Y_MIN, cr.Y_MAX], B: [-cr.Y_MAX, -cr.Y_MIN], C: [-cr.Y_MAX, -cr.Y_MIN] };
  const P1 = ["A", "C"], P2 = ["B", "D"], ev = []; let t = 0;
  const set = (leg, y, z, label) => ev.push({ t, leg, target: [X, y, z], label });
  P1.forEach((n) => set(n, range[n][0], Z, "start pose")); P2.forEach((n) => set(n, range[n][1], Z, "start pose"));
  const half = (sw, st) => {
    const nm = "legs " + sw.join(" + ");
    sw.forEach((n) => set(n, range[n][0], zl, `${nm}: lift`)); t += d;
    sw.forEach((n) => set(n, range[n][1], zl, `${nm}: swing forward`)); st.forEach((n) => set(n, range[n][0], Z, `legs ${st.join(" + ")}: push the body forward`)); t += d;
    sw.forEach((n) => set(n, range[n][1], Z, `${nm}: lower`)); t += d + 0.05;
  };
  for (let k = 0; k < cycles; k++) { half(P1, P2); half(P2, P1); }
  return { events: ev, duration: t };
}

function hull(pts) {
  const p = [...pts].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (p.length < 3) return p;
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], hi = [];
  for (const q of p) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
  for (const q of p.reverse()) { while (hi.length >= 2 && cr(hi[hi.length - 2], hi[hi.length - 1], q) <= 0) hi.pop(); hi.push(q); }
  return lo.slice(0, -1).concat(hi.slice(0, -1));
}

export async function init() {
  const el = $("#s5-stage");
  const T = await loadModel();
  const stage = makeStage(el, { camPos: [50, -60, 42], target: [0, 0, -8], size: 600, radius: 36 });
  const groundZ = C.creep.DEFAULT_Z + C.model.hipRise_cm - C.model.footRadius_cm;
  stage.grid.position.z = groundZ;
  const robot = buildRobot(T, NAMES);
  stage.scene.add(robot.root);

  const MAXTRAIL = 500, trails = NAMES.map(() => {
    const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(MAXTRAIL * 3), 3)); g.setDrawRange(0, 0);
    const l = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0x3b82f6 })); l.frustumCulled = false; stage.scene.add(l); return { l, n: 0 };
  });
  const tmarks = []; const tmGeo = new THREE.SphereGeometry(0.45, 8, 6), tmMat = new THREE.MeshBasicMaterial({ color: 0xff8a1f });
  const polyGeo = new THREE.BufferGeometry(); polyGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(8 * 3 * 3), 3));
  const poly = new THREE.Mesh(polyGeo, new THREE.MeshBasicMaterial({ color: 0xff8a1f, transparent: true, opacity: 0.35, side: THREE.DoubleSide, depthWrite: false })); poly.frustumCulled = false; stage.scene.add(poly);
  const plGeo = new THREE.BufferGeometry(); plGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(12 * 3), 3));
  const polyLine = new THREE.LineLoop(plGeo, new THREE.LineBasicMaterial({ color: 0xff8a1f })); polyLine.frustumCulled = false; stage.scene.add(polyLine);
  // centre of mass: a white marker at body height, a dashed drop line, and its footprint on the ground
  const com = dot(0xffffff, 0.45, true); stage.scene.add(com);                 // the footprint (ground projection)
  const comBall = dot(0xffffff, 0.9, true); stage.scene.add(comBall);
  const comLine = lineObj(2, 0xffffff, { dashed: true, opacity: 0.9 }); stage.scene.add(comLine);
  const comTag = label("COM", "#ffffff", 4.2); stage.scene.add(comTag);
  const gauge = $("#s5-com");
  gauge.innerHTML = `<span class="mt">COM margin</span><div class="trk"><i class="zero"></i><b></b></div><span class="mv"></span>`;
  const gFill = gauge.querySelector("b"), gVal = gauge.querySelector(".mv");
  const tgtDots = NAMES.map(() => null);

  // ---- the twelve joint angles over the last few seconds, one panel per leg ----
  const JCOL = ["#ffc857", "#ff6a22", "#ffffff"], JN = ["Hip yaw", "Femur", "Knee bend"], WIN = 6;
  const acard = $("#s5-angles"); acard.classList.add("angcard");
  acard.innerHTML = `<div class="tk-head"><b>Joint angles, last ${WIN} seconds</b><span>12 joints</span></div>
    <div class="angkey">${JN.map((n, j) => `<span><i style="background:${JCOL[j]}"></i>${n}</span>`).join("")}<span class="sw"><i></i>foot in the air</span></div>
    <div class="angs">${NAMES.map((n) => `<div class="ap"><div class="ph"><b>Leg ${n}</b><span class="av">${JCOL.map((c) => `<em style="color:${c}">0°</em>`).join("")}</span></div><div class="pc"><canvas></canvas></div></div>`).join("")}</div>`;
  const hist = [];                                       // {t, a: [4][3] angles, air: [4]}
  const panels = [...acard.querySelectorAll(".ap")].map((root, i) => ({ root, cv: root.querySelector("canvas"), vals: [...root.querySelectorAll(".av em")], i }));
  function drawAngles(now) {
    panels.forEach(({ cv, i }) => {
      const { w, h, ctx } = fit(cv); ctx.clearRect(0, 0, w, h);
      const X = (t) => ((t - (now - WIN)) / WIN) * w, pad = 6;
      ctx.fillStyle = "rgba(255,106,34,0.16)";
      for (let k = 0, s0 = -1; k <= hist.length; k++) {
        const on = k < hist.length && hist[k].air[i];
        if (on && s0 < 0) s0 = k; else if (!on && s0 >= 0) { ctx.fillRect(X(hist[s0].t), 0, Math.max(1, X(hist[k - 1].t) - X(hist[s0].t)), h); s0 = -1; }
      }
      ctx.strokeStyle = "rgba(255,255,255,0.08)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2); ctx.stroke();
      for (let j = 0; j < 3; j++) {
        const [lo, hi] = jointLimits(i, j); ctx.strokeStyle = JCOL[j]; ctx.lineWidth = 1.8; ctx.lineJoin = "round"; ctx.beginPath();
        hist.forEach((q, k) => { const x = X(q.t), y = h - pad - Math.min(1, Math.max(0, (q.a[i][j] - lo) / (hi - lo))) * (h - 2 * pad); k ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
        ctx.stroke();
      }
    });
  }
  let lastSample = -1;
  function sampleAngles(dt, force) {
    const a = NAMES.map((n) => cur[n].slice()), air = NAMES.map((n) => prevLocal[n].z > C.creep.DEFAULT_Z + C.model.hipRise_cm + 1.5);
    if (dt > 0 && st.t - lastSample >= 0.04) { hist.push({ t: st.t, a, air }); lastSample = st.t; while (hist.length && hist[0].t < st.t - WIN) hist.shift(); }
    panels.forEach((p, i) => a[i].forEach((v, j) => setText(p.vals[j], fmt(v, 0) + "°")));
    if (dt > 0 || force) drawAngles(st.t);
  }
  onRedraw(acard, () => drawAngles(st.t));

  const GAITS = { creep: () => creepEvents(40), trot: () => trotEvents(60) };
  let gait = "creep", { events, duration } = GAITS.creep();
  const st = { t: 0, i: 0, playing: false, speed: 1, body: new THREE.Vector2(), label: "", margin: null, down: 0 };
  const cmd = {}, cur = {}, prevLocal = {};
  const maxStep = C.model.servoMaxDegPerSec;
  const v = new THREE.Vector3(), local = {};

  function reset() {
    st.t = 0; st.i = 0; st.body.set(0, 0); st.label = "start pose";
    const s = NAMES.map((n) => events.find((e) => e.label === "start pose" && e.leg === n).target);
    NAMES.forEach((n, k) => { const ph = physicalAngles(k, getInverse(...s[k])); cmd[n] = [ph.yaw, ph.femur, ph.knee]; cur[n] = cmd[n].slice(); robot.setAngles(n, ...cur[n], true); });
    st.i = events.findIndex((e) => e.label !== "start pose");   // the start-pose events are applied above
    hist.length = 0; lastSample = -1;
    trails.forEach((t) => { t.n = 0; t.l.geometry.setDrawRange(0, 0); });
    tmarks.splice(0).forEach((m) => stage.scene.remove(m));
    robot.root.position.set(0, 0, 0);
    NAMES.forEach((n) => { robot.footWorld(n, v); local[n] = v.clone(); prevLocal[n] = v.clone(); });
    frame(0, true);
  }

  function applyEvents() {
    while (st.i < events.length && events[st.i].t <= st.t) {
      const e = events[st.i++], k = NAMES.indexOf(e.leg), r = legCommands(k, ...e.target);
      st.label = e.label;
      if (r.ok) { const ph = physicalAngles(k, r.ik); cmd[e.leg] = [ph.yaw, ph.femur, ph.knee]; }   // else: not written, as in the robot code
      if (e.label !== "start pose") {
        const w = legToTrunk(e.leg, ...e.target), m = new THREE.Mesh(tmGeo, tmMat);
        m.position.set(w[0] + st.body.x, w[1] + st.body.y, w[2]); stage.scene.add(m); tmarks.push(m);
        if (tmarks.length > 60) stage.scene.remove(tmarks.shift());
      }
    }
  }

  function frame(dt, force) {
    // servos: each joint slews toward its command at the servo's no-load speed
    const step = maxStep * dt;
    let moving = false;
    NAMES.forEach((n) => {
      for (let j = 0; j < 3; j++) { const d = cmd[n][j] - cur[n][j]; if (Math.abs(d) > 1e-6) { cur[n][j] += Math.max(-step, Math.min(step, d)); moving = true; } }
      robot.setAngles(n, ...cur[n], true);
    });
    // body: planted feet (those low enough to carry weight) stay put, so the body moves the opposite way
    robot.root.position.set(st.body.x, st.body.y, 0);
    const contact = [];
    let dx = 0, dy = 0;
    NAMES.forEach((n) => {
      robot.footWorld(n, v); const lx = v.x - st.body.x, ly = v.y - st.body.y, lz = v.z;
      local[n].set(lx, ly, lz);
      if (lz <= C.creep.DEFAULT_Z + C.model.hipRise_cm + 1.5 && prevLocal[n].z <= C.creep.DEFAULT_Z + C.model.hipRise_cm + 1.5) { contact.push(n); dx += lx - prevLocal[n].x; dy += ly - prevLocal[n].y; }
    });
    if (contact.length && dt > 0) { st.body.x -= dx / contact.length; st.body.y -= dy / contact.length; robot.root.position.set(st.body.x, st.body.y, 0); }
    NAMES.forEach((n) => { robot.footWorld(n, v); prevLocal[n].set(v.x - st.body.x, v.y - st.body.y, v.z); });
    // trails, support polygon, body centre
    const feet = NAMES.map((n) => { robot.footWorld(n, v); return v.clone(); });
    if (dt > 0) NAMES.forEach((n, k) => { const t = trails[k]; if (t.n >= MAXTRAIL) { const arr = t.l.geometry.attributes.position.array; arr.copyWithin(0, 3); t.n = MAXTRAIL - 1; } t.l.geometry.attributes.position.setXYZ(t.n++, feet[k].x, feet[k].y, feet[k].z); t.l.geometry.attributes.position.needsUpdate = true; t.l.geometry.setDrawRange(0, t.n); });
    const down = NAMES.filter((n) => prevLocal[n].z <= C.creep.DEFAULT_Z + C.model.hipRise_cm + 1.5).map((n) => feet[NAMES.indexOf(n)]);
    const H = hull(down.map((f) => [f.x, f.y]));
    const gz = groundZ + 0.1, pa = polyGeo.attributes.position;
    for (let i = 0; i < 24; i++) pa.setXYZ(i, 0, 0, gz);
    for (let i = 1; i + 1 < H.length; i++) { pa.setXYZ(3 * (i - 1), H[0][0], H[0][1], gz); pa.setXYZ(3 * (i - 1) + 1, H[i][0], H[i][1], gz); pa.setXYZ(3 * (i - 1) + 2, H[i + 1][0], H[i + 1][1], gz); }
    pa.needsUpdate = true;
    H.slice(0, 12).forEach((p, i) => plGeo.attributes.position.setXYZ(i, p[0], p[1], gz));
    plGeo.attributes.position.needsUpdate = true; plGeo.setDrawRange(0, Math.min(H.length, 12));
    com.position.set(st.body.x, st.body.y, gz);
    const zc = 1.5; comBall.position.set(st.body.x, st.body.y, zc); comTag.position.set(st.body.x, st.body.y, zc + 3.2);
    setLine(comLine, [[st.body.x, st.body.y, zc], [st.body.x, st.body.y, gz]]);
    let margin = null;
    if (H.length >= 3) margin = Math.min(...H.map((p, i) => { const q = H[(i + 1) % H.length]; return ((q[0] - p[0]) * (st.body.y - p[1]) - (q[1] - p[1]) * (st.body.x - p[0])) / Math.hypot(q[0] - p[0], q[1] - p[1]); }));
    st.margin = margin; st.down = down.length;
    const inside = margin !== null && margin >= 0, tone = margin === null ? 0xf5b642 : inside ? 0xff8a1f : 0xff3b3b;
    poly.material.color.setHex(tone); polyLine.material.color.setHex(tone); com.material.color.setHex(inside || margin === null ? 0xffffff : 0xff6b6b);
    const lo = -6, hi = 10, zero = (0 - lo) / (hi - lo) * 100, pos = margin === null ? zero : (Math.min(hi, Math.max(lo, margin)) - lo) / (hi - lo) * 100;
    gFill.style.left = Math.min(zero, pos) + "%"; gFill.style.width = Math.abs(pos - zero) + "%"; gauge.classList.toggle("bad", margin !== null && !inside); gauge.classList.toggle("na", margin === null);
    setText(gVal, margin === null ? "needs 3 feet" : `${inside ? "inside" : "outside"} by ${fmt(Math.abs(margin), 1)} cm`);
    // camera follows the body
    stage.controls.target.lerp(new THREE.Vector3(st.body.x, st.body.y, -8), dt ? Math.min(1, dt * 4) : 1);
    stage.camera.position.x += (st.body.x - (stage.camera.position.x - stage.camera.position.x)) * 0; // (orbit keeps its own offset)
    stage.grid.position.set(Math.round(st.body.x / 5) * 5, Math.round(st.body.y / 5) * 5, groundZ);
    sampleAngles(dt, force);
    const s = $("#s5-status");
    s.className = "status " + (margin === null ? (gait === "trot" ? "ok" : "warn") : margin >= 0 ? "ok" : "bad");
    setText(s, `${st.label} · feet down: ${st.down}` + (margin === null ? (gait === "trot" ? " · two feet down: a trot balances while moving, so the polygon test does not apply" : " · fewer than three feet down") : ` · COM ${fmt(Math.abs(margin), 1)} cm ${margin >= 0 ? "inside" : "outside"} the support polygon`));
    return moving || force;
  }

  stage.animate = (dt) => {
    if (!st.playing) return false;
    const sdt = dt * st.speed;
    st.t += sdt; if (st.t > duration) { reset(); return true; }
    applyEvents(); frame(sdt);
    return true;
  };
  const play = $("#s5-play");
  play.addEventListener("click", () => { st.playing = !st.playing; play.textContent = st.playing ? "⏸ Pause" : "▶ Play"; });
  $("#s5-step").addEventListener("click", () => {      // jump to the next waypoint and let the servos settle
    st.playing = false; play.textContent = "▶ Play";
    const next = events.find((e, i) => i >= st.i);
    if (!next) return reset();
    st.t = next.t; applyEvents();
    for (let k = 0; k < 120; k++) frame(0.01);
    st.t = next.t; stage.invalidate();
  });
  document.querySelectorAll("input[name=s5gait]").forEach((r) => r.addEventListener("change", () => {
    if (!r.checked) return; gait = r.value; ({ events, duration } = GAITS[gait]()); reset(); stage.invalidate();
  }));
  $("#s5-restart").addEventListener("click", () => { reset(); stage.invalidate(); });
  bindRange($("#s5-speed"), $("#s5-speed-o"), 2, (x) => (st.speed = x));
  reset();
  window.__s5 = { st, events, duration, cur, cmd, robot, stage };
}
