// mascot.js -- the big Venom at the top of each page: a cartoon of what the page is about.
//   ik        : a detective. Pokes each foot target, nods when the angles solve, then reaches for one that is too far.
//   gait      : bouncy creep, trot and a twirl, with dust where the feet land and a word or two of commentary.
//   terrain   : leans into a slope, hops a staircase, tiptoes over gravel.
//   modelling : a scan line turns the solid model into wireframe, the physics boxes pop in, then drop test and shoves.
//   results   : runs the benchmark scenarios and does a victory hop after each one.
//   journey   : rebuilds itself through the project's history: parts fly on and snap in.
// On top of that every page has a pool of freestyle gags (backflip, wave,
// play dead, sneeze, ...) that break every rule of the real robot: joint limits off, legs that grow, flips.
// The pose is real: ik.js for the legs, playsim.js for the walking. The cartoon part is squash and stretch, overshoot,
// dust, speech bubbles and timing, all in this file.
import * as THREE from "three";
import { getInverse, physicalAngles, legCommands, trunkToLeg, legToTrunk, LINKS } from "./ik.js";
import { loadModel, buildRobot, makeStage, lineObj, setLine, dot } from "./rig.js";
import { createSim, LEGS } from "./playsim.js";
import { makeGround } from "./groundmesh.js";

const ALT = {
  ik: "The Venom robot playing detective: poking foot targets, solving the angles, then failing to reach one. Drag to rotate.",
  gait: "The Venom robot trotting in place with a bounce, then twirling. Drag to rotate.",
  terrain: "The Venom robot leaning into a slope, hopping up stairs and tiptoeing over gravel. Drag to rotate.",
  modelling: "The Venom robot turning from a solid model into a wireframe, then being dropped and shoved. Drag to rotate.",
  results: "The Venom robot running benchmark scenarios and celebrating each one. Drag to rotate.",
  journey: "The Venom robot being rebuilt through its history: aluminium frame, flat plate, assembly, balloon feet, simulation. Drag to rotate.",
};
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const lerp = (a, b, t) => a + (b - a) * t;
const ease = (t) => (t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2);
const outBack = (t) => { const c1 = 2.2, c3 = c1 + 1; return 1 + c3 * Math.pow(t - 1, 3) + c1 * Math.pow(t - 1, 2); };   // overshoots, then settles

/** Find (or make) the hero stage: on the tab pages it is added behind the page header. */
function mount() {
  let el = document.getElementById("hero-stage"), host;
  if (!el) {
    const header = document.querySelector("header.tab-head, header.top, header.jy-title");
    if (!header) return null;
    host = document.createElement("div"); host.className = "mascot-band";
    header.before(host); host.append(header);
    el = document.createElement("div"); el.className = "hero-stage"; el.id = "hero-stage"; el.setAttribute("role", "img");
    host.prepend(el);
  } else host = el.parentElement;
  return { el, host };
}

export async function initMascot(kind) {
  const m = mount(); if (!m) return;
  m.el.setAttribute("aria-label", ALT[kind] || ALT.ik); m.el.classList.add("mascot");
  const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;
  const T = await loadModel();

  const stage = makeStage(m.el, { camPos: [64, -54, 30], target: [-5, 0, -6], fov: 28, radius: 41, size: 400 });
  stage.grid.visible = false;
  const ctl = stage.controls;
  ctl.enableZoom = false; ctl.enablePan = false; ctl.minPolarAngle = 0.9; ctl.maxPolarAngle = 1.55;
  stage.renderer.localClippingEnabled = true;

  // world (ground at z = 0, lowered so the standing body sits where the hero's body does) > squash (pivot on the ground) > robot
  const world = new THREE.Group(); stage.scene.add(world);
  const ref = createSim(), STAND = ref.z;
  world.position.z = -STAND;
  const squashG = new THREE.Group(); world.add(squashG);
  const robot = buildRobot(T, LEGS, { legColor: 0xff7a2e });
  squashG.add(robot.root);
  const bots = [robot];
  const stand = Object.fromEntries(LEGS.map((n) => [n, ref.legs[n].world.slice()]));

  const grid = new THREE.GridHelper(300, 60, 0x888888, 0x888888);
  grid.rotation.x = Math.PI / 2; grid.material.transparent = true; grid.material.opacity = 0.28; grid.position.z = 0.02; world.add(grid);

  // ---- readout chip and speech bubble ----
  const chip = document.createElement("div"); chip.className = "mascot-chip"; chip.setAttribute("aria-hidden", "true");
  const label = document.createElement("b"), sub = document.createElement("span"), dots = document.createElement("span");
  dots.className = "feet"; dots.innerHTML = LEGS.map((n) => `<i data-leg="${n}">${n}</i>`).join("");
  chip.append(label, sub, dots); m.host.appendChild(chip);
  const feetEls = Object.fromEntries(LEGS.map((n) => [n, dots.querySelector(`[data-leg=${n}]`)]));
  const say = (l, s, showFeet = false) => { if (label.textContent !== l) label.textContent = l; if (sub.textContent !== s) sub.textContent = s; dots.hidden = !showFeet; };

  const bub = document.createElement("div"); bub.className = "mascot-bubble"; bub.hidden = true; bub.setAttribute("aria-hidden", "true"); m.el.appendChild(bub);
  let bubLeft = 0;
  const bubble = (text, secs = 1.8, cls = "") => {
    bub.textContent = text; bub.className = "mascot-bubble " + cls; bub.hidden = false;
    bub.style.animation = "none"; void bub.offsetWidth; bub.style.animation = ""; bubLeft = secs;
  };
  const pv = new THREE.Vector3();
  function placeBubble(dt) {
    if (bubLeft <= 0) { if (!bub.hidden) bub.hidden = true; return; }
    bubLeft -= dt;
    pv.setFromMatrixPosition(robot.trunk.matrixWorld); pv.z += 11; pv.project(stage.camera);
    bub.style.left = ((pv.x * 0.5 + 0.5) * m.el.clientWidth).toFixed(0) + "px";
    bub.style.top = ((-pv.y * 0.5 + 0.5) * m.el.clientHeight).toFixed(0) + "px";
  }

  // ---- squash and stretch: a spring on the body's height, pivoting on the ground ----
  let bob = 0;                                                      // an extra, steady squash (the walkers' stride bounce)
  const sq = { s: 0, v: 0 };                                       // s > 0 squashes, s < 0 stretches
  const kick = (a) => { sq.v += a; };
  function stepSquash(dt) {
    let t = dt;
    while (t > 1e-6) { const h = Math.min(t, 1 / 120); sq.v += (-240 * sq.s - 12 * sq.v) * h; sq.s += sq.v * h; t -= h; }
    const s = clamp(sq.s + bob, -0.3, 0.4);
    squashG.scale.set(1 + 0.45 * s, 1 + 0.45 * s, 1 - s);
  }

  // ---- dust puffs where feet land ----
  const puffs = Array.from({ length: 16 }, () => {
    const mesh = new THREE.Mesh(new THREE.SphereGeometry(0.9, 10, 8), new THREE.MeshBasicMaterial({ color: 0xd9cfc0, transparent: true, opacity: 0, depthWrite: false }));
    mesh.visible = false; world.add(mesh); return { mesh, life: 0, x: 0, y: 0, z: 0 };
  });
  const puff = (x, y, z = 0.6, n = 1) => {
    for (let i = 0; i < n; i++) {
      const p = puffs.find((q) => q.life <= 0); if (!p) return;
      p.life = 0.55; p.x = x + (n > 1 ? Math.cos(i * 2.4) * 5 : 0); p.y = y + (n > 1 ? Math.sin(i * 2.4) * 5 : 0); p.z = z; p.mesh.visible = true;
    }
  };
  function stepPuffs(dt, ox = 0, oy = 0) {
    for (const p of puffs) {
      if (p.life <= 0) continue; p.life -= dt;
      const k = 1 - clamp(p.life / 0.55, 0, 1);
      p.mesh.position.set(p.x - ox, p.y - oy, p.z + k * 2); p.mesh.scale.setScalar(0.6 + k * 2.4); p.mesh.material.opacity = 0.5 * (1 - k);
      if (p.life <= 0) p.mesh.visible = false;
    }
  }

  // ---- pose helpers (they drive every robot in `bots`) ----
  const qa = new THREE.Quaternion(), inv = new THREE.Quaternion(), v = new THREE.Vector3(), e = new THREE.Euler(), m4 = new THREE.Matrix4();
  const setAngles = (n, a, b, c) => bots.forEach((r) => r.setAngles(n, a, b, c, true));
  const setBody = (pos, quat) => bots.forEach((r) => { r.root.position.copy(pos); r.root.quaternion.copy(quat); });
  /** Body at `pos` with orientation `quat`, feet planted at `feet` (world, cm): angles by the page's IK. */
  function poseFeet(pos, quat, feet) {
    setBody(pos, quat); inv.copy(quat).invert();
    LEGS.forEach((n, i) => {
      const f = feet[n]; v.set(f[0] - pos.x, f[1] - pos.y, f[2] - pos.z).applyQuaternion(inv);
      const t = trunkToLeg(n, v.x, v.y, v.z), r = legCommands(i, t[0], t[1], t[2]);
      if (r.ok) { const p = physicalAngles(i, r.ik); setAngles(n, p.yaw, p.femur, p.knee); }
    });
  }
  const pos0 = new THREE.Vector3();
  const setRoot = (z = STAND, rx = 0, ry = 0, rz = 0) => setBody(pos0.set(0, 0, z), qa.setFromEuler(e.set(rx, ry, rz, "ZYX")));
  const standPose = (z = STAND, rx = 0, ry = 0, rz = 0, feet = stand) => poseFeet(pos0.set(0, 0, z), qa.setFromEuler(e.set(rx, ry, rz, "ZYX")).clone(), feet);
  /** Show what a playsim walker is doing. `follow`: the walker really moves through the world (terrain). */
  function showSim(sim, follow = false) {
    squashG.position.set(follow ? sim.x : 0, follow ? sim.y : 0, 0);
    pos0.set(0, 0, sim.z);
    const R = sim.R; m4.set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1);
    qa.setFromRotationMatrix(m4); setBody(pos0, qa);
    LEGS.forEach((n) => setAngles(n, ...sim.angles[n]));
  }
  const runSim = (sim, dt) => { let t = dt; while (t > 1e-6) { const s = Math.min(t, 1 / 90); sim.step(s); t -= s; } };
  /** A hop: crouch, jump, land with a squash and dust. Returns { lift, done } and drives the squash spring. */
  function hopper() {
    let t = 0, state = 0;
    return (dt, ox = 0, oy = 0) => {
      t += dt; let lift = 0;
      if (t < 0.2) { if (state === 0) { state = 1; kick(1.2); } }
      else if (t < 0.62) { if (state === 1) { state = 2; kick(-2.4); } lift = 7 * Math.sin(Math.PI * (t - 0.2) / 0.42); }
      else if (state === 2) { state = 3; kick(2.6); puff(ox, oy, 0.6, 6); }
      return { lift, done: t > 1.0 };
    };
  }


  // ---- eyes: removed; eyeFx stays as a no-op hook ----
  const eyeFx = { mode: "normal", closed: 0 };
  const eyes = [];                                                  // eyes removed (looked bad): kept as an empty list so the gag hooks stay harmless
  const ptr = { x: 0, y: 0, at: -1e9 };
  addEventListener("pointermove", (ev) => { ptr.x = ev.clientX; ptr.y = ev.clientY; ptr.at = performance.now(); }, { passive: true });
  const eq = new THREE.Quaternion(), ew = new THREE.Vector3(), ed = new THREE.Vector3(), ray = new THREE.Vector3(), wander = new THREE.Vector2();
  let blinkAt = 2, blink = 0, wanderAt = 0;
  function stepEyes(dt) {
    const now = performance.now(), rc = m.el.getBoundingClientRect();
    blinkAt -= dt; if (blinkAt <= 0) { blink = 0.14; blinkAt = 2.5 + Math.random() * 3.5; }
    blink = Math.max(0, blink - dt);
    const closed = Math.max(eyeFx.closed, blink > 0 ? 1 : 0);
    robot.trunk.getWorldQuaternion(eq).invert();
    let nx, ny;
    if (now - ptr.at < 3500 && rc.width) { nx = ((ptr.x - rc.left) / rc.width) * 2 - 1; ny = -(((ptr.y - rc.top) / rc.height) * 2 - 1); }
    else { wanderAt -= dt; if (wanderAt <= 0) { wander.set((Math.random() * 2 - 1) * 0.7, (Math.random() * 2 - 1) * 0.5); wanderAt = 1 + Math.random() * 2; } nx = wander.x; ny = wander.y; }
    const wide = eyeFx.mode === "wide" ? 1.25 : 1;
    eyes.forEach((E, i) => {
      E.g.updateWorldMatrix(true, false); ew.setFromMatrixPosition(E.g.matrixWorld);
      ray.set(nx, ny, 0.5).unproject(stage.camera).sub(stage.camera.position).normalize();
      ed.copy(stage.camera.position).addScaledVector(ray, ew.distanceTo(stage.camera.position)).sub(ew).normalize().applyQuaternion(eq);
      if (eyeFx.mode === "dizzy") { const a = now / 90 + i * 1.3; ed.set(0.6, Math.cos(a), Math.sin(a)).normalize(); }
      E.d.lerp(ed, 1 - Math.exp(-14 * dt));
      E.pupil.position.copy(E.d).setLength(E.r * 0.56);
      E.lid += (closed - E.lid) * (1 - Math.exp(-30 * dt));
      E.g.scale.set(wide, wide, wide * (1 - 0.88 * E.lid));
    });
  }

  // ---- freestyle gags: poses that ignore the real robot's limits ----
  // A gag returns body offsets (dx dy dz, rx ry rz) and leg-frame foot targets; joint limits are off and unreachable targets are stretched to.
  const baseLeg = Object.fromEntries(LEGS.map((n) => [n, trunkToLeg(n, stand[n][0], stand[n][1], stand[n][2] - STAND)]));
  const angOf = (n, p, L = LINKS) => { const r = getInverse(p[0], p[1], p[2], L); return r.ok ? [r.th1, r.th2, r.th3 - 90] : null; };   // no servo clamp
  const nearest = (n, p) => {
    if (angOf(n, p)) return p;
    const b = baseLeg[n]; let lo = 0, hi = 1;
    for (let i = 0; i < 14; i++) { const k = (lo + hi) / 2; angOf(n, [b[0] + (p[0] - b[0]) * k, b[1] + (p[1] - b[1]) * k, b[2] + (p[2] - b[2]) * k]) ? (lo = k) : (hi = k); }
    return [b[0] + (p[0] - b[0]) * lo, b[1] + (p[1] - b[1]) * lo, b[2] + (p[2] - b[2]) * lo];
  };
  const at = (n, dx = 0, dy = 0, dz = 0) => [baseLeg[n][0] + dx, baseLeg[n][1] + dy, baseLeg[n][2] + dz];
  const all = (fn) => Object.fromEntries(LEGS.map((n, i) => [n, fn(n, i)]));
  const tuck = (n) => [baseLeg[n][0] * 0.55, baseLeg[n][1] * 0.8, -6.5];
  const S = { ang: {}, pos: new THREE.Vector3(), quat: new THREE.Quaternion() };
  const readPose = (P) => { LEGS.forEach((n) => { const L = robot.legs[n]; P.ang[n] = (L.cur || L.goal || [0, 0, 0]).slice(); }); P.pos.copy(robot.root.position); P.quat.copy(robot.root.quaternion); };
  const applyPose = (P) => { LEGS.forEach((n) => setAngles(n, ...P.ang[n])); setBody(P.pos, P.quat); };
  const gpuff = (dx, dy, z, n) => puff(squashG.position.x + S.pos.x + dx, squashG.position.y + S.pos.y + dy, z, n);
  const GAGS = {
    wave:     { title: "hello!", dur: 3.2, f: (t, once) => { once("a", () => bubble("hi!", 1.4)); const w = t > 0.5 ? Math.sin(t * 15) * 4.5 : 0; return { rz: 0.28, dz: 1.5, legs: { A: at("A", 6, 7 + w, 12) }, eyes: "wide" }; } },
    dance:    { title: "dance break", dur: 4.6, f: (t, once) => { once("a", () => bubble("♪  ♫", 4)); const b = Math.sin(t * 7); return { rz: 0.3 * Math.sin(t * 3.5), dz: 1.2 * Math.abs(b), rx: 0.08 * Math.sin(t * 3.5), legs: all((n, i) => at(n, 0, 0, 3.4 * Math.max(0, Math.sin(t * 7 + i * Math.PI / 2)))) }; } },
    backflip: { title: "backflip", dur: 1.9, f: (t, once) => {
      once("c", () => { kick(1.0); bubble("watch this!", 0.9); });
      const u = clamp((t - 0.4) / 0.8, 0, 1), air = t > 0.4 && t < 1.2;
      if (t > 1.2) once("l", () => { kick(3.0); gpuff(0, 0, 0.6, 8); bubble("ta-da!", 1.0, "ok"); });
      return { ry: -2 * Math.PI * ease(u), dz: air ? 20 * Math.sin(Math.PI * u) : (t < 0.4 ? -2.2 * Math.sin(Math.PI * t / 0.4) : 0), kp: 60, k: 30, legs: air ? all(tuck) : null, eyes: air ? "wide" : "normal" }; } },
    spin:     { title: "spin jump", dur: 2.4, f: (t, once) => {
      once("c", () => { kick(1.0); bubble("wheee!", 1.1); });
      const u = clamp((t - 0.35) / 0.9, 0, 1), air = t > 0.35 && t < 1.25;
      if (t > 1.25) once("l", () => { kick(2.8); gpuff(0, 0, 0.6, 8); bubble("whoa…", 1.1); });
      return { rz: 4 * Math.PI * ease(u), dz: air ? 12 * Math.sin(Math.PI * u) : 0, kp: 60, k: 30, legs: air ? all((n) => at(n, 2, 0, 5)) : null, eyes: t > 1.25 ? "dizzy" : "normal" }; } },
    dead:     { title: "playing dead", dur: 5.2, f: (t, once) => {
      const down = ease(clamp(t / 0.8, 0, 1)), up = ease(clamp((t - 3.7) / 0.6, 0, 1)), r = down * (1 - up);
      once("a", () => bubble("x_x", 2.2, "bad")); if (t > 3.4) once("b", () => { bubble("boo!", 1.0); kick(-2.2); });
      const twitch = t > 1.8 && t < 3.0 ? Math.sin(t * 22) * 1.6 : 0;
      return { rx: Math.PI * r, dz: -(STAND - 5.5) * r + (t > 3.7 && t < 4.4 ? 7 * Math.sin(Math.PI * (t - 3.7) / 0.7) : 0), kp: 40, legs: twitch ? { B: at("B", twitch, twitch, 0) } : null, closed: t > 0.6 && t < 3.4 ? 1 : 0 }; } },
    sneeze:   { title: "a-choo", dur: 3.0, f: (t, once) => {
      once("a", () => bubble("ah… ah…", 1.5)); const go = t > 1.5;
      if (go) once("b", () => { kick(-2.0); gpuff(-6, 0, 1.5, 5); bubble("ACHOO!", 1.2, "ok"); });
      return { dz: t < 1.5 ? -2.5 * ease(t / 1.5) : 0, ry: t < 1.5 ? -0.18 * ease(t / 1.5) : 0.25 * Math.exp(-(t - 1.5) * 7), dx: go ? -5 * Math.exp(-(t - 1.5) * 4) : 0, closed: t > 0.9 && t < 1.8 ? 1 : 0, eyes: go ? "wide" : "normal", k: 40, kp: 50 }; } },
    pogo:     { title: "pogo", dur: 3.4, f: (t, once) => {
      once("a", () => bubble("boing boing", 2.6)); const ph = (t % 1.1) / 1.1, air = t < 3.3 && ph > 0.1 && ph < 0.9;
      if (t < 3.3 && ph < 0.06) once("h" + Math.floor(t / 1.1), () => { kick(1.6); gpuff(0, 0, 0.6, 4); });
      return { dz: air ? 9 * Math.sin(Math.PI * (ph - 0.1) / 0.8) : -1.5, legs: air ? all(tuck) : null, kp: 50, k: 30 }; } },
    cartwheel:{ title: "cartwheel", dur: 2.1, f: (t, once) => {
      once("c", () => { kick(1.0); bubble("ta-da!", 1.0, "ok"); });
      const u = clamp((t - 0.35) / 1.0, 0, 1), air = t > 0.35 && t < 1.35;
      if (t > 1.35) once("l", () => { kick(2.8); gpuff(0, 0, 0.6, 8); });
      return { rx: 2 * Math.PI * ease(u), dz: air ? 14 * Math.sin(Math.PI * u) : 0, dy: -8 * ease(u), kp: 60, k: 30, legs: air ? all((n) => at(n, 7, baseLeg[n][1] > 0 ? 6 : -6, 4)) : null }; } },
    peek:     { title: "peekaboo", dur: 3.8, f: (t, once) => {
      once("a", () => bubble("…", 1.6)); const pop = t > 2.0;
      if (pop) once("b", () => { kick(-2.6); bubble("boo!", 1.0, "ok"); });
      return { dz: t < 2.0 ? -8 * ease(clamp(t / 0.5, 0, 1)) : (t < 2.7 ? 8 * Math.sin(Math.PI * (t - 2.0) / 0.7) : 0), legs: t < 2.0 ? all(tuck) : null, closed: t > 0.6 && t < 2.0 ? 1 : 0, eyes: pop ? "wide" : "normal", kp: 40 }; } },
  };
  const POOL = {
    ik: ["wave", "peek", "sneeze", "dance"], gait: ["dance", "spin", "pogo", "cartwheel"], terrain: ["backflip", "dead", "pogo", "wave"],
    modelling: ["dead", "backflip", "cartwheel", "peek"], results: ["dance", "backflip", "spin", "wave"], journey: ["wave", "dance", "dead", "sneeze", "spin"],
  };
  let gag = null, settle = 0, gagCool = 4 + Math.random() * 3, lastGag = "";
  const Ps = { ang: {}, pos: new THREE.Vector3(), quat: new THREE.Quaternion() }, qg = new THREE.Quaternion(), gp = new THREE.Vector3();
  function startGag(name) {
    readPose(S); lastGag = name;
    gag = { def: GAGS[name], t: 0, p0: S.pos.clone(), q0: S.quat.clone(), a0: Object.fromEntries(LEGS.map((n) => [n, S.ang[n].slice()])), fired: {} };
    say("Freestyle", gag.def.title);
  }
  const once = (key, fn) => { if (!gag.fired[key]) { gag.fired[key] = 1; fn(); } };
  function stepGag(dt) {
    gag.t += dt; const o = gag.def.f(gag.t, once) || {}, k = 1 - Math.exp(-(o.k || 16) * dt);
    LEGS.forEach((n) => {
      const goal = o.legs && o.legs[n] ? angOf(n, nearest(n, o.legs[n])) : gag.a0[n];
      if (goal) for (let j = 0; j < 3; j++) S.ang[n][j] += (goal[j] - S.ang[n][j]) * k;
    });
    gp.copy(gag.p0).add(v.set(o.dx || 0, o.dy || 0, o.dz || 0)); S.pos.lerp(gp, 1 - Math.exp(-(o.kp || 30) * dt));
    S.quat.copy(gag.q0).multiply(qg.setFromEuler(e.set(o.rx || 0, o.ry || 0, o.rz || 0, "ZYX")));
    eyeFx.mode = o.eyes || "normal"; eyeFx.closed = o.closed || 0;
    applyPose(S);
    if (gag.t >= gag.def.dur) { gag = null; settle = 0.55; eyeFx.mode = "normal"; eyeFx.closed = 0; }
  }
  function settleBack(dt, ox, oy) {                              // glide from the gag's last pose into whatever the script wants
    readPose(Ps); const a = 1 - Math.exp(-14 * dt);
    LEGS.forEach((n) => { for (let j = 0; j < 3; j++) S.ang[n][j] += (Ps.ang[n][j] - S.ang[n][j]) * a; });
    S.pos.lerp(Ps.pos, a); S.quat.slerp(Ps.quat, a); applyPose(S);
  }

  // ================= scripts: each returns tick(dt) =================
  const scripts = {
    // ---- IK: the detective. Pokes targets, then breaks the rules: the leg that cannot reach simply grows ----
    ik() {
      standPose();
      const OFFS = [[0, 0, 5], [4, 6, 2], [-3, 7, 0], [-5, -4, 4]];
      const FAR = [20, 0, 3];                                       // a target nobody can reach
      const marker = dot(0xff6a22, 0.85, true), ring = new THREE.Mesh(new THREE.TorusGeometry(1.6, 0.12, 8, 28), new THREE.MeshBasicMaterial({ color: 0xff6a22, transparent: true, opacity: 0.9, depthTest: false }));
      ring.renderOrder = 9; marker.add(ring); robot.trunk.add(marker);
      const beam = lineObj(2, 0xff6a22, { dashed: true, opacity: 0.8 }); robot.trunk.add(beam);
      const paint = (c) => { marker.material.color.setHex(c); ring.material.color.setHex(c); beam.material.color.setHex(c); };
      let tScale = 1;                                               // the noodle: shin length factor of the leg being tested
      const place = (n, p, ts = 1) => {                             // joint angles for a leg-frame point (no servo limits); false when out of reach
        const a = angOf(n, p, ts === 1 ? LINKS : { ...LINKS, tibia: LINKS.tibia * ts }); if (!a) return false;
        setAngles(n, a[0], a[1], a[2]); return { yaw: a[0], femur: a[1], knee: a[2] };
      };
      const setShin = (n, k) => bots.forEach((r) => { r.legs[n].tibia.scale.x = k; });
      LEGS.forEach((n) => place(n, baseLeg[n]));
      const reachable = (n, tm) => { const b = baseLeg[n]; return !!angOf(n, [b[0] + FAR[0] * tm, b[1] + FAR[1] * tm, b[2] + FAR[2] * tm]); };
      const maxReach = (n) => { let lo = 0, hi = 1; for (let i = 0; i < 18; i++) { const mid = (lo + hi) / 2; reachable(n, mid) ? (lo = mid) : (hi = mid); } return lo; };
      const needScale = (n) => { const b = baseLeg[n], p = [b[0] + FAR[0], b[1] + FAR[1], b[2] + FAR[2]]; for (let k = 1; k < 4; k += 0.05) if (angOf(n, p, { ...LINKS, tibia: LINKS.tibia * k })) return k * 1.06; return 2.5; };
      const pos = [0, 0, 0], vel = [0, 0, 0];
      let li = 0, step = 0, mode = "crouch", t = 0, hold = 0, yaw = 0, yawGoal = 0, seq = 0, sTarget = 1, sVel = 0, sNeed = 2;
      const yawFor = { A: 0.3, B: -0.3, C: -0.3, D: 0.3 };
      const tgtPoint = () => { const b = baseLeg[LEGS[li]], o = OFFS[step]; return [b[0] + o[0], b[1] + o[1], b[2] + o[2]]; };
      const startLeg = () => { const b = baseLeg[LEGS[li]]; pos[0] = b[0]; pos[1] = b[1]; pos[2] = b[2]; vel[0] = vel[1] = vel[2] = 0; step = 0; mode = "crouch"; t = 0; yawGoal = yawFor[LEGS[li]]; paint(0xff6a22); bubble("hmm…", 1.2); };
      startLeg();
      const f = (dt) => {
        const n = LEGS[li]; t += dt;
        yaw = lerp(yaw, yawGoal, 1 - Math.exp(-4 * dt));
        let goal = null, far = false;
        if (mode === "crouch") {                                    // anticipation: sink, look at the leg
          if (t < 0.01) kick(0.9);
          if (t > 0.55) { mode = "poke"; t = 0; hold = 0; }
          goal = baseLeg[n];
        } else if (mode === "poke") {
          goal = tgtPoint();
          const d = Math.hypot(goal[0] - pos[0], goal[1] - pos[1], goal[2] - pos[2]);
          if (d < 0.7 && Math.hypot(vel[0], vel[1], vel[2]) < 6) {
            hold += dt;
            if (hold > 0.32) { hold = 0; step++; kick(0.5); if (step >= OFFS.length) { mode = "solved"; t = 0; goal = baseLeg[n]; } }
          }
        } else if (mode === "solved") {
          goal = baseLeg[n];
          if (t < 0.01) { bubble("solved!", 1.1, "ok"); kick(-1.6); }
          if (t > 1.0) { li++; if (li >= LEGS.length) { mode = "far"; li = 2; t = 0; seq = 0; hold = 0; const b = baseLeg.C; pos[0] = b[0]; pos[1] = b[1]; pos[2] = b[2]; vel[0] = vel[1] = vel[2] = 0; yawGoal = yawFor.C; sNeed = needScale("C"); } else startLeg(); }
        }
        if (mode === "far") {                                       // the impossible one: try, fail, then grow
          const b = baseLeg.C, tm = maxReach("C"); far = true;
          if (seq === 0) { paint(0xff3b3b); bubble("can I reach that…", 1.4); seq = 1; t = 0; kick(0.8); }
          if (seq === 1 && t > 0.7) { seq = 2; t = 0; bubble("Inverse not possible!", 2.0, "bad"); kick(-1.8); eyeFx.mode = "wide"; }
          if (seq === 2 && t > 2.0) { seq = 3; t = 0; bubble("or… just grow!", 1.8); sTarget = sNeed; sVel += 3; eyeFx.mode = "normal"; }
          if (seq === 3 && t > 1.0) paint(0x3ddc84);
          if (seq === 3 && t > 2.6) { seq = 4; t = 0; sTarget = 1; kick(1.6); bubble("…next!", 1.0); yawGoal = 0.6; }
          if (seq === 5 || (seq === 4 && t > 1.0)) { li = 0; yawGoal = 0; sTarget = 1; startLeg(); far = false; seq = 0; }
          const wob = seq === 2 ? Math.sin(t * 40) * 0.8 * Math.exp(-t * 1.6) : 0;
          const grown = seq === 3;
          goal = grown ? [b[0] + FAR[0], b[1] + FAR[1], b[2] + FAR[2]] : [b[0] + FAR[0] * tm * (seq ? 1 : 0) + wob, b[1] + FAR[1] * tm + wob * 0.5, b[2] + FAR[2] * tm * (seq ? 1 : 0)];
          if (seq === 4) goal = b;
        }
        // shin length springs (rubber-leg overshoot)
        { let r = dt; while (r > 1e-6) { const h = Math.min(r, 1 / 120); sVel += ((sTarget - tScale) * 90 - sVel * 7) * h; tScale += sVel * h; r -= h; } }
        if (goal) { let r = dt; while (r > 1e-6) { const h = Math.min(r, 1 / 120); for (let k = 0; k < 3; k++) { vel[k] += ((goal[k] - pos[k]) * 190 - vel[k] * 11) * h; pos[k] += vel[k] * h; } r -= h; } }
        const nm = mode === "far" ? "C" : LEGS[Math.min(li, 3)];
        setShin("C", mode === "far" ? tScale : 1); if (mode !== "far" && Math.abs(tScale - 1) > 0.01) { tScale = 1; sVel = 0; }
        const a = place(nm, pos, nm === "C" && mode === "far" ? tScale : 1);
        const shownTarget = far ? [baseLeg.C[0] + FAR[0], baseLeg.C[1] + FAR[1], baseLeg.C[2] + FAR[2]] : (mode === "poke" ? tgtPoint() : pos);
        const tpt = legToTrunk(nm, shownTarget[0], shownTarget[1], shownTarget[2]), hip = legToTrunk(nm, 0, 0, 0);
        marker.position.set(...tpt); marker.scale.setScalar(1 + 0.25 * Math.sin(performance.now() / 160)); setLine(beam, [hip, tpt]);
        marker.visible = beam.visible = mode === "poke" || mode === "far";
        setRoot(STAND, 0, 0, yaw + (mode === "far" && seq === 4 ? Math.sin(t * 22) * 0.12 : 0));
        if (mode === "far" && seq >= 1) say(`Leg C  ·  target ${shownTarget.map((x) => x.toFixed(0)).join(", ")} cm`, seq === 3 ? `shin ×${tScale.toFixed(1)}: reached` : seq >= 2 ? "no solution: out of reach" : "reaching…");
        else if (a) say(`Leg ${nm}  ·  target ${pos.map((x) => x.toFixed(1)).join(", ")} cm`, `θ ${a.yaw.toFixed(0)}°  ${a.femur.toFixed(0)}°  ${a.knee.toFixed(0)}°`);
        return true;
      };
      f.canGag = () => mode === "crouch" && t < 0.4;
      return f;
    },

    // ---- gait ----
    gait() { return walkScript([
      { label: "Creep", sub: "one foot at a time", gait: "creep", v: 1, w: 0, dur: 8.5, rate: 2.2, talk: "sneaky…" },
      { label: "Trot", sub: "diagonal pairs", gait: "trot", v: 1, w: 0, dur: 6, rate: 1.7, talk: "zoom!" },
      { label: "Spot rotate", sub: "turning on the spot", gait: "creep", v: 0, w: 1, dur: 7.5, rate: 3, talk: "wheee!" },
      { label: "Moonwalk", sub: "backwards, with attitude", gait: "trot", v: -1, w: 0, dur: 5.5, rate: 1.7, talk: "smooth…" },
    ]); },

    // ---- results: each scenario ends in a victory hop ----
    results() { return walkScript([
      { label: "Flat creep", gait: "creep", v: 1, w: 0, dur: 8, rate: 2.4, talk: "off I go" },
      { label: "Flat trot", gait: "trot", v: 1, w: 0, dur: 6, rate: 1.7, talk: "faster!" },
      { label: "Spot turn", gait: "creep", v: 0, w: 1, dur: 7, rate: 3, talk: "dizzy…" },
    ], true); },

    // ---- terrain ----
    terrain() {
      const sim = createSim();
      const ground = makeGround(sim, { scene: world, invalidate: stage.invalidate });
      grid.visible = false;
      const RUNS = [
        { label: "Slope", sub: "12°, body held level", kind: "slope", p: 12, level: true, tall: false, len: 120, talk: "huff… puff…" },
        { label: "Stairs", sub: "4 cm steps, stance raised", kind: "stairs", p: 4, level: false, tall: true, len: 90, talk: "hop, hop!" },
        { label: "Gravel", sub: "rocks up to 8 cm", kind: "gravel", p: 8, level: false, tall: true, len: 110, talk: "careful…" },
      ];
      let ri = -1, pause = 0, t = 0, snap = true;
      const tgt = new THREE.Vector3(), prev = new THREE.Vector3(), swing = {};
      const start = () => {
        ri = (ri + 1) % RUNS.length; const r = RUNS[ri];
        sim.setGait("creep"); sim.setTerrain(r.kind, r.p); sim.level = r.level; sim.tall = r.tall; sim.reset(); ground(); t = 0;
        sim.cmd.v = 1; sim.cmd.w = 0; snap = true; say(r.label, r.sub); bubble(r.talk, 2);
        LEGS.forEach((n) => (swing[n] = sim.legs[n].swing));
      };
      start();
      const hop = { fn: null };
      const tick = (dt) => {
        const r = RUNS[ri], d = Math.min(dt, 0.05);
        if (pause > 0) {
          pause -= d; sim.cmd.v = 0; runSim(sim, d * 2); showSim(sim, true);
          if (!hop.fn) { hop.fn = hopper(); bubble("made it!", 1.2, "ok"); }
          const h = hop.fn(d, sim.x, sim.y); squashG.position.z = h.lift;
          stepPuffs(d); if (pause <= 0) { hop.fn = null; squashG.position.z = 0; start(); }
          return true;
        }
        t += d; runSim(sim, d * 3.2); showSim(sim, true);
        LEGS.forEach((n) => {                                       // dust and a little squash where a foot lands
          const L = sim.legs[n]; if (swing[n] && !L.swing) { puff(L.world[0], L.world[1], L.world[2] + 0.4); kick(r.kind === "gravel" ? 0.5 : 0.22); } swing[n] = L.swing;
        });
        stepPuffs(d);
        tgt.set(sim.x, sim.y, Math.max(2, sim.z * 0.5) - STAND);
        if (snap) { stage.camera.position.add(tgt.clone().sub(ctl.target)); ctl.target.copy(tgt); snap = false; }
        else { prev.copy(ctl.target); ctl.target.lerp(tgt, 0.12); stage.camera.position.add(ctl.target.clone().sub(prev)); }
        if (sim.x > 45 + r.len || t > 30) pause = 1.3;
        return true;
      };
      tick.canGag = () => pause <= 0 && t < 0.4 && sim.x < 20;      // flat ground, just after the start
      return tick;
    },

    // ---- modelling: scan to wireframe, physics boxes, drop, shoves ----
    modelling() {
      standPose();
      // a second, wireframe copy of the robot; a clipping plane sweeps along x and decides which copy shows
      const wire = buildRobot(T, LEGS, { legColor: 0xff7a2e });
      squashG.add(wire.root); bots.push(wire);
      const planeA = new THREE.Plane(new THREE.Vector3(1, 0, 0), 0), planeB = new THREE.Plane(new THREE.Vector3(-1, 0, 0), 0);   // A keeps x >= s, B keeps x <= s
      const INK = 0xc9c5bd;
      robot.root.traverse((o) => {                                   // the solid copy: light plastic body, dark outlines
        if (o.isMesh && o.material.isMeshBasicMaterial) o.material = new THREE.MeshStandardMaterial({ color: 0xe9e4da, roughness: 0.6, flatShading: true });
        else if (o.isLineSegments && o.material.color.getHex() === INK) { o.material = o.material.clone(); o.material.color.setHex(0x1a1612); o.material.opacity = 0.45; }
      });
      wire.root.traverse((o) => {                                    // the wireframe copy: dark fill, light edges, everything
        if (o.isMesh && o.material.isMeshStandardMaterial && o.geometry.type !== "SphereGeometry") o.material = new THREE.MeshBasicMaterial({ color: 0x151311, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
        else if (o.isLineSegments) { o.material = o.material.clone(); o.material.color.setHex(INK); o.material.opacity = 0.8; }
      });
      const clip = (root, plane) => root.traverse((o) => { if (o.material) { o.material.clippingPlanes = [plane]; } });
      clip(robot.root, planeA); clip(wire.root, planeB);
      const scan = (s) => { planeA.constant = -s; planeB.constant = s; const on = s > -33 && s < 33; beamMat.opacity = on ? 0.22 : 0; edgeMat.opacity = on ? 1 : 0; sweep.position.x = s; };
      // the scan line itself
      const beamMat = new THREE.MeshBasicMaterial({ color: 0xff6a22, transparent: true, opacity: 0, side: THREE.DoubleSide, depthWrite: false, blending: THREE.AdditiveBlending });
      const edgeMat = new THREE.LineBasicMaterial({ color: 0xff9a50, transparent: true, opacity: 0 });
      const sweep = new THREE.Mesh(new THREE.PlaneGeometry(56, 30), beamMat); sweep.add(new THREE.LineSegments(new THREE.EdgesGeometry(sweep.geometry), edgeMat)); sweep.rotation.y = Math.PI / 2; sweep.position.z = 8; world.add(sweep);
      scan(-34);
      // physics shapes: one translucent box per part (bounding box of its mesh), riding on the wireframe copy
      const boxes = [];
      const bboxOf = (parts) => { const b = new THREE.Box3(); parts.forEach((p) => { p.geometry.computeBoundingBox(); b.union(p.geometry.boundingBox); }); return b; };
      const addBox = (group, parts) => {
        const b = bboxOf(parts), size = b.getSize(new THREE.Vector3()), ctr = b.getCenter(new THREE.Vector3());
        const g = new THREE.Group(); g.position.copy(ctr);
        const fill = new THREE.MeshBasicMaterial({ color: 0xff6a22, transparent: true, opacity: 0.32, depthWrite: false, clippingPlanes: [planeB] });
        const edge = new THREE.LineBasicMaterial({ color: 0xffa060, clippingPlanes: [planeB] });
        const geo = new THREE.BoxGeometry(size.x, size.y, size.z);
        g.add(new THREE.Mesh(geo, fill), new THREE.LineSegments(new THREE.EdgesGeometry(geo), edge));
        g.scale.setScalar(0.0001); g.visible = false; group.add(g); boxes.push(g);
      };
      addBox(wire.trunk, T.trunk);
      LEGS.forEach((n) => { const L = wire.legs[n]; addBox(L.hip, T.hip); addBox(L.femur, T.femur); addBox(L.tibia, T.tibia); });
      const footMats = LEGS.map((n) => { const f = wire.legs[n].foot; f.material = f.material.clone(); f.material.clippingPlanes = [planeB]; return f.material; });
      const boxesK = (k) => {                                        // k 0..1: boxes pop in one by one with overshoot
        boxes.forEach((g, i) => { const u = clamp((k * 1.6 - (i / boxes.length) * 0.6) / 1.0, 0, 1); g.visible = u > 0; g.scale.setScalar(Math.max(0.0001, outBack(u))); });
        footMats.forEach((fm) => fm.color.setHex(k > 0.5 ? 0xff6a22 : 0x1b1714));
      };

      const G = 130, H = 14, W = 16, Z = 0.2;                        // slowed gravity, drop height, spring rate and damping
      const shake = (t, A) => { const w = 11, z = 0.28, wd = w * Math.sqrt(1 - z * z); return A * Math.exp(-z * w * t) * Math.sin(wd * t); };
      const fall = Math.sqrt(2 * H / G), v0 = G * fall;
      const wd = W * Math.sqrt(1 - Z * Z);
      const steps = [
        { label: "The CAD model", sub: "solid meshes, drawn for looks", dur: 2.8, enter() { bubble("scanning…", 1.6); }, f: (t) => { scan(lerp(-34, 34, ease(t / 2.8))); return { z: STAND }; } },
        { label: "Physics shapes", sub: "mass boxes and foot spheres", dur: 3.2, enter() { bubble("what the solver sees", 2.2); }, f: (t) => { boxesK(t / 2.2); return { z: STAND }; } },
        { label: "Drop test", sub: "released 14 cm up", dur: fall, enter() { bubble("eek!", 0.8); }, f: (t) => ({ z: STAND + H - 0.5 * G * t * t, flight: true }) },
        { label: "Contact settles", sub: "springs and dampers in the legs", dur: 1.6, enter() { kick(2.8); puff(0, 0, 0.6, 8); bubble("squash!", 1.0); }, f: (t) => ({ z: STAND - (v0 / wd) * Math.exp(-Z * W * t) * Math.sin(wd * t) }) },
        { label: "At rest", sub: "", dur: 0.7, f: () => ({ z: STAND }) },
        { label: "Shove", sub: "roll", dur: 1.7, enter() { kick(1.0); bubble("boing!", 1.1); }, f: (t) => ({ z: STAND, rx: shake(t, 0.24) }) },
        { label: "At rest", sub: "", dur: 0.5, f: () => ({ z: STAND }) },
        { label: "Shove", sub: "pitch", dur: 1.7, enter() { kick(1.0); bubble("whoa!", 1.1); }, f: (t) => ({ z: STAND, ry: shake(t, 0.2) }) },
        { label: "At rest", sub: "", dur: 0.6, f: () => ({ z: STAND }) },
        { label: "Back to the model", sub: "boxes away, meshes back", dur: 2.8, enter() { bubble("ta-da", 1.2, "ok"); }, f: (t) => { boxesK(clamp(1 - t / 0.9, 0, 1)); scan(lerp(34, -34, ease(clamp((t - 0.5) / 2.3, 0, 1)))); return { z: STAND }; } },
      ];
      let si = 0, t = 0, entered = false;
      const mtick = (dt) => {
        const s = steps[si]; t += dt;
        if (!entered) { entered = true; s.enter?.(); }
        const st = s.f(Math.min(t, s.dur)), rx = st.rx || 0, ry = st.ry || 0;
        const feet = st.flight ? Object.fromEntries(LEGS.map((n) => [n, [stand[n][0], stand[n][1], stand[n][2] + (st.z - STAND)]])) : stand;
        standPose(st.z, rx, ry, 0, feet);
        stepPuffs(dt);
        const tilt = Math.hypot(rx, ry) * 57.3;
        say(s.label + (s.label === "Shove" ? `: ${s.sub}` : ""), s.label === "Shove" ? `tilt ${tilt.toFixed(1)}°` : s.sub || `body height ${st.z.toFixed(1)} cm`);
        if (t >= s.dur) { si = (si + 1) % steps.length; t = 0; entered = false; }
        return true;
      };
      mtick.canGag = () => si === 0 && t < 0.5;
      return mtick;
    },
    // ---- journey: rebuilt through the project's history ----
    journey() {
      const sim = createSim();
      const base = Object.fromEntries(LEGS.map((n) => [n, robot.legs[n].mount.position.clone()]));
      const fly = Object.fromEntries(LEGS.map((n, i) => { const m0 = base[n]; return [n, { off: new THREE.Vector3(Math.sign(m0.x) * 46, Math.sign(m0.y) * 46, 34), vel: new THREE.Vector3(), delay: i * 0.16 }]; }));
      const legMeshes = [];
      LEGS.forEach((n) => { ["hip", "femur", "tibia"].forEach((g) => robot.legs[n][g].traverse((o) => { if (o.isMesh) legMeshes.push(o); })); });
      const box = new THREE.Mesh(new THREE.BoxGeometry(7, 5, 3), new THREE.MeshStandardMaterial({ color: 0xf4f1ea, roughness: 0.5 }));
      box.position.set(-4, 0, 3.6); box.scale.setScalar(0.0001); robot.trunk.add(box);
      const footMat = new THREE.MeshStandardMaterial({ color: 0xe8e4da, roughness: 0.15, transparent: true, opacity: 0.88 });
      const origFoot = robot.legs.A.foot.material;
      const STAGES = [
        { year: "Oct 2018", title: "aluminium frame, hobby servos", color: 0xaeb3b8, say: "my first frame", walk: false, box: false, feet: false },
        { year: "Dec 2018", title: "flat plate, stronger servos", color: 0xf1eee8, say: "stronger!", walk: false, box: false, feet: false },
        { year: "Jan 2019", title: "assembled, first gait tests", color: 0xf1eee8, say: "calibrating…", walk: false, box: true, feet: false },
        { year: "Jul 2019", title: "balloon feet, walking outdoors", color: 0x34302d, say: "grip!", walk: true, gait: "creep", rate: 2.4, box: true, feet: true },
        { year: "Now", title: "simulation twin", color: 0xff7a2e, say: "hello, MuJoCo", walk: true, gait: "trot", rate: 1.7, box: true, feet: false },
      ];
      let si = -1, t = 0, boxK = 0, boxGoal = 0, feetK = 0, feetGoal = 0, flyT = 0, sway = 0;
      const swing = {};
      const setFeet = (on) => LEGS.forEach((n) => { robot.legs[n].foot.material = on ? footMat : origFoot; });
      const enter = (i) => {
        si = i; t = 0; const S0 = STAGES[si];
        legMeshes.forEach((o) => { o.material.color.setHex(S0.color); });
        boxGoal = S0.box ? 1 : 0; feetGoal = S0.feet ? 1 : 0; setFeet(S0.feet || feetK > 0.05);
        if (si === 0) { flyT = 0; LEGS.forEach((n, k) => { const o = fly[n].off; o.set(Math.sign(base[n].x) * 46, Math.sign(base[n].y) * 46, 34); fly[n].vel.set(0, 0, 0); fly[n].delay = k * 0.16; }); }
        else kick(1.4);
        bubble(S0.say, 2.2); puff(0, 0, 0.6, 6);
        if (S0.walk) { sim.reset(); sim.setGait(S0.gait); sim.cmd.v = 1; sim.cmd.w = 0; LEGS.forEach((n) => (swing[n] = false)); }
        say(S0.year, S0.title);
      };
      enter(0);
      const f = (dt) => {
        const S0 = STAGES[si]; t += dt; flyT += dt;
        // parts fly on and snap in with a boing
        LEGS.forEach((n) => {
          const F = fly[n], mt = robot.legs[n].mount;
          if (flyT < F.delay) { mt.visible = false; return; }
          mt.visible = true; let r = dt;
          while (r > 1e-6) { const h = Math.min(r, 1 / 120); F.vel.addScaledVector(F.off, -75 * h).addScaledVector(F.vel, -8 * h); F.off.addScaledVector(F.vel, h); r -= h; }
          if (!F.landed && F.off.length() < 2.5 && flyT > F.delay + 0.2) { F.landed = true; kick(0.5); puff(base[n].x * 1, base[n].y * 1, 0.6, 1); }
          if (si === 0 && flyT < F.delay + 0.05) F.landed = false;
          mt.position.copy(base[n]).add(F.off);
        });
        boxK += (boxGoal - boxK) * (1 - Math.exp(-6 * dt)); box.scale.setScalar(Math.max(0.0001, boxGoal ? outBack(clamp(boxK, 0, 1)) : boxK));
        feetK += (feetGoal - feetK) * (1 - Math.exp(-7 * dt)); LEGS.forEach((n) => robot.legs[n].foot.scale.setScalar(1 + 1.4 * outBack(clamp(feetK, 0, 1))));
        if (!feetGoal && feetK < 0.02) setFeet(false);
        if (S0.walk) {
          runSim(sim, dt * S0.rate); showSim(sim, false);
          bob = (sim.gait === "trot" ? 0.045 : 0.016) * Math.sin(sim.phase * Math.PI * 2 * (sim.gait === "trot" ? 2 : 4));
          grid.position.set(-(sim.x % 5), -(sim.y % 5), 0.02);
          LEGS.forEach((n) => { const L = sim.legs[n]; if (swing[n] && !L.swing) puff(L.world[0], L.world[1], 0.5); swing[n] = L.swing; });
          stepPuffs(dt, sim.x, sim.y);
        } else {
          bob = 0; sway += dt; standPose(STAND, 0, 0, 0.18 * Math.sin(sway * 0.9)); stepPuffs(dt);
        }
        if (t > (S0.walk ? 6.5 : 3.6)) enter((si + 1) % STAGES.length);
        return true;
      };
      f.canGag = () => !STAGES[si].walk && t > 2.8 && flyT > 1.5;
      return f;
    },
  };

  /** Walking in place on a sliding ground: a list of { label, sub, gait, v, w, dur, rate, talk } phases, looped. */
  function walkScript(phases, victory = false) {
    const sim = createSim(), swing = {};
    let pi = 0, t = 0, mode = "run", flash = 0, hop = null;
    const begin = () => { const p = phases[pi]; sim.setGait(p.gait); sim.cmd.v = p.v; sim.cmd.w = p.w; t = 0; mode = "run"; hop = null; bubble(p.talk, 1.6); LEGS.forEach((n) => (swing[n] = false)); };
    begin();
    const wtick = (dt) => {
      const p = phases[pi], d = Math.min(dt, 0.05);
      if (mode === "run") {
        t += d; runSim(sim, d * p.rate);
        if (t >= p.dur) { mode = "stop"; sim.cmd.v = 0; sim.cmd.w = 0; flash = victory ? 1.3 : 0.5; hop = victory ? hopper() : null; if (victory) bubble("✓", 1.3, "big ok"); }
      } else {                                                      // feet settle (and the winner hops), then the next scenario
        runSim(sim, d * 2); flash -= d;
        if (sim.resting && flash <= 0) { pi = (pi + 1) % phases.length; begin(); }
      }
      showSim(sim, false);
      if (hop) { const h = hop(d, 0, 0); squashG.position.z = h.lift; } else squashG.position.z = 0;
      bob = mode === "run" && p.v ? (sim.gait === "trot" ? 0.045 : 0.016) * Math.sin(sim.phase * Math.PI * 2 * (sim.gait === "trot" ? 2 : 4)) : 0;   // a little bounce with each stride
      grid.position.set(-(sim.x % 5), -(sim.y % 5), 0.02);
      LEGS.forEach((n) => {                                         // touchdown: dust, and light the foot's dot
        const L = sim.legs[n]; feetEls[n].classList.toggle("on", !L.swing);
        if (swing[n] && !L.swing && p.v) puff(L.world[0], L.world[1], 0.5);
        swing[n] = L.swing;
      });
      stepPuffs(d, sim.x, sim.y);
      if (victory) say(p.label, mode === "stop" ? "passed ✓" : `scenario ${pi + 1} / ${phases.length}  ·  running…`, true);
      else say(p.label, p.sub, true);
      return true;
    };
    wtick.canGag = () => (mode === "stop" && flash < 0.35 && flash > -1) || (mode === "run" && t < 0.25);
    return wtick;
  }

  const tick = (scripts[kind] || scripts.ik)();
  const pool = POOL[kind] || POOL.ik;
  if (!reduce) stage.animate = (dt) => {
    const d = Math.min(dt, 0.05);
    if (gag) { stepGag(d); stepPuffs(d, 0, 0); }
    else {
      gagCool -= d;
      if (gagCool <= 0 && tick.canGag && tick.canGag()) {                    // between routines, now and then: a gag
        const names = pool.filter((nm) => nm !== lastGag); startGag(names[Math.floor(Math.random() * names.length)]); gagCool = 10 + Math.random() * 6; stepGag(d); stepPuffs(d, 0, 0);
      } else {
        tick(d);
        if (settle > 0) { settle -= d; settleBack(d); }
      }
    }
    stepSquash(d); stepEyes(d); placeBubble(d); return true;
  };
  else { stage.animate = null; stage.invalidate(); }
  m.el.classList.add("ready");
  window.__mascot = { stage, robot, kind };
}
