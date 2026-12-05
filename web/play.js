// play.js -- the playground: renders playsim.js (a kinematic fake sim) with the page's robot rig.
import * as THREE from "three";
import { C } from "./constants.js";
import { loadModel, buildRobot, makeStage, lineObj, setLine } from "./rig.js";
import { createSim, GAITS, TERRAINS, LEGS } from "./playsim.js";
import { makeGround } from "./groundmesh.js";
import { $, bindRange, fit, setText, fmt } from "./ui.js";


export async function init() {
  const el = $("#play-stage");
  const T = await loadModel();
  const sim = createSim();
  const stage = makeStage(el, { camPos: [-75, -85, 55], target: [0, 0, 10], size: 400, radius: 42 });
  stage.grid.visible = false;
  const robot = buildRobot(T, LEGS);
  stage.scene.add(robot.root);
  const footMats = {};
  LEGS.forEach((n) => { const f = robot.legs[n].foot; f.material = f.material.clone(); footMats[n] = f.material; });

  const buildGround = makeGround(sim, stage);

  // ---- body path trail ----
  const TR = 400, trail = lineObj(TR, 0xff6a22, { opacity: 0.7 }); stage.scene.add(trail);
  let trailPts = [];

  // ---- input: keys and the on-screen pad share one set ----
  const down = new Set();
  const press = (k, on) => { on ? down.add(k) : down.delete(k); document.querySelector(`.drive [data-key=${k}]`)?.classList.toggle("on", on); if (on) $("#play-hint").classList.add("gone"); };
  addEventListener("keydown", (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey || /^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName) && e.target.type === "text") return;
    const k = e.key.toLowerCase();
    if ("wasdqe".includes(k) && k.length === 1) { press(k, true); e.preventDefault(); }
    else if (k === " ") { down.clear(); document.querySelectorAll(".drive .on").forEach((b) => b.classList.remove("on")); e.preventDefault(); }
  });
  addEventListener("keyup", (e) => { const k = e.key.toLowerCase(); if ("wasdqe".includes(k) && k.length === 1) press(k, false); });
  addEventListener("blur", () => [...down].forEach((k) => press(k, false)));
  document.querySelectorAll(".drive button").forEach((b) => {
    const k = b.dataset.key;
    b.addEventListener("pointerdown", (e) => { b.setPointerCapture(e.pointerId); press(k, true); e.preventDefault(); });
    b.addEventListener("pointerup", () => press(k, false)); b.addEventListener("pointercancel", () => press(k, false));
    b.addEventListener("contextmenu", (e) => e.preventDefault());
  });
  el.addEventListener("pointerdown", () => el.focus({ preventScroll: true }));

  // ---- controls ----
  const tpWrap = $("#tp-wrap"), tp = $("#tp");
  const setTerrain = (kind) => {
    const P = TERRAINS[kind].param;
    tpWrap.hidden = !P;
    if (P) { $("#tp-label").textContent = P.label; tp.min = P.min; tp.max = P.max; tp.step = P.step; tp.value = P.value; tpCtl.set(P.value); }
    sim.setTerrain(kind, P ? P.value : 0);
    if (["stairs", "gravel", "blocks", "bumps"].includes(kind)) { $("#tall").checked = true; sim.tall = true; } else { $("#tall").checked = false; sim.tall = false; }
    sim.reset(); trailPts = []; buildGround(); sync(true);
  };
  const tpCtl = bindRange(tp, $("#tp-o"), 1, (v) => { sim.tParam = v; buildGround(); });
  let rate = 2.5; bindRange($("#pw"), $("#pw-o"), 2, (v) => (rate = v));
  document.querySelectorAll("input[name=gait]").forEach((r) => r.addEventListener("change", () => { if (r.checked) { sim.setGait(r.value); sync(true); } }));
  document.querySelectorAll("input[name=terrain]").forEach((r) => r.addEventListener("change", () => { if (r.checked) setTerrain(r.value); }));
  let settle = 0;                                       // keep stepping for a moment after a body setting changes, so a resting robot follows
  $("#lvl").addEventListener("change", (e) => { sim.level = e.target.checked; settle = 2; });
  $("#tall").addEventListener("change", (e) => { sim.tall = e.target.checked; settle = 2; });
  $("#reset").addEventListener("click", () => { sim.reset(); trailPts = []; sync(true); camSnap = true; });

  // ---- gait diagram: swing windows over one cycle, with the playhead ----
  const diag = $("#play-gaitdiag");
  function drawDiag() {
    const { w, h, ctx } = fit(diag); ctx.clearRect(0, 0, w, h);
    const g = GAITS[sim.gait], sw = 1 - g.duty, pad = 22, rh = (h - 6) / 4;
    ctx.font = "10px system-ui, sans-serif"; ctx.textBaseline = "middle";
    LEGS.forEach((n, i) => {
      const y = 3 + i * rh;
      ctx.fillStyle = "rgba(255,255,255,0.07)"; ctx.fillRect(pad, y + 2, w - pad - 4, rh - 4);
      ctx.fillStyle = "rgba(255,255,255,0.6)"; ctx.fillText(n, 4, y + rh / 2);
      const live = sim.legs[n].swing;
      ctx.fillStyle = live ? "#ff6a22" : "rgba(255,106,34,0.45)";
      const o = g.off[n], bw = w - pad - 4;
      const seg = (a, b) => ctx.fillRect(pad + a * bw, y + 2, (b - a) * bw, rh - 4);
      if (o + sw <= 1) seg(o, o + sw); else { seg(o, 1); seg(0, o + sw - 1); }
    });
    if (!sim.resting) { const x = pad + (sim.phase % 1) * (w - pad - 4); ctx.fillStyle = "#fff"; ctx.fillRect(x - 1, 0, 2, h); }
  }

  // ---- HUD ----
  const H = { gait: $("#h-gait"), speed: $("#h-speed"), head: $("#h-head"), pitch: $("#h-pitch"), roll: $("#h-roll"), down: $("#h-down") };
  const warn = $("#play-warn");
  let lastWarn = 0;
  function hud() {
    setText(H.gait, sim.gait === "creep" ? "Creep" : "Trot");
    setText(H.speed, fmt(Math.abs(sim.vel), 1));
    setText(H.head, fmt(((sim.yaw * 180 / Math.PI) % 360 + 540) % 360 - 180, 0));
    setText(H.pitch, fmt(sim.pitch * 180 / Math.PI, 0)); setText(H.roll, fmt(sim.roll * 180 / Math.PI, 0));
    setText(H.down, String(sim.feetDown()));
    const bad = LEGS.filter((n) => !sim.reach[n]);
    if (bad.length) lastWarn = performance.now();
    const show = performance.now() - lastWarn < 600 && lastWarn > 0;
    warn.hidden = !show; if (show) setText(warn, `Leg ${bad.join(", ") || "…"} at its joint limit`);
  }

  // ---- frame ----
  const m4 = new THREE.Matrix4(), tgt = new THREE.Vector3(), prevT = new THREE.Vector3();
  let camSnap = true;
  function sync(force) {
    robot.root.position.set(sim.x, sim.y, sim.z);
    const R = sim.R; m4.set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1);
    robot.root.quaternion.setFromRotationMatrix(m4);
    LEGS.forEach((n) => { robot.setAngles(n, ...sim.angles[n], true); footMats[n].color.setHex(sim.reach[n] ? 0x1b1714 : 0xff3b3b); });
    tgt.set(sim.x, sim.y, Math.max(2, sim.z * 0.5));
    if (camSnap || force) { stage.camera.position.add(tgt.clone().sub(stage.controls.target)); stage.controls.target.copy(tgt); camSnap = false; }
    else { prevT.copy(stage.controls.target); stage.controls.target.lerp(tgt, 0.18); stage.camera.position.add(stage.controls.target.clone().sub(prevT)); }
    const last = trailPts[trailPts.length - 1];
    if (!last || Math.hypot(last[0] - sim.x, last[1] - sim.y) > 2) { trailPts.push([sim.x, sim.y, sim.height(sim.x, sim.y) + 0.3]); if (trailPts.length > TR) trailPts.shift(); setLine(trail, trailPts.length > 1 ? trailPts : [[0, 0, 0], [0, 0, 0]]); }
    hud(); drawDiag(); stage.invalidate();
  }

  stage.animate = (dt) => {
    const v = (down.has("w") ? 1 : 0) - (down.has("s") ? 1 : 0), w = (down.has("a") || down.has("q") ? 1 : 0) - (down.has("d") || down.has("e") ? 1 : 0);
    sim.cmd.v = v; sim.cmd.w = w;
    settle = Math.max(0, settle - dt);
    const busy = !sim.resting || Math.abs(sim.vel) > 0.01 || Math.abs(sim.wel) > 0.001 || v || w || settle > 0;
    if (!busy) return false;
    let t = Math.min(dt, 0.05) * rate;
    while (t > 1e-6) { const d = Math.min(t, 1 / 90); sim.step(d); t -= d; }
    sync(false);
    return true;
  };

  document.querySelector("input[name=terrain]:checked").dispatchEvent(new Event("change"));
  new ResizeObserver(() => drawDiag()).observe(diag);
  window.__play = { sim, stage, robot };
}
