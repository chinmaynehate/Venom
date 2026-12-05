// terrain.js -- "watch it walk": the fake kinematic walker (playsim.js) crossing each terrain on a loop,
// with a side-view profile and the body tilt over time.  Not MuJoCo; the clips below are the real runs.
import * as THREE from "three";
import { loadModel, buildRobot, makeStage } from "./rig.js";
import { createSim, TERRAINS, LEGS } from "./playsim.js";
import { makeGround } from "./groundmesh.js";
import { $, bindRange, fit, fmt, onRedraw, setText } from "./ui.js";

const END = 340, WIN = 12;
const NOTES = {
  slope: "A ramp: the body tilts with it. Switch on levelling to hold it flat as far as the legs reach (about 6°).",
  stairs: "Steps 25 cm deep. With the stock stance the foot lift is 3 cm, so the robot stalls above 3 cm; the tall stance climbs up to about 5 cm.",
  bumps: "Smooth mounds: each foot lands at a different height, so the body rocks gently.",
  blocks: "Flat-topped rubble with sharp edges: feet drop between blocks and the body steps up and down.",
  hill: "A 10° incline covered in bumps: tilt from the slope plus rocking from the bumps.",
  gravel: "Small rocks all over: the hardest ground. Raise the rock height to see the legs reach their limits.",
};

export async function init() {
  const el = $("#tw-stage"), T = await loadModel(), sim = createSim();
  const stage = makeStage(el, { camPos: [-20, -95, 38], target: [0, 0, 12], size: 400, radius: 38 });
  stage.grid.visible = false;
  const robot = buildRobot(T, LEGS); stage.scene.add(robot.root);
  const buildGround = makeGround(sim, stage);
  const m4 = new THREE.Matrix4(), tgt = new THREE.Vector3(), prev = new THREE.Vector3();
  let camSnap = true, playing = true, rate = 2.5, hist = [], peak = 0, hits = 0, minDown = 4, hitNow = false;

  function startRun() { sim.reset(); hist = []; peak = 0; hits = 0; minDown = 4; camSnap = true; sim.cmd.v = 1; sim.cmd.w = 0; render(0); }
  function setTerrain(kind) {
    const P = TERRAINS[kind].param, tp = $("#tw-p");
    tp.min = P.min; tp.max = P.max; tp.step = P.step; tp.value = P.value; ctl.set(P.value);
    $("#tw-p-label").textContent = P.label;
    sim.setTerrain(kind, P.value);
    sim.tall = ["stairs", "bumps", "blocks", "gravel"].includes(kind); $("#tw-tall").checked = sim.tall;
    sim.level = false; $("#tw-lvl").checked = false;
    buildGround(); startRun(); setText($("#tw-note"), NOTES[kind]);
  }
  const ctl = bindRange($("#tw-p"), $("#tw-p-o"), 1, (v) => { sim.tParam = v; buildGround(); startRun(); });
  bindRange($("#tw-rate"), $("#tw-rate-o"), 2, (v) => (rate = v));
  document.querySelectorAll("input[name=twt]").forEach((r) => r.addEventListener("change", () => r.checked && setTerrain(r.value)));
  document.querySelectorAll("input[name=twg]").forEach((r) => r.addEventListener("change", () => { if (r.checked) { sim.setGait(r.value); startRun(); } }));
  $("#tw-lvl").addEventListener("change", (e) => { sim.level = e.target.checked; startRun(); });
  $("#tw-tall").addEventListener("change", (e) => { sim.tall = e.target.checked; startRun(); });
  const play = $("#tw-play"); play.addEventListener("click", () => { playing = !playing; play.textContent = playing ? "❚❚ Pause" : "▶ Play"; });
  $("#tw-restart").addEventListener("click", startRun);

  // ---- side view: terrain profile along the path, body, feet and the body's track ----
  const side = $("#tw-side"), tilt = $("#tw-tilt");
  const prof = [];                                     // rebuilt per draw (cheap): terrain height every 2 cm along x
  function drawSide() {
    const { w, h, ctx } = fit(side); ctx.clearRect(0, 0, w, h);
    const x0 = -30, x1 = END + 40; let zmax = 20;
    prof.length = 0; for (let x = x0; x <= x1; x += 2) { const z = sim.height(x, 0); prof.push(z); zmax = Math.max(zmax, z + 34); }
    const sx = (x) => ((x - x0) / (x1 - x0)) * w, sc = Math.min(w / (x1 - x0), (h - 18) / (zmax + 6)), zb = h - 10, sz = (z) => zb - z * sc;
    // ground
    ctx.beginPath(); ctx.moveTo(sx(x0), h); prof.forEach((z, i) => ctx.lineTo(sx(x0 + 2 * i), sz(z))); ctx.lineTo(sx(x1), h); ctx.closePath();
    ctx.fillStyle = "rgba(255,255,255,0.06)"; ctx.fill();
    ctx.beginPath(); prof.forEach((z, i) => { const X = sx(x0 + 2 * i), Y = sz(z); i ? ctx.lineTo(X, Y) : ctx.moveTo(X, Y); });
    ctx.strokeStyle = "rgba(255,255,255,0.55)"; ctx.lineWidth = 1.4; ctx.stroke();
    // body track
    ctx.strokeStyle = "rgba(255,106,34,0.5)"; ctx.lineWidth = 1.2; ctx.beginPath();
    hist.forEach((q, i) => { const X = sx(q.x), Y = sz(q.z); i ? ctx.lineTo(X, Y) : ctx.moveTo(X, Y); }); ctx.stroke();
    // body: a plate tilted by the pitch, with the four feet below it
    const bx = sx(sim.x), bz = sz(sim.z), L = 46 * sc;
    ctx.save(); ctx.translate(bx, bz); ctx.rotate(-sim.pitch); ctx.fillStyle = "#ff6a22"; ctx.fillRect(-L / 2, -2.5, L, 5); ctx.restore();
    LEGS.forEach((n) => {
      const f = sim.legs[n].world, X = sx(f[0]), Y = sz(f[2]);
      ctx.strokeStyle = "rgba(255,255,255,0.25)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(bx + (f[0] - sim.x) * sc * 0.55, bz); ctx.lineTo(X, Y); ctx.stroke();
      ctx.fillStyle = !sim.reach[n] ? "#ff5d5d" : sim.legs[n].swing ? "#ffc857" : "#fff"; ctx.beginPath(); ctx.arc(X, Y, 3.2, 0, 7); ctx.fill();
    });
    ctx.fillStyle = "rgba(255,255,255,0.55)"; ctx.font = "11px system-ui, sans-serif"; ctx.fillText("side view · cm", 8, 14);
  }
  function drawTilt() {
    const { w, h, ctx } = fit(tilt); ctx.clearRect(0, 0, w, h);
    const t1 = sim.time ?? 0, X = (t) => ((t - (t1 - WIN)) / WIN) * w, lim = 30, Y = (a) => h / 2 - (a / lim) * (h / 2 - 8);
    ctx.strokeStyle = "rgba(255,255,255,0.1)"; ctx.lineWidth = 1; [0, 15, -15].forEach((a) => { ctx.beginPath(); ctx.moveTo(0, Y(a)); ctx.lineTo(w, Y(a)); ctx.stroke(); });
    ctx.fillStyle = "rgba(255,255,255,0.5)"; ctx.font = "10px system-ui, sans-serif"; ctx.fillText("+15°", 4, Y(15) - 3); ctx.fillText("−15°", 4, Y(-15) + 11);
    [["p", "#ff6a22"], ["r", "#fff"]].forEach(([k, col]) => { ctx.strokeStyle = col; ctx.lineWidth = 1.8; ctx.lineJoin = "round"; ctx.beginPath(); hist.forEach((q, i) => { const x = X(q.t), y = Y(q[k] * 180 / Math.PI); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); }); ctx.stroke(); });
  }
  onRedraw(side, () => { drawSide(); }); onRedraw(tilt, drawTilt);

  const S = { pitch: $("#tw-s-pitch"), peak: $("#tw-s-peak"), down: $("#tw-s-down"), hits: $("#tw-s-hits") };
  let lastSample = -1;
  function render(dt) {
    robot.root.position.set(sim.x, sim.y, sim.z);
    const R = sim.R; m4.set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1); robot.root.quaternion.setFromRotationMatrix(m4);
    LEGS.forEach((n) => robot.setAngles(n, ...sim.angles[n], true));
    tgt.set(sim.x + 8, sim.y, Math.max(8, sim.z * 0.6));
    if (camSnap) { stage.camera.position.add(tgt.clone().sub(stage.controls.target)); stage.controls.target.copy(tgt); camSnap = false; }
    else { prev.copy(stage.controls.target); stage.controls.target.lerp(tgt, 0.12); stage.camera.position.add(stage.controls.target.clone().sub(prev)); }
    if (dt > 0 && sim.time - lastSample > 0.05) {
      lastSample = sim.time; hist.push({ t: sim.time, x: sim.x, z: sim.z, p: sim.pitch, r: sim.roll }); while (hist.length && hist[0].t < sim.time - WIN) hist.shift();
    }
    peak = Math.max(peak, Math.hypot(sim.pitch, sim.roll) * 180 / Math.PI); minDown = Math.min(minDown, sim.feetDown());
    const bad = LEGS.some((n) => !sim.reach[n]); if (bad && !hitNow) hits++; hitNow = bad;
    setText(S.pitch, fmt(sim.pitch * 180 / Math.PI, 0) + "°"); setText(S.peak, fmt(peak, 0) + "°"); setText(S.down, `${sim.feetDown()} (min ${minDown})`);
    setText(S.hits, String(hits));
    drawSide(); drawTilt(); stage.invalidate();
  }
  stage.animate = (dt) => {
    if (!playing) return false;
    let t = Math.min(dt, 0.05) * rate; const t0 = t;
    while (t > 1e-6) { const d = Math.min(t, 1 / 90); sim.step(d); sim.time = (sim.time ?? 0) + d; t -= d; }
    if (sim.x > END) startRun(); else render(t0);
    return true;
  };
  setTerrain("slope");
  window.__tw = { sim, stage };
}
