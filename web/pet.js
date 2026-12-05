// pet.js -- a tiny Venom that lives on the page and does its own thing.
// It is the playground's kinematic walker (playsim.js) under a small behaviour loop: stroll, trot somewhere, look around,
// rest, twirl, stand tall, dash about, glance at the pointer. Come near with the pointer and it runs; click it and it leaves.
// A small fixed canvas rides on the robot; the scene is a 3/4 view of flat ground, so screen position <-> ground is a plain scale.
import * as THREE from "three";
import { loadModel, buildRobot } from "./rig.js";
import { createSim, LEGS } from "./playsim.js";

const SIZE = 210;                       // canvas edge, CSS px
const PX = 2.2;                         // screen px per cm along x (the robot is ~30 cm wide, so ~66 px)
const ELEV = 52 * Math.PI / 180;        // camera elevation
const SY = Math.sin(ELEV);              // ground y is foreshortened by this
const LIFT = 5;                         // the camera looks at this height, so the canvas centre sits a little above the ground point
const MARGIN = 50;                      // keep the pet this many px inside the window
const SHY = 170;                        // px: a pointer closer than this makes it skip away
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const rnd = (a, b) => a + Math.random() * (b - a);

export async function initPet() {
  let off = false, saved = null;
  try { saved = localStorage.getItem("venomPet"); } catch {}
  off = saved ? saved === "off" : matchMedia("(prefers-reduced-motion: reduce)").matches;   // motion-sensitive visitors opt in

  const btn = document.createElement("button");
  btn.className = "pet-toggle"; btn.type = "button";
  const paint = () => { btn.setAttribute("aria-pressed", String(!off)); btn.textContent = off ? "Pet: off" : "Pet: on"; };
  paint(); document.body.appendChild(btn);

  let T;
  try { T = await loadModel(); } catch { btn.remove(); return; }

  const cv = document.createElement("canvas");
  cv.className = "pet"; cv.setAttribute("aria-hidden", "true");
  document.body.appendChild(cv);
  let renderer;
  try { renderer = new THREE.WebGLRenderer({ canvas: cv, antialias: true, alpha: true }); } catch { cv.remove(); btn.remove(); return; }
  renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2)); renderer.setSize(SIZE, SIZE, false); renderer.setClearColor(0x000000, 0);

  const scene = new THREE.Scene();
  const h = SIZE / 2 / PX;
  const cam = new THREE.OrthographicCamera(-h, h, h, -h, 1, 400);
  cam.up.set(0, 0, 1);
  const D = 150; cam.position.set(0, -Math.cos(ELEV) * D, LIFT + Math.sin(ELEV) * D); cam.lookAt(0, 0, LIFT);
  scene.add(new THREE.HemisphereLight(0xffffff, 0xc8c4d0, 1.9));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(40, -50, 90); scene.add(sun);
  const fill = new THREE.DirectionalLight(0xffffff, 0.7); fill.position.set(-60, 40, 30); scene.add(fill);

  const shadow = new THREE.Mesh(new THREE.CircleGeometry(1, 40), new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.26, depthWrite: false }));
  shadow.scale.set(21, 16, 1); shadow.position.z = 0.05; scene.add(shadow);

  const robot = buildRobot(T, LEGS, { legColor: 0xff7a2e });
  scene.add(robot.root);

  const sim = createSim();
  sim.setGait("trot");
  const m4 = new THREE.Matrix4();

  // ground <-> screen: ground origin is where the pet first appears
  const ox = innerWidth - 150, oy = innerHeight - 120;
  const toScreen = (x, y) => [ox + x * PX, oy - y * PX * SY];
  const toGround = (px, py) => [(px - ox) / PX, -(py - oy) / (PX * SY)];
  sim.yaw = Math.PI * 0.8;

  const cur = { x: null, y: null, at: -1e9, inside: false };
  const note = (e) => { cur.x = e.clientX; cur.y = e.clientY; cur.at = performance.now(); cur.inside = true; };
  addEventListener("pointermove", note, { passive: true });
  addEventListener("pointerdown", note, { passive: true });
  document.documentElement.addEventListener("pointerleave", () => { cur.inside = false; });

  const inside = ([x, y]) => { const [px, py] = toScreen(x, y); return px > MARGIN && px < innerWidth - MARGIN && py > MARGIN + 30 && py < innerHeight - MARGIN; };
  // a random ground point `lo`..`hi` cm away that is still on screen
  // `low` prefers the bottom strip of the window, where it is out of the way of the text
  function spot(lo, hi, from = [sim.x, sim.y], low = false) {
    for (let i = 0; i < 40; i++) {
      const a = Math.random() * Math.PI * 2, r = rnd(lo, hi), p = [from[0] + Math.cos(a) * r, from[1] + Math.sin(a) * r];
      if (inside(p) && (!low || i > 25 || toScreen(...p)[1] > innerHeight * 0.72)) return p;
    }
    return toGround(innerWidth / 2, innerHeight / 2);
  }
  // walked off one side: come back in from the other, carrying the planted feet along
  function loop() {
    const [px, py] = toScreen(sim.x, sim.y), span = innerWidth + 140;
    if (px > -70 && px < innerWidth + 70) return null;
    const fromRight = px > innerWidth / 2, dx = (fromRight ? -span : span) / PX;
    sim.x += dx; for (const n of LEGS) sim.legs[n].world[0] += dx;
    const g = goTo(toGround(innerWidth * (fromRight ? rnd(0.15, 0.35) : rnd(0.65, 0.85)), py), 3.2, 20); g.free = true; return g;
  }
  const keepInside = () => {
    const [px, py] = toScreen(sim.x, sim.y);
    const cx = clamp(px, MARGIN, innerWidth - MARGIN), cy = clamp(py, MARGIN + 30, innerHeight - MARGIN);
    if (cx !== px || cy !== py) { const g = toGround(cx, cy); sim.x = g[0]; sim.y = g[1]; }
  };

  // ---- behaviour ----
  // Each action is { rate, run(dt) -> true while still going }. `act` is the one in progress.
  let act = null, pause = 1.5, force = 0, last = "";
  const heading = (to) => Math.atan2(to[1] - sim.y, to[0] - sim.x);
  const turnTo = (yaw, tol = 0.1) => {                    // spot turn toward a heading; true once facing it
    const err = wrap(yaw - sim.yaw);
    sim.cmd.v = 0; sim.cmd.w = Math.abs(err) > tol ? clamp(err * 2.2, -1, 1) : 0;
    return Math.abs(err) <= tol;
  };
  function goTo(to, rate, timeout = 14) {                 // turn, then walk until close
    const o = { rate, t: 0, run(dt) {
      const t = (o.t += dt);
      const dx = to[0] - sim.x, dy = to[1] - sim.y;
      if (Math.hypot(dx, dy) < 7 || t > timeout) return false;
      const err = wrap(Math.atan2(dy, dx) - sim.yaw);
      sim.cmd.w = clamp(err * 2.2, -1, 1); sim.cmd.v = Math.abs(err) < 0.7 ? 1 : 0;
      return true;
    } };
    return o;
  }
  const goStep = (to, rate) => { const g = goTo(to, rate, 40); return (dt) => g.run(dt); };
  const wait = (s) => { let t = 0; return (dt) => ((t += dt) < s); };
  function sequence(rate, steps) {                        // run a list of (dt)->bool steps one after another
    let i = 0;
    return { rate, run(dt) { while (i < steps.length) { if (steps[i](dt)) return true; sim.cmd.v = sim.cmd.w = 0; i++; dt = 0; } return false; } };
  }
  const ACTIONS = {
    stroll: [3, () => goTo(spot(40, 110, undefined, true), 2.4)],
    trot:   [3, () => goTo(spot(120, 320, undefined, true), 4.2)],
    dash:   [1, () => { const pts = [spot(80, 200)]; pts.push(spot(80, 200, pts[0]), spot(80, 200, pts[1]));
                        let k = 0, g = goTo(pts[0], 7); return { rate: 7, run(dt) { if (g.run(dt)) return true; if (++k >= pts.length) return false; g = goTo(pts[k], 7); return true; } }; }],
    look:   [3, () => lookAround()],
    // an unhurried walk along the bottom edge, a pause to look around, then off the far side (he loops back in from the other)
    cross:  [2.5, () => {
      const [px] = toScreen(sim.x, sim.y), toRight = px < innerWidth / 2, y = innerHeight - rnd(70, 110);
      const mid = toGround(innerWidth * (toRight ? rnd(0.4, 0.6) : rnd(0.4, 0.6)), y), out = toGround(toRight ? innerWidth + 110 : -110, y);
      const a = sequence(3, [goStep(mid, 3.2), wait(rnd(0.8, 1.6)), goStep(out, 3.2)]); a.free = true; return a;
    }],
    rest:   [2, () => sequence(1, [wait(rnd(2.5, 6))])],
    twirl:  [1.5, () => { const dir = Math.random() < 0.5 ? -1 : 1, turns = Math.random() < 0.4 ? 2 : 1; let prev = sim.yaw, acc = 0;
                          return { rate: 4.5, run() { acc += Math.abs(wrap(sim.yaw - prev)); prev = sim.yaw; sim.cmd.v = 0; sim.cmd.w = dir; return acc < turns * Math.PI * 2 - 0.4; } }; }],
    tall:   [1.5, () => { let on = false; return { rate: 1, run: ((w) => (dt) => { if (!on) { on = true; sim.tall = true; force = 3.6; } return w(dt); })(wait(rnd(2.2, 3.4))), end() { sim.tall = false; force = 2.5; } }; }],
    peek:   [1.5, () => { if (cur.x == null) return null; const to = toGround(cur.x, cur.y); let held = 0; return { rate: 2.8, run(dt) { if (!turnTo(heading(to), 0.12)) return true; return (held += dt) < rnd(1.2, 1.8); } }; }],
  };
  function pick() {
    const names = Object.keys(ACTIONS).filter((n) => n !== last);
    let tot = names.reduce((s, n) => s + ACTIONS[n][0], 0), r = Math.random() * tot, name = names[0];
    for (const n of names) { r -= ACTIONS[n][0]; if (r <= 0) { name = n; break; } }
    const a = ACTIONS[name][1]();
    if (!a) return pick();
    last = name; return a;
  }
  function lookAround() {                                 // a few spot turns to random headings, each with a pause
    let yaw = sim.yaw; const steps = [];
    for (let i = 0, n = Math.round(rnd(2, 3)); i < n; i++) {
      let a = null;
      steps.push(() => { if (a == null) { a = yaw + rnd(0.9, 2.4) * (Math.random() < 0.5 ? -1 : 1); yaw = a; } return !turnTo(a); }, wait(rnd(0.5, 1.3)));
    }
    return sequence(2.8, steps);
  }

  // run from the pointer: pick the on-screen spot, a few strides off, that is farthest from it
  function shy() {
    if (leaving || !cur.inside || cur.x == null) return null;
    const [px, py] = toScreen(sim.x, sim.y);
    if (Math.hypot(cur.x - px, cur.y - py + 12) > SHY) return null;
    if (act?.flee && act.t < 0.7) return null;                        // let a dash get going before re-planning
    const [gx, gy] = toGround(cur.x, cur.y);
    let best = null, bd = -1;
    for (let i = 0; i < 16; i++) { const p = spot(70, 170), d = Math.hypot(p[0] - gx, (p[1] - gy) * 1.3); if (d > bd) { bd = d; best = p; } }
    const g = goTo(best, 9, 6); g.flee = true; return g;
  }
  // click him and he leaves: bolts off the nearest side of the window and stays gone until the toggle is pressed
  let leaving = false;
  addEventListener("pointerdown", (e) => {
    if (off || leaving) return;
    const [px, py] = toScreen(sim.x, sim.y);
    if (Math.hypot(e.clientX - px, e.clientY - py + 14) > 46) return;
    leaving = true; act?.end?.(); sim.tall = false;
    const edge = px < innerWidth / 2 ? -140 : innerWidth + 140, to = toGround(edge, py), g = goTo(to, 10, 8);
    act = { rate: 10, run: (dt) => g.run(dt), end() { leaving = false; off = true; cv.style.opacity = "0"; paint(); try { localStorage.setItem("venomPet", "off"); } catch {} } };
  }, { passive: true });

  let lastT = performance.now(), shown = false;
  function frame(now) {
    requestAnimationFrame(frame);
    const dt = Math.min(0.05, (now - lastT) / 1000); lastT = now;
    if (off) return;
    force = Math.max(0, force - dt);
    const wasLeaving = leaving;
    const flee = shy();
    if (flee) { act?.end?.(); act = flee; sim.tall = false; pause = 0; }
    if (act) {
      if (!act.run(dt)) { act.end?.(); act = null; sim.cmd.v = sim.cmd.w = 0; pause = rnd(0.4, 1.4); }
    } else if (sim.resting && Math.abs(sim.vel) < 0.1 && (pause -= dt) <= 0) {
      act = pick();
    }
    const busy = !sim.resting || Math.abs(sim.vel) > 0.01 || Math.abs(sim.wel) > 0.001 || sim.cmd.v || sim.cmd.w || force > 0;
    if (busy) {
      let t = dt * (act ? act.rate : 2);
      while (t > 1e-6) { const s = Math.min(t, 1 / 90); sim.step(s); t -= s; }
      const back = !wasLeaving && act?.free ? loop() : null;
      if (back) act = back; else if (!wasLeaving && !act?.free) keepInside();
      pose();
    } else if (!shown) pose();
    if (!shown) { shown = true; cv.style.opacity = "1"; }
  }

  function place() {
    const [px, py] = toScreen(sim.x, sim.y);
    cv.style.transform = `translate3d(${(px - SIZE / 2).toFixed(1)}px, ${(py - SIZE / 2 - LIFT * Math.cos(ELEV) * PX).toFixed(1)}px, 0)`;
  }
  function pose() {
    robot.root.position.set(0, 0, sim.z);
    const R = sim.R; m4.set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1);
    robot.root.quaternion.setFromRotationMatrix(m4);
    LEGS.forEach((n) => robot.setAngles(n, ...sim.angles[n], true));
    place(); renderer.render(scene, cam);
  }
  pose();
  requestAnimationFrame((t) => { lastT = t; frame(t); });

  btn.addEventListener("click", () => {
    off = !off; paint();
    try { localStorage.setItem("venomPet", off ? "off" : "on"); } catch {}
    cv.style.opacity = off ? "0" : "1";
    if (off) { act?.end?.(); act = null; sim.cmd.v = sim.cmd.w = 0; }
  });
  addEventListener("resize", () => { keepInside(); place(); });
  window.__pet = { sim, get act() { return last; }, run(n) { act?.end?.(); act = ACTIONS[n][1](); last = n; } };
}
