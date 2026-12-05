// pet.js -- a tiny Venom that lives on the page and does its own thing.
// It is the playground's kinematic walker (playsim.js) under a small behaviour loop: stroll, trot somewhere, look around,
// rest, twirl, stand tall, dash about, glance at the pointer. Come near with the pointer and it runs; click it and it leaves.
// A small fixed canvas rides on the robot; the scene is a 3/4 view of flat ground, so screen position <-> ground is a plain scale.
import * as THREE from "three";
import { loadModel, buildRobot } from "./rig.js";
import { createSim, LEGS } from "./playsim.js";
import { getInverse, trunkToLeg } from "./ik.js";

const SIZE = 210;                       // canvas edge, CSS px
const PX = 2.2;                         // screen px per cm along x (the robot is ~30 cm wide, so ~66 px)
const ELEV = 52 * Math.PI / 180;        // camera elevation
const SY = Math.sin(ELEV);              // ground y is foreshortened by this
const LIFT = 5;                         // the camera looks at this height, so the canvas centre sits a little above the ground point
const MARGIN = 50;                      // keep the pet this many px inside the window
const GAP = 105;                        // px: pets keep at least this far apart
const SHY = 170;                        // px: a pointer closer than this makes it skip away
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const rnd = (a, b) => a + Math.random() * (b - a);
const lerp = (a, b, t) => a + (b - a) * t;
const ease = (t) => (t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2);

const COLORS = [0xff7a2e, 0x2ec4b6, 0x9d7bff];     // orange, teal, violet

export async function initPet() {
  if (matchMedia("(max-width: 760px), (pointer: coarse)").matches) return;   // no mini venoms on phones: no pointer to play with, and they crowd the page
  if (window.__petsStarted) return;                      // home.js and ui.js may both ask
  window.__petsStarted = true;
  let off = false, saved = null;
  try { saved = localStorage.getItem("venomPet2"); } catch {}
  off = saved === "off";   // on by default; the toggle remembers a choice

  const btn = document.createElement("button");
  btn.className = "pet-toggle"; btn.type = "button";
  const paint = () => { btn.setAttribute("aria-pressed", String(!off)); btn.textContent = off ? "Mini venoms: off" : "Mini venoms: on"; };
  paint(); document.body.appendChild(btn);

  // ---- web-zip effects: one full-window canvas above the pets for the thread and a speech bubble ----
  const fx = document.createElement("canvas"); fx.setAttribute("aria-hidden", "true");
  fx.style.cssText = "position:fixed;left:0;top:0;width:100vw;height:100vh;z-index:42;pointer-events:none";
  document.body.appendChild(fx);
  const fctx = fx.getContext("2d"); let fdpr = 1;
  const fit = () => { fdpr = Math.min(devicePixelRatio || 1, 2); fx.width = Math.round(innerWidth * fdpr); fx.height = Math.round(innerHeight * fdpr); };
  fit(); addEventListener("resize", fit);
  const fxs = [];
  const clk = () => performance.now() / 1000;
  (function fxLoop() {
    requestAnimationFrame(fxLoop);
    if (!fxs.length && !fx.dataset.dirty) return;
    fctx.setTransform(fdpr, 0, 0, fdpr, 0, 0); fctx.clearRect(0, 0, innerWidth, innerHeight);
    const now = clk(); for (let k = fxs.length - 1; k >= 0; k--) if (!fxs[k](fctx, now)) fxs.splice(k, 1);
    fx.dataset.dirty = fxs.length ? "1" : "";
  })();
  function say(pet, text, secs = 1) {                        // speech bubble that follows a pet
    const t0 = clk();
    fxs.push((c, now) => {
      const age = now - t0; if (age > secs) return false;
      const a = Math.min(1, age / 0.14, (secs - age) / 0.25), [x, y] = pet.pos(), by = y - 66;
      c.save(); c.globalAlpha = a; c.font = "600 12px system-ui, -apple-system, sans-serif";
      const w = c.measureText(text).width + 20, h = 24, r = 9, x0 = x - w / 2, y0 = by - h;
      c.translate(x, by); c.scale(0.85 + 0.15 * a, 0.85 + 0.15 * a); c.translate(-x, -by);
      c.beginPath(); c.moveTo(x0 + r, y0); c.arcTo(x0 + w, y0, x0 + w, y0 + h, r); c.arcTo(x0 + w, y0 + h, x0, y0 + h, r); c.arcTo(x0, y0 + h, x0, y0, r); c.arcTo(x0, y0, x0 + w, y0, r);
      c.lineTo(x + 4, by); c.lineTo(x, by + 7); c.lineTo(x - 4, by); c.closePath();
      c.fillStyle = "rgba(255,255,255,.96)"; c.strokeStyle = "rgba(0,0,0,.25)"; c.lineWidth = 1; c.fill(); c.stroke();
      c.fillStyle = "#101014"; c.textAlign = "center"; c.textBaseline = "middle"; c.fillText(text, x, y0 + h / 2 + 0.5);
      c.restore(); return true;
    });
  }
  function web(getA, getB, life = 1.5, grow = 0.15) {        // a thread that shoots from A to B and stays until it is killed
    const t0 = clk(); let endAt = t0 + life;
    const h = { kill() { endAt = Math.min(endAt, clk() + 0.2); } };
    fxs.push((c, now) => {
      if (now > endAt) return false;
      const a = Math.max(0, Math.min(1, (endAt - now) / 0.2)), p = Math.min(1, (now - t0) / grow), A = getA(), B = getB();
      const x = lerp(A[0], B[0], p), y = lerp(A[1], B[1], p), sag = Math.min(12, Math.hypot(B[0] - A[0], B[1] - A[1]) * 0.04) * (1 - p * 0.6);
      c.save(); c.globalAlpha = a; c.lineCap = "round";
      c.beginPath(); c.moveTo(A[0], A[1]); c.quadraticCurveTo((A[0] + x) / 2, (A[1] + y) / 2 + sag, x, y);
      c.strokeStyle = "rgba(30,35,55,.35)"; c.lineWidth = 3; c.stroke();
      c.strokeStyle = "rgba(255,255,255,.97)"; c.lineWidth = 1.5; c.stroke();
      if (p >= 1) {                                          // sticky splat where it lands
        c.translate(B[0], B[1]); c.strokeStyle = "rgba(255,255,255,.95)"; c.lineWidth = 1.2;
        for (let q = 0; q < 6; q++) { const t = (q / 6) * Math.PI * 2 + 0.3; c.beginPath(); c.moveTo(Math.cos(t) * 2, Math.sin(t) * 2); c.lineTo(Math.cos(t) * 7, Math.sin(t) * 7); c.stroke(); }
      }
      c.restore(); return true;
    });
    return h;
  }

  let T;
  try { T = await loadModel(); } catch { btn.remove(); return; }

  // ground <-> screen, shared by every pet: the ground origin is the bottom-right of the window
  const ox = innerWidth - 150, oy = innerHeight - 120;
  const toScreen = (x, y) => [ox + x * PX, oy - y * PX * SY];
  const toGround = (px, py) => [(px - ox) / PX, -(py - oy) / (PX * SY)];
  const inside = ([x, y]) => { const [px, py] = toScreen(x, y); return px > MARGIN && px < innerWidth - MARGIN && py > MARGIN + 30 && py < innerHeight - MARGIN; };

  const cur = { x: null, y: null, at: -1e9, inside: false };
  const note = (e) => { cur.x = e.clientX; cur.y = e.clientY; cur.at = performance.now(); cur.inside = true; };
  addEventListener("pointermove", note, { passive: true });
  addEventListener("pointerdown", note, { passive: true });
  document.documentElement.addEventListener("pointerleave", () => { cur.inside = false; });

  const pets = [];
  function spawn(color, i) {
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

  const robot = buildRobot(T, LEGS, { legColor: color });
  scene.add(robot.root);

  const sim = createSim();
  sim.setGait("trot");
  const m4 = new THREE.Matrix4();

  sim.yaw = Math.PI * rnd(0.6, 1.0);
  let gone = false, lift = 0, hide = 0, shiver = false; const tuck = {};      // hide: 0 standing .. 1 curled up
  const teleport = (x, y) => { const dx = x - sim.x, dy = y - sim.y; sim.x = x; sim.y = y; for (const n of LEGS) { sim.legs[n].world[0] += dx; sim.legs[n].world[1] += dy; } };
  // Start beyond a random side of the window; the behaviour loop will bring
  // each pet in from a different height instead of popping them into place.
  { const edgeX = Math.random() < 0.5 ? -95 : innerWidth + 95, edgeY = rnd(MARGIN + 45, innerHeight - MARGIN - 25); const g = toGround(edgeX, edgeY); teleport(g[0], g[1]); }

  // pets keep out of each other's way: targets are chosen away from the others, and one that gets too close steps aside
  const others = () => pets.filter((o) => o !== api && !o.gone());
  const clear = (p, gap = GAP * 1.15) => { const [px, py] = toScreen(...p); return others().every((o) => { const [qx, qy] = toScreen(o.sim.x, o.sim.y); return Math.hypot(px - qx, py - qy) > gap; }); };
  const HARD = GAP * 0.9;                                  // hard floor: no two pets ever closer than this, whatever they are doing (asleep, entering, leaving...)
  let nudged = false;
  function crowded() {
    let hit = null, hd = GAP;
    for (const o of others()) {
      const [px, py] = toScreen(sim.x, sim.y), [qx, qy] = toScreen(o.sim.x, o.sim.y);
      let dx = px - qx, dy = py - qy, d = Math.hypot(dx, dy);
      if (d < hd) { hd = d; hit = o; }
      if (d < HARD) {
        if (d < 1) { const a = Math.random() * 6.283; dx = Math.cos(a); dy = Math.sin(a); d = 1; }
        const k = (HARD - d) * 0.5 + 0.5;                 // each of the two pets moves half the overlap
        teleport(sim.x + (dx / d) * k / PX, sim.y - (dy / d) * k / (PX * SY)); nudged = true;
      }
    }
    return hit;
  }
  // Pets play at the edges of the window (the side gutters and the bottom strip), clear of the text. Every so often one
  // wanders in over the page for a few seconds, then heads back out. `visiting` lifts the restriction.
  let visiting = false, visitUntil = 0, nextVisit = performance.now() + 14000 + i * 17000 + rnd(0, 12000);
  const gutter = () => Math.max(0, (innerWidth - 1180) / 2);
  const onEdge = (p) => { const [px, py] = toScreen(...p), g = gutter(); return py > innerHeight * 0.82 || px < g + 30 || px > innerWidth - g - 30; };
  const edgeSpot = () => {                                  // a point in a text-free zone, whichever side is nearer
    const [px] = toScreen(sim.x, sim.y), g = Math.max(gutter(), 0), left = px < innerWidth / 2;
    const x = g > 90 ? (left ? rnd(MARGIN + 20, g) : rnd(innerWidth - g, innerWidth - MARGIN - 20)) : rnd(innerWidth * 0.2, innerWidth * 0.8);
    return toGround(x, g > 90 && Math.random() < 0.7 ? rnd(MARGIN + 80, innerHeight - MARGIN - 20) : innerHeight - rnd(60, 100));
  };
  // a random ground point `lo`..`hi` cm away that is still on screen
  // `low` prefers the bottom strip of the window, where it is out of the way of the text
  function spot(lo, hi, from = [sim.x, sim.y], low = false) {
    for (let i = 0; i < 40; i++) {
      const a = Math.random() * Math.PI * 2, r = rnd(lo, hi), p = [from[0] + Math.cos(a) * r, from[1] + Math.sin(a) * r];
      if (inside(p) && (visiting || onEdge(p)) && (i > 34 || clear(p)) && (!low || i > 25 || toScreen(...p)[1] > innerHeight * 0.72)) return p;
    }
    return visiting ? toGround(innerWidth / 2, innerHeight / 2) : edgeSpot();
  }
  // walked off one side: come back in from the other, carrying the planted feet along
  function loop() {
    const [px, py] = toScreen(sim.x, sim.y), span = innerWidth + 140;
    if (px > -70 && px < innerWidth + 70) return null;
    const fromRight = px > innerWidth / 2, dx = (fromRight ? -span : span) / PX;
    sim.x += dx; for (const n of LEGS) sim.legs[n].world[0] += dx;
    const gx = Math.max(gutter(), 130), g = goTo(toGround(fromRight ? innerWidth - rnd(MARGIN + 20, gx) : rnd(MARGIN + 20, gx), py), 3.2, 20); g.free = true; return g;
  }
  const keepInside = () => {
    const [px, py] = toScreen(sim.x, sim.y);
    const cx = clamp(px, MARGIN, innerWidth - MARGIN), cy = clamp(py, MARGIN + 30, innerHeight - MARGIN);
    if (cx !== px || cy !== py) { const g = toGround(cx, cy); sim.x = g[0]; sim.y = g[1]; }
  };

  // ---- behaviour ----
  // Each action is { rate, run(dt) -> true while still going }. `act` is the one in progress.
  let act = null, entering = true, pause = 1.2 + i * 0.9, force = 0, last = "";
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
    // web zip: face a far spot, thwip a thread to it and get reeled across
    zip: [2, () => {
      const to = spot(170, 340), end = toScreen(to[0], to[1]); let st = 0, t = 0, from = null, thread = null;
      return { rate: 2, fancy: true,
        run(dt) {
          if (st === 0) { if (!turnTo(heading(to), 0.1)) return true; st = 1; t = 0; say(api, "thwip!", 0.9); thread = web(() => api.pos(), () => [end[0], end[1] - 6], 1.6, 0.16); }
          if (st === 1) { if ((t += dt) < 0.2) return true; st = 2; t = 0; from = [sim.x, sim.y]; }
          if (st === 2) {
            t += dt; const p = Math.min(1, t / 0.5); teleport(lerp(from[0], to[0], ease(p)), lerp(from[1], to[1], ease(p))); lift = Math.sin(p * Math.PI) * 12;
            if (p < 1) return true;
            lift = 0; st = 3; t = 0; thread.kill();
          }
          return (t += dt) < 0.3;
        },
        end() { lift = 0; thread?.kill(); } };
    }],
    peek:   [1.5, () => { if (cur.x == null) return null; const to = toGround(cur.x, cur.y); let held = 0; return { rate: 2.8, run(dt) { if (!turnTo(heading(to), 0.12)) return true; return (held += dt) < rnd(1.2, 1.8); } }; }],
  };
  {
    const entry = edgeSpot();
    act = goTo(entry, 3.2, 20); act.enter = true;
  }
  const ACROSS = new Set(["cross", "peek"]);          // these head over the page, so only on a visit
  function pick() {
    const names = Object.keys(ACTIONS).filter((n) => n !== last && (visiting || !ACROSS.has(n)));
    let tot = names.reduce((s, n) => s + ACTIONS[n][0], 0), r = Math.random() * tot, name = names[0];
    for (const n of names) { r -= ACTIONS[n][0]; if (r <= 0) { name = n; break; } }
    const a = ACTIONS[name][1]();
    if (!a) return pick();
    last = name;
    return a;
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
  // click him and he gets shy: curls into a ball and trembles, peeks out, then (if you are still close) hides again, else unfurls
  let leaving = false;
  function shyHide() {
    if (leaving) return; leaving = true; act?.end?.(); act = null; sim.tall = false; sim.cmd.v = sim.cmd.w = 0;
    for (const n of LEGS) {                                                  // folded pose: feet pulled up under the body (as the big mascot's tuck)
      const b = sim.legs[n].body, q = trunkToLeg(n, b[0], b[1], b[2]), r = getInverse(q[0] * 0.55, q[1] * 0.8, -6.5);
      tuck[n] = r.ok ? [r.th1, r.th2, r.th3 - 90] : null;
    }
    say(api, "eep!", 0.9);
    let st = 0, t = 0, h0 = 0, hold = 0, tries = 0;
    const near = () => cur.inside && cur.x != null && Math.hypot(cur.x - toScreen(sim.x, sim.y)[0], cur.y - toScreen(sim.x, sim.y)[1] + 12) < SHY * 1.1;
    act = { rate: 1, fancy: true, yield: true,
      run(dt) {
        t += dt;
        if (st === 0) { const k = ease(Math.min(1, t / 0.28)); hide = lerp(h0, 1, k); if (t < 0.28) return true; st = 1; t = 0; hold = rnd(1.6, 2.4); }
        if (st === 1) { hide = 1; shiver = true; if (t < hold) return true; shiver = false; st = 2; t = 0; }
        if (st === 2) {                                                      // peek out
          hide = lerp(1, 0.5, ease(Math.min(1, t / 0.35)));
          if (t < 1.2) return true;
          if (near() && tries++ < 2) { st = 0; t = 0; h0 = hide; say(api, "eep!", 0.8); return true; }
          st = 3; t = 0;
        }
        hide = lerp(0.5, 0, ease(Math.min(1, t / 0.4)));                     // unfurl
        return t < 0.4;
      },
      end() { hide = 0; shiver = false; leaving = false; } };
  }
  addEventListener("pointerdown", (e) => {
    if (off || gone || leaving) return;
    const [px, py] = toScreen(sim.x, sim.y);
    if (Math.hypot(e.clientX - px, e.clientY - py + 14) > 46) return;
    shyHide();
  }, { passive: true });

  let lastT = performance.now(), shown = false;
  function frame(now) {
    requestAnimationFrame(frame);
    const dt = Math.min(0.05, (now - lastT) / 1000); lastT = now;
    if (off || gone) return;
    force = Math.max(0, force - dt);
    if (!leaving && !entering) {
      if (!visiting && now > nextVisit && !act?.flee) { visiting = true; visitUntil = now + rnd(8000, 14000); if (act && !act.flee) { act.end?.(); act = null; sim.cmd.v = sim.cmd.w = 0; } pause = 0; }
      else if (visiting && now > visitUntil) {
        visiting = false; nextVisit = now + rnd(35000, 70000);
        act?.end?.(); const g = goTo(edgeSpot(), 4, 30); g.free = false; act = g; sim.tall = false;
      }
    }
    const wasLeaving = leaving;
    const flee = shy(), near = flee ? null : crowded();
    if (flee) { act?.end?.(); act = flee; sim.tall = false; pause = 0; }
    else if (near && i > near.index && !leaving && !act?.flee && !act?.yield && !act?.enter) { // the later pet gives way
      let best = null, bd = -1;
      for (let k = 0; k < 14; k++) { const p = spot(60, 150), [qx, qy] = toScreen(near.sim.x, near.sim.y), [rx, ry] = toScreen(...p), d = Math.hypot(rx - qx, ry - qy); if (d > bd) { bd = d; best = p; } }
      act?.end?.(); act = goTo(best, 5, 6); act.yield = true; sim.tall = false; pause = 0.4;
    }
    if (act) {
      if (!act.run(dt)) { const wasEntering = act.enter; act.end?.(); act = null; sim.cmd.v = sim.cmd.w = 0; pause = rnd(0.4, 1.4); if (wasEntering) entering = false; }
    } else if (sim.resting && Math.abs(sim.vel) < 0.1 && (pause -= dt) <= 0) {
      act = pick();
    }
    const busy = !sim.resting || Math.abs(sim.vel) > 0.01 || Math.abs(sim.wel) > 0.001 || sim.cmd.v || sim.cmd.w || force > 0;
    if (busy) {
      let t = dt * (act ? act.rate : 2) * pace;
      while (t > 1e-6) { const s = Math.min(t, 1 / 90); sim.step(s); t -= s; }
      const back = !wasLeaving && act?.free ? loop() : null;
      if (back) act = back; else if (!wasLeaving && !act?.free && !act?.enter && !entering) keepInside();
      pose();
    } else if (!shown || nudged || act?.fancy) pose();
    nudged = false;
    if (!shown) { shown = true; cv.style.opacity = "1"; }
  }

  function place() {
    const [px, py] = toScreen(sim.x, sim.y);
    cv.style.transform = `translate3d(${(px - SIZE / 2).toFixed(1)}px, ${(py - SIZE / 2 - LIFT * Math.cos(ELEV) * PX - lift).toFixed(1)}px, 0)`;
  }
  function pose() {
    const sc = 1 - 0.38 * hide; robot.root.scale.setScalar(sc);
    robot.root.position.set(shiver ? rnd(-0.35, 0.35) : 0, shiver ? rnd(-0.35, 0.35) : 0, sim.z * sc);
    shadow.scale.set(21 * (1 - 0.3 * hide), 16 * (1 - 0.3 * hide), 1);
    const R = sim.R; m4.set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1);
    robot.root.quaternion.setFromRotationMatrix(m4);
    LEGS.forEach((n) => { const a = sim.angles[n], t = tuck[n]; robot.setAngles(n, ...(hide > 0 && t ? a.map((v, j) => lerp(v, t[j], hide)) : a), true); });
    place(); renderer.render(scene, cam);
  }
  pose();
  requestAnimationFrame((t) => { lastT = t; frame(t); });

  addEventListener("resize", () => { keepInside(); place(); });
  const pace = [1, 0.88, 1.12][i % 3];
  const api = {
    gone: () => gone, index: i, get leaving() { return leaving; },
    stop() { act?.end?.(); act = null; sim.cmd.v = sim.cmd.w = 0; cv.style.opacity = "0"; },
    start() { gone = false; leaving = false; const g = spot(0, 400, [0, 0]); teleport(g[0], g[1]); pause = 0.6 + i * 0.7; pose(); cv.style.opacity = "1"; },
    pos() { const [px, py] = toScreen(sim.x, sim.y); return [px, py - 16 - lift]; },
    run(n) { act?.end?.(); act = ACTIONS[n][1](); last = n; }, sim, get act() { return last; },
  };
  return api;
  }
  try { COLORS.forEach((c, i) => pets.push(spawn(c, i))); } catch (e) { console.error("pet", e); pets.forEach((p) => p.stop()); btn.remove(); return; }
  if (off) pets.forEach((p) => p.stop());

  btn.addEventListener("click", () => {
    off = !off; paint();
    try { localStorage.setItem("venomPet2", off ? "off" : "on"); } catch {}
    pets.forEach((p) => (off ? p.stop() : p.start()));
  });
  window.__pets = pets;
}
