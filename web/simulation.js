// simulation.js -- the Simulation tab: runtime toggle, photo compare, servo torque-speed curve, IMU model demo.
import { $, $$, fit, onRedraw, bindRange, setText, fmt, initChrome } from "./ui.js";

initChrome("header.tab-head > *, main section > *");

/* ---- Sim2Real loop: swap the actuation and sensing layer ---- */
const HAL = {
  sim: ["Simulated servos", "position PD · torque-speed limit", "Simulated IMU", "80 Hz · 25 ms lag · noise"],
  robot: ["Real servos", "PCA9685 · I²C PWM", "Real IMU", "MPU-9250 via RTIMULib"],
};
$$('input[name="htarget"]').forEach((r) => r.addEventListener("change", () => {
  if (!r.checked) return; const t = HAL[r.value];
  setText($("#f-act"), t[0]); setText($("#f-act-s"), t[1]); setText($("#f-obs"), t[2]); setText($("#f-obs-s"), t[3]);
}));

/* ---- photos: front / top ---- */
const VIEWS = { front: ["assets/img/real_front.jpg", "assets/img/sim_front.jpg"], top: ["assets/img/real_top.jpg", "assets/img/sim_top.jpg"] };
$$('input[name="pview"]').forEach((r) => r.addEventListener("change", () => { if (!r.checked) return; $("#img-real").src = VIEWS[r.value][0]; $("#img-sim").src = VIEWS[r.value][1]; }));

const ORANGE = "#ff6a22", GREY = "#9aa3b2", GRID = "rgba(255,255,255,0.08)", TXT = "rgba(255,255,255,0.55)";
const axes = (ctx, w, h, m, xl, yl) => {
  ctx.strokeStyle = GRID; ctx.lineWidth = 1; ctx.fillStyle = TXT; ctx.font = "11px Outfit, system-ui, sans-serif";
  for (let i = 0; i <= 4; i++) { const y = m.t + (h - m.t - m.b) * i / 4; ctx.beginPath(); ctx.moveTo(m.l, y); ctx.lineTo(w - m.r, y); ctx.stroke(); }
  ctx.textAlign = "center"; ctx.fillText(xl, (m.l + w - m.r) / 2, h - 4);
  ctx.save(); ctx.translate(11, (m.t + h - m.b) / 2); ctx.rotate(-Math.PI / 2); ctx.fillText(yl, 0, 0); ctx.restore();
};

/* ---- physics model: what the solver actually has ---- */
{
  const el = $("#phys-stage");
  const CATS = {                                                              // label, colour, collides
    foot: ["Foot spheres", 0xffd23f, true], baseplate: ["Base plate", 0xffd23f, true],
    servo: ["Servos", 0xff6a22], plate: ["Plates", 0x9aa3b2], electronics: ["Controller and battery", 0xf3efe8], bracket: ["Brackets and links", 0xc9a227], tip: ["Foot tips", 0xb86b3a],
  };
  const COPIES = { trunk: 1, hip: 4, femur: 4, tibia: 4 };
  let started = false;
  const start = async () => {
    if (started) return; started = true;
    const [THREE, { C }, ik, rig, { creepStart }, phys] = await Promise.all([import("three"), import("./constants.js"), import("./ik.js"), import("./rig.js"), import("./s4.js"), fetch("assets/physics.json").then((r) => r.json())]);
    const T = await rig.loadModel();
    const stage = rig.makeStage(el, { camPos: [58, -62, 38], target: [0, 0, -9], radius: 34 });
    stage.grid.position.z = C.creep.DEFAULT_Z + C.model.hipRise_cm - C.model.footRadius_cm;
    const robot = rig.buildRobot(T, C.legNames, { legColor: 0xe6e0d6 });
    stage.scene.add(robot.root); stage.tickers.push(robot.step);
    creepStart().forEach((t, i) => { const p = ik.physicalAngles(i, ik.getInverse(...t)); robot.setAngles(C.legNames[i], p.yaw, p.femur, p.knee, true); });

    // visual meshes: collect them before the physics shapes are added
    const nodes = [robot.trunk, ...C.legNames.flatMap((n) => [robot.legs[n].hip, robot.legs[n].femur, robot.legs[n].tibia])];
    const detail = nodes.flatMap((g) => g.children.filter((c) => (c.isMesh && c !== robot.legs[C.legNames[0]].foot && !C.legNames.some((n) => robot.legs[n].foot === c)) || c.isLineSegments));
    const foots = C.legNames.map((n) => robot.legs[n].foot);
    // physics shapes
    const byCat = {}, groups = [];
    const addShapes = (node, list) => {
      const g = new THREE.Group(); node.add(g); groups.push(g);
      for (const s of list) {
        const col = CATS[s.cat][1], geo = s.t === "box" ? new THREE.BoxGeometry(2 * s.size[0], 2 * s.size[1], 2 * s.size[2]) : new THREE.SphereGeometry(s.size[0], 24, 16);
        const fill = new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: s.collide ? 0.55 : 0.22, depthWrite: false });
        const m = new THREE.Mesh(geo, fill), e = new THREE.LineSegments(new THREE.EdgesGeometry(geo, 20), new THREE.LineBasicMaterial({ color: col, transparent: true, opacity: s.collide ? 1 : 0.8 }));
        const o = new THREE.Group(); o.add(m, e); o.position.set(...s.pos); o.quaternion.set(s.quat[1], s.quat[2], s.quat[3], s.quat[0]); g.add(o);
        (byCat[s.cat] ||= []).push({ fill, edge: e.material, obj: m, line: e, base: [fill.opacity, e.material.opacity] });
      }
    };
    addShapes(robot.trunk, phys.trunk);
    C.legNames.forEach((n) => { const L = robot.legs[n]; addShapes(L.hip, phys.hip); addShapes(L.femur, phys.femur); addShapes(L.tibia, phys.tibia); });
    foots.forEach((f) => (f.visible = false));                                   // the foot sphere is drawn as a physics shape

    // view switch
    const view = (v) => {
      detail.forEach((o) => (o.visible = v !== "phys"));
      groups.forEach((g) => (g.visible = v !== "detail"));
      foots.forEach((f) => (f.visible = v === "detail"));
      for (const list of Object.values(byCat)) for (const q of list) { q.fill.depthTest = q.edge.depthTest = v !== "both"; q.fill.needsUpdate = q.edge.needsUpdate = true; q.obj.renderOrder = v === "both" ? 10 : 0; q.line.renderOrder = v === "both" ? 11 : 0; }   // overlay: see the shapes through the meshes
      stage.invalidate();
    };
    $$('input[name="pview3d"]').forEach((r) => r.addEventListener("change", () => r.checked && view(r.value)));
    view("phys");

    // mass breakdown
    const mass = {}; let total = 0, n = {};
    for (const [k, c] of Object.entries(COPIES)) for (const s of phys[k]) { mass[s.cat] = (mass[s.cat] || 0) + s.mass_g * c; n[s.cat] = (n[s.cat] || 0) + c; total += s.mass_g * c; }
    setText($("#mass-total"), fmt(total / 1000, 2) + " kg");
    const order = Object.keys(CATS).filter((k) => mass[k] !== undefined).sort((a, b) => mass[b] - mass[a]);
    const hex = (c) => "#" + c.toString(16).padStart(6, "0");
    $("#mass-stack").innerHTML = order.filter((k) => mass[k] > 0).map((k) => `<i data-c="${k}" style="width:${mass[k] / total * 100}%;background:${hex(CATS[k][1])}"></i>`).join("");
    $("#mass-rows").innerHTML = order.map((k) => `<div class="mass-row" data-c="${k}"><i style="background:${hex(CATS[k][1])}"></i><span>${CATS[k][0]}${CATS[k][2] ? '<em class="tag">collides</em>' : ""}</span><em>×${n[k]}</em><b>${Math.round(mass[k])} g</b></div>`).join("");
    const nCollide = Object.entries(byCat).filter(([k]) => CATS[k][2]).reduce((s, [, v]) => s + v.length, 0), nAll = Object.values(byCat).reduce((s, v) => s + v.length, 0);
    setText($("#phys-note"), `${nAll} shapes carry the mass; ${nCollide} touch the world (four feet and the base plate).`);
    const hi = (cat) => {
      for (const [k, list] of Object.entries(byCat)) for (const q of list) { const on = !cat || k === cat; q.fill.opacity = q.base[0] * (on ? (cat ? 2.2 : 1) : 0.25); q.edge.opacity = Math.min(1, q.base[1] * (on ? 1 : 0.25)); }
      $$("#mass-stack i").forEach((i) => (i.style.opacity = !cat || i.dataset.c === cat ? 1 : 0.25));
      $$(".mass-row").forEach((r) => r.classList.toggle("hot", r.dataset.c === cat));
      stage.invalidate();
    };
    $$(".mass-row").forEach((r) => { r.addEventListener("pointerenter", () => hi(r.dataset.c)); r.addEventListener("pointerleave", () => hi(null)); });
    const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;
    stage.controls.autoRotate = !reduce; stage.controls.autoRotateSpeed = 0.8;
    stage.animate = () => stage.controls.autoRotate;
    stage.controls.addEventListener("start", () => (stage.controls.autoRotate = false));
    window.__phys = { stage, robot, byCat };
  };
  new IntersectionObserver((e) => { if (e[0].isIntersecting) start().catch((err) => { console.error(err); const m = el.querySelector(".msg"); if (m) m.textContent = "The 3D view could not start: " + err.message; }); }, { rootMargin: "400px" }).observe(el);
}

/* ---- tiny animation helper: runs fn(dt) every frame while the canvas is on screen; `idle()` is true until the user touches the controls ---- */
function animateWhileVisible(cv, fn) {
  if (matchMedia("(prefers-reduced-motion: reduce)").matches) return { poke() {}, idle: () => false };
  let on = false, last = 0, touched = -1e9;
  const loop = (t) => { if (!on) return; const dt = Math.min(0.05, (t - last) / 1000 || 0); last = t; fn(dt); requestAnimationFrame(loop); };
  new IntersectionObserver((e) => { const v = e[0].isIntersecting; if (v && !on) { on = true; last = performance.now(); requestAnimationFrame(loop); } else if (!v) on = false; }).observe(cv);
  return { poke() { touched = performance.now(); }, idle: () => performance.now() - touched > 4000 };
}

/* ---- servo torque-speed line (AX-12A: 1.5 N·m stall, 354 deg/s no-load) ---- */
{
  const STALL = 1.5, W0 = 354, cv = $("#servo-cv"), st = { w: 120 }, pose = { cmd: 0, act: 0 };
  const torque = (w) => STALL * Math.min(1, Math.max(0.05, 1 - Math.abs(w) / W0));
  const draw = () => {
    const { w, h, ctx } = fit(cv); ctx.clearRect(0, 0, w, h);
    const m = { l: 36, r: 14, t: 12, b: 26 }, X = (v) => m.l + (w - m.l - m.r) * v / W0, Y = (v) => h - m.b - (h - m.t - m.b) * v / STALL;
    axes(ctx, w, h, m, "joint speed (°/s)", "torque (N·m)");
    ctx.textAlign = "right"; [0, 0.5, 1, 1.5].forEach((v) => ctx.fillText(v.toFixed(1), m.l - 6, Y(v) + 4));
    ctx.textAlign = "center"; [0, 100, 200, 300].forEach((v) => ctx.fillText(v, X(v), h - m.b + 14));
    ctx.fillStyle = "rgba(255,106,34,0.10)"; ctx.beginPath(); ctx.moveTo(X(0), Y(0)); for (let v = 0; v <= W0; v += 6) ctx.lineTo(X(v), Y(torque(v))); ctx.lineTo(X(W0), Y(0)); ctx.fill();
    ctx.strokeStyle = ORANGE; ctx.lineWidth = 2; ctx.beginPath(); for (let v = 0; v <= W0; v += 6) { const x = X(v), y = Y(torque(v)); v ? ctx.lineTo(x, y) : ctx.moveTo(x, y); } ctx.stroke();
    const px = X(st.w), py = Y(torque(st.w));
    ctx.strokeStyle = "rgba(255,255,255,0.35)"; ctx.setLineDash([4, 4]); ctx.beginPath(); ctx.moveTo(px, h - m.b); ctx.lineTo(px, py); ctx.lineTo(m.l, py); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(px, py, 5, 0, 7); ctx.fill();
  };
  // the joint itself: a servo body, its horn, a bracket link and the load it has to swing; dashed ghost = the command
  const jcv = $("#joint-cv");
  const drawJoint = () => {
    const { w, h, ctx } = fit(jcv); ctx.clearRect(0, 0, w, h);
    const f = torque(st.w) / STALL, u = Math.min(w / 4.6, h / 3.3), px = w / 2 - u * 0.55, py = h * 0.46;       // shaft position
    const link = (ang, ghost) => {
      ctx.save(); ctx.translate(px, py); ctx.rotate(ang);
      ctx.beginPath(); ctx.roundRect(-u * 0.3, -u * 0.22, u * 2.55, u * 0.44, u * 0.22);
      if (ghost) { ctx.setLineDash([4, 4]); ctx.strokeStyle = "rgba(255,255,255,0.4)"; ctx.lineWidth = 1.5; ctx.stroke(); ctx.setLineDash([]); }
      else { ctx.fillStyle = "#cfcac1"; ctx.fill(); }
      ctx.restore();
    };
    const load = (ang, ghost) => {
      ctx.beginPath(); ctx.arc(px + Math.cos(ang) * u * 2.25, py + Math.sin(ang) * u * 2.25, u * 0.34, 0, 7);
      if (ghost) { ctx.setLineDash([3, 3]); ctx.strokeStyle = "rgba(255,255,255,0.4)"; ctx.lineWidth = 1.5; ctx.stroke(); ctx.setLineDash([]); }
      else { ctx.fillStyle = f < 0.35 ? "#ff7a5c" : ORANGE; ctx.fill(); }
    };
    link(pose.cmd, true); load(pose.cmd, true);
    ctx.fillStyle = "#2a2724"; ctx.strokeStyle = "#4a4641"; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.roundRect(px - u * 1.5, py - u * 0.72, u * 1.7, u * 1.44, u * 0.14); ctx.fill(); ctx.stroke();
    ctx.fillStyle = ORANGE; ctx.fillRect(px - u * 1.5, py - u * 0.72, u * 0.16, u * 1.44);
    ctx.fillStyle = "rgba(255,255,255,0.55)"; ctx.font = `${Math.max(9, u * 0.22)}px system-ui, sans-serif`; ctx.textAlign = "center"; ctx.fillText("AX-12A", px - u * 0.82, py + u * 0.08);
    link(pose.act, false); load(pose.act, false);
    ctx.fillStyle = "#e9e6df"; ctx.beginPath(); ctx.arc(px, py, u * 0.3, 0, 7); ctx.fill();
    ctx.fillStyle = "#6b6760"; ctx.beginPath(); ctx.arc(px, py, u * 0.1, 0, 7); ctx.fill();
    const lag = Math.abs(pose.cmd - pose.act) * 180 / Math.PI;
    ctx.font = "12px system-ui, sans-serif"; ctx.fillStyle = "rgba(255,255,255,0.8)"; ctx.textAlign = "center";
    ctx.fillText(st.w < 5 ? "holding the load" : lag < 4 ? "keeps up with the command" : lag < 14 ? "falls a little behind" : "can't keep up: too fast", w / 2, h - 6);
  };
  let ph = 0, cmdPh = 0;
  const anim = animateWhileVisible(cv, (dt) => {
    if (anim.idle()) { ph += dt * 0.35; st.w = W0 * (0.5 - 0.5 * Math.cos(ph)); sv.set(Math.round(st.w)); texts(); }
    const A = 0.62, f = torque(st.w) / STALL;                                // command swings +-35 deg at a peak speed of w; the arm follows with a pull that shrinks as torque falls
    cmdPh += (st.w * Math.PI / 180 / A) * dt; pose.cmd = A * Math.sin(cmdPh);
    pose.act += (pose.cmd - pose.act) * Math.min(1, (2 + 30 * f * f) * dt * (st.w < 5 ? 3 : 1)); draw(); drawJoint();
  });
  const sv = bindRange($("#sv-w"), $("#sv-w-o"), 0, (v) => { st.w = v; anim.poke(); show(); });
  const texts = () => {
    const t = torque(st.w);
    setText($("#sv-t"), fmt(t, 2) + " N·m"); setText($("#sv-t2"), fmt(t / 0.0980665, 1) + " kg·cm"); setText($("#sv-p"), Math.round(t / STALL * 100) + "%");
  };
  const show = () => { texts(); draw(); };
  onRedraw(cv, draw); onRedraw(jcv, drawJoint); show(); drawJoint();
}

/* ---- foot contact: friction cone on a slope (rubber balloon over the end-effector ball) ---- */
{
  const cv = $("#fr-cv"), st = { mu: 1.5, a: 10 };
  let slide = 0, sv = 0, ph = 0;
  const draw = () => {
    const { w, h, ctx } = fit(cv); ctx.clearRect(0, 0, w, h);
    const th = st.a * Math.PI / 180, slip = Math.tan(th) > st.mu, cx = w * 0.5, cy = h * 0.62, L = Math.min(w, h) * 0.5;
    const col = slip ? "#ff5c5c" : ORANGE, R = Math.min(w, h) * 0.034;
    ctx.save(); ctx.translate(cx, cy); ctx.rotate(-th);                       // slope frame: x along the slope (uphill right), y up from the surface
    ctx.fillStyle = "rgba(255,255,255,0.07)"; ctx.fillRect(-w, 0, 2 * w, h);
    ctx.strokeStyle = "rgba(255,255,255,0.5)"; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(-w, 0); ctx.lineTo(w, 0); ctx.stroke();
    const half = Math.atan(st.mu), len = L * 0.9;                              // friction cone: forces inside it are held
    ctx.fillStyle = slip ? "rgba(255,92,92,0.14)" : "rgba(255,106,34,0.16)"; ctx.strokeStyle = col; ctx.lineWidth = 1.5; ctx.setLineDash([5, 4]);
    ctx.beginPath(); ctx.moveTo(0, -R); ctx.lineTo(len * Math.sin(-half), -R - len * Math.cos(half)); ctx.arc(0, -R, len, -Math.PI / 2 - half, -Math.PI / 2 + half); ctx.closePath(); ctx.fill(); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = slip ? "rgba(255,92,92,0.35)" : "rgba(245,182,66,0.3)"; ctx.beginPath(); ctx.arc(0, -R, R, 0, 7); ctx.fill();       // where the foot was placed
    ctx.fillStyle = slip ? "#ff8a6a" : "#f5b642"; ctx.beginPath(); ctx.ellipse(slide, -R * (slip ? 1 : 0.94), R * (slip ? 1.1 : 1.06), R * (slip ? 1 : 0.94), 0, 0, 7); ctx.fill();   // the balloon-covered foot: squashed when it grips, slides when it can't
    if (slip && slide < -R) { ctx.strokeStyle = "rgba(255,138,106,0.5)"; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(0, -R * 0.3); ctx.lineTo(slide + R, -R * 0.3); ctx.stroke(); }
    ctx.restore();
    const arrow = (x0, y0, dx, dy, c, label) => {
      ctx.strokeStyle = c; ctx.fillStyle = c; ctx.lineWidth = 2.5; ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x0 + dx, y0 + dy); ctx.stroke();
      const a = Math.atan2(dy, dx); ctx.beginPath(); ctx.moveTo(x0 + dx, y0 + dy); ctx.lineTo(x0 + dx - 9 * Math.cos(a - 0.4), y0 + dy - 9 * Math.sin(a - 0.4)); ctx.lineTo(x0 + dx - 9 * Math.cos(a + 0.4), y0 + dy - 9 * Math.sin(a + 0.4)); ctx.fill();
      ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left"; ctx.fillText(label, x0 + dx + 6, y0 + dy + 4);
    };
    const fx = cx + R * Math.sin(th), fy = cy - R * Math.cos(th), g = L * 0.7;  // foot centre in canvas, weight straight down
    arrow(fx, fy, 0, g, "#9aa3b2", "weight");
    arrow(fx, fy, -g * Math.sin(th) * Math.cos(th), g * Math.sin(th) * Math.sin(th), slip ? "#ff5c5c" : "#6fb1ff", "sliding part");
    ctx.fillStyle = "rgba(255,255,255,0.7)"; ctx.font = "11px system-ui, sans-serif"; ctx.textAlign = "left";
    ctx.fillText("Dashed cone: forces the contact can hold.", 12, 20); ctx.fillText("Weight inside the cone: the foot stays.", 12, 36);
  };
  const texts = () => {
    const need = Math.tan(st.a * Math.PI / 180), use = need / st.mu;
    setText($("#fr-need"), "μ " + fmt(need, 2)); setText($("#fr-need2"), `${Math.round(use * 100)}% of the available grip`);
    setText($("#fr-max"), fmt(Math.atan(st.mu) * 180 / Math.PI, 0) + "°");
    const c = use > 1 ? "bad" : ""; if ($("#fr-need").className !== c) $("#fr-need").className = c;
  };
  const show = () => { texts(); draw(); };
  let ang;
  const anim = animateWhileVisible(cv, (dt) => {
    if (anim.idle()) { ph += dt * 0.3; st.a = 4 + 54 * (0.5 - 0.5 * Math.cos(ph)); ang.set(Math.round(st.a)); texts(); }       // slowly tilt the slope until the foot lets go
    const th = st.a * Math.PI / 180;
    if (Math.tan(th) > st.mu) {                                           // beyond the friction cone: it slides downhill, then is put back
      sv += 160 * (Math.sin(th) - st.mu * Math.cos(th)) * dt; slide -= sv * dt; if (slide < -Math.min(cv.clientWidth, cv.clientHeight) * 0.5) { slide = 0; sv = 0; }
    } else { slide = 0; sv = 0; }
    draw();
  });
  const mu = bindRange($("#fr-mu"), $("#fr-mu-o"), 2, (v) => { st.mu = v; anim.poke(); show(); });
  ang = bindRange($("#fr-a"), $("#fr-a-o"), 0, (v) => { st.a = v; anim.poke(); show(); });
  $$('input[name="frfoot"]').forEach((r) => r.addEventListener("change", () => { mu.set(+r.value); st.mu = +r.value; anim.poke(); show(); }));
  onRedraw(cv, draw); show();
}

/* ---- IMU model: true tilt vs what the controller reads ---- */
{
  const cv = $("#imu-cv"), RATE = 80, WIN = 10, TAU = 30, N = 4096;
  const p = { ideal: false, noise: 1, lag: 25, bias: 0.3 };
  let seed = 7; const rnd = () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
  const gauss = () => Math.sqrt(-2 * Math.log(rnd() + 1e-12)) * Math.cos(2 * Math.PI * rnd());
  const noise = Float32Array.from({ length: N }, gauss), bias = new Float32Array(N), a = Math.exp(-1 / (RATE * TAU));
  for (let k = 1; k < N; k++) bias[k] = bias[k - 1] * a + Math.sqrt(1 - a * a) * gauss();
  for (let k = 0; k < 600; k++) bias[k] *= 1;                               // unit-sd bias series, scaled by the slider
  const truth = (t) => 6 * Math.sin(2 * Math.PI * 0.3 * t) + 2.5 * Math.sin(2 * Math.PI * 0.85 * t + 1);
  let t0 = 0, rms = 0;
  const draw = () => {
    const { w, h, ctx } = fit(cv); ctx.clearRect(0, 0, w, h);
    const m = { l: 36, r: 14, t: 12, b: 26 }, lo = -12, hi = 12, X = (t) => m.l + (w - m.l - m.r) * (t - t0) / WIN, Y = (v) => h - m.b - (h - m.t - m.b) * (v - lo) / (hi - lo);
    axes(ctx, w, h, m, "time (s)", "tilt (°)");
    ctx.textAlign = "right"; [-10, -5, 0, 5, 10].forEach((v) => ctx.fillText(v, m.l - 6, Y(v) + 4));
    ctx.strokeStyle = GREY; ctx.lineWidth = 1.6; ctx.beginPath(); for (let i = 0; i <= 160; i++) { const t = t0 + WIN * i / 160, x = X(t), y = Y(truth(t)); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); } ctx.stroke();
    const k0 = Math.floor(t0 * RATE), k1 = Math.floor((t0 + WIN) * RATE), lag = p.ideal ? 0 : p.lag / 1000;
    ctx.strokeStyle = ORANGE; ctx.lineWidth = 1.5; ctx.beginPath(); let e2 = 0, n = 0;
    for (let k = k0; k <= k1; k++) {
      const ts = k / RATE, i = ((k % N) + N) % N;
      const v = p.ideal ? truth(ts) : truth(ts - lag) + p.noise * 0.15 * noise[i] + p.bias * bias[i];   // reading delivered at ts, taken lag earlier
      const x = X(ts), y = Y(Math.max(lo, Math.min(hi, v))); k === k0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
      e2 += (v - truth(ts)) ** 2; n++;
    }
    ctx.stroke(); rms = Math.sqrt(e2 / Math.max(1, n));
    setText($("#imu-s"), p.ideal ? "Ideal IMU: the controller sees the true angle." : `Reading is off by ${fmt(rms, 2)}° RMS over this window.`);
  };
  const wire = (id, key, d) => bindRange($(id), $(id + "-o"), d, (v) => { p[key] = v; draw(); });
  wire("#imu-n", "noise", 2); wire("#imu-l", "lag", 0); wire("#imu-b", "bias", 2);
  $("#imu-ideal").addEventListener("change", (e) => { p.ideal = e.target.checked; draw(); });
  onRedraw(cv, draw); draw();
  if (!matchMedia("(prefers-reduced-motion: reduce)").matches) {
    let vis = false, last = 0;
    new IntersectionObserver((e) => { vis = e[0].isIntersecting; last = performance.now(); }).observe(cv);
    (function loop(now) { if (vis) { t0 += Math.min(0.1, (now - last) / 1000); draw(); } last = now; requestAnimationFrame(loop); })(performance.now());
  }
}
