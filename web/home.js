// home.js -- interactive engineering design document modules for Venom (homepage).
import * as THREE from "three";
import { C } from "./constants.js";
import { getInverse, physicalAngles, legToTrunk, planarFK, LINKS } from "./ik.js";
import { loadModel, buildRobot, makeStage, dot, lineObj, setLine } from "./rig.js";
import { creepStart } from "./s4.js";
import { $, $$, css, fit, onRedraw, bindRange, setText, fmt, initChrome } from "./ui.js";

initChrome();

if ($("#hero-stage")) {
  import("./hero.js").then((h) => h.initHero()).catch((e) => console.error("hero", e));
}

const M = C.model;
const NAMES = C.legNames;

/* ---------------- Section 1: Real vs Simulation Photo Angle Toggle ---------------- */
const photoViews = {
  front: {
    real: "assets/img/real_front.jpg",
    sim: "assets/img/sim_front.jpg",
    capReal: "Acrylic sandwich chassis + rubber balloon feet",
    capSim: "CAD STL meshes + calibrated contact model",
  },
  top: {
    real: "assets/img/real_top.jpg",
    sim: "assets/img/sim_top.jpg",
    capReal: "X-layout corner mounts + CM-510 controller",
    capSim: "Matched ±45° / ±135° leg origins & inertias",
  },
};
$$('input[name="pview"]').forEach((r) => r.addEventListener("change", () => {
  const v = photoViews[r.value];
  $("#img-real").src = v.real;
  $("#img-sim").src = v.sim;
  setText($("#cap-real"), v.capReal);
  setText($("#cap-sim"), v.capSim);
}));

/* ---------------- Section 2: 3D CAD Stage ---------------- */
const archStageEl = $("#h-stage");
if (archStageEl) initArchStage(archStageEl);

async function initArchStage(el) {
  const presets = {
    creep: () => creepStart(),
    trot: () => NAMES.map(() => [C.trot.DEFAULT_X, 0, C.trot.DEFAULT_Z]),
    tall: () => NAMES.map(() => [C.creep.DEFAULT_X, 0, -19]),
    wide: () => NAMES.map(() => [13, 0, C.creep.DEFAULT_Z]),
  };

  try {
    const T = await loadModel();
    const stage = makeStage(el, { camPos: [44, -52, 28], target: [0, 0, -7], fov: 34, size: 320, radius: 32 });
    const robot = buildRobot(T, NAMES, { legColor: 0xff7a2e });
    stage.scene.add(robot.root);

    const polyGeo = new THREE.BufferGeometry();
    polyGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6 * 3), 3));
    const poly = new THREE.Mesh(polyGeo, new THREE.MeshBasicMaterial({ color: 0xff6a22, transparent: true, opacity: 0.25, side: THREE.DoubleSide, depthWrite: false }));
    stage.scene.add(poly);
    const polyEdge = new THREE.LineLoop(new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(new Float32Array(4 * 3), 3)), new THREE.LineBasicMaterial({ color: 0xff8a3d }));
    stage.scene.add(polyEdge);
    const comDot = dot(0xffffff, 0.7, true);
    const comDrop = lineObj(2, 0xffffff, { dashed: true, opacity: 0.85 });
    stage.scene.add(comDot, comDrop);

    const v = new THREE.Vector3();
    const hud = $("#h-hud"), statusEl = $("#h-pose-status");

    const syncGround = () => {
      const feet = NAMES.map((n) => { robot.footWorld(n, v); return [v.x, v.y, v.z]; });
      const gz = Math.min(...feet.map((f) => f[2])) - M.footRadius_cm + 0.08;
      stage.grid.position.z = gz - 0.08;
      const p = polyGeo.attributes.position;
      [feet[0], feet[1], feet[2], feet[0], feet[2], feet[3]].forEach((pt, i) => p.setXYZ(i, pt[0], pt[1], gz));
      p.needsUpdate = true;
      const ep = polyEdge.geometry.attributes.position;
      feet.forEach((pt, i) => ep.setXYZ(i, pt[0], pt[1], gz));
      ep.needsUpdate = true;
      comDot.position.set(0, 0, gz);
      setLine(comDrop, [[0, 0, 0], [0, 0, gz]]);
    };

    const applyPreset = (key, snap = false) => {
      const targets = presets[key]();
      const clamped = [];
      targets.forEach((t, i) => {
        const ph = physicalAngles(i, getInverse(...t));
        robot.setAngles(NAMES[i], ph.yaw, ph.femur, ph.knee, snap);
        if (ph.cmds.some((c) => c.clamped)) clamped.push(NAMES[i]);
      });
      syncGround();
      stage.invalidate();
      const [x0, , z0] = targets[0];
      hud.innerHTML = `<span><b>${key.toUpperCase()}</b> · x ${fmt(x0, 1)} cm · z ${fmt(z0, 1)} cm</span>`;
      statusEl.className = "status " + (clamped.length ? "warn" : "ok");
      setText(statusEl, clamped.length ? `Clamped on leg ${clamped.join(", ")}` : `${key} stance · all 12 servos inside [0°, 180°]`);
    };

    applyPreset("creep", true);
    stage.animate = (dt) => { const m = robot.step(dt); if (m) syncGround(); return m; };
    $$('input[name="hpose"]').forEach((r) => r.addEventListener("change", () => applyPreset(r.value, false)));
  } catch (err) {
    const msg = el.querySelector(".msg");
    if (msg) msg.textContent = "3D view unavailable: " + err.message;
  }
}

/* ---------------- Section 3: Interactive Morphology & Support Polygon ---------------- */
const mCanvas = $("#m-canvas");
if (mCanvas) initMorphology(mCanvas, $("#m-side"));

function hull(pts) {
  const p = [...pts].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (p.length < 3) return p;
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], hi = [];
  for (const q of p) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
  for (const q of p.reverse()) { while (hi.length >= 2 && cr(hi[hi.length - 2], hi[hi.length - 1], q) <= 0) hi.pop(); hi.push(q); }
  return lo.slice(0, -1).concat(hi.slice(0, -1));
}

function initMorphology(cv, sideCv) {
  const st = { x: 9, z: -17, lift: "all", footScreen: [] };
  const setRadio = (val) => {
    st.lift = val;
    const r = $(`input[name="mlift"][value="${val}"]`);
    if (r) r.checked = true;
    drawAll();
  };

  bindRange($("#m-x"), $("#m-x-o"), 1, (v) => { st.x = v; drawAll(); });
  bindRange($("#m-z"), $("#m-z-o"), 1, (v) => { st.z = v; drawAll(); });
  $$('input[name="mlift"]').forEach((r) => r.addEventListener("change", () => { st.lift = r.value; drawAll(); }));

  cv.addEventListener("click", (e) => {
    const rect = cv.getBoundingClientRect();
    const px = e.clientX - rect.left, py = e.clientY - rect.top;
    const hit = st.footScreen.find((f) => Math.hypot(f.sx - px, f.sy - py) < 22);
    if (!hit) return;
    setRadio(st.lift === hit.name ? "all" : hit.name);
  });

  function drawTop() {
    const { w, h, ctx } = fit(cv);
    const colA = css("--a"), colAmb = css("--amber"), colBad = css("--bad"), colFg = css("--fg"), colGrid = css("--grid");
    ctx.clearRect(0, 0, w, h);

    const scale = Math.min(w, h) / 62;
    const toS = (bx, by) => [w / 2 - by * scale, h / 2 - bx * scale];

    ctx.strokeStyle = colGrid; ctx.lineWidth = 1;
    for (let g = -30; g <= 30; g += 5) {
      const [x1, y1] = toS(g, -35), [x2, y2] = toS(g, 35);
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
      const [ax1, ay1] = toS(-35, g), [ax2, ay2] = toS(35, g);
      ctx.beginPath(); ctx.moveTo(ax1, ay1); ctx.lineTo(ax2, ay2); ctx.stroke();
    }

    const [pL, pT] = toS(7.7, 8.065), [pR, pB] = toS(-7.7, -8.065);
    ctx.fillStyle = "rgba(255,255,255,0.04)";
    ctx.strokeStyle = "rgba(255,255,255,0.28)"; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.roundRect(pL, pT, pR - pL, pB - pT, 10); ctx.fill(); ctx.stroke();

    const lifted = st.lift === "trot" ? new Set(["A", "C"]) : st.lift === "all" ? new Set() : new Set([st.lift]);
    const creepY = { A: C.creep.Y_MIN, B: -C.creep.Y_MIN, C: -C.creep.Y_MEAN, D: C.creep.Y_MEAN };
    const feet = NAMES.map((name, idx) => {
      const yOff = st.lift === "all" ? 0 : creepY[name];
      const [bx, by] = legToTrunk(name, st.x, yOff, st.z);
      const m = M.legMount[name];
      const yawRad = m.yawDeg * Math.PI / 180;
      const piv = [m.hx_cm + Math.cos(yawRad) * M.R1_cm, m.hy_cm + Math.sin(yawRad) * M.R1_cm];
      return { name, idx, m, bx, by, piv, down: !lifted.has(name) };
    });

    const downPts = feet.filter((f) => f.down).map((f) => [f.bx, f.by]);
    const H = hull(downPts);
    let margin = null;
    if (H.length >= 3) {
      margin = Math.min(...H.map((p, i) => {
        const q = H[(i + 1) % H.length];
        return ((q[0] - p[0]) * (0 - p[1]) - (q[1] - p[1]) * (0 - p[0])) / Math.hypot(q[0] - p[0], q[1] - p[1]);
      }));
    }
    const inside = margin !== null && margin >= 0;
    const polyCol = margin === null ? colAmb : inside ? colA : colBad;

    if (H.length >= 2) {
      ctx.beginPath();
      H.forEach((p, i) => { const [sx, sy] = toS(p[0], p[1]); if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy); });
      if (H.length >= 3) ctx.closePath();
      ctx.fillStyle = margin === null ? "rgba(245,182,66,.12)" : inside ? "rgba(255,106,34,.18)" : "rgba(255,92,92,.18)";
      if (H.length >= 3) ctx.fill();
      ctx.strokeStyle = polyCol; ctx.lineWidth = 2; ctx.stroke();
    }

    const [ox, oy] = toS(0, 0), [xx, xy] = toS(5.2, 0), [yx, yy] = toS(0, 5.2);
    ctx.strokeStyle = colA; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(xx, xy); ctx.stroke();
    ctx.strokeStyle = colAmb; ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(yx, yy); ctx.stroke();
    ctx.font = "11px ui-monospace, monospace"; ctx.fillStyle = colA; ctx.fillText("+X fwd", xx + 6, xy + 4);
    ctx.fillStyle = colAmb; ctx.fillText("+Y left", yx - 42, yy - 6);

    st.footScreen = [];
    feet.forEach((f) => {
      const [hx, hy] = toS(f.m.hx_cm, f.m.hy_cm);
      const [px, py] = toS(f.piv[0], f.piv[1]);
      const [fx, fy] = toS(f.bx, f.by);
      st.footScreen.push({ name: f.name, sx: fx, sy: fy });

      ctx.strokeStyle = "rgba(255,255,255,.32)"; ctx.lineWidth = 2.5;
      ctx.beginPath(); ctx.moveTo(ox + Math.sign(hx - ox) * 6.5 * scale, oy + Math.sign(hy - oy) * 6.5 * scale); ctx.lineTo(hx, hy); ctx.stroke();

      ctx.strokeStyle = f.down ? colFg : "rgba(255,255,255,.28)"; ctx.lineWidth = 3;
      if (!f.down) ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.moveTo(hx, hy); ctx.lineTo(fx, fy); ctx.stroke();
      ctx.setLineDash([]);

      ctx.fillStyle = "#181614"; ctx.strokeStyle = colA; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(hx, hy, 5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      ctx.fillStyle = colAmb; ctx.beginPath(); ctx.arc(px, py, 3, 0, Math.PI * 2); ctx.fill();

      ctx.beginPath(); ctx.arc(fx, fy, f.down ? 7.5 : 6, 0, Math.PI * 2);
      ctx.fillStyle = f.down ? colA : "#181614"; ctx.fill();
      ctx.strokeStyle = f.down ? "#fff" : colAmb; ctx.lineWidth = 1.8; ctx.stroke();

      ctx.font = "600 12px Outfit, system-ui, sans-serif";
      ctx.fillStyle = f.down ? colFg : colAmb;
      ctx.fillText(`${f.name} (${f.m.yawDeg > 0 ? "+" : ""}${f.m.yawDeg}°)`, fx + (f.m.hy_cm > 0 ? -58 : 11), fy + (f.m.hx_cm > 0 ? -10 : 16));
    });

    ctx.beginPath(); ctx.arc(ox, oy, 5.5, 0, Math.PI * 2);
    ctx.fillStyle = inside || margin === null ? "#fff" : colBad; ctx.fill();

    const sEl = $("#m-status");
    sEl.className = "status " + (margin === null ? "warn" : inside ? "ok" : "bad");
    setText(sEl, margin === null
      ? "2 feet down (trot): dynamic balance — polygon test does not apply"
      : `${downPts.length} feet down · COM ${fmt(Math.abs(margin), 2)} cm ${inside ? "inside" : "outside"} support polygon`);
  }

  function drawSide() {
    const { w, h, ctx } = fit(sideCv);
    const colA = css("--a"), colAmb = css("--amber"), colFg = css("--fg"), colMut = css("--muted"), colGrid = css("--grid");
    ctx.clearRect(0, 0, w, h);

    const sc = Math.min((w - 150) / 22, h / 28);
    const ox = 42, oy = 30;
    const toP = (r, z) => [ox + r * sc, oy - z * sc];

    ctx.strokeStyle = colGrid; ctx.lineWidth = 1;
    for (let z = -25; z <= 5; z += 5) {
      const [, py] = toP(0, z);
      ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(w, py); ctx.stroke();
    }

    const ik = getInverse(st.x, 0, st.z, LINKS);
    const [hx, hy] = toP(0, 0);
    const [fx, fy] = toP(LINKS.offset, -LINKS.hipDrop);
    ctx.strokeStyle = colMut; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(hx, hy); ctx.lineTo(hx, fy); ctx.lineTo(fx, fy); ctx.stroke();

    if (ik.ok) {
      const { knee, foot } = planarFK(ik.th2, ik.th3, LINKS);
      const [kx, ky] = toP(LINKS.offset + knee[0], -LINKS.hipDrop + knee[1]);
      const [tx, ty] = toP(LINKS.offset + foot[0], -LINKS.hipDrop + foot[1]);
      ctx.strokeStyle = colA; ctx.lineWidth = 4; ctx.lineCap = "round";
      ctx.beginPath(); ctx.moveTo(fx, fy); ctx.lineTo(kx, ky); ctx.lineTo(tx, ty); ctx.stroke();
      ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(kx, ky, 4, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = colA; ctx.beginPath(); ctx.arc(tx, ty, 5, 0, Math.PI * 2); ctx.fill();

      ctx.font = "11px ui-monospace, monospace";
      ctx.fillStyle = colAmb;
      ctx.textAlign = "right"; ctx.fillText("l₁", hx - 7, (hy + fy) / 2 + 4);
      ctx.textAlign = "center"; ctx.fillText("R₁", (hx + fx) / 2, fy - 7);
      ctx.fillStyle = colFg;
      ctx.textAlign = "left"; ctx.fillText("l₂", kx + 8, (fy + ky) / 2);
      ctx.textAlign = "right"; ctx.fillText("l₃", Math.min(kx, tx) - 8, (ky + ty) / 2 + 4);
    }
    ctx.fillStyle = colFg; ctx.beginPath(); ctx.arc(hx, hy, 4, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = colAmb; ctx.beginPath(); ctx.arc(fx, fy, 4, 0, Math.PI * 2); ctx.fill();

    const rx = w - 12;
    const keyRows = [
      ["l₁ hip drop", `${LINKS.hipDrop} cm`, colAmb],
      ["R₁ bracket", `${LINKS.offset} cm`, colAmb],
      ["l₂ femur", `${LINKS.femur} cm`, colFg],
      ["l₃ tibia", `${LINKS.tibia} cm`, colFg],
      ["foot r", `${M.footRadius_cm} cm`, colMut],
    ];
    ctx.font = "11px ui-monospace, monospace";
    keyRows.forEach(([k, val, col], idx) => {
      const y = 34 + idx * 24;
      ctx.textAlign = "right";
      ctx.fillStyle = colMut; ctx.fillText(k, rx - 56, y);
      ctx.fillStyle = col; ctx.fillText(val, rx, y);
    });
    ctx.textAlign = "left";
  }

  function drawAll() { drawTop(); drawSide(); }
  onRedraw(cv, drawAll);
  drawAll();
}

/* ---------------- Section 4: Runtime HAL Switch ---------------- */
const halCopy = {
  sim: [
    "AX-12A Torque-Speed Loop",
    "Position PD + reflected 254:1 armature clipped to the DC stall-to-no-load line.",
    "Noisy 80 Hz IMUModel",
    "25 ms latency, Gaussian noise, wandering pitch/roll bias, and yaw drift.",
  ],
  robot: [
    "PCA9685 PWM Drivers (0x40 / 0x41)",
    "Raw [0°, 180°] angles sent over I2C to left (A, B) and right (C, D) buses.",
    "MPU-9250 via RTIMULib",
    "Daemon thread streaming fused (yaw, pitch, roll) directly to levelling.level_body().",
  ],
};
$$('input[name="htarget"]').forEach((r) => r.addEventListener("change", () => {
  const [aT, aS, iT, iS] = halCopy[r.value];
  setText($("#s-act-title"), aT);
  setText($("#s-act-sub"), aS);
  setText($("#s-imu-title"), iT);
  setText($("#s-imu-sub"), iS);
}));

/* ---------------- Section 5: Actuator & Payload Capacity Calculator ---------------- */
if ($("#calculator")) initCalculator();

function initCalculator() {
  const SERVOS = {
    ax12: { label: "Dynamixel AX-12A", kgcm: 15.3, massG: 54.6 },
    pwm20: { label: "Min Spec PWM (>20 kg·cm)", kgcm: 20.0, massG: 60.0 },
    coreless35: { label: "35 kg·cm Coreless (alt)", kgcm: 35.0, massG: 75.0 },
    custom: { label: "Custom Servo", kgcm: 25.0, massG: 65.0 },
  };
  const GAIT_SHARE = { stand: 0.25, creep: 0.45, trot: 0.55 };
  // CAD acrylic plates (301.4 g) + 8 tibia plates (110.4 g) + 4 end effectors (50.8 g) + hip/femur brackets (92 g)
  const CAD_PLATES_G = 301.4;
  const CAD_LEGS_G = 110.4 + 50.8 + 92.0;
  const G = 9.81;

  const st = { preset: "ax12", kgcm: 15.3, servoMassG: 54.6, batG: 350, computeG: 180, fastG: 80, gait: "creep", armCm: 9, sf: 2.0 };
  const tqControl = bindRange($("#c-tq"), $("#c-tq-o"), 1, (v) => {
    st.kgcm = v;
    if (st.preset !== "custom") {
      st.preset = "custom";
      $('input[name="cservo"][value="custom"]').checked = true;
    }
    update();
  });
  bindRange($("#c-bat"), $("#c-bat-o"), 0, (v) => { st.batG = v; update(); });
  bindRange($("#c-compute"), $("#c-compute-o"), 0, (v) => { st.computeG = v; update(); });
  bindRange($("#c-fast"), $("#c-fast-o"), 0, (v) => { st.fastG = v; update(); });
  bindRange($("#c-arm"), $("#c-arm-o"), 1, (v) => { st.armCm = v; update(); });
  bindRange($("#c-sf"), $("#c-sf-o"), 1, (v) => { st.sf = v; update(); });

  $$('input[name="cservo"]').forEach((r) => r.addEventListener("change", () => {
    st.preset = r.value;
    const s = SERVOS[r.value];
    st.kgcm = s.kgcm;
    st.servoMassG = s.massG;
    tqControl.set(s.kgcm);
    update();
  }));
  $$('input[name="cgait"]').forEach((r) => r.addEventListener("change", () => { st.gait = r.value; update(); }));

  function update() {
    const servosG = 12 * st.servoMassG;
    const dryG = CAD_PLATES_G + CAD_LEGS_G + servosG + st.batG + st.computeG + st.fastG;
    const dryKg = dryG / 1000;

    const stallNm = st.kgcm * 0.0980665;
    const safeNm = stallNm / st.sf;
    const safeKgcm = st.kgcm / st.sf;
    const armM = st.armCm / 100;
    const share = GAIT_SHARE[st.gait];

    // Worst-loaded femur static torque for dry mass alone
    const dryFemurNm = dryKg * G * share * armM;
    const dryFemurKgcm = dryFemurNm / 0.0980665;

    // Max gross robot mass within safe torque budget
    const maxGrossKg = safeNm / (G * share * armM);
    const payloadKg = maxGrossKg - dryKg;
    const utilPct = (dryFemurNm / safeNm) * 100;

    const payEl = $("#c-pay");
    payEl.textContent = `${payloadKg >= 0 ? "+" : ""}${fmt(payloadKg, 2)} kg`;
    payEl.className = payloadKg < 0 ? "bad" : payloadKg < 0.3 ? "" : "hot";
    setText($("#c-gross"), `max gross ${fmt(maxGrossKg, 2)} kg @ ${fmt(safeKgcm, 1)} kg·cm safe`);

    setText($("#c-dry"), `${fmt(dryKg, 2)} kg`);
    setText($("#c-servo-mass"), `12× ${fmt(st.servoMassG, 0)} g (${fmt(servosG, 0)} g)`);

    setText($("#c-femur-tq"), `${fmt(dryFemurKgcm, 1)} / ${fmt(safeKgcm, 1)} kg·cm (${fmt(utilPct, 0)}%)`);
    const trk = $("#c-tq-trk"), fill = $("#c-tq-fill");
    trk.className = "bar-trk" + (utilPct > 100 ? " bad" : utilPct > 80 ? " warn" : "");
    fill.style.width = `${Math.min(100, utilPct)}%`;

    setText($("#c-mass-sum"), `${fmt(dryG, 0)} g total`);
    const parts = [
      { label: "12× Servos", g: servosG, color: "#ff6a22" },
      { label: "LiPo battery", g: st.batG, color: "#f5b642" },
      { label: "Compute + wiring", g: st.computeG, color: "#d49a44" },
      { label: "Fasteners + margin", g: st.fastG, color: "#9f7342" },
      { label: "Acrylic Frames", g: CAD_PLATES_G, color: "#d8d5ce" },
      { label: "Legs & Brackets", g: CAD_LEGS_G, color: "#6e6a63" },
    ];
    $("#mass-stack").innerHTML = parts.map((p) => `<i style="width:${(p.g / dryG) * 100}%;background:${p.color}"></i>`).join("");
    $("#mass-legend").innerHTML = parts.map((p) => `<span><i style="background:${p.color}"></i>${p.label} ${fmt(p.g, 0)} g</span>`).join("");

    const sEl = $("#c-status");
    if (payloadKg < 0) {
      sEl.className = "status bad";
      setText(sEl, `Over safe torque limit by ${fmt(-payloadKg, 2)} kg — increase servo torque or reduce stance reach x`);
    } else if (utilPct > 80) {
      sEl.className = "status warn";
      setText(sEl, `Tight margin (${fmt(utilPct, 0)}% of safe torque) — explains why docs/robot.md recommends >20 kg·cm or 35 kg·cm coreless servos`);
    } else {
      sEl.className = "status ok";
      setText(sEl, `Healthy margin: ${fmt(payloadKg, 2)} kg payload headroom under ${fmt(st.sf, 1)}× safety factor`);
    }
  }

  update();
}


/* ---- overview tiles: small line animations, drawn only while on screen ---- */
{
  const O = "#ff6a22", WH = "rgba(255,255,255,.88)", GR = "rgba(255,255,255,.3)", FAINT = "rgba(255,255,255,.14)";
  const gl = (c, col) => { if (col === O) { c.shadowColor = "rgba(255,106,34,.9)"; c.shadowBlur = 12; } };
  const line = (c, a, b, x, y, w = 2, col = WH) => { c.save(); gl(c, col); c.strokeStyle = col; c.lineWidth = w; c.lineCap = "round"; c.beginPath(); c.moveTo(a, b); c.lineTo(x, y); c.stroke(); c.restore(); };
  const dot = (c, x, y, r, col = WH) => { c.save(); gl(c, col); c.fillStyle = col; c.beginPath(); c.arc(x, y, r, 0, 7); c.fill(); c.restore(); };
  const ring = (c, x, y, r, col = O, w = 2, dash = []) => { c.save(); gl(c, col); c.strokeStyle = col; c.lineWidth = w; c.setLineDash(dash); c.beginPath(); c.arc(x, y, r, 0, 7); c.stroke(); c.restore(); };
  const txt = (c, s, x, y, px, col = GR, al = "left") => { c.fillStyle = col; c.font = `500 ${Math.max(8, px)}px ui-monospace, SFMono-Regular, Menlo, monospace`; c.textAlign = al; c.textBaseline = "middle"; c.fillText(s, x, y); };
  const backdrop = (c, w, h) => {                                                // soft orange glow and a faint dot grid, the same in every tile
    const g = c.createRadialGradient(w * 0.5, h * 0.42, 0, w * 0.5, h * 0.42, Math.max(w, h) * 0.6); g.addColorStop(0, "rgba(255,106,34,.2)"); g.addColorStop(1, "rgba(255,106,34,0)");
    c.fillStyle = g; c.fillRect(0, 0, w, h); c.fillStyle = "rgba(255,255,255,.065)";
    for (let x = 11; x < w; x += 18) for (let y = 11; y < h; y += 18) c.fillRect(x, y, 1.3, 1.3);
  };
  const robotTop = (c, x, y, s, col, legCol = col) => {                          // the robot from above: rounded body, hip servos, jointed legs, feet
    const lw = Math.max(1.4, s * 0.12);
    [[-1, -1], [1, -1], [-1, 1], [1, 1]].forEach(([a, b]) => {
      const hx = x + a * s * 0.8, hy = y + b * s * 0.42, kx = x + a * s * 1.55, ky = y + b * s * 0.98, fx = x + a * s * 1.95, fy = y + b * s * 1.8;
      line(c, hx, hy, kx, ky, lw * 1.15, legCol); line(c, kx, ky, fx, fy, lw, legCol); dot(c, kx, ky, lw * 0.95, legCol); ring(c, fx, fy, lw * 1.5, col, lw * 0.8); dot(c, hx, hy, lw * 1.3, col);
    });
    c.save(); gl(c, col); c.strokeStyle = col; c.lineWidth = lw; c.beginPath(); c.roundRect(x - s * 0.88, y - s * 0.6, s * 1.76, s * 1.2, s * 0.2); c.stroke(); c.restore();
    c.save(); c.globalAlpha = 0.5; c.strokeStyle = col; c.lineWidth = lw * 0.55; c.beginPath(); c.roundRect(x - s * 0.5, y - s * 0.3, s, s * 0.6, s * 0.1); c.stroke(); c.restore();
    dot(c, x, y, lw * 0.9, col);
  };
  const x_on = (x, reach) => x <= reach + 1;
  const ART = {
    journey(c, w, h, t) {                                                        // five milestones; the robot hops along and its legs change
      const xs = [0.12, 0.31, 0.5, 0.69, 0.88].map((f) => f * w), y = h * 0.5, p = (t / 1.1) % 6, s = Math.min(4, Math.floor(p)), f = Math.min(1, p - s);
      line(c, xs[0], y, xs[4], y, 2, FAINT);
      const reach = s >= 5 ? xs[4] : xs[s] + (xs[Math.min(4, s + 1)] - xs[s]) * (p >= 5 ? 0 : (f < 0.5 ? 0 : (f - 0.5) * 2));
      line(c, xs[0], y, Math.max(xs[0], reach), y, 3, O);
      xs.forEach((x, i) => { dot(c, x, y, 6, x <= reach + 1 ? O : "#2a2623"); ring(c, x, y, 6, x <= reach + 1 ? O : GR, 1.5); });
      const cur = Math.min(4, Math.floor(p)), nxt = Math.min(4, cur + 1), hop = f > 0.5 ? (f - 0.5) * 2 : 0;
      const rx = xs[cur] + (xs[nxt] - xs[cur]) * (p >= 5 ? 0 : hop), ry = y - h * 0.2 - Math.sin(hop * Math.PI) * h * 0.08 - (p >= 5 ? 0 : 0);
      robotTop(c, rx, ry, w * 0.035, cur >= 4 || p >= 5 ? O : WH, cur >= 4 || p >= 5 ? O : cur < 2 ? GR : WH);
      ["2018", "Dec", "2019", "Jul", "Now"].forEach((l, i) => txt(c, l, xs[i], y + h * 0.12, w * 0.032, x_on(xs[i], reach) ? WH : GR, "center"));
      c.save(); c.globalAlpha = 0.35; c.fillStyle = "#000"; c.beginPath(); c.ellipse(rx, ry + w * 0.075, w * 0.07, w * 0.015, 0, 0, 7); c.fill(); c.restore();
    },
    ik(c, w, h, t) {                                                             // two links reach for a moving target; two circles show where the knee can sit
      const px = w * 0.3, py = h * 0.22, L1 = w * 0.2, L2 = w * 0.32;
      const tx = px + w * 0.24 + w * 0.12 * Math.cos(t * 1.1), ty = py + h * 0.3 + h * 0.12 * Math.sin(t * 1.7);
      let dx = tx - px, dy = ty - py, d = Math.hypot(dx, dy); const dd = Math.min(Math.max(d, Math.abs(L1 - L2) + 2), L1 + L2 - 2);
      const a = Math.atan2(dy, dx), b = Math.acos((L1 * L1 + dd * dd - L2 * L2) / (2 * L1 * dd)), th = a - b;
      const kx = px + L1 * Math.cos(th), ky = py + L1 * Math.sin(th), fx = px + dd * Math.cos(a), fy = py + dd * Math.sin(a);
      ring(c, px, py, L1, FAINT, 1.5, [4, 5]); ring(c, fx, fy, L2, FAINT, 1.5, [4, 5]);
      line(c, px, py, kx, ky, 4, WH); line(c, kx, ky, fx, fy, 4, WH);
      line(c, px, py, px + L1 * 0.9, py, 1.2, FAINT);
      c.save(); c.strokeStyle = O; c.lineWidth = 1.6; c.beginPath(); c.arc(px, py, L1 * 0.28, 0, th, th < 0); c.stroke(); c.restore();
      const a2 = Math.atan2(fy - ky, fx - kx); c.save(); c.strokeStyle = GR; c.lineWidth = 1.4; c.beginPath(); c.arc(kx, ky, L1 * 0.22, th, a2, a2 < th); c.stroke(); c.restore();
      txt(c, "θ1", px + L1 * 0.4, py + (th > 0 ? 1 : -1) * L1 * 0.12, w * 0.032, O); txt(c, "θ2", kx + L1 * 0.28, ky + L1 * 0.02, w * 0.032, WH);
      dot(c, px, py, 6, O); dot(c, kx, ky, 5, WH); ring(c, tx, ty, 9 + 2 * Math.sin(t * 4), O, 1.6); line(c, tx - 14, ty, tx + 14, ty, 1, GR); line(c, tx, ty - 14, tx, ty + 14, 1, GR); dot(c, fx, fy, 4, O);
    },
    gait(c, w, h, t) {                                                           // creep: one foot lifts at a time, the support triangle follows
      const cx = w * 0.5, cy = h * 0.4, bw = w * 0.1, bh = h * 0.07, fo = [[-1, -1], [1, -1], [-1, 1], [1, 1]], ord = [0, 3, 1, 2], seg = Math.floor(t / 0.9) % 4, fr = (t / 0.9) % 1, up = ord[seg], lift = Math.sin(fr * Math.PI);
      const feet = fo.map(([a, b], i) => { const out = i === up ? lift * w * 0.025 : 0; return [cx + a * (w * 0.2 + out), cy + b * (h * 0.2 + out * 0.8)]; });
      const down = feet.filter((_, i) => i !== up);
      c.fillStyle = "rgba(255,106,34,.2)"; c.strokeStyle = O; c.lineWidth = 2; c.beginPath(); down.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y))); c.closePath(); c.fill(); c.stroke();
      fo.forEach(([a, b], i) => line(c, cx + a * bw, cy + b * bh, feet[i][0], feet[i][1], 2, GR));
      c.strokeStyle = WH; c.lineWidth = 2.5; c.strokeRect(cx - bw, cy - bh, bw * 2, bh * 2);
      feet.forEach(([x, y], i) => { if (i === up) ring(c, x, y, w * 0.022 * (1 + lift * 0.4), O, 2.5); else dot(c, x, y, w * 0.02, WH); });
      txt(c, `foot ${"ABCD"[up]} swings`, w * 0.5, cy + h * 0.33, w * 0.03, GR, "center");
      const com = down.reduce((s, [x, y]) => [s[0] + x / 3, s[1] + y / 3], [0, 0]); dot(c, cx + (com[0] - cx) * 0.55, cy + (com[1] - cy) * 0.55, 4.5, "#fff");
    },
    terrain(c, w, h, t) {                                                        // the robot rides a scrolling profile: ramp, stairs, bumps
      const k = w / 320, P = 560, gy = h * 0.62, g = (x) => { x = ((x % P) + P) % P; let y = 0;
        if (x < 80) y = 0; else if (x < 180) y = (x - 80) * 0.36; else if (x < 250) y = 36; else if (x < 370) y = 36 - Math.floor((x - 250) / 40) * 12; else if (x < 400) y = 0; else if (x < 520) y = 9 * Math.abs(Math.sin((x - 400) / 19)); else y = 0; return y; };
      const sc = t * 46, X = (sx) => sx / k + sc;
      c.beginPath(); c.moveTo(0, h); for (let sx = 0; sx <= w; sx += 3) c.lineTo(sx, gy - g(X(sx)) * k); c.lineTo(w, h); c.closePath(); c.fillStyle = "rgba(255,255,255,.05)"; c.fill();
      c.save(); c.beginPath(); c.moveTo(0, h); for (let sx = 0; sx <= w; sx += 3) c.lineTo(sx, gy - g(X(sx)) * k); c.lineTo(w, h); c.closePath(); c.clip();
      c.strokeStyle = "rgba(255,255,255,.07)"; c.lineWidth = 1; for (let i = -h; i < w + h; i += 9) { c.beginPath(); c.moveTo(i, h); c.lineTo(i + h * 0.6, gy - 60 * k); c.stroke(); } c.restore();
      c.beginPath(); for (let sx = 0; sx <= w; sx += 3) { const y = gy - g(X(sx)) * k; sx ? c.lineTo(sx, y) : c.moveTo(sx, y); } c.strokeStyle = "rgba(255,255,255,.55)"; c.lineWidth = 2.2; c.stroke();
      const bx = w * 0.5, sep = 34 * k, yb = gy - g(X(bx - sep / 2)) * k, yf = gy - g(X(bx + sep / 2)) * k, ang = Math.atan2(yf - yb, sep), my = (yb + yf) / 2 - 30 * k;
      c.save(); c.translate(bx, my); c.rotate(ang); c.strokeStyle = O; c.lineWidth = 3; c.strokeRect(-20 * k, -6 * k, 40 * k, 12 * k); c.restore();
      if (Math.abs(ang) > 0.04) txt(c, `${Math.abs(Math.round(ang * 57.3))}°`, bx + 30 * k, my - 18 * k, w * 0.034, O);
      [[-1, yb], [1, yf]].forEach(([s, y]) => { const hx = bx + s * 14 * k * Math.cos(ang), hy = my + s * 14 * k * Math.sin(ang) + 6 * k; line(c, hx, hy, bx + s * sep / 2, y, 2.5, WH); dot(c, bx + s * sep / 2, y, 3.2 * k + 1, O); });
    },
    sim(c, w, h, t) {                                                            // a wireframe body is dropped, squashes and settles: the contact model
      const gy = h * 0.6, T = 3.2, s = t % T, bw = w * 0.3, bh = h * 0.08, rest = gy - h * 0.2, drop = h * 0.2;
      let dy; if (s < 0.55) dy = -drop * (1 - (s / 0.55) ** 2); else { const u = s - 0.55; dy = -h * 0.045 * Math.exp(-4 * u) * Math.sin(16 * u); }
      const by = rest + dy, cx = w * 0.5;
      line(c, w * 0.08, gy, w * 0.92, gy, 2, GR);
      const feet = [cx - bw * 0.62, cx + bw * 0.62];
      c.save(); c.strokeStyle = "rgba(255,255,255,.06)"; c.lineWidth = 1; for (let i = -h; i < w + h; i += 9) { c.beginPath(); c.moveTo(i, h); c.lineTo(i + h * 0.5, gy + 4); c.stroke(); } c.restore();
      if (s < 0.55) { c.save(); c.setLineDash([3, 4]); [0.7, 0.45, 0.2].forEach((f) => { c.strokeStyle = `rgba(255,255,255,${0.1 + f * 0.1})`; c.strokeRect(cx - bw / 2, rest - drop * (1 - (1 - f) * (s / 0.55) ** 2) - drop * f * 0.2, bw, bh * 1.4); }); c.restore(); }
      feet.forEach((fx, i) => { const hx = cx + (i ? 1 : -1) * bw * 0.4; line(c, hx, by + bh, fx, gy, 2.5, WH); dot(c, fx, gy, 4, O); });
      if (s > 0.55 && s < 1.2) { const u2 = 1 - (s - 0.55) / 0.65; feet.forEach((fx) => { line(c, fx, gy - 4, fx, gy - 4 - u2 * h * 0.14, 2, O); line(c, fx - 4, gy - 4 - u2 * h * 0.14 + 5, fx, gy - 4 - u2 * h * 0.14, 2, O); line(c, fx + 4, gy - 4 - u2 * h * 0.14 + 5, fx, gy - 4 - u2 * h * 0.14, 2, O); }); }
      c.strokeStyle = O; c.lineWidth = 2.5; c.strokeRect(cx - bw / 2, by, bw, bh * 1.4);
      c.strokeStyle = GR; c.lineWidth = 1.5; c.setLineDash([3, 3]); [[-0.3, 0.5], [0, 0.5], [0.3, 0.5]].forEach(([fx]) => c.strokeRect(cx + fx * bw - bw * 0.1, by + bh * 0.25, bw * 0.2, bh * 0.9)); c.setLineDash([]);
      if (s > 0.55 && s < 1.5) { const u = (s - 0.55) / 0.95; c.globalAlpha = 1 - u; feet.forEach((fx) => { c.strokeStyle = O; c.lineWidth = 1.5; c.beginPath(); c.ellipse(fx, gy, 8 + u * 30, 3 + u * 8, 0, 0, 7); c.stroke(); }); c.globalAlpha = 1; }
    },
    s2r(c, w, h, t) {                                                            // the real robot and its sim twin walk in step; two timing bars close the gap
      const u = Math.min(w, h * 1.5), T = 3.4, ph = (t % T) / T, sw = Math.sin(ph * Math.PI * 2), s = u * 0.05;
      const lx = w * 0.27, rx = w * 0.73, y = h * 0.36, off = sw * u * 0.06;
      robotTop(c, lx + off, y, s, WH, GR); robotTop(c, rx + off, y, s, O, "rgba(255,106,34,.45)");
      c.strokeStyle = FAINT; c.lineWidth = 1.5; c.setLineDash([4, 5]); c.beginPath(); c.moveTo(lx + s * 2.4, y); c.lineTo(rx - s * 2.4, y); c.stroke(); c.setLineDash([]);
      dot(c, w * 0.5, y, 3 + 1.5 * Math.sin(ph * Math.PI * 4), O);
      const bx = w * 0.14, bw = w * 0.72, k = Math.min(1, ph / 0.8), by = h * 0.62, bh = Math.max(4, h * 0.035);
      txt(c, "REAL", lx, y - h * 0.2, w * 0.03, WH, "center"); txt(c, "SIM", rx, y - h * 0.2, w * 0.03, O, "center");
      [[WH, 1, 0], [O, 0.62 + 0.34 * k, 1]].forEach(([col, f, i]) => { const yy = by + i * bh * 2.4; c.fillStyle = "rgba(255,255,255,.08)"; c.beginPath(); c.roundRect(bx, yy, bw, bh, bh / 2); c.fill();
        c.fillStyle = col; c.beginPath(); c.roundRect(bx, yy, bw * f * 0.94, bh, bh / 2); c.fill(); });
    },
    play(c, w, h, t) {                                                           // arrow keys light up in turn and the robot nudges that way
      const u = Math.min(w, h * 2.7), cx = w * 0.5, cy = h * 0.4, ks = u * 0.085, gp = u * 0.11, seq = Math.floor(t / 0.85) % 4, dirs = [[0, -1], [1, 0], [0, 1], [-1, 0]], fr = (t / 0.85) % 1;
      dirs.forEach(([a, b], i) => { const x = cx + a * gp, y = cy + b * gp, on = i === seq; c.fillStyle = on ? O : "rgba(255,255,255,.05)"; c.strokeStyle = on ? O : GR; c.lineWidth = 2; c.beginPath(); c.roundRect(x - ks / 2, y - ks / 2, ks, ks, 8); c.fill(); c.stroke();
        c.fillStyle = on ? "#fff" : GR; c.beginPath(); const r = ks * 0.2; c.moveTo(x + a * r * 1.3 - b * r, y + b * r * 1.3 + a * r); c.lineTo(x + a * r * 1.3 + b * r, y + b * r * 1.3 - a * r); c.lineTo(x - a * r * 0.9, y - b * r * 0.9); c.closePath(); c.fill(); });
      const nudge = Math.sin(fr * Math.PI) * u * 0.018; for (let i = 0; i < 4; i++) { const ox = -dirs[seq][0] * (u * 0.06 + i * u * 0.025), oy = -dirs[seq][1] * (u * 0.06 + i * u * 0.025); c.save(); c.globalAlpha = (0.4 - i * 0.09) * fr; robotTop(c, cx + ox, cy + oy, u * 0.03, GR, GR); c.restore(); }
       robotTop(c, cx + dirs[seq][0] * nudge, cy + dirs[seq][1] * nudge, u * 0.03, WH, GR);
    },
  };
  const arts = [...document.querySelectorAll("canvas.tile-art[data-art]")];
  if (arts.length) {
    const still = matchMedia("(prefers-reduced-motion: reduce)").matches, vis = new Set(); let raf = 0, t0 = performance.now();
    const paint = (cv, t) => {
      const dpr = Math.min(window.devicePixelRatio || 1, 2), r = cv.getBoundingClientRect(), w = Math.max(1, Math.round(r.width)), h = Math.max(1, Math.round(r.height));
      if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
      const c = cv.getContext("2d"); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, w, h);
      backdrop(c, w, h); try { ART[cv.dataset.art](c, w, h, t); } catch (e) { /* a drawing error must never take the page down */ }
    };
    const loop = (now) => { const t = (now - t0) / 1000; vis.forEach((cv) => paint(cv, t)); raf = vis.size ? requestAnimationFrame(loop) : 0; };
    const io = new IntersectionObserver((es) => es.forEach((e) => {
      if (e.isIntersecting) { vis.add(e.target); paint(e.target, still ? 1.6 : (performance.now() - t0) / 1000); } else vis.delete(e.target);
      if (!still && vis.size && !raf) raf = requestAnimationFrame(loop);
    }), { rootMargin: "60px" });
    arts.forEach((cv) => io.observe(cv));
  }
}
