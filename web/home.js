// home.js -- interactive engineering design document modules for Venom (homepage).
import * as THREE from "three";
import { C } from "./constants.js";
import { getInverse, physicalAngles, legToTrunk, planarFK, LINKS } from "./ik.js";
import { loadModel, buildRobot, makeStage, dot, lineObj, setLine } from "./rig.js";
import { creepStart } from "./s4.js";
import { $, $$, css, fit, onRedraw, bindRange, setText, fmt, initChrome } from "./ui.js";

initChrome();
import("./pet.js").then((m) => m.initPet()).catch((e) => console.error("pet", e));

if ($("#hero-stage")) {
  import("./hero.js").then((h) => h.initHero()).catch((e) => console.error("hero", e));
}

const M = C.model;
const NAMES = C.legNames;

/* ---------------- Section 1: Real vs Twin Photo Angle Toggle ---------------- */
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

/* ---------------- Section 2: 3D CAD Twin Stage ---------------- */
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
    "Daemon thread streaming fused (yaw, pitch, roll) directly to Quadruped.levelBody().",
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
