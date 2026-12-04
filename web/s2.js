// Section 2: reachability, joint limits, singularity.
import { C } from "./constants.js";
import { LINKS, ikTrace, planarReach, servoRaw, jointAngleRange, solutionPose, bestEffortPose, planarFK, explain, D2R, R2D } from "./ik.js";
import { PlaneView } from "./plane.js";
import { $, css, fmt, bindRange, onRedraw, fit, lazyLegView } from "./ui.js";

const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const F = [LINKS.offset, -LINKS.hipDrop];
const add = (p, q) => [p[0] + q[0], p[1] + q[1]];
const CAP = 20;   // deg/mm shown on the sensitivity plot

function patternCanvas(kind, color) {
  const c = document.createElement("canvas"); c.width = c.height = 8;
  const g = c.getContext("2d"); g.strokeStyle = color; g.fillStyle = color; g.lineWidth = 1.2;
  if (kind === "hatch") { g.beginPath(); g.moveTo(-1, 9); g.lineTo(9, -1); g.moveTo(-1, 1); g.lineTo(1, -1); g.moveTo(7, 9); g.lineTo(9, 7); g.stroke(); }
  else { g.beginPath(); g.arc(4, 4, 1.4, 0, 7); g.fill(); }
  return c;
}

export function initS2() {
  $("#s2-outer").textContent = fmt(LINKS.femur + LINKS.tibia, 1);
  $("#s2-inner").textContent = fmt(Math.abs(LINKS.tibia - LINKS.femur), 1);
  $("#s2-cap").textContent = CAP;
  const cv = $("#s2-canvas");
  const st = { x: 9, z: -17, leg: 3 };
  const xs = bindRange($("#s2-x"), $("#s2-x-o"), 1, (v) => { st.x = v; draw(); });
  const zs = bindRange($("#s2-z"), $("#s2-z-o"), 1, (v) => { st.z = v; draw(); });
  $("#s2-leg").addEventListener("change", (e) => { st.leg = +e.target.value; raster = null; draw(); });

  let view = null; lazyLegView($("#s2-stage"), (v) => { view = v; draw(); });
  const pv = new PlaneView(cv, { u0: -4, u1: 26, v0: -31, v1: 19 }, {
    handle: () => [st.x, st.z],
    move: (u, v) => { st.x = clamp(u, 0, 26); st.z = clamp(v, -31, 19); xs.set(st.x); zs.set(st.z); draw(); },
  });

  // ---- cached region raster: 0 = unreachable, 1 = ok, 2 = reachable but a servo clamps ----
  let raster = null;
  function buildRaster() {
    const cell = 3, w = Math.ceil(pv.w / cell), h = Math.ceil(pv.h / cell);
    const key = [st.leg, pv.w, pv.h, matchMedia("(prefers-color-scheme: dark)").matches].join();
    if (raster && raster.key === key) return raster;
    const cat = new Uint8Array(w * h);
    for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) {
      const u = pv.U((i + 0.5) * cell), v = pv.V((j + 0.5) * cell);
      if (u < 0) { cat[j * w + i] = 3; continue; }
      const t = ikTrace(u, 0, v);
      if (!t.ok) { cat[j * w + i] = 0; continue; }
      const clamped = [t.th1, t.th02, t.th03].some((a, k) => servoRaw(st.leg, k, a).clamped);
      cat[j * w + i] = clamped ? 2 : 1;
    }
    const layer = (which, pattern, alpha) => {
      const m = document.createElement("canvas"); m.width = w; m.height = h;
      const g = m.getContext("2d"), id = g.createImageData(w, h);
      for (let k = 0; k < w * h; k++) if (cat[k] === which) { id.data[4 * k + 3] = 255; }
      g.putImageData(id, 0, 0);
      const out = document.createElement("canvas"); out.width = pv.w; out.height = pv.h;
      const o = out.getContext("2d");
      o.fillStyle = o.createPattern(pattern, "repeat"); o.fillRect(0, 0, pv.w, pv.h);
      o.globalCompositeOperation = "destination-in"; o.imageSmoothingEnabled = false; o.drawImage(m, 0, 0, pv.w, pv.h);
      o.globalAlpha = 1; return out;
    };
    raster = {
      key,
      unreach: layer(0, patternCanvas("hatch", css("--bad")), 1),
      limit: layer(2, patternCanvas("dots", css("--warn")), 1),
      neg: layer(3, patternCanvas("hatch", css("--axis")), 1),
    };
    return raster;
  }

  function draw() {
    const ctx = pv.layout();
    const R = buildRaster();
    ctx.save(); ctx.globalAlpha = 0.55; ctx.drawImage(R.unreach, 0, 0, pv.w, pv.h); ctx.restore();
    ctx.save(); ctx.globalAlpha = 0.9; ctx.drawImage(R.limit, 0, 0, pv.w, pv.h); ctx.drawImage(R.neg, 0, 0, pv.w, pv.h); ctx.restore();
    pv.grid(5);
    pv.circle(F, LINKS.femur + LINKS.tibia, { color: css("--fg"), width: 2 });
    pv.circle(F, Math.abs(LINKS.tibia - LINKS.femur), { color: css("--fg"), width: 2, dash: [6, 5] });
    pv.text([F[0] + (LINKS.femur + LINKS.tibia) * 0.72, F[1] + (LINKS.femur + LINKS.tibia) * 0.72], `max reach ${fmt(LINKS.femur + LINKS.tibia, 1)} cm`, { size: 11, color: css("--fg") });
    pv.text([F[0] + 0.3, F[1] - Math.abs(LINKS.tibia - LINKS.femur) - 1.4], `dead zone (< ${fmt(Math.abs(LINKS.tibia - LINKS.femur), 1)} cm)`, { size: 11, color: css("--fg"), dx: -40 });
    pv.dot(F, { color: css("--fg"), r: 4 });
    pv.line([0, 19], [0, -31], { color: css("--axis"), width: 1.5, dash: [6, 5] });
    pv.text([-4, 18], "behind the hip: not used", { size: 10.5, color: css("--muted"), dx: 4, dy: 2 });

    const t = ikTrace(st.x, 0, st.z), a = css("--a"), bad = css("--bad"), warn = css("--warn");
    const info = explain(st.x, 0, st.z, st.leg);
    if (t.ok) {
      const p = solutionPose(t, 0);
      pv.line(F, add(F, p.knee), { color: info.kind === "ok" ? a : warn, width: 4, dash: info.kind === "ok" ? [] : [10, 5] });
      pv.line(add(F, p.knee), add(F, p.foot), { color: info.kind === "ok" ? a : warn, width: 4, dash: info.kind === "ok" ? [] : [10, 5] });
      pv.dot(add(F, p.knee), { color: info.kind === "ok" ? a : warn, r: 5 });
      if (info.kind === "limit") {          // pose the joints really reach at their limits
        const eff = [1, 2].map((k) => { const q = servoRaw(st.leg, k, k === 1 ? t.th02 : t.th03); return (q.raw - q.fixed) * q.dir; });
        const pe = planarFK(eff[0], eff[1]);
        pv.line(F, add(F, pe.knee), { color: bad, width: 2.5 });
        pv.line(add(F, pe.knee), add(F, pe.foot), { color: bad, width: 2.5 });
        pv.dot(add(F, pe.foot), { color: bad, r: 6, shape: "square", fill: false });
        pv.text(add(F, pe.foot), "foot at the limit", { color: bad, size: 11, dx: 10, dy: 16 });
      }
    } else {
      const be = bestEffortPose(st.x - F[0], st.z - F[1]);
      pv.line(F, add(F, be.knee), { color: bad, width: 4, dash: [2, 6] });
      pv.line(add(F, be.knee), add(F, be.foot), { color: bad, width: 4, dash: [2, 6] });
    }
    pv.target([st.x, st.z], { color: info.kind === "bad" || info.kind === "outer" || info.kind === "inner" ? bad : css("--card") });

    const s = $("#s2-status"); const cls = info.kind === "ok" ? "ok" : info.kind === "limit" ? "warn" : "bad";
    s.className = "status " + cls; s.textContent = info.text;
    plots(t);
    view?.update(st.x, st.z, { leg: st.leg });
  }

  // ---- plots: joint angles and sensitivity versus R along the target's direction ----
  function sweep() {
    const dirU = st.x - F[0], dirV = st.z - F[1], alpha = Math.atan2(dirV, dirU);
    const inner = Math.abs(LINKS.tibia - LINKS.femur), outer = LINKS.tibia + LINKS.femur, pts = [];
    const at = (Rr) => ikTrace(F[0] + Rr * Math.cos(alpha), 0, F[1] + Rr * Math.sin(alpha));
    for (let i = 0; i <= 240; i++) {
      const Rr = inner + (outer - inner) * (i / 240), h = 0.004;
      const t = at(Rr), t1 = at(Math.min(outer, Rr + h)), t0 = at(Math.max(inner, Rr - h));
      if (!t.ok) { pts.push(null); continue; }
      let dk = NaN, df = NaN;
      if (t1.ok && t0.ok && Rr + h <= outer && Rr - h >= inner) {
        dk = Math.abs(t1.th03 - t0.th03) / (2 * h) / 10; df = Math.abs(t1.th02 - t0.th02) / (2 * h) / 10;   // deg per mm
      }
      pts.push({ R: Rr, fem: t.th02, knee: t.th03 - 90, dk, df });
    }
    return { pts, inner, outer, R: Math.hypot(dirU, dirV) };
  }

  function chart(canvas, series, { yMin, yMax, title, unit, marker, xmin, xmax, hlines = [] }) {
    const { w, h, ctx } = fit(canvas); ctx.clearRect(0, 0, w, h);
    const m = { l: 44, r: 10, t: 18, b: 22 }, X = (v) => m.l + (w - m.l - m.r) * (v - xmin) / (xmax - xmin), Y = (v) => h - m.b - (h - m.t - m.b) * (v - yMin) / (yMax - yMin);
    ctx.font = "11px system-ui, sans-serif"; ctx.fillStyle = css("--muted"); ctx.strokeStyle = css("--grid"); ctx.lineWidth = 1;
    ctx.fillText(title, m.l, 11);
    for (let k = 0; k <= 4; k++) { const v = yMin + (yMax - yMin) * k / 4, y = Y(v); ctx.beginPath(); ctx.moveTo(m.l, y); ctx.lineTo(w - m.r, y); ctx.stroke(); ctx.fillText(Math.round(v), 4, y + 4); }
    for (const v of [xmin, (xmin + xmax) / 2, xmax]) ctx.fillText(fmt(v, 1), X(v) - 10, h - 6);
    ctx.fillText("distance (cm)", w - 44, h - 6);
    for (const hl of hlines) { if (hl.v < yMin || hl.v > yMax) continue; ctx.save(); ctx.strokeStyle = hl.color; ctx.setLineDash([3, 3]); ctx.beginPath(); ctx.moveTo(m.l, Y(hl.v)); ctx.lineTo(w - m.r, Y(hl.v)); ctx.stroke(); ctx.fillStyle = hl.color; ctx.fillText(hl.label, w - 150, Y(hl.v) - 3); ctx.restore(); }
    series.forEach((s, si) => {
      ctx.save(); ctx.strokeStyle = s.color; ctx.lineWidth = 2.2; ctx.setLineDash(s.dash || []); ctx.beginPath();
      let pen = false;
      for (const p of s.data) { if (!p || !Number.isFinite(p.y)) { pen = false; continue; } const x = X(p.x), y = Y(clamp(p.y, yMin, yMax)); pen ? ctx.lineTo(x, y) : ctx.moveTo(x, y); pen = true; }
      ctx.stroke(); ctx.fillStyle = s.color; ctx.fillText(s.label, m.l + 8 + si * 150, m.t + 12); ctx.restore();
    });
    if (marker >= xmin && marker <= xmax) { ctx.save(); ctx.strokeStyle = css("--fg"); ctx.setLineDash([2, 3]); ctx.beginPath(); ctx.moveTo(X(marker), m.t); ctx.lineTo(X(marker), h - m.b); ctx.stroke(); ctx.restore(); }
  }

  function plots(t) {
    const sw = sweep(), leg = st.leg;
    const [fLo, fHi] = jointAngleRange(leg, 1), [kLo, kHi] = jointAngleRange(leg, 2);
    const fem = sw.pts.map((p) => p && { x: p.R, y: p.fem }), kn = sw.pts.map((p) => p && { x: p.R, y: p.knee });
    const ys = sw.pts.filter(Boolean).flatMap((p) => [p.fem, p.knee]);
    const lo = Math.floor(Math.min(...ys, 0) / 20) * 20 - 20, hi = Math.ceil(Math.max(...ys, 0) / 20) * 20 + 20;
    chart($("#s2-plot"), [{ data: fem, color: css("--a"), label: "femur angle (°)" }, { data: kn, color: css("--b"), dash: [7, 4], label: "knee bend (°)" }],
      { yMin: lo, yMax: hi, title: `joint angles vs distance from femur pivot, leg ${C.legNames[leg]}`, marker: sw.R, xmin: sw.inner, xmax: sw.outer,
        hlines: [{ v: fLo, color: css("--warn"), label: `joint limit ${fmt(fLo, 0)}` }, { v: fHi, color: css("--warn"), label: `joint limit ${fmt(fHi, 0)}` }] });
    chart($("#s2-sens"), [{ data: sw.pts.map((p) => p && { x: p.R, y: p.dk }), color: css("--b"), dash: [7, 4], label: "knee °/mm" }, { data: sw.pts.map((p) => p && { x: p.R, y: p.df }), color: css("--a"), label: "femur °/mm" }],
      { yMin: 0, yMax: CAP, title: "sensitivity: degrees per mm of foot travel", marker: sw.R, xmin: sw.inner, xmax: sw.outer });
  }

  // limits table, from FixedPoints / dirVector
  const tb = $("#s2-limits");
  tb.innerHTML = `<tr><th class="l">leg</th><th>hip yaw</th><th>femur</th><th>knee</th></tr>` +
    C.legNames.map((n, i) => `<tr><td class="l">${n}</td>` + [0, 1, 2].map((j) => { const [lo, hi] = jointAngleRange(i, j); return `<td>${fmt(lo, 0)} … ${fmt(hi, 0)}°</td>`; }).join("") + "</tr>").join("");
  $("#s2-legend").innerHTML = `
    <span><svg viewBox="0 0 34 14"><rect width="34" height="14" fill="none" stroke="var(--border)"/></svg>reachable</span>
    <span><svg viewBox="0 0 34 14"><defs><pattern id="ph" width="8" height="8" patternUnits="userSpaceOnUse"><path d="M-1 9L9 -1" stroke="var(--bad)" stroke-width="1.5"/></pattern></defs><rect width="34" height="14" fill="url(#ph)" stroke="var(--border)"/></svg>unreachable (hatched)</span>
    <span><svg viewBox="0 0 34 14"><defs><pattern id="pd" width="7" height="7" patternUnits="userSpaceOnUse"><circle cx="3.5" cy="3.5" r="1.4" fill="var(--warn)"/></pattern></defs><rect width="34" height="14" fill="url(#pd)" stroke="var(--border)"/></svg>reachable, but a joint hits its limit (dotted)</span>`;
  onRedraw(cv, () => { raster = null; draw(); })();
}
