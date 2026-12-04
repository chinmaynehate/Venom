// Section 3 (id sd): how the solution is built, as four pictures.
//   1 hip yaw aims the leg at the foot (top view)   2 the knee lies on the femur's circle
//   3 the knee is one tibia length from the foot    4 where the two circles cross is the knee (0, 1 or 2 ways)
import { LINKS } from "./ik.js";
import { PlaneView } from "./plane.js";
import { $, css, fmt, onRedraw } from "./ui.js";

const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const F = [0, -LINKS.hipDrop];                         // femur pivot in the leg plane
const CAPTIONS = [
  "The hip turns the whole leg to face the foot. Drag the foot.",
  "The femur has a fixed length, so the knee can only sit on this circle.",
  "The tibia has a fixed length, so the knee is also exactly this far from the foot.",
  "The knee is where the circles cross: two crossings, two solutions. Drag the foot out of reach and they stop touching: no solution.",
];

export function initSd() {
  const cv = $("#sd-canvas"), cap = $("#sd-caption");
  const st = { step: 0, x: 11, y: 5, z: -17, phase: 0.6 };
  const view = (s) => (s === 0 ? { u0: -4, u1: 28, v0: -14, v1: 20 } : { u0: -8, u1: 30, v0: -34, v1: 12 });
  const rhoOf = () => Math.hypot(st.x, st.y);

  const pv = new PlaneView(cv, view(0), {
    handle: () => (st.step === 0 ? [st.x, st.y] : [rhoOf(), st.z]),
    move: (u, v) => {
      if (st.step === 0) { st.x = clamp(u, 2, 26); st.y = clamp(v, -12, 18); }
      else { const th = Math.atan2(st.y, st.x), r = clamp(u, 0, 28); st.x = r * Math.cos(th); st.y = r * Math.sin(th); st.z = clamp(v, -33, 10); }
      draw();
    },
    keyStep: 0.2,
  });

  document.querySelectorAll("input[name=sdstep]").forEach((r) => r.addEventListener("change", () => {
    if (!r.checked) return; st.step = +r.value; pv.view = view(st.step); cap.textContent = CAPTIONS[st.step]; draw();
  }));
  cap.textContent = CAPTIONS[0];

  function draw() {
    const ctx = pv.layout(); pv.grid(5);
    const a = css("--a"), b = css("--b"), amber = css("--amber"), fg = css("--fg"), mut = css("--muted"), bad = css("--bad");
    if (st.step === 0) return top(a, mut, fg);
    const T = [rhoOf(), st.z], d = Math.hypot(T[0] - F[0], T[1] - F[1]);
    const fem = LINKS.femur, tib = LINKS.tibia;
    // fixed hardware
    pv.line([0, 12], [0, -34], { color: css("--axis"), width: 1.5, dash: [6, 5] });
    pv.line([0, 0], F, { color: mut, width: 3 });
    pv.dot(F, { color: fg, r: 5 }); pv.text(F, "femur pivot", { color: mut, size: 11, dx: -9, dy: 16, align: "right" });
    // the femur circle (steps 2-4)
    pv.circle(F, fem, { color: a, width: 2, dash: [3, 5] });
    pv.text([F[0] - fem * 0.72, F[1] + fem * 0.72], "femur circle", { color: a, size: 11, dx: -4, dy: -4, align: "right" });
    if (st.step === 1) {
      const k = [F[0] + fem * Math.cos(st.phase), F[1] + fem * Math.sin(st.phase)];
      pv.line(F, k, { color: a, width: 4 }); pv.dot(k, { color: a, r: 6 });
      pv.text(k, "knee", { color: fg, size: 12, dx: 10, dy: -8 });
      pv.target(T, { color: css("--card") });
      return;
    }
    // the tibia circle around the foot (steps 3-4)
    pv.circle(T, tib, { color: amber, width: 2, dash: [8, 5] });
    pv.text([T[0] + tib * 0.7, T[1] - tib * 0.7], "tibia circle", { color: amber, size: 11, dx: 6, dy: 14 });
    if (st.step === 2) {
      const k = [F[0] + fem * Math.cos(st.phase), F[1] + fem * Math.sin(st.phase)];
      const len = Math.hypot(T[0] - k[0], T[1] - k[1]), hit = Math.abs(len - tib) < 0.5;
      pv.line(F, k, { color: a, width: 4 }); pv.line(k, T, { color: hit ? a : mut, width: hit ? 4 : 2, dash: hit ? [] : [5, 4] });
      pv.dot(k, { color: hit ? a : mut, r: 6 });
      pv.text([(k[0] + T[0]) / 2, (k[1] + T[1]) / 2], `${fmt(len, 1)} cm${hit ? " = tibia length ✓" : ""}`, { color: hit ? a : mut, size: 12, dx: 10, dy: -6, bold: hit });
      pv.target(T, { color: css("--card") });
      return;
    }
    // step 4: the crossings
    const ok = d <= fem + tib && d >= Math.abs(tib - fem);
    if (ok) {
      const aa = (fem * fem - tib * tib + d * d) / (2 * d), h = Math.sqrt(Math.max(0, fem * fem - aa * aa));
      const ux = (T[0] - F[0]) / d, uy = (T[1] - F[1]) / d;
      const mid = [F[0] + aa * ux, F[1] + aa * uy];
      const up = [mid[0] - h * uy, mid[1] + h * ux], down = [mid[0] + h * uy, mid[1] - h * ux];   // up = left of pivot -> foot (CCW): the robot's choice
      pv.line(F, down, { color: b, width: 3, dash: [7, 5] }); pv.line(down, T, { color: b, width: 3, dash: [7, 5] });
      pv.line(F, up, { color: a, width: 4 }); pv.line(up, T, { color: a, width: 4 });
      pv.dot(down, { color: b, r: 7, shape: "square", fill: false }); pv.dot(up, { color: a, r: 7 });
      pv.text(up, "knee up (used)", { color: a, size: 12, dx: -10, dy: -10, bold: true, align: "right" });
      pv.text(down, "knee down", { color: fg, size: 12, dx: -10, dy: 18, align: "right" });
      cap.className = "status ok";
    } else {
      pv.line(F, T, { color: bad, width: 3, dash: [2, 6] });
      pv.text([(F[0] + T[0]) / 2, (F[1] + T[1]) / 2], d > fem + tib ? "circles don't touch: too far" : "one circle inside the other: too close", { color: bad, size: 12, dx: 12, dy: 0, bold: true });
      cap.className = "status bad";
    }
    pv.target(T, { color: ok ? css("--card") : bad });
  }

  function top(a, mut, fg) {
    const ctx = pv.ctx, th = Math.atan2(st.y, st.x), r = rhoOf(), P = [st.x, st.y];
    pv.line([-4, 0], [28, 0], { color: css("--axis"), width: 1.5 }); pv.line([0, -14], [0, 20], { color: css("--axis"), width: 1.5 });
    pv.text([27, 0], "x", { color: mut, size: 11, dx: -2, dy: -6 }); pv.text([0, 19], "y", { color: mut, size: 11, dx: 6, dy: 8 });
    pv.line([0, 0], P, { color: a, width: 4 });
    pv.line(P, [r, 0].map((_, i) => (i ? 0 : P[0])), { color: mut, width: 1, dash: [3, 4] });
    pv.arc([0, 0], 0, th, 70, { color: a, width: 2 });
    pv.text([0, 0], `hip yaw ${fmt(th * 180 / Math.PI, 0)}°`, { color: a, size: 13, dx: 80, dy: 24, bold: true });
    pv.text([P[0] / 2, P[1] / 2], `${fmt(r, 1)} cm out`, { color: fg, size: 12, dx: -6, dy: -12, align: "right" });
    pv.dot([0, 0], { color: fg, r: 6 }); pv.text([0, 0], "hip axis (top view)", { color: mut, size: 11, dx: 10, dy: 18 });
    pv.target(P, { color: css("--card") });
    cap.className = "status";
  }

  // the knee slowly travels round its circle in steps 2 and 3
  const still = matchMedia("(prefers-reduced-motion: reduce)").matches;
  let visible = false, last = performance.now();
  new IntersectionObserver((e) => { visible = e[0].isIntersecting; }).observe(cv);
  (function loop(now) {
    requestAnimationFrame(loop);
    const dt = Math.min(0.05, (now - last) / 1000); last = now;
    if (!visible || still || (st.step !== 1 && st.step !== 2)) return;
    st.phase = (st.phase + dt * 0.7) % (2 * Math.PI); draw();
  })(last);

  onRedraw(cv, draw)();
}
