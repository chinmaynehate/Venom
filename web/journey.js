// journey.js -- scroll-driven hero (photos cross-fade, year counter, a tiny Venom that builds itself and walks), before/after sliders, videos that play in view.
import { C } from "./constants.js";
import { getInverse, physicalAngles } from "./ik.js";
import { loadModel, buildRobot, makeStage } from "./rig.js";
import { creepStart } from "./s4.js";

const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x));
const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;

export function initJourney() {
  hero(); sliders(); videos();
}

function hero() {
  const root = document.getElementById("jy");
  const bgs = [...root.querySelectorAll(".jy-bg")], caps = [...root.querySelectorAll(".jy-cap")];
  const yearEl = document.getElementById("jy-year"), fill = document.getElementById("jy-fill"), walker = document.getElementById("jy-walker");
  const hint = document.getElementById("jy-hint");
  const n = bgs.length;
  let walk = null, lastP = -1, phase = 0;

  const progress = () => {
    const r = root.getBoundingClientRect();
    return clamp(-r.top / Math.max(1, r.height - innerHeight));
  };
  const frame = () => {
    const p = progress();
    if (p === lastP) return; 
    const f = p * (n - 1);
    bgs.forEach((b, i) => {
      const o = clamp(1 - Math.abs(f - i));
      b.style.opacity = o;
      b.style.transform = reduce ? "" : `scale(${1.02 + 0.07 * clamp(f - i + 0.5)})`;
    });
    caps.forEach((c, i) => {
      const o = clamp(1.2 - Math.abs(f - i) * 3.4);
      c.style.opacity = o; c.style.transform = `translateY(${(i - f) * 26}px)`;
    });
    const yr = Math.round(2018 + p * 8);
    yearEl.textContent = p > 0.985 ? "Now" : yr;
    fill.style.width = p * 100 + "%";
    walker.style.left = `calc(${p * 100}% - 100px)`;
    hint.style.opacity = p < 0.02 ? 1 : 0;
    if (walk) { phase += Math.abs(p - lastP) * 90; walk.update(p, phase); }
    lastP = p;
  };
  addEventListener("scroll", frame, { passive: true }); addEventListener("resize", () => { lastP = -1; frame(); });
  frame();

  loadModel().then((T) => {
    const stage = makeStage(walker, { camPos: [0, -80, 14], target: [0, 0, -5], fov: 26, radius: 30 });
    stage.grid.visible = false;
    stage.controls.enabled = false; stage.renderer.domElement.style.pointerEvents = "none";
    const names = C.legNames;
    const robot = buildRobot(T, names, { legColor: 0xff7a2e });
    stage.scene.add(robot.root); robot.root.rotation.z = Math.PI / 2;
    const base = creepStart().map((t, i) => physicalAngles(i, getInverse(...t)));
    const set = (i, d = [0, 0, 0]) => robot.setAngles(names[i], base[i].yaw + d[0], base[i].femur + d[1], base[i].knee + d[2], true);
    walk = {
      update(p, ph) {
        // build-up: bare frame, then the legs arrive one by one, then it walks
        names.forEach((nm, i) => { robot.legs[nm].mount.visible = p > 0.18 + i * 0.1; });
        const walking = p > 0.62;
        names.forEach((nm, i) => {
          const s = Math.sin(ph + (i % 2 ? Math.PI : 0)), lift = Math.max(0, Math.cos(ph + (i % 2 ? Math.PI : 0)));
          set(i, walking ? [14 * s, 10 * lift, -8 * lift] : [0, 0, 0]);
        });
        robot.root.position.z = walking ? Math.abs(Math.sin(ph)) * 0.2 : 0;
        stage.invalidate();
      },
    };
    lastP = -1; frame();
    window.__jy = { stage, robot };
  }).catch((e) => console.warn("journey walker", e));
}

function sliders() {
  document.querySelectorAll(".ba").forEach((b) => {
    const top = b.querySelector(".ba-top"), r = b.querySelector("input");
    const upd = () => { b.style.setProperty("--x", r.value + "%"); };
    r.addEventListener("input", upd); upd();
    if (!reduce) {   // a little nudge when first seen, so it reads as draggable
      new IntersectionObserver((e, o) => {
        if (!e[0].isIntersecting) return; o.disconnect();
        let t0 = performance.now(); const go = (t) => { const k = (t - t0) / 1400; if (k >= 1) { r.value = 50; upd(); return; } r.value = 50 + 22 * Math.sin(k * Math.PI * 2) * (1 - k); upd(); requestAnimationFrame(go); };
        requestAnimationFrame(go);
      }, { threshold: 0.7 }).observe(b);
    }
  });
}

function videos() {
  const vs = [...document.querySelectorAll(".film video")];
  if (reduce) { vs.forEach((v) => { v.controls = true; v.preload = "metadata"; }); return; }
  const io = new IntersectionObserver((es) => es.forEach((e) => {
    const v = e.target;
    if (e.isIntersecting) v.play().catch(() => {}); else v.pause();
  }), { threshold: 0.5 });
  vs.forEach((v) => { v.preload = "metadata"; io.observe(v); });
}
