// journey.js -- before/after sliders, videos that play in view.

const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;

export function initJourney() {
  sliders(); videos();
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
