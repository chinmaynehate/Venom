// ui.js -- small DOM / canvas helpers shared by the sections.
export const $ = (s, el = document) => el.querySelector(s);
export const $$ = (s, el = document) => [...el.querySelectorAll(s)];

export function css(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }

/** Size a canvas to its CSS box at device pixel ratio; returns {w, h, ctx} in CSS pixels. */
export function fit(canvas) {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const r = canvas.getBoundingClientRect();
  const w = Math.max(1, Math.round(r.width)), h = Math.max(1, Math.round(r.height));
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { w, h, ctx };
}

/** Run fn on theme change and on resize of the element (debounced to one frame). */
export function onRedraw(el, fn) {
  let q = 0;
  const go = () => { cancelAnimationFrame(q); q = requestAnimationFrame(fn); };
  matchMedia("(prefers-color-scheme: dark)").addEventListener("change", go);
  if (window.ResizeObserver) new ResizeObserver(go).observe(el); else addEventListener("resize", go);
  return go;
}

/** Number -> string, never "-0.00". */
export function fmt(v, d = 2) {
  if (!Number.isFinite(v)) return "—";
  const s = v.toFixed(d);
  return /^-0(\.0*)?$/.test(s) ? s.slice(1) : s;
}

/** Wire <input type=range id=ID> to <output for=ID>; calls onInput(value) and keeps the output text in sync. */
export function bindRange(input, out, d, onInput) {
  const sync = () => {
    if (out) out.textContent = fmt(+input.value, d);
    const lo = +input.min, hi = +input.max;
    input.style.setProperty("--p", `${hi > lo ? ((+input.value - lo) / (hi - lo)) * 100 : 0}%`);   // filled part of the track
  };
  input.addEventListener("input", () => { sync(); onInput(+input.value); });
  sync();
  return { set(v) { input.value = v; sync(); }, get: () => +input.value };
}

export function setText(el, s) { if (el.textContent !== s) el.textContent = s; }

/** Create the small 3D leg view in `el` when it nears the screen, then call `cb(view)`. */
export function lazyLegView(el, cb) {
  const io = new IntersectionObserver((e) => {
    if (!e[0].isIntersecting) return;
    io.disconnect();
    import("./legdemo.js").then((m) => m.createLegView(el)).then(cb)
      .catch((err) => { el.querySelector(".msg").textContent = "3D view unavailable: " + err.message; });
  }, { rootMargin: "300px" });
  io.observe(el);
}
