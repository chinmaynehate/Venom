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

/** Shared page chrome: ambient background glow, sticky section highlight, scroll reveals, hero parallax. */
export function initChrome(revealSelector = "header.top .wrap > *, main section > *") {
  if (!window.__pet && /(^|\/)(index\.html)?$/.test(location.pathname)) {      // the pets live on the home page only
    window.__pet = true;
    import("./pet.js?v=143").then((m) => m.initPet()).catch((e) => console.error("pet", e));
  }
  // autoplay videos load and play only while on screen (they used to all download at page load)
  const vids = [...document.querySelectorAll("video[data-autoplay], video[autoplay]")];
  if (vids.length && "IntersectionObserver" in window) {
    const vio = new IntersectionObserver((es) => es.forEach((e) => { if (e.isIntersecting) e.target.play().catch(() => {}); else e.target.pause(); }), { rootMargin: "120px" });
    vids.forEach((v) => { v.removeAttribute("autoplay"); v.preload = "none"; vio.observe(v); });
  }
  const tab = document.querySelector(".site-nav .tabs a.on");           // narrow screens: bring the current page's tab into view
  if (tab) { const t = tab.parentElement; t.scrollLeft = tab.offsetLeft - (t.clientWidth - tab.offsetWidth) / 2; }
  const links = [...document.querySelectorAll("nav.sticky a")];
  if (links.length) {
    const nav = new IntersectionObserver((entries) => {
      for (const e of entries) if (e.isIntersecting) links.forEach((a) => { const on = a.getAttribute("href") === "#" + e.target.id; a.classList.toggle("on", on); if (on) { const p = a.parentElement; p.scrollLeft = a.offsetLeft - (p.clientWidth - a.offsetWidth) / 2; } });
    }, { rootMargin: "-45% 0px -50% 0px" });
    document.querySelectorAll("main section[id]").forEach((s) => nav.observe(s));
  }

  const bg = document.createElement("div"); bg.className = "bg"; bg.setAttribute("aria-hidden", "true");
  bg.innerHTML = "<i></i><i></i><i></i>"; document.body.prepend(bg);
  if (matchMedia("(prefers-reduced-motion: reduce)").matches) return;

  const targets = [...document.querySelectorAll(revealSelector)];
  const ro = new IntersectionObserver((es) => es.forEach((e) => { if (e.isIntersecting) { e.target.classList.add("in"); ro.unobserve(e.target); } }), { rootMargin: "0px 0px -8% 0px", threshold: 0.05 });
  targets.forEach((el, i) => { el.classList.add("rv"); el.style.setProperty("--d", `${Math.min(i % 6, 5) * 0.07}s`); ro.observe(el); });
  let pend = 0;
  addEventListener("scroll", () => { cancelAnimationFrame(pend); pend = requestAnimationFrame(() => document.querySelectorAll(".rv:not(.in)").forEach((el) => { if (el.getBoundingClientRect().top < innerHeight * 0.95) el.classList.add("in"); })); }, { passive: true });

  const hero = document.querySelector("header.top");
  if (!hero) return;
  let px = 0, py = 0, pq = 0;
  addEventListener("pointermove", (e) => {
    px = (e.clientX / innerWidth - 0.5) * -30; py = (e.clientY / innerHeight - 0.5) * -20;
    if (!pq) pq = requestAnimationFrame(() => { pq = 0; hero.style.setProperty("--mx", px.toFixed(1) + "px"); hero.style.setProperty("--my", py.toFixed(1) + "px"); });
  }, { passive: true });
}
