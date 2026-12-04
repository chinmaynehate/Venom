import { C } from "./constants.js";
import { LINKS } from "./ik.js";
import { initS1 } from "./s1.js";
import { initS2 } from "./s2.js";

// numbers shown in the prose come from the generated constants, not from the HTML
const vals = { femur: LINKS.femur, tibia: LINKS.tibia, hipDrop: LINKS.hipDrop, R1: C.model.R1_cm };
document.querySelectorAll("[data-c]").forEach((el) => { el.textContent = vals[el.dataset.c]; });

initS1();
initS2();
import("./hero.js").then((h) => h.initHero()).catch((e) => console.error("hero", e));

// 3D sections load only when scrolled near, one WebGL context at a time per section
const lazy = { s3: "./s3.js", s4: "./s4.js", s5: "./s5.js" };
const io = new IntersectionObserver((entries) => {
  for (const e of entries) {
    if (!e.isIntersecting || !lazy[e.target.id]) continue;
    const id = e.target.id; const path = lazy[id]; delete lazy[id];
    import(path).then((m) => m.init()).catch((err) => {
      console.error(id, err);
      const msg = document.querySelector(`#${id} .stage .msg`);
      if (msg) msg.textContent = "The 3D view could not start: " + err.message;
    });
  }
}, { rootMargin: "600px 0px" });
["s3", "s4", "s5"].forEach((id) => io.observe(document.getElementById(id)));

// sticky nav highlight
const links = [...document.querySelectorAll("nav.sticky a")];
const nav = new IntersectionObserver((entries) => {
  for (const e of entries) if (e.isIntersecting) links.forEach((a) => a.classList.toggle("on", a.getAttribute("href") === "#" + e.target.id));
}, { rootMargin: "-45% 0px -50% 0px" });
document.querySelectorAll("main section").forEach((s) => nav.observe(s));

// Slider fill: keep the orange part of every range track equal to its value, whatever changed it.
const paintRange = (el) => { const lo = +el.min || 0, hi = +el.max || 100; el.style.setProperty("--p", `${hi > lo ? ((+el.value - lo) / (hi - lo)) * 100 : 0}%`); };
document.addEventListener("input", (e) => { if (e.target.matches?.("input[type=range]")) paintRange(e.target); });
const paintAll = () => document.querySelectorAll("input[type=range]").forEach(paintRange);
paintAll(); addEventListener("load", paintAll);
// sliders moved by code (the linked forward/inverse demo) do not fire "input": catch their value changes too
const desc = Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value");
Object.defineProperty(HTMLInputElement.prototype, "value", { ...desc, set(v) { desc.set.call(this, v); if (this.type === "range") { paintRange(this); this.dispatchEvent(new Event("vc")); } } });

// ---- motion: ambient background, scroll reveals, hero parallax (all off for reduced motion) ----
{
  const bg = document.createElement("div"); bg.className = "bg"; bg.setAttribute("aria-hidden", "true");
  bg.innerHTML = "<i></i><i></i><i></i>"; document.body.prepend(bg);
  if (!matchMedia("(prefers-reduced-motion: reduce)").matches) {
    const targets = [...document.querySelectorAll("header.top .wrap > *, main section > :not(.stage):not(.split), main section .split > :not(.stage)")];
    const ro = new IntersectionObserver((es) => es.forEach((e) => { if (e.isIntersecting) { e.target.classList.add("in"); ro.unobserve(e.target); } }), { rootMargin: "0px 0px -8% 0px", threshold: 0.05 });
    targets.forEach((el, i) => { el.classList.add("rv"); el.style.setProperty("--d", `${Math.min(i % 6, 5) * 0.07}s`); ro.observe(el); });
    // fast jumps (anchor links, scrollbar drags): reveal everything already above the fold edge
    let pend = 0;
    addEventListener("scroll", () => { cancelAnimationFrame(pend); pend = requestAnimationFrame(() => document.querySelectorAll(".rv:not(.in)").forEach((el) => { if (el.getBoundingClientRect().top < innerHeight * 0.95) el.classList.add("in"); })); }, { passive: true });
    // hero glow follows the pointer: one rAF-throttled transform on the hero only (no page-wide style recalcs)
    const hero = document.querySelector("header.top"); let px = 0, py = 0, pq = 0;
    addEventListener("pointermove", (e) => {
      px = (e.clientX / innerWidth - 0.5) * -30; py = (e.clientY / innerHeight - 0.5) * -20;
      if (!pq) pq = requestAnimationFrame(() => { pq = 0; hero.style.setProperty("--mx", px.toFixed(1) + "px"); hero.style.setProperty("--my", py.toFixed(1) + "px"); });
    }, { passive: true });
  }
}
