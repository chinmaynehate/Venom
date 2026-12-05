import { C } from "./constants.js";
import { LINKS } from "./ik.js";
import { initChrome } from "./ui.js";
import { initS1 } from "./s1.js";
import { initS2 } from "./s2.js";

// numbers shown in the prose come from the generated constants, not from the HTML
const vals = { femur: LINKS.femur, tibia: LINKS.tibia, hipDrop: LINKS.hipDrop, R1: C.model.R1_cm };
document.querySelectorAll("[data-c]").forEach((el) => { el.textContent = vals[el.dataset.c]; });

initS1();
initS2();
import("./mascot.js?v=144").then((m) => m.initMascot("ik")).catch((e) => console.error("mascot", e));

// 3D sections load only when scrolled near, one WebGL context at a time per section
const lazy = { s3: "./s3.js", s5: "./s5.js" };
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
["s3"].forEach((id) => { const el = document.getElementById(id); if (el) io.observe(el); });

// Slider fill: keep the orange part of every range track equal to its value, whatever changed it.
const paintRange = (el) => { const lo = +el.min || 0, hi = +el.max || 100; el.style.setProperty("--p", `${hi > lo ? ((+el.value - lo) / (hi - lo)) * 100 : 0}%`); };
document.addEventListener("input", (e) => { if (e.target.matches?.("input[type=range]")) paintRange(e.target); });
const paintAll = () => document.querySelectorAll("input[type=range]").forEach(paintRange);
paintAll(); addEventListener("load", paintAll);
// sliders moved by code (the linked forward/inverse demo) do not fire "input": catch their value changes too
const desc = Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value");
Object.defineProperty(HTMLInputElement.prototype, "value", { ...desc, set(v) { desc.set.call(this, v); if (this.type === "range") { paintRange(this); this.dispatchEvent(new Event("vc")); } } });

initChrome("header.top .wrap > *, main section > :not(.stage):not(.split), main section .split > :not(.stage)");
