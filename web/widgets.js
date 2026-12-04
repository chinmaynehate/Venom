// widgets.js -- small visual readouts: ring gauges for the three joints, a tick meter for all twelve.
import { jointAngleRange } from "./ik.js";
import { fmt } from "./ui.js";

/** Displayed [lo, hi] (deg) of joint j of leg i: yaw and femur as geometric angles, knee as the bend (th3 - 90). */
export function jointLimits(leg, j) {
  const [lo, hi] = jointAngleRange(leg, j), o = j === 2 ? -90 : 0;
  return [lo + o, hi + o];
}

const NAMES = ["Hip yaw", "Femur", "Knee bend"];

/** Three ring gauges. Each shows where the joint sits inside its range; at either end it flags "limit". */
/** onInput(j, value): when given, the rings are tunable: drag around the arc, or use the arrow keys, Page Up/Down, Home/End. */
export function jointRings(el, leg, onInput = null) {
  el.classList.add("rings");
  el.innerHTML = "";
  const rings = NAMES.map((name, j) => {
    const [lo, hi] = jointLimits(leg, j);
    const d = document.createElement("div"); d.className = "ring";
    d.innerHTML = `<svg viewBox="0 0 100 100" aria-hidden="true">
      <circle class="trk" cx="50" cy="50" r="40" pathLength="100" stroke-dasharray="75 100" transform="rotate(135 50 50)"/>
      <circle class="val" cx="50" cy="50" r="40" pathLength="100" stroke-dasharray="0 100" transform="rotate(135 50 50)"/>
      <circle class="knob" r="4.5" cx="50" cy="50"/></svg>
      <div class="num"><b>0°</b><span>${name}</span></div><i class="lim">at limit</i>`;
    el.appendChild(d);
    const set = (v) => { const [a, b] = [lo, hi]; v = Math.min(b, Math.max(a, Math.round(v * 2) / 2)); onInput(j, v); };
    if (onInput) {
      d.classList.add("tunable"); d.tabIndex = 0; d.setAttribute("role", "slider"); d.setAttribute("aria-label", name + " angle");
      d.setAttribute("aria-valuemin", Math.round(lo)); d.setAttribute("aria-valuemax", Math.round(hi)); d.title = "Drag around the ring to turn the " + name.toLowerCase();
      const from = (e) => {                                                // pointer position -> angle along the 270 degree arc
        const r = d.querySelector("svg").getBoundingClientRect(), a = Math.atan2(e.clientY - (r.top + r.height / 2), e.clientX - (r.left + r.width / 2)) * 180 / Math.PI;
        let f = (((a - 135) % 360) + 360) % 360 / 270;
        if (f > 1) f = (f - 1) * 270 < 45 ? 1 : 0;                         // the gap at the bottom snaps to the nearer end
        set(lo + f * (hi - lo));
      };
      let down = false;
      d.addEventListener("pointerdown", (e) => { down = true; d.setPointerCapture(e.pointerId); d.focus({ preventScroll: true }); from(e); e.preventDefault(); });
      d.addEventListener("pointermove", (e) => { if (down) from(e); });
      d.addEventListener("pointerup", () => (down = false)); d.addEventListener("pointercancel", () => (down = false));
      d.addEventListener("keydown", (e) => {
        const step = { ArrowRight: 1, ArrowUp: 1, ArrowLeft: -1, ArrowDown: -1, PageUp: 10, PageDown: -10 }[e.key];
        if (e.key === "Home") { e.preventDefault(); set(lo); } else if (e.key === "End") { e.preventDefault(); set(hi); }
        else if (step) { e.preventDefault(); set(cur + step * (e.shiftKey ? 5 : 1)); }
      });
    }
    const val = d.querySelector(".val"), knob = d.querySelector(".knob"), b = d.querySelector("b");
    let shown = NaN, cur = 0;
    return (v) => {
      if (v === shown) return; shown = v; cur = v; d.setAttribute("aria-valuenow", Math.round(v)); d.setAttribute("aria-valuetext", fmt(v, 0) + " degrees");
      const f = Math.max(0, Math.min(1, (v - lo) / (hi - lo)));
      val.setAttribute("stroke-dasharray", `${(f * 75).toFixed(2)} 100`);
      const a = (135 + f * 270) * Math.PI / 180;
      knob.setAttribute("cx", (50 + 40 * Math.cos(a)).toFixed(2)); knob.setAttribute("cy", (50 + 40 * Math.sin(a)).toFixed(2));
      b.textContent = fmt(v, 0) + "°";
      d.classList.toggle("hit", v <= lo + 0.1 || v >= hi - 0.1);
    };
  });
  return { set(vals) { vals.forEach((v, j) => rings[j](v)); } };
}

/** A row of vertical ticks, three per leg, tall = close to the joint limit; the dashed line is the limit. */
export function tickMeter(el, legs = ["A", "B", "C", "D"]) {
  el.classList.add("tickmeter");
  el.innerHTML = `<div class="tk-head"><b>Joint range used</b><span>12 joints</span></div><div class="tk-plot"><div class="tk-line"><span>Max limit</span></div><div class="tk-groups"></div></div>`;
  const wrap = el.querySelector(".tk-groups"), ticks = [];
  legs.forEach((n) => {
    const g = document.createElement("div"); g.className = "tk-leg";
    const bars = document.createElement("div"); bars.className = "tk-bars";
    for (let j = 0; j < 3; j++) {
      const c = document.createElement("div"); c.className = "tk-joint"; c.title = `${n}: ${NAMES[j]}`;
      const t = []; for (let k = 0; k < 4; k++) { const s = document.createElement("i"); c.appendChild(s); t.push(s); }
      bars.appendChild(c); ticks.push(t);
    }
    g.appendChild(bars); const l = document.createElement("span"); l.textContent = "Leg " + n; g.appendChild(l); wrap.appendChild(g);
  });
  const last = new Array(12).fill(-1);
  return {
    /** use[i*3+j] = 0..1, how much of the joint's range is used (distance from mid-range). */
    set(use) {
      use.forEach((u, k) => {
        const q = Math.round(Math.min(1, u) * 50) / 50; if (q === last[k]) return; last[k] = q;
        const h = 16 + 84 * q, cls = q >= 0.99 ? "hit" : q > 0.72 ? "hot" : "";
        ticks[k].forEach((s) => { s.style.height = h + "%"; s.className = cls; });
      });
    },
  };
}
