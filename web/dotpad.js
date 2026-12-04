// dotpad.js -- a dot-matrix pad on the leg's vertical plane (x out across, z up); the wheel swings the plane (y). The sliders stay the accessible twin.
import { legCommands } from "./ik.js";

/** el: container; hs (x, across), vs (z, up), ws (y, wheel): the range inputs. leg(): leg index used for the reachability glow. */
export function dotPad(el, { hs, vs, ws, leg }) {
  const cv = document.createElement("canvas"); cv.className = "padcv"; cv.tabIndex = 0; cv.setAttribute("role", "application");
  cv.setAttribute("aria-label", "Foot target pad on the leg plane: horizontal is x, vertical is z. Arrow keys move the target. Mouse wheel changes y. Same values as the sliders.");
  el.appendChild(cv);
  el.insertAdjacentHTML("beforeend", `<span class="pl t">Z</span><span class="pl r">X</span><span class="pl l">−X</span><span class="pz"></span><span class="pleg"><i class="on"></i>reachable<i class="off"></i>out of reach</span>`);
  const N = 17, num = (i) => +i.value, rng = (i) => [+i.min, +i.max];
  let cache = { key: "", ok: new Uint8Array(N * N) };
  const reach = () => {
    const [x0, x1] = rng(hs), [z0, z1] = rng(vs), y = num(ws), L = leg(), key = [L, y, x0, x1, z0, z1].join();
    if (key === cache.key) return cache.ok;
    const ok = new Uint8Array(N * N);
    for (let r = 0; r < N; r++) for (let c = 0; c < N; c++) ok[r * N + c] = legCommands(L, x0 + (c + 0.5) / N * (x1 - x0), y, z1 - (r + 0.5) / N * (z1 - z0)).ok ? 1 : 0;
    cache = { key, ok }; return ok;
  };
  // eased on-screen positions (0..1 across, 0..1 down), so the white dot glides
  let tx = 0.5, ty = 0.5, px = -1, py = -1, hover = 0, raf = 0, W = 1, H = 1, dpr = 1;
  const target = () => { const [x0, x1] = rng(hs), [z0, z1] = rng(vs); return [(num(hs) - x0) / (x1 - x0), 1 - (num(vs) - z0) / (z1 - z0)]; };
  let goal = target(), cur = goal.slice(), ph = [0.5, 0.5];

  function size() {
    dpr = Math.min(devicePixelRatio || 1, 2); const r = cv.getBoundingClientRect();
    W = Math.max(1, r.width); H = Math.max(1, r.height); cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); wake();
  }
  function draw() {
    const g = cv.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
    const ok = reach(), pad = Math.min(W, H) * 0.09, w = W - 2 * pad, h = H - 2 * pad, cell = Math.min(w, h) / N;
    for (let r = 0; r < N; r++) for (let c = 0; c < N; c++) {
      const u = (c + 0.5) / N, v = (r + 0.5) / N;
      const dt = Math.hypot(u - cur[0], v - cur[1]) * N, dh = hover ? Math.hypot(u - ph[0], v - ph[1]) * N : 99;
      const k = Math.exp(-dt * dt / 5) + 0.4 * hover * Math.exp(-dh * dh / 3.5);          // glow around the target and the pointer
      const on = ok[r * N + c], kk = Math.min(1, k);
      const x = pad + u * w, y = pad + v * h;
      if (on) { g.globalAlpha = 0.3 + 0.7 * kk; g.fillStyle = "#fff"; g.beginPath(); g.arc(x, y, cell * (0.07 + 0.3 * kk), 0, 6.2832); g.fill(); }
      else { g.globalAlpha = 0.28; g.fillStyle = "#5a1800"; g.beginPath(); g.arc(x, y, cell * 0.05, 0, 6.2832); g.fill(); }
    }
    g.globalAlpha = 1;
    const X = pad + cur[0] * w, Y = pad + cur[1] * h;
    g.fillStyle = "rgba(255,255,255,.16)"; g.beginPath(); g.arc(X, Y, cell * 1.0, 0, 6.2832); g.fill();
    g.fillStyle = "#fff"; g.shadowColor = "rgba(0,0,0,.35)"; g.shadowBlur = 10; g.beginPath(); g.arc(X, Y, cell * 0.5, 0, 6.2832); g.fill(); g.shadowBlur = 0;
  }
  function frame() {
    raf = 0; const k = 0.28;
    goal = target();
    cur[0] += (goal[0] - cur[0]) * k; cur[1] += (goal[1] - cur[1]) * k;
    if (hover) { ph[0] += (px - ph[0]) * 0.4; ph[1] += (py - ph[1]) * 0.4; }
    draw();
    if (Math.abs(goal[0] - cur[0]) > 0.0008 || Math.abs(goal[1] - cur[1]) > 0.0008 || (hover && (Math.abs(px - ph[0]) > 0.001 || Math.abs(py - ph[1]) > 0.001))) wake();
  }
  const wake = () => { if (!raf) raf = requestAnimationFrame(frame); };

  function setFrom(e) {
    const r = cv.getBoundingClientRect(), pad = Math.min(r.width, r.height) * 0.09, w = r.width - 2 * pad, h = r.height - 2 * pad;
    const u = Math.min(1, Math.max(0, (e.clientX - r.left - pad) / w)), v = Math.min(1, Math.max(0, (e.clientY - r.top - pad) / h));
    const [x0, x1] = rng(hs), [z0, z1] = rng(vs);
    put(hs, x0 + u * (x1 - x0)); put(vs, z1 - v * (z1 - z0));
  }
  function put(inp, val) { const s = +inp.step || 0.1; inp.value = (Math.round(val / s) * s).toFixed(2); inp.dispatchEvent(new Event("input", { bubbles: true })); }
  let down = false;
  cv.addEventListener("pointerdown", (e) => { down = true; cv.setPointerCapture(e.pointerId); cv.focus({ preventScroll: true }); setFrom(e); });
  cv.addEventListener("pointermove", (e) => {
    const r = cv.getBoundingClientRect(); px = (e.clientX - r.left) / r.width; py = (e.clientY - r.top) / r.height; if (!hover) { hover = 1; ph = [px, py]; } wake();
    if (down) setFrom(e);
  });
  cv.addEventListener("pointerup", () => (down = false)); cv.addEventListener("pointercancel", () => (down = false));
  cv.addEventListener("pointerleave", () => { hover = 0; wake(); });
  cv.style.touchAction = "none";
  // wheel over the pad swings the plane (changes y); at either end of the slider the page scrolls again, so it never traps you
  const pz = el.querySelector(".pz"), showZ = () => { pz.textContent = "y " + (+ws.value).toFixed(1) + " cm · scroll"; };
  cv.addEventListener("wheel", (e) => {
    const lo = +ws.min, hi = +ws.max, d = -e.deltaY * (e.deltaMode === 1 ? 16 : 1) * 0.012, v = num(ws);
    if ((d > 0 && v >= hi) || (d < 0 && v <= lo)) return;
    e.preventDefault(); put(ws, Math.min(hi, Math.max(lo, v + d)));
  }, { passive: false });
  ws.addEventListener("input", showZ); ws.addEventListener("vc", showZ); showZ();
  cv.addEventListener("keydown", (e) => {
    const s = (+hs.step || 0.1) * (e.shiftKey ? 2 : 10), d = { ArrowRight: [s, 0], ArrowLeft: [-s, 0], ArrowUp: [0, s], ArrowDown: [0, -s] }[e.key];
    if (!d) return; e.preventDefault(); put(hs, num(hs) + d[0]); put(vs, num(vs) + d[1]);
  });
  for (const i of [hs, vs, ws]) { i.addEventListener("input", wake); i.addEventListener("vc", wake); }
  new ResizeObserver(size).observe(cv); size();
  return { redraw: wake };
}
