// plane.js -- a 2D "leg plane" view: horizontal axis = distance out from the hip-yaw axis (cm),
// vertical = height z (cm, up).  Handles equal-aspect scaling, pointer / touch / keyboard dragging of a target.
import { fit, css } from "./ui.js";

export class PlaneView {
  /**  view = {u0,u1,v0,v1} in cm; handle() -> [u,v] current target;  move(u,v) called when the user drags it */
  constructor(canvas, view, { handle, move, keyStep = 0.1 }) {
    Object.assign(this, { c: canvas, view, handle, move, keyStep });
    this.drag = false;
    canvas.addEventListener("pointerdown", (e) => this.down(e));
    canvas.addEventListener("pointermove", (e) => this.moveEv(e));
    canvas.addEventListener("pointerup", (e) => this.up(e));
    canvas.addEventListener("pointercancel", (e) => this.up(e));
    // touch: only claim the gesture (stop page scroll) when it starts on the handle
    canvas.addEventListener("touchstart", (e) => { if (this.near(e.touches[0])) e.preventDefault(); }, { passive: false });
    canvas.addEventListener("keydown", (e) => this.key(e));
  }
  layout() {
    const { w, h, ctx } = fit(this.c), v = this.view;
    const s = Math.min(w / (v.u1 - v.u0), h / (v.v1 - v.v0));
    this.s = s; this.w = w; this.h = h; this.ctx = ctx;
    this.ox = (w - s * (v.u1 - v.u0)) / 2 - s * v.u0;
    this.oy = (h - s * (v.v1 - v.v0)) / 2 + s * v.v1;
    ctx.clearRect(0, 0, w, h);
    return ctx;
  }
  X(u) { return this.ox + this.s * u; }
  Y(v) { return this.oy - this.s * v; }
  U(px) { return (px - this.ox) / this.s; }
  V(py) { return (this.oy - py) / this.s; }
  pos(e) { const r = this.c.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; }
  near(e) {
    const [px, py] = this.pos(e), [u, v] = this.handle();
    return Math.hypot(px - this.X(u), py - this.Y(v)) < 34;
  }
  down(e) {
    const touch = e.pointerType === "touch";
    if (touch && !this.near(e)) return;               // let the page scroll
    this.drag = true; this.c.setPointerCapture(e.pointerId); this.c.focus({ preventScroll: true });
    this.moveEv(e);
  }
  moveEv(e) {
    if (!this.drag) return;
    const [px, py] = this.pos(e);
    this.move(this.U(px), this.V(py));
  }
  up(e) { this.drag = false; try { this.c.releasePointerCapture(e.pointerId); } catch {} }
  key(e) {
    const d = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key];
    if (!d) return;
    e.preventDefault();
    const k = this.keyStep * (e.shiftKey ? 10 : 1), [u, v] = this.handle();
    this.move(u + d[0] * k, v + d[1] * k);
  }

  // ---- drawing helpers (call after layout) ----
  grid(step = 5) {
    const { ctx, view: v } = this;
    ctx.save(); ctx.lineWidth = 1; ctx.font = "11px system-ui, sans-serif"; ctx.fillStyle = css("--muted");
    for (let u = Math.ceil(v.u0 / step) * step; u <= v.u1; u += step) {
      ctx.strokeStyle = u === 0 ? css("--axis") : css("--grid");
      ctx.beginPath(); ctx.moveTo(this.X(u), this.Y(v.v0)); ctx.lineTo(this.X(u), this.Y(v.v1)); ctx.stroke();
      if (u % 10 === 0) ctx.fillText(u, this.X(u) + 3, this.Y(v.v0) - 4);
    }
    for (let z = Math.ceil(v.v0 / step) * step; z <= v.v1; z += step) {
      ctx.strokeStyle = z === 0 ? css("--axis") : css("--grid");
      ctx.beginPath(); ctx.moveTo(this.X(v.u0), this.Y(z)); ctx.lineTo(this.X(v.u1), this.Y(z)); ctx.stroke();
      if (z % 10 === 0) ctx.fillText(z, this.X(v.u0) + 3, this.Y(z) - 3);
    }
    ctx.restore();
  }
  line(a, b, { color, width = 2, dash = [] } = {}) {
    const { ctx } = this; ctx.save();
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash); ctx.lineCap = "round";
    ctx.beginPath(); ctx.moveTo(this.X(a[0]), this.Y(a[1])); ctx.lineTo(this.X(b[0]), this.Y(b[1])); ctx.stroke(); ctx.restore();
  }
  dot(p, { color, r = 5, shape = "circle", fill = true, width = 2 } = {}) {
    const { ctx } = this; ctx.save();
    ctx.fillStyle = fill ? color : css("--card"); ctx.strokeStyle = color; ctx.lineWidth = width;
    const x = this.X(p[0]), y = this.Y(p[1]);
    ctx.beginPath();
    if (shape === "square") ctx.rect(x - r, y - r, 2 * r, 2 * r); else ctx.arc(x, y, r, 0, 2 * Math.PI);
    ctx.fill(); ctx.stroke(); ctx.restore();
  }
  circle(c, rad, { color, width = 1.5, dash = [] } = {}) {
    const { ctx } = this; ctx.save();
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash);
    ctx.beginPath(); ctx.arc(this.X(c[0]), this.Y(c[1]), rad * this.s, 0, 2 * Math.PI); ctx.stroke(); ctx.restore();
  }
  text(p, s, { color = css("--fg"), size = 12, dx = 6, dy = -6, bold = false, align = "left" } = {}) {
    const { ctx } = this; ctx.save();
    ctx.fillStyle = color; ctx.font = `${bold ? "600 " : ""}${size}px system-ui, sans-serif`; ctx.textAlign = align;
    ctx.fillText(s, this.X(p[0]) + dx, this.Y(p[1]) + dy); ctx.restore();
  }
  /** arc at centre c from angle a0 to a1 (rad, math convention: counter-clockwise from +u), radius in px */
  arc(c, a0, a1, rpx, { color, width = 1.5 } = {}) {
    const { ctx } = this; ctx.save();
    ctx.strokeStyle = color; ctx.lineWidth = width;
    ctx.beginPath(); ctx.arc(this.X(c[0]), this.Y(c[1]), rpx, -a0, -a1, a1 > a0); ctx.stroke(); ctx.restore();
  }
  target(p, { color, ring = css("--fg") } = {}) {
    const { ctx } = this; const x = this.X(p[0]), y = this.Y(p[1]);
    ctx.save(); ctx.lineWidth = 2; ctx.strokeStyle = ring; ctx.fillStyle = color;
    ctx.beginPath(); ctx.arc(x, y, 9, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x - 15, y); ctx.lineTo(x + 15, y); ctx.moveTo(x, y - 15); ctx.lineTo(x, y + 15); ctx.stroke(); ctx.restore();
  }
}
