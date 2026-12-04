// Section 1: the leg plane.
import { C } from "./constants.js";
import { LINKS, ikTrace, planarFK, planarReach, solutionPose, bestEffortPose, JOINTS, D2R, R2D } from "./ik.js";
import { PlaneView } from "./plane.js";
import { $, css, fmt, bindRange, onRedraw, lazyLegView } from "./ui.js";

const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const F = [LINKS.offset, -LINKS.hipDrop];                  // femur axis in the leg plane (u = rho, v = z)
const add = (p, q) => [p[0] + q[0], p[1] + q[1]];

export function initS1() {
  const cv = $("#s1-canvas");
  const st = { x: 9, z: -17, leg: 0, sol: 0 };
  const xs = bindRange($("#s1-x"), $("#s1-x-o"), 1, (v) => { st.x = v; draw(); });
  const zs = bindRange($("#s1-z"), $("#s1-z-o"), 1, (v) => { st.z = v; draw(); });
  document.querySelectorAll("input[name=s1sol]").forEach((r) => r.addEventListener("change", () => { st.sol = +r.value; draw(); }));

  let view = null; lazyLegView($("#s1-stage"), (v) => { view = v; draw(); });
  const pv = new PlaneView(cv, { u0: -7, u1: 29, v0: -32, v1: 10 }, {
    handle: () => [st.x, st.z],
    move: (u, v) => { st.x = clamp(u, 0, 26); st.z = clamp(v, -32, 8); xs.set(st.x); zs.set(st.z); draw(); },
  });

  function draw() {
    const t = ikTrace(st.x, 0, st.z);
    const ctx = pv.layout();
    pv.grid(5);
    // fixed hardware: yaw axis (dashed vertical), hip, femur axis
    pv.line([0, 10], [0, -32], { color: css("--axis"), width: 1.5, dash: [6, 5] });
    pv.dot([0, 0], { color: css("--muted"), r: 4, shape: "square" });
    pv.text([0, 9], "hip yaw axis", { color: css("--muted"), size: 11, dx: 6, dy: 4 });
    pv.line([0, 0], F, { color: css("--muted"), width: 3 });
    pv.dot(F, { color: css("--fg"), r: 5 });
    pv.text(F, "femur axis", { color: css("--muted"), size: 11, dx: -9, dy: 4, align: "right" });
    pv.text([0, 0], `l1 = ${LINKS.hipDrop} cm`, { color: css("--muted"), size: 11, dx: -9, dy: pv.s * LINKS.hipDrop / 2 - 8, align: "right" });

    const a = css("--a"), b = css("--b"), bad = css("--bad");
    const tgt = [st.x, st.z];

    if (t.ok) {
      const poses = [solutionPose(t, 0), solutionPose(t, 1)];
      const style = [
        { color: a, dash: [], shape: "circle", fill: true, name: "knee up" },
        { color: b, dash: [8, 6], shape: "square", fill: false, name: "knee down" },
      ];
      // the non-selected one first (underneath), the selected one thicker
      for (const i of [1 - st.sol, st.sol]) {
        const p = poses[i], s = style[i], sel = i === st.sol;
        const knee = add(F, p.knee), foot = add(F, p.foot);
        const w = sel ? 5 : 2.5;
        pv.line(F, knee, { color: s.color, width: w, dash: s.dash });
        pv.line(knee, foot, { color: s.color, width: w, dash: s.dash });
        pv.dot(knee, { color: s.color, r: sel ? 6 : 5, shape: s.shape, fill: s.fill });
        pv.text(knee, `${s.name}${sel ? "  ← used" : ""}`, { color: s.color, size: 12, bold: sel, dx: i ? -10 : 12, dy: i ? 18 : -10, align: i ? "right" : "left" });
      }
      // angle arcs for the selected solution
      const th0 = (st.sol ? t.th12 : t.th02) * D2R, thk = ((st.sol ? t.th13 : t.th03) - 90) * D2R;
      const col = style[st.sol].color, kn = add(F, poses[st.sol].knee);
      pv.line(F, [F[0] + 9, F[1]], { color: css("--axis"), width: 1, dash: [3, 3] });
      pv.arc(F, 0, th0, 38, { color: col });
      pv.text(F, `femur ${fmt(th0 * R2D, 1)}°`, { color: col, size: 12, dx: 48 * Math.cos(th0 / 2) + 4, dy: -48 * Math.sin(th0 / 2) + 4 });
      pv.line(kn, [kn[0] + 7 * Math.cos(th0), kn[1] + 7 * Math.sin(th0)], { color: css("--axis"), width: 1, dash: [3, 3] });
      pv.arc(kn, th0, th0 + thk, 26, { color: col });
    } else {
      const be = bestEffortPose(st.x - F[0], st.z - F[1]);
      const knee = add(F, be.knee), foot = add(F, be.foot);
      pv.line(F, knee, { color: bad, width: 4, dash: [2, 6] });
      pv.line(knee, foot, { color: bad, width: 4, dash: [2, 6] });
      pv.dot(knee, { color: bad, r: 5, fill: false });
      pv.text(foot, `no solution: the leg ${be.mode === "stretched" ? "stretches toward" : "folds toward"} the target`, { color: bad, size: 12, dx: 12, dy: -12 });
    }
    pv.target(tgt, { color: t.ok ? css("--card") : bad });
    pv.text(tgt, `(${fmt(st.x, 1)}, ${fmt(st.z, 1)})`, { size: 12, dx: 14, dy: 20, color: css("--fg") });

    readout(t);
    view?.update(st.x, st.z, { sol: st.sol, leg: 3 });
  }

  function readout(t) {
    const tb = $("#s1-read");
    const r = planarReach(st.x, 0, st.z);
    if (!t.ok) {
      tb.innerHTML = `<tr><td class="l bad">No solution</td></tr><tr><td class="l">The foot is ${fmt(r.R)} cm from the femur pivot; reachable range is ${fmt(r.inner, 1)} to ${fmt(r.outer, 1)} cm.</td></tr>`;
      return;
    }
    const sel = st.sol;
    const ang = [t.th1, sel ? t.th12 : t.th02, sel ? t.th13 : t.th03];
    const names = ["hip yaw", "femur", "knee bend"];
    const shown = [ang[0], ang[1], ang[2] - 90];          // knee shown as the bend relative to the femur
    tb.innerHTML = `<tr><th class="l">joint</th><th>angle</th></tr>` +
      names.map((n, j) => `<tr><td class="l">${n}</td><td>${fmt(shown[j], 1)}°</td></tr>`).join("");
  }

  onRedraw(cv, draw)();
}
