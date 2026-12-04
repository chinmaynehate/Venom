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
    // fixed hardware: yaw axis (dashed vertical), hip, femur axis
    pv.line([0, 10], [0, -32], { color: css("--axis"), width: 1.5, dash: [6, 5] });
    pv.dot([0, 0], { color: css("--muted"), r: 4, shape: "square" });
    pv.line([0, 0], F, { color: css("--muted"), width: 3 });
    pv.dot(F, { color: css("--fg"), r: 5 });

    const a = css("--a"), b = css("--b"), bad = css("--bad"), amber = css("--amber");
    const tgt = [st.x, st.z];
    // the two circles: the knee is on the femur circle (around the femur axis) and on the tibia circle (around the foot)
    pv.circle(F, LINKS.femur, { color: a, width: 1.5, dash: [3, 5] });
    pv.circle(tgt, LINKS.tibia, { color: amber, width: 1.5, dash: [8, 5] });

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
        pv.text(knee, s.name, { color: s.color, size: 12, bold: sel, dx: i ? -10 : 12, dy: i ? 18 : -10, align: i ? "right" : "left" });
      }
    } else {
      const be = bestEffortPose(st.x - F[0], st.z - F[1]);
      const knee = add(F, be.knee), foot = add(F, be.foot);
      pv.line(F, knee, { color: bad, width: 4, dash: [2, 6] });
      pv.line(knee, foot, { color: bad, width: 4, dash: [2, 6] });
      pv.dot(knee, { color: bad, r: 5, fill: false });
      pv.text(foot, `no solution: the leg ${be.mode === "stretched" ? "stretches toward" : "folds toward"} the target`, { color: bad, size: 12, dx: 12, dy: -12 });
    }
    pv.target(tgt, { color: t.ok ? css("--card") : bad });

    readout(t);
    view?.update(st.x, st.z, { sol: st.sol, leg: 3 });
  }

  function readout(t) {
    const note = $("#s1-rnote");
    if (t.ok) { note.textContent = "The real CAD leg, side-on, follows the same target."; note.className = "note"; return; }
    const r = planarReach(st.x, 0, st.z);
    note.textContent = `No solution: the foot is ${fmt(r.R)} cm from the femur pivot; reachable range is ${fmt(r.inner, 1)} to ${fmt(r.outer, 1)} cm.`; note.className = "note bad";
  }

  onRedraw(cv, draw)();
}
