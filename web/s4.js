// Section 5: the whole robot -- four legs, per-leg targets, body pose.
import * as THREE from "three";
import { C } from "./constants.js";
import { legToTrunk, trunkToLeg, legCommands, physicalAngles, explain, getInverse } from "./ik.js";
import { loadModel, buildRobot, makeStage, dot } from "./rig.js";
import { $, $$, fmt, bindRange, setText } from "./ui.js";
import { jointLimits, tickMeter } from "./widgets.js";
import { dotPad } from "./dotpad.js";

const NAMES = C.legNames, D2R = Math.PI / 180;

/** go2CreepStartPosition: A (X, Y_MIN), B (X, -Y_MIN), C (X, -Y_MEAN), D (X, Y_MEAN), all at DEFAULT_Z */
export function creepStart() {
  const c = C.creep;
  return [[c.DEFAULT_X, c.Y_MIN, c.DEFAULT_Z], [c.DEFAULT_X, -c.Y_MIN, c.DEFAULT_Z], [c.DEFAULT_X, -c.Y_MEAN, c.DEFAULT_Z], [c.DEFAULT_X, c.Y_MEAN, c.DEFAULT_Z]];
}

export async function init() {
  const el = $("#s4-stage");
  const T = await loadModel();
  const stage = makeStage(el, { camPos: [58, -62, 38], target: [0, 0, -9], radius: 34 });
  stage.grid.position.z = C.creep.DEFAULT_Z - C.model.footRadius_cm;
  const robot = buildRobot(T, NAMES);
  stage.scene.add(robot.root);
  stage.tickers.push(robot.step);

  const targets = creepStart().map((t) => t.slice());
  const body = { h: 0, pitch: 0, roll: 0 };
  const eff = creepStart().map((t, i) => physicalAngles(i, getInverse(...t)));      // last written angles per leg
  const markers = NAMES.map(() => { const d = dot(0xffffff, 0.7); stage.scene.add(d); return d; });
  let sel = 3, lastAll = [0, 0, 0];
  const axes = ["x", "y", "z"];
  const sliders = axes.map((k, i) => bindRange($(`#s4-${k}`), $(`#s4-${k}-o`), 1, (v) => {
    if (sel === "all") { const d = v - lastAll[i]; lastAll[i] = v; targets.forEach((t) => (t[i] += d)); } else targets[sel][i] = v;
    solve();
  }));
  const hS = bindRange($("#s4-h"), $("#s4-h-o"), 1, (v) => { body.h = v; solve(); });
  const pS = bindRange($("#s4-p"), $("#s4-p-o"), 1, (v) => { body.pitch = v; solve(); });
  const rS = bindRange($("#s4-r"), $("#s4-r-o"), 1, (v) => { body.roll = v; solve(); });
  const syncSliders = () => {
    const v = sel === "all" ? axes.map((_, i) => targets.reduce((s, t) => s + t[i], 0) / 4) : targets[sel];
    if (sel === "all") lastAll = v.slice();
    v.forEach((x, i) => sliders[i].set(x));
  };
  $$("input[name=s4leg]").forEach((r) => r.addEventListener("change", () => { sel = r.value === "all" ? "all" : +r.value; syncSliders(); }));
  $("#s4-reset").addEventListener("click", () => {
    creepStart().forEach((t, i) => (targets[i] = t.slice()));
    Object.assign(body, { h: 0, pitch: 0, roll: 0 }); hS.set(0); pS.set(0); rS.set(0); syncSliders(); solve();
  });

  const q = new THREE.Quaternion(), eul = new THREE.Euler(), inv = new THREE.Quaternion();

  function solve() {
    // body pose: roll about +x (left side up), then pitch about +y (nose down); feet stay planted at their nominal spots
    eul.set(body.roll * D2R, body.pitch * D2R, 0, "YXZ"); q.setFromEuler(eul); inv.copy(q).invert();
    const p = new THREE.Vector3(0, 0, body.h), foot = new THREE.Vector3();
    const rows = [], failed = [];
    let clamps = 0;
    NAMES.forEach((n, i) => {
      const w = legToTrunk(n, ...targets[i]);                               // nominal planted foot, trunk frame at rest
      foot.set(w[0], w[1], w[2]).sub(p).applyQuaternion(inv);               // the same point in the moved body's frame
      const l = trunkToLeg(n, foot.x, foot.y, foot.z);                      // ... and in the leg's frame
      const cmd = legCommands(i, ...l);
      markers[i].position.set(w[0], w[1], w[2]);
      if (cmd.ok) { const ph = physicalAngles(i, cmd.ik); eff[i] = ph; rows.push({ n, ph, ok: true, l }); clamps += ph.cmds.filter((c) => c.clamped).length; }
      else { rows.push({ n, ph: eff[i], ok: false, l }); failed.push(n); }
      robot.setAngles(n, eff[i].yaw, eff[i].femur, eff[i].knee);
    });
    robot.root.position.copy(p); robot.root.quaternion.copy(q);
    ticks.set(eff.flatMap((e, i) => [e.yaw, e.femur, e.knee].map((v, j) => { const [lo, hi] = jointLimits(i, j); return Math.abs(v - (lo + hi) / 2) / ((hi - lo) / 2); })));
    const s = $("#s4-status");
    s.className = "status " + (failed.length ? "bad" : clamps ? "warn" : "ok");
    setText(s, failed.length ? `No solution for leg ${failed.join(", ")}: it stays where it was. ` + explain(...rows.find((r) => !r.ok).l, NAMES.indexOf(failed[0])).text + "."
      : clamps ? `${clamps} joint${clamps > 1 ? "s hit" : " hits"} ${clamps > 1 ? "their" : "its"} limit; the model shows the limited pose.` : "All twelve joints are within their limits.");
    stage.invalidate();
  }
  const ticks = tickMeter($("#s4-ticks"));
  dotPad($("#s4-pad"), { hs: $("#s4-x"), vs: $("#s4-z"), ws: $("#s4-y"), leg: () => (sel === "all" ? 3 : sel) });
  syncSliders(); solve();
  window.__s4 = { robot, targets, body, solve, eff };
}
