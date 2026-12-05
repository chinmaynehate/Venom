// Section 1 (id s3): one leg in 3D -- hip yaw picks the plane, then the planar solve.
import * as THREE from "three";
import { C } from "./constants.js";
import { LINKS, ikTrace, legToTrunk, planarFK, legFK, legCommands, explain, physicalAngles, D2R } from "./ik.js";
import { loadModel, buildRobot, makeStage, label, lineObj, setLine, dot, hex } from "./rig.js";
import { $, css, fmt, bindRange, setText } from "./ui.js";
import { jointRings } from "./widgets.js";
import { dotPad } from "./dotpad.js";

const NAME = "D", LEG = 3;          // front-right: a right leg uses the leg frame as it is (left legs are mirrored)

export async function init() {
  const el = $("#s3-stage");
  const T = await loadModel();
  const hipP = C.model.legMount[NAME];
  const stage = makeStage(el, { camPos: [hipP.hx_cm + 46, hipP.hy_cm + 46, 22], target: [hipP.hx_cm + 6, hipP.hy_cm - 6, -9], radius: 24 });
  stage.grid.position.set(hipP.hx_cm, hipP.hy_cm, C.creep.DEFAULT_Z + C.model.hipRise_cm - C.model.footRadius_cm);
  const robot = buildRobot(T, [NAME], { trunkOpacity: 0.3 });
  stage.scene.add(robot.root);
  stage.tickers.push(robot.step);

  const L2T = (x, y, z) => legToTrunk(NAME, x, y, z);
  const colA = hex("--a"), colB = hex("--b");
  const tgt = dot(0xffffff, 0.8);
  stage.scene.add(tgt);
  const skel = lineObj(3, 0xfff0e4); stage.scene.add(skel);
  const proj = lineObj(3, 0x888888, { opacity: 0.8 }); stage.scene.add(proj);   // hip axis -> projection -> target
  const arcL = lineObj(25, 0x2563eb); stage.scene.add(arcL);
  // the plane the yaw selects
  const sheetGeo = new THREE.BufferGeometry();
  sheetGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(12), 3)); sheetGeo.setIndex([0, 1, 2, 0, 2, 3]);
  const sheet = new THREE.Mesh(sheetGeo, new THREE.MeshBasicMaterial({ color: 0x3b82f6, transparent: true, opacity: 0.16, side: THREE.DoubleSide, depthWrite: false }));
  const edge = lineObj(5, 0x3b82f6, { opacity: 0.8 }); stage.scene.add(sheet, edge);
  // leg frame axes at the hip
  const o = L2T(0, 0, 0);
  for (const [d, c, t] of [[[1, 0, 0], 0xe5484d, "x"], [[0, 1, 0], 0x30a46c, "y"], [[0, 0, 1], 0x3b82f6, "z"]]) {
    const p = L2T(d[0] * 9, d[1] * 9, d[2] * 9), q = new THREE.Vector3(p[0] - o[0], p[1] - o[1], p[2] - o[2]);
    stage.scene.add(new THREE.ArrowHelper(q.clone().normalize(), new THREE.Vector3(...o), q.length(), c, 1.8, 1));
    const lb = label(t, "#" + new THREE.Color(c).getHexString(), 3.2); lb.position.set(p[0] + (q.x > 0 ? 0 : 0) , p[1], p[2] + 1.6); stage.scene.add(lb);
  }

  const st = { x: 9, y: 3, z: -17 }, last = { yaw: 0, femur: 0, knee: 0 };
  const ctl = ["x", "y", "z"].map((k) => bindRange($(`#s3-${k}`), $(`#s3-${k}-o`), 1, (v) => { st[k] = v; mode = "inv"; update(); }));
  // forward mode: the three joint angles are the input and the foot position is the output
  let mode = "inv";
  const fwd = { yaw: 0, femur: 30, knee: -90 };       // knee = bend relative to the femur

  const KEYS = ["yaw", "femur", "knee"];
  const rings = jointRings($("#s3-rings"), LEG, (j, v) => { Object.assign(fwd, last); fwd[KEYS[j]] = v; mode = "fwd"; update(); });   // forward: turn a joint on its gauge
  dotPad($("#s3-pad"), { hs: $("#s3-x"), vs: $("#s3-z"), ws: $("#s3-y"), leg: () => LEG });

  function update() {
    let x, y, z, th, t = null, cmd = null, msg, cls, skelKnee = null;
    if (mode === "fwd") {
      [x, y, z] = legFK(fwd.yaw, fwd.femur, fwd.knee + 90); th = fwd.yaw * D2R;
      Object.assign(last, fwd); Object.assign(st, { x, y, z }); ctl.forEach((c, i) => c.set([x, y, z][i])); skelKnee = planarFK(fwd.femur, fwd.knee + 90).knee;
      cls = "ok";
      msg = `Forward: hip yaw ${fmt(fwd.yaw, 1)}°, femur ${fmt(fwd.femur, 1)}° and knee bend ${fmt(fwd.knee, 1)}° put the foot at x ${fmt(x, 1)}, y ${fmt(y, 1)}, z ${fmt(z, 1)} cm. One answer, always.`;
    } else {
      ({ x, y, z } = st); t = ikTrace(x, y, z); cmd = legCommands(LEG, x, y, z); th = Math.atan2(y, x);
    }
    const rho = Math.hypot(x, y);
    // plane sheet at yaw th, from the axis out to 26 cm, z -30..8
    const c = [[0, -30], [26, -30], [26, 8], [0, 8]].map(([r, zz]) => L2T(r * Math.cos(th), r * Math.sin(th), zz));
    const a = sheetGeo.attributes.position; c.forEach((p, i) => a.setXYZ(i, ...p)); a.needsUpdate = true; sheetGeo.computeBoundingSphere();
    setLine(edge, [...c, c[0]]);
    // yaw arc on the horizontal plane, and the drop lines
    const arc = []; for (let i = 0; i <= 24; i++) { const u = th * i / 24; arc.push(L2T(7 * Math.cos(u), 7 * Math.sin(u), 0)); } setLine(arcL, arc);
    setLine(proj, [L2T(0, 0, 0), L2T(x, y, 0), L2T(x, y, z)]);
    tgt.position.set(...L2T(x, y, z));
    if (mode === "inv") {
      if (cmd.ok) {
        const p = physicalAngles(LEG, cmd.ik);
        Object.assign(last, { yaw: p.yaw, femur: p.femur, knee: p.knee }); Object.assign(fwd, last);
        skelKnee = planarFK(t.th02, t.th03).knee;       // idealised skeleton (zero offset)
        const info = explain(x, y, z, LEG);
        cls = info.kind === "ok" ? "ok" : "warn";
        msg = `Inverse: to put the foot there, hip yaw ${fmt(cmd.ik.th1, 1)}° turns the leg into the plane; there the foot is ${fmt(rho, 1)} cm out. Femur ${fmt(cmd.ik.th2, 1)}°, knee bend ${fmt(cmd.ik.th3 - 90, 1)}°.` + (info.kind === "limit" ? " " + info.text + "." : "");
      } else { cls = "bad"; msg = explain(x, y, z, LEG).text + ". The leg stays where it was."; }
    }
    if (skelKnee) {
      const ro = LINKS.offset, kr = ro + skelKnee[0], cs = Math.cos(th), sn = Math.sin(th);
      setLine(skel, [L2T(0, 0, 0), L2T(ro * cs, ro * sn, 0), L2T(ro * cs, ro * sn, -LINKS.hipDrop), L2T(kr * cs, kr * sn, skelKnee[1] - LINKS.hipDrop), L2T(x, y, z)]);
      skel.visible = true;
    } else skel.visible = false;
    robot.setAngles(NAME, last.yaw, last.femur, last.knee);
    rings.set([last.yaw, last.femur, last.knee]);
    const s = $("#s3-status"); s.className = "status " + cls; setText(s, msg);
    stage.invalidate();
  }
  update();
  window.__s3 = { robot, st, update };   // for tests
}
