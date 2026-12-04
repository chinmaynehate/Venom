// A small 3D view of one real CAD leg, side-on, driven by the same planar target as the 2D diagrams
// in sections 2 and 3. Loaded lazily (see ui.js lazyLegView).
import * as THREE from "three";
import { C } from "./constants.js";
import { ikTrace, legToTrunk, physicalAngles } from "./ik.js";
import { loadModel, buildRobot, makeStage, dot } from "./rig.js";

const NAME = "D";                       // right leg: uses the leg frame as it is

export async function createLegView(el) {
  const T = await loadModel();
  const L2T = (x, y, z) => legToTrunk(NAME, x, y, z);
  const o = L2T(0, 0, 0);
  const stage = makeStage(el, { camPos: L2T(9, -70, -12), target: L2T(9, 0, -12), radius: 17 });
  stage.grid.position.set(o[0], o[1], C.creep.DEFAULT_Z - C.model.footRadius_cm);
  const robot = buildRobot(T, [NAME], { trunkOpacity: 0.3 });
  stage.scene.add(robot.root);
  // The 2D diagrams put the femur pivot on the hip axis. The real bracket holds it R1 further out, so the real foot lands R1 beyond
  // the target (section 1 shows that). Here the hip never turns, so slide the whole leg R1 inward and the foot lands on the target.
  robot.legs[NAME].hip.position.x = -C.model.R1_cm;
  const tgt = dot(0xff8a1f, 0.8); stage.scene.add(tgt);
  const last = { yaw: 0, femur: 0, knee: 0 };

  /** x = distance out, z = height (cm, leg frame, y = 0); sol 0 = knee up (the robot's), 1 = knee down; leg = servo-limit leg index. */
  function update(x, z, { sol = 0, leg = 3 } = {}) {
    const t = ikTrace(x, 0, z);
    tgt.position.set(...L2T(x, 0, z));
    tgt.material.color.set(t.ok ? 0xff8a1f : 0xff3b3b);
    if (t.ok) {
      const p = physicalAngles(leg, { th1: t.th1, th2: sol ? t.th12 : t.th02, th3: sol ? t.th13 : t.th03 });
      Object.assign(last, { yaw: p.yaw, femur: p.femur, knee: p.knee });
    }
    robot.setAngles(NAME, last.yaw, last.femur, last.knee);   // an unreachable target leaves the leg where it was
    stage.invalidate();
  }
  return { update, stage };
}
