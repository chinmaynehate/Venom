// hero.js -- the real CAD robot as the page's opening image: orange legs, blueprint body, slow turn, pointer-reactive.
import { C } from "./constants.js";
import { getInverse, physicalAngles } from "./ik.js";
import { loadModel, buildRobot, makeStage } from "./rig.js";
import { creepStart } from "./s4.js";

export async function initHero() {
  const el = document.getElementById("hero-stage");
  const T = await loadModel();
  const stage = makeStage(el, { camPos: [64, -54, 30], target: [-5, 0, -6], fov: 28, radius: 41 });
  stage.grid.visible = false;
  const c = stage.controls;
  c.enableZoom = false; c.enablePan = false; c.minPolarAngle = 0.9; c.maxPolarAngle = 1.55;
  const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;
  c.autoRotate = !reduce; c.autoRotateSpeed = 0.9;
  const robot = buildRobot(T, C.legNames, { legColor: 0xff7a2e });
  stage.scene.add(robot.root);
  creepStart().forEach((t, i) => { const p = physicalAngles(i, getInverse(...t)); robot.setAngles(C.legNames[i], p.yaw, p.femur, p.knee, true); });
  // gentle breathing: the body bobs a little so the hero never looks frozen
  let t0 = 0;
  stage.animate = (dt) => { t0 += dt; robot.root.position.z = Math.sin(t0 * 0.9) * 0.45; return !reduce; };
  // pause turning while the user drags, resume after
  let idle;
  c.addEventListener("start", () => { c.autoRotate = false; clearTimeout(idle); });
  c.addEventListener("end", () => { idle = setTimeout(() => { c.autoRotate = !reduce; }, 2500); });
  el.classList.add("ready");
  window.__hero = { stage, robot };
}
