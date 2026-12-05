// ik.js -- the one shared kinematics module for every section of the page.
//
// getInverse() is a line-for-line port of getInverse() in src/Quadruped/Core/kinematics.py
// (Chinmay Nehate, 2018).  web/verify/ checks it against the Python on random targets.
// Everything else here (forward kinematics, servo mapping, leg mounting) is helper code that
// the page needs for drawing; it is not part of the robot's control code, except where a
// comment says it follows Quadruped.py / pwmServo.py / sim/venom_model.py.
//
// Units: cm and degrees, as the robot code.  Leg frame: x outward from the hip-yaw axis,
// y "forward" (the gait code's +y), z up, origin on the hip-yaw axis.

import { C } from "./constants.js";

/** The link lengths exactly as the robot code has them (the radial offset is 0). verify/ uses these. */
export const LINKS_ORIGINAL = {
  hipDrop: C.linkLength[0],   // l1: hip-yaw axis -> femur axis, vertical
  offset: C.linkLength[1],    // l01 (r1 in the code): radial offset hip axis -> femur axis. 0 in the original.
  femur: C.linkLength[2],     // l2 (r2)
  tibia: C.linkLength[3],     // l3 (r3)
};
/** What the page uses: the same solver, but with the real bracket offset filled in (the code has a parameter for it),
 *  so the CAD foot lands exactly on the target. This is the one deliberate deviation from the original constants. */
export const LINKS = { ...LINKS_ORIGINAL, offset: C.model.R1_cm };
export const D2R = Math.PI / 180;
export const R2D = 180 / Math.PI;

/**
 * Port of kinematics.getInverse(x, y, z).
 * Returns { th1, th2, th3, ok } in degrees.  th2 is the femur angle, th3 the knee value *as the
 * code returns it* (relative knee angle + 90).  Unreachable -> { 0, 0, 0, ok: false }.
 *
 * The Python wraps everything in a bare try/except; the only exception that can fire for finite
 * input is math.pow(negative, 0.5) -> ValueError, i.e. disc < 0 below.
 */
export function getInverse(x, y, z, L = LINKS) {
  const t = ikTrace(x, y, z, L);
  return t.ok
    ? { th1: t.th1, th2: t.th02, th3: t.th03, ok: true }
    : { th1: 0, th2: 0, th3: 0, ok: false };
}

/**
 * Same computation, but keeps every intermediate and BOTH solutions, so the page can show the
 * code's own numbers.  Names follow the Python: th02/th03 is the solution the robot uses,
 * th12/th13 the other one.  All angles in degrees, th03/th13 already include the +90.
 */
export function ikTrace(x, y, z, L = LINKS) {
  const l1 = L.hipDrop, l01 = L.offset, l2 = L.femur, l3 = L.tibia;
  const r1 = l01, r2 = l2, r3 = l3;

  z += l1;                                    // shift of origin: femur axis becomes the origin in z

  const th1 = Math.atan2(y, x);               // hip yaw: turn the leg into the vertical plane through the foot
  const rho = x * Math.cos(th1) + y * Math.sin(th1);   // horizontal distance in that plane (= hypot(x,y))

  // Planar 2-link problem in the leg plane, solved as  A cos(th0) + B sin(th0) = D  (see page, Sec. 1)
  const A = -z;
  const B = r1 - rho;
  const D = (2 * r1 * rho + r3 ** 2 - r2 ** 2 - r1 ** 2 - z ** 2 - rho ** 2) / (2 * r2);

  const phi = Math.atan2(B, A);
  const disc = A ** 2 + B ** 2 - D ** 2;      // the Python's math.pow(disc, 0.5) raises when this is < 0
  const base = { ok: false, x, y, z, th1: th1 * R2D, rho, A, B, D, phi: phi * R2D, disc };
  if (!(disc >= 0)) return base;              // also catches NaN, like the bare except would
  const s = Math.pow(disc, 0.5);

  const th02 = -phi + Math.atan2(D, +s);
  const th12 = -phi + Math.atan2(D, -s);
  const th03 = Math.atan2(z - r2 * Math.sin(th02), rho - r2 * Math.cos(th02) - r1) - th02;
  const th13 = Math.atan2(z - r2 * Math.sin(th12), rho - r2 * Math.cos(th12) - r1) - th12;

  return {
    ...base, ok: true, sqrtDisc: s,
    th02: th02 * R2D, th12: th12 * R2D,
    th03: th03 * R2D + 90, th13: th13 * R2D + 90,
  };
}

// ---------------------------------------------------------------------------------------------
// Geometry helpers for drawing (not in the robot code)
// ---------------------------------------------------------------------------------------------

/** Distance from the femur axis to the target, in the leg plane (cm), and the two annulus radii. */
export function planarReach(x, y, z, L = LINKS) {
  const rho = Math.hypot(x, y) - L.offset;
  const zz = z + L.hipDrop;
  return { rho, z: zz, R: Math.hypot(rho, zz), inner: Math.abs(L.tibia - L.femur), outer: L.tibia + L.femur };
}

/**
 * Forward kinematics in the leg plane, from the code's angles.
 * thFemur: femur angle from +radial towards +z (deg).  thKneeServo: the th3 value the code returns
 * (relative knee angle + 90).  Returns points relative to the femur axis: {knee, foot}.
 */
export function planarFK(thFemur, thKneeServo, L = LINKS) {
  const a = thFemur * D2R, b = (thFemur + thKneeServo - 90) * D2R;
  const knee = [L.femur * Math.cos(a), L.femur * Math.sin(a)];
  return { knee, foot: [knee[0] + L.tibia * Math.cos(b), knee[1] + L.tibia * Math.sin(b)] };
}

/** Full leg FK in the leg frame (hip yaw th1, femur th2, knee servo value th3) -> foot (x,y,z) cm. */
export function legFK(th1, th2, th3, L = LINKS) {
  const { foot } = planarFK(th2, th3, L);
  const rho = foot[0] + L.offset;
  const t = th1 * D2R;
  return [rho * Math.cos(t), rho * Math.sin(t), foot[1] - L.hipDrop];
}

// ---------------------------------------------------------------------------------------------
// Servo mapping: pwmServo.writeAngle  raw = angle * dirVector + fixedPoint, clamped to [0, 180]
// ---------------------------------------------------------------------------------------------
export const JOINTS = ["yaw", "femur", "knee"];
export const LEG_INDEX = { A: 0, B: 1, C: 2, D: 3 };

/** Raw servo command for one joint of one leg. Returns { raw, clamped: 'low'|'high'|null, geometric, dir, fixed }. */
export function servoRaw(legIdx, jointIdx, angleDeg) {
  const i = legIdx * 3 + jointIdx;
  const dir = C.dirVector[i], fixed = C.FixedPoints[i];
  let raw = angleDeg * dir + fixed, clamped = null;
  if (raw >= C.servo.rawMax) { raw = C.servo.rawMax; clamped = "high"; }       // pwmServo: >=180 -> 180
  else if (raw <= C.servo.rawMin) { raw = C.servo.rawMin; clamped = "low"; }   //           <=0   -> 0
  return { raw, clamped, geometric: angleDeg, dir, fixed, channel: C.servoId[i] };
}

/** Geometric-angle range [lo, hi] (deg) that keeps one joint inside the raw servo clamp (0,180). */
export function jointAngleRange(legIdx, jointIdx) {
  const i = legIdx * 3 + jointIdx;
  const dir = C.dirVector[i], fixed = C.FixedPoints[i];
  const a = (C.servo.rawMin - fixed) / dir, b = (C.servo.rawMax - fixed) / dir;
  return [Math.min(a, b), Math.max(a, b)];
}

/** What Leg.setLegPos + pwmServo.writeAngle would send: three raw values, with clamp flags. */
export function legCommands(legIdx, x, y, z) {
  const r = getInverse(x, y, z);
  if (!r.ok) return { ok: false, joints: null, ik: r };
  const ang = [r.th1, r.th2, r.th3];
  return { ok: true, ik: r, joints: ang.map((a, j) => servoRaw(legIdx, j, a)) };
}

// ---------------------------------------------------------------------------------------------
// Leg mounting on the body: sim/venom_model.py  leg_to_trunk()  (trunk frame: x forward, y left, z up)
// ---------------------------------------------------------------------------------------------
export function isLeft(name) { return C.model.leftLegs.includes(name); }

/** Leg-frame point (cm) -> trunk frame (cm), exactly venom_model.leg_to_trunk (left legs are mirrored in y). */
export function legToTrunk(name, x, y, z) {
  const m = C.model.legMount[name];
  const c = Math.cos(m.yawDeg * D2R), s = Math.sin(m.yawDeg * D2R);
  const yy = isLeft(name) ? -y : y;
  return [m.hx_cm + c * x - s * yy, m.hy_cm + s * x + c * yy, z + C.model.hipRise_cm];   // the leg frame's origin is hipRise above the hip horn
}

/** Inverse of legToTrunk. */
export function trunkToLeg(name, X, Y, Z) {
  const m = C.model.legMount[name];
  const c = Math.cos(m.yawDeg * D2R), s = Math.sin(m.yawDeg * D2R);
  const dx = X - m.hx_cm, dy = Y - m.hy_cm;
  const x = c * dx + s * dy, yy = -s * dx + c * dy;
  return [x, isLeft(name) ? -yy : yy, Z - C.model.hipRise_cm];
}

// ---------------------------------------------------------------------------------------------
// Drawing helpers for targets the IK rejects (not in the robot code: the real Leg.setLegPos just
// prints "Inverse Not Possible" and leaves the servos where they were)
// ---------------------------------------------------------------------------------------------

/** Planar pose (relative to the femur axis) for solution `which` (0 = th02/th03, 1 = th12/th13) of an ikTrace. */
export function solutionPose(t, which = 0, L = LINKS) {
  return planarFK(which ? t.th12 : t.th02, which ? t.th13 : t.th03, L);
}

/**
 * Closest the leg can get to a target the IK rejects, in the leg plane (relative to the femur axis).
 * Too far: both links point at the target (fully stretched).  Inside the dead zone: the femur points
 * AWAY from the target and the tibia back towards it (fully folded), which leaves the foot at |l3 - l2|.
 */
export function bestEffortPose(rho, z, L = LINKS) {
  const R = Math.hypot(rho, z), a = Math.atan2(z, rho);
  const inner = Math.abs(L.tibia - L.femur), outer = L.tibia + L.femur;
  if (R >= outer) {
    const k = [L.femur * Math.cos(a), L.femur * Math.sin(a)];
    return { knee: k, foot: [outer * Math.cos(a), outer * Math.sin(a)], mode: "stretched" };
  }
  const b = a + Math.PI;
  const k = [L.femur * Math.cos(b), L.femur * Math.sin(b)];
  return { knee: k, foot: [k[0] + L.tibia * Math.cos(a), k[1] + L.tibia * Math.sin(a)], mode: "folded" };
}

/** Why a (x, y, z) target fails, or what the servo clamp does with it. Used by the readouts. */
export function explain(x, y, z, legIdx, L = LINKS) {
  const t = ikTrace(x, y, z, L);
  const r = planarReach(x, y, z, L);
  if (!t.ok) {
    return r.R > r.outer
      ? { kind: "outer", text: `too far: ${r.R.toFixed(1)} cm from the femur pivot, the leg reaches at most ${r.outer.toFixed(1)} cm` }
      : { kind: "inner", text: `too close: ${r.R.toFixed(1)} cm from the femur pivot, the leg cannot fold tighter than ${r.inner.toFixed(1)} cm (the tibia is longer than the femur)` };
  }
  const ang = [t.th1, t.th02, t.th03];
  const clamps = ang.map((a, j) => ({ j, ...servoRaw(legIdx, j, a) })).filter((c) => c.clamped);
  if (clamps.length) {
    return { kind: "limit", clamps, text: clamps.map((c) =>
      `the ${JOINTS[c.j]} joint would need ${c.geometric.toFixed(0)}°, beyond its limit, so it stops at ${((c.raw - c.fixed) * c.dir).toFixed(0)}°`).join("; ") };
  }
  return { kind: "ok", text: "reachable, all joints within their limits" };
}

/** The angles a leg's servos really reach for an IK result: after pwmServo's 0..180 clamp.
 *  Returns { cmds: [3 servoRaw results], yaw, femur, knee } with knee as the bend relative to the femur (deg). */
export function physicalAngles(legIdx, r) {
  const cmds = [r.th1, r.th2, r.th3].map((a, j) => servoRaw(legIdx, j, a));
  const eff = cmds.map((q) => (q.raw - q.fixed) * q.dir);
  return { cmds, yaw: eff[0], femur: eff[1], knee: eff[2] - 90 };
}
