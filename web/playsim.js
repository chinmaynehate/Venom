// playsim.js -- the "play with the robot" fake simulator. No physics engine and no MuJoCo: a kinematic walker.
//
//   * a gait scheduler (creep: one foot at a time; trot: diagonal pairs) times each foot's swing and stance
//   * stance feet stay planted in the world, so the body is carried by the commanded velocity and yaw rate
//   * each swing foot flies a smooth arc to a touchdown point a half-stride ahead (so it also works while turning)
//   * the terrain is a height function; the body pose is a plane fitted under the four footprints (or held level)
//   * every foot target goes through the page's real leg IK (ik.js) and the servo clamp
//
// Pure maths, no DOM and no three.js, so it can be tested in node.  Units: cm, degrees out, radians inside.
import { C } from "./constants.js";
import { legToTrunk, trunkToLeg, legCommands, physicalAngles } from "./ik.js";

export const LEGS = C.legNames;                         // ["A","B","C","D"]
const R_FOOT = C.model.footRadius_cm;
const STAND = -C.creep.DEFAULT_Z - C.model.hipRise_cm + R_FOOT;   // trunk origin height above the ground when standing: 16.2 cm
const D2R = Math.PI / 180;
const LEVEL_RANGE = 6 * D2R, TALL = 2.5;

/** Nominal foot positions in the trunk frame: the creep start stance (x 9, y +-1.5, z -17 in each leg frame). */
const NOMINAL = Object.fromEntries(LEGS.map((n) => {
  const y = { A: 1, B: -1, C: -1, D: 1 }[n] * C.creep.Y_MEAN;
  const p = legToTrunk(n, C.creep.DEFAULT_X + 3, y, C.creep.DEFAULT_Z);
  return [n, [p[0], p[1], p[2]]];
}));

export const GAITS = {
  // T: cycle time (s); duty: share of the cycle on the ground; off: when each leg's swing starts (share of the cycle);
  // stride: longest foot stroke (cm); lift: foot clearance (cm)
  creep: { T: 2.4, duty: 0.75, off: { A: 0, C: 0.25, D: 0.5, B: 0.75 }, stride: 9, lift: 2.8, slots: 4 },
  trot:  { T: 0.8, duty: 0.5,  off: { A: 0, C: 0, B: 0.5, D: 0.5 },     stride: 8,  lift: 2.8, slots: 2 },
};

// ------------------------------------------------------------------------------------------ terrain
function hash(ix, iy, seed) {
  let h = (ix * 374761393 + iy * 668265263 + seed * 1442695041) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177); h ^= h >>> 16;
  return (h >>> 0) / 4294967295;
}
function vnoise(x, y, seed) {                             // smooth value noise in 0..1
  const ix = Math.floor(x), iy = Math.floor(y), fx = x - ix, fy = y - iy;
  const u = fx * fx * (3 - 2 * fx), w = fy * fy * (3 - 2 * fy);
  const a = hash(ix, iy, seed), b = hash(ix + 1, iy, seed), c = hash(ix, iy + 1, seed), d = hash(ix + 1, iy + 1, seed);
  return a + (b - a) * u + (c - a) * w + (a - b - c + d) * u * w;
}

export const TERRAINS = {
  flat:   { name: "Flat", param: null },
  slope:  { name: "Slope", param: { label: "Slope (°)", min: 3, max: 25, step: 1, value: 12 } },
  stairs: { name: "Stairs", param: { label: "Step height (cm)", min: 1, max: 7, step: 0.5, value: 4 } },
  bumps:  { name: "Bumps", param: { label: "Bump height (cm)", min: 1, max: 8, step: 0.5, value: 5 } },
  blocks: { name: "Blocks", param: { label: "Block height (cm)", min: 1, max: 8, step: 0.5, value: 4 } },
  hill:   { name: "Hill", param: { label: "Bump height (cm)", min: 0, max: 6, step: 0.5, value: 3 } },
  gravel: { name: "Gravel", param: { label: "Rock height (cm)", min: 1, max: 10, step: 0.5, value: 8 } },
};
export const TERRAIN_START = 45;                          // the rough part starts this far ahead (cm)

export function terrainHeight(kind, p, x, y) {
  const d = x - TERRAIN_START;
  switch (kind) {
    case "slope": return d <= 0 ? 0 : Math.tan(p * D2R) * Math.min(d, 170);
    case "stairs": return d <= 0 ? 0 : p * Math.min(8, Math.floor(d / 28) + 1);
    case "bumps": { if (d <= -10) return 0; return p * Math.min(1, (d + 10) / 40) * vnoise(x / 19, y / 19, 5); }
    case "blocks": { if (d <= -10) return 0; return p * Math.min(1, (d + 10) / 40) * Math.round(hash(Math.floor(x / 11), Math.floor(y / 11), 7) * 3) / 3; }
    case "hill": { if (d <= 0) return 0; return Math.tan(10 * D2R) * Math.min(d, 170) + p * Math.min(1, d / 40) * vnoise(x / 14, y / 14, 11); }
    case "gravel": {
      if (d <= -10) return 0;
      const f = Math.min(1, (d + 10) / 40);
      const n = 0.6 * vnoise(x / 15, y / 15, 3) + 0.4 * vnoise(x / 7, y / 7, 9);
      return p * f * Math.max(0, (n - 0.25) / 0.75);
    }
    default: return 0;
  }
}

// ------------------------------------------------------------------------------------------ small maths
const rotZ = (a) => [Math.cos(a), -Math.sin(a), 0, Math.sin(a), Math.cos(a), 0, 0, 0, 1];
const rotY = (a) => [Math.cos(a), 0, Math.sin(a), 0, 1, 0, -Math.sin(a), 0, Math.cos(a)];
const rotX = (a) => [1, 0, 0, 0, Math.cos(a), -Math.sin(a), 0, Math.sin(a), Math.cos(a)];
const mul = (A, B) => { const o = new Array(9); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) o[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j]; return o; };
const app = (R, v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
const appT = (R, v) => [R[0] * v[0] + R[3] * v[1] + R[6] * v[2], R[1] * v[0] + R[4] * v[1] + R[7] * v[2], R[2] * v[0] + R[5] * v[1] + R[8] * v[2]];
const lerp = (a, b, t) => a + (b - a) * t;
const frac = (x) => x - Math.floor(x);

export function createSim() {
  const s = {
    gait: "creep", level: false, tall: false, terrain: "flat", tParam: 0,
    cmd: { v: 0, w: 0 },                                 // -1..1 each: forward (back) and turn left (right)
    power: 1,                                            // 0.2..1 scale on the commands
    x: 0, y: 0, yaw: 0, z: STAND, pitch: 0, roll: 0, R: rotZ(0),
    vel: 0, wel: 0, dist: 0, phase: 0, resting: true, idleAcc: 0,
    legs: {}, angles: {}, reach: {},                     // per leg: world foot, swing state; joint angles; IK ok flags
    ratio: 0,
  };
  const height = (x, y) => terrainHeight(s.terrain, s.tParam, x, y);
  s.height = height;

  const toWorld = (b) => { const r = app(s.R, b); return [r[0] + s.x, r[1] + s.y, r[2] + s.z]; };
  const toBody = (w) => appT(s.R, [w[0] - s.x, w[1] - s.y, w[2] - s.z]);

  function limits() {                                    // the commanded (v, w) after the stride limit
    const g = GAITS[s.gait], stance = g.T * g.duty, cap = g.stride / stance;
    let v = s.cmd.v, w = s.cmd.w;
    const vmax = cap, wmax = cap / 26;
    v *= vmax * s.power; w *= wmax * s.power;
    let worst = 0;
    for (const n of LEGS) { const q = NOMINAL[n]; worst = Math.max(worst, Math.hypot(v - w * q[1], w * q[0])); }
    if (worst > cap) { const k = cap / worst; v *= k; w *= k; }
    return { v, w };
  }

  function planPose(dt) {
    // fit a plane under the four nominal footprints, in the heading frame
    const c = Math.cos(s.yaw), n = Math.sin(s.yaw);
    const pts = LEGS.map((l) => { const b = NOMINAL[l], gx = s.x + c * b[0] - n * b[1], gy = s.y + n * b[0] + c * b[1]; return [b[0], b[1], height(gx, gy)]; });
    let sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0;
    for (const [px, py, pz] of pts) { sx += px; sy += py; sz += pz; sxx += px * px; syy += py * py; sxy += px * py; sxz += px * pz; syz += py * pz; }
    const m = pts.length, mx = sx / m, my = sy / m, mz = sz / m;
    const Sxx = sxx - m * mx * mx, Syy = syy - m * my * my, Sxy = sxy - m * mx * my, Sxz = sxz - m * mx * mz, Syz = syz - m * my * mz;
    const det = Sxx * Syy - Sxy * Sxy;
    const a = (Sxz * Syy - Syz * Sxy) / det, b = (Syz * Sxx - Sxz * Sxy) / det;     // slope along x (forward) and y (left)
    const z0 = mz - a * mx - b * my;                                                  // plane height under the body centre
    const k = dt >= 1 ? 1 : 1 - Math.exp(-dt / 0.18);
    // slope levelling keeps the body flat as far as the legs can stretch (about 6 deg); only the excess tilts it
    const tilt = (q) => (s.level ? Math.sign(q) * Math.max(0, Math.abs(q) - LEVEL_RANGE) : q);
    const tp = tilt(Math.atan(a)), tr = tilt(Math.atan(b));
    s.pitch = lerp(s.pitch, tp, k); s.roll = lerp(s.roll, tr, k);
    const up = 1 / Math.cos(Math.hypot(tp, tr)), stand = STAND + (s.tall ? TALL : 0);
    s.z = lerp(s.z, z0 + stand * up, k);
    s.R = mul(rotZ(s.yaw), mul(rotY(-s.pitch), rotX(s.roll)));
  }

  function plant(n) {                                    // put a foot down where it is
    const L = s.legs[n], w = toWorld(L.body);
    L.world = [w[0], w[1], height(w[0], w[1]) + R_FOOT]; L.swing = false;
  }

  function reset() {
    s.x = s.y = s.yaw = 0; s.vel = s.wel = s.dist = s.phase = 0; s.resting = true; s.idleAcc = 0;
    s.z = STAND; s.pitch = s.roll = 0; s.R = rotZ(0);
    for (const n of LEGS) s.legs[n] = { body: NOMINAL[n].slice(), world: null, swing: false, s: 0, start: NOMINAL[n].slice(), target: NOMINAL[n].slice(), startZ: 0 };
    planPose(1); LEGS.forEach(plant);
    solve();
  }

  function solve() {
    LEGS.forEach((n, i) => {
      const L = s.legs[n], b = toBody(L.world);
      L.body = b;
      const q = trunkToLeg(n, b[0], b[1], b[2]), r = legCommands(i, q[0], q[1], q[2]);
      if (r.ok) { const p = physicalAngles(i, r.ik); s.angles[n] = [p.yaw, p.femur, p.knee]; s.reach[n] = !r.joints.some((j) => j.clamped); }
      else { s.reach[n] = false; s.angles[n] ??= [0, 0, 0]; }     // as on the robot: "Inverse Not Possible", servos stay put
    });
  }

  function step(dt) {
    const g = GAITS[s.gait], c = limits(), active = Math.abs(s.cmd.v) + Math.abs(s.cmd.w) > 0.02;
    // body: commanded velocities, smoothed
    const k = 1 - Math.exp(-dt / 0.3);
    s.vel = lerp(s.vel, c.v, k); s.wel = lerp(s.wel, c.w, k);
    s.yaw += s.wel * dt;
    s.x += Math.cos(s.yaw) * s.vel * dt; s.y += Math.sin(s.yaw) * s.vel * dt; s.dist += Math.abs(s.vel) * dt;
    planPose(dt);
    // gait clock: runs while driving, and for one more cycle after letting go so every foot returns to its stance spot
    const slotNow = Math.floor(s.phase * g.slots + 1e-9);
    if (active) { s.resting = false; s.idleAcc = 0; }
    if (!s.resting) {
      const dph = dt / g.T;
      s.phase += dph; if (!active) s.idleAcc += dph;
      if (!active && s.idleAcc >= 1 && Math.floor(s.phase * g.slots + 1e-9) !== slotNow) {
        s.phase = Math.round(s.phase * g.slots) / g.slots; s.resting = true; s.idleAcc = 0;
        LEGS.forEach((n) => { if (s.legs[n].swing) plant(n); });
      }
    }
    // feet
    const stanceT = g.T * g.duty, swingShare = 1 - g.duty;
    for (const n of LEGS) {
      const L = s.legs[n], nom = NOMINAL[n];
      const ph = frac(s.phase - g.off[n]);
      const wantSwing = !s.resting && ph < swingShare;
      if (wantSwing && !L.swing) {                       // lift off: plan the touchdown half a stride ahead
        const vx = c.v - c.w * nom[1], vy = c.w * nom[0];
        L.start = L.body.slice(); L.target = [nom[0] + vx * stanceT / 2, nom[1] + vy * stanceT / 2, nom[2]]; L.swing = true;
        // arc height: the gait's lift, raised just enough to clear the ground along the planned path
        const zS = L.world[2], tw0 = toWorld([L.target[0], L.target[1], 0]), zE = height(tw0[0], tw0[1]) + R_FOOT;
        let A = g.lift + (s.tall ? 2 : 0);
        for (let i = 2; i < 9; i++) {
          const u = i / 10, e = 0.5 - 0.5 * Math.cos(Math.PI * u), pw = toWorld([lerp(L.start[0], L.target[0], e), lerp(L.start[1], L.target[1], e), 0]);
          A = Math.max(A, (height(pw[0], pw[1]) + R_FOOT + 0.5 - lerp(zS, zE, e)) / Math.sin(Math.PI * u));
        }
        L.amp = Math.min(A, 12); L.startZ = zS;
      } else if (!wantSwing && L.swing) { L.body = L.target.slice(); plant(n); }
      if (L.swing) {
        const u = Math.min(1, ph / swingShare), e = 0.5 - 0.5 * Math.cos(Math.PI * u);
        const bx = lerp(L.start[0], L.target[0], e), by = lerp(L.start[1], L.target[1], e);
        const w = toWorld([bx, by, 0]);
        const tw = toWorld([L.target[0], L.target[1], 0]);
        const zEnd = height(tw[0], tw[1]) + R_FOOT;
        const z = Math.max(lerp(L.startZ, zEnd, e) + L.amp * Math.sin(Math.PI * u), height(w[0], w[1]) + R_FOOT + 0.2);
        L.world = [w[0], w[1], z];
      }
    }
    solve();
  }

  /** Ground contact: a foot counts as down when it is within 1 cm of the ground. */
  s.feetDown = () => LEGS.filter((n) => !s.legs[n].swing).length;
  /** Change gait where the robot stands: all feet go to the stance spots and the gait clock restarts. */
  s.setGait = (g) => {
    s.gait = g; s.phase = 0; s.resting = true; s.idleAcc = 0;
    for (const n of LEGS) { s.legs[n].body = NOMINAL[n].slice(); plant(n); }
    solve();
  };
  s.step = step; s.reset = reset;
  s.setTerrain = (kind, p) => { s.terrain = kind; s.tParam = p ?? TERRAINS[kind].param?.value ?? 0; };
  s.nominal = NOMINAL; s.stand = STAND;
  reset();
  return s;
}
