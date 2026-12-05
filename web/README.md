# Venom website

A static, no-backend site for the 12-DOF quadruped Venom: kinematics, gaits, terrain, the MuJoCo model and a sim-to-real comparison, driven by the real CAD model.
Plain HTML, CSS and ES modules; three.js 0.170.0 is vendored in `vendor/` (MIT, licence included).

**Credit.** The inverse kinematics and the robot code are from the Venom project (2018), Society of Robotics and Automation, VJTI.
This page explains that work and does not claim the original derivation. The page and the simulation model were built with AI assistance (Claude).
Licence: MIT, as the repository.

## Run locally

ES modules and the GLB need an HTTP server (not `file://`):

```bash
cd web && python3 -m http.server 8077
```

Then open <http://localhost:8077/>.

## Layout

| Path | What |
| --- | --- |
| `index.html`, `home.js` | overview: stats, real vs simulated, 2D explore tiles |
| `journey.html`, `journey.js` | the build story, 2018 to now |
| `ik.html`, `main.js` | inverse kinematics: one leg, two solutions, reach and limits, the maths |
| `gait.html`, `terrain.html` | gait generation (creep, trot, turning, spot rotate, dynamic creep) and terrain limits |
| `simulation.html`, `simulation.js` | what the physics model contains: loop, actuator, contact, sensor, purpose and known estimates |
| `simulation-results.html`, `simulation-results.js`, `reality.js` | Sim 2 Real: verdict scorecard, footage side by side, calibration bars, robustness table |
| `play.html` | drive the robot yourself |
| `pet.js`, `mascot.js` | mini venoms (overview only, they roam the edges) and the per-page mascot |
| `ik.js`, `constants.js` | shared kinematics port; **generated** constants |
| `rig.js`, `playsim.js`, `ui.js`, `widgets.js`, `hero.js`, `dotpad.js` | 3D rig, kinematic walker, page chrome, gauges, hero |
| `assets/` | rigged CAD (`venom.glb`), photos, hardware footage and simulation clips |
| `tools/`, `verify/` | generators for `constants.js`, the GLB and `physics.json`; Python-vs-JS cross-check |

Autoplay videos load only while on screen. Keep clips short, and give each a poster.

## Regenerating

Run from the repository root with the project venv.

```bash
.venv/bin/python web/tools/export_constants.py   # reads src/ and sim/, writes web/constants.js
.venv/bin/python web/tools/build_glb.py          # writes web/assets/venom.glb
.venv/bin/python web/verify/crosscheck.py        # regenerates vectors, runs node, writes verify/result.txt
```

**Meshes.** `build_glb.py` takes the part list and colours from `sim/visual_parts.manifest()` and the STL files in `model/meshes/vis/`.
It splits them into one node per link (`trunk`, `hip`, `femur`, `tibia`, per leg) in that link's own frame, so the sim's joint frames are the rig.
Units are cm, and it asserts that the four legs are identical. The GLB has no normals; the page uses flat shading.
Leg mounting and mirroring follow `sim/venom_model.py`.

## Verification

`verify/crosscheck.py` runs the real Python `getInverse` and `ik.js` on 3,222 targets (uniform, near the reach boundaries, near each servo clamp, special values, gait set-points).
Targets with a discriminant under 1e-6 cm² are ill-conditioned, because the angles scale with its square root. They are reported separately.
See `verify/result.txt` for the numbers.

## What is an addition

The body-pose control in section 4 is not in the original code (its `Transform3D` is unfinished). It uses the same per-leg IK and leaves failing legs unwritten, like `Leg.setLegPos`.
The servo 0–180 clamp is applied outside the IK in the original, and the page shows it the same way.

## One deliberate deviation

The original code has a radial-offset parameter between the hip axis and the femur pivot and sets it to 0, so on the real leg the foot lands about 4.5 cm further out than commanded
(the simulation shows this). For explanation, the page fills that parameter with the bracket length from the CAD model, so the foot lands exactly on the target and there is a single dot.
`ik.js` exports both link sets: `LINKS_ORIGINAL` (as in the robot code, used by `verify/`) and `LINKS` (used by the page). The cross-check still passes against the original.
