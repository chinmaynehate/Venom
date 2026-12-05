# Venom IK explainer

A static, no-backend page that explains the inverse kinematics of the 12-DOF quadruped Venom, driven by the real CAD model.
Plain HTML, CSS and ES modules; three.js 0.170.0 is vendored in `vendor/` (MIT, licence included).

**Credit.** The inverse kinematics and the robot code are by Chinmay Nehate (2018), Venom project, Society of Robotics and Automation, VJTI.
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
| `index.html`, `home.js`, `style.css` | homepage design document, physical-vs-twin gallery, modelling notes, MuJoCo pipeline, morphology and actuator/payload calculator |
| `ik.html`, `main.js` | interactive inverse-kinematics explainer |
| `gait.html`, `terrain.html`, `simulation.html` | concept pages for foot-target gait generation, terrain adaptation, and the MuJoCo Sim2Real boundary |
| `ik.js` | the one shared kinematics module: port of `getInverse`, forward kinematics, servo mapping, leg mounting |
| `constants.js` | **generated**, every number on the page (link lengths, servo offsets, gait constants, leg mounts) |
| `s1.js` … `s5.js`, `legdemo.js`, `plane.js`, `rig.js`, `ui.js`, `main.js` | section scripts and helpers; 3D sections load lazily |
| `hero.js`, `dotpad.js`, `widgets.js` | the 3D hero robot, the dot-matrix foot-target pad, ring gauges and the joint-range tick meter |
| `assets/venom.glb` | rigged CAD (about 1.1 MB) |
| `assets/physics.json` | the simulation's physics shapes per link, for the Simulation tab |
| `tools/` | generators for `constants.js`, the GLB and `physics.json` (`export_physics.py`) |
| `verify/` | Python-vs-JS cross-check, test vectors, result |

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
