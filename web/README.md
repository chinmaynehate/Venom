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
| `index.html`, `style.css` | page and styling (dark theme) |
| `ik.js` | the one shared kinematics module: port of `getInverse`, forward kinematics, servo mapping, leg mounting |
| `constants.js` | **generated**, every number on the page (link lengths, servo offsets, gait constants, leg mounts) |
| `s1.js` … `s5.js`, `plane.js`, `rig.js`, `ui.js`, `main.js` | section scripts and helpers; 3D sections load lazily |
| `assets/venom.glb` | rigged CAD (about 1.1 MB) |
| `tools/` | generators for `constants.js` and the GLB |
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
