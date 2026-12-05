# Jacobian joint-velocity control (Feb 2019)

**Status: abandoned, kept for reference.** The gaits use closed-form IK and write joint *angles* only.

## The idea

The servos move at a set speed toward a goal angle. If each joint just runs at full speed, the
three joints arrive at different times and the foot cuts a curved, uncontrolled path.

Instead: plan the foot path in Cartesian space (a cubic from start to end with chosen end
velocities), and at every instant turn the desired foot velocity into joint velocities with the Jacobian:

```
q̇ = J⁺ ẋ          J = ∂(foot pose)/∂(q1, q2, q3)  (6×3: 3 linear + 3 angular rows)
J⁺ = (JᵀJ)⁻¹Jᵀ    (pseudo-inverse, because J is not square)
```

The result, divided by the servo's speed unit (0.01162 rad/s = 0.111 rpm per unit), is written to each
Dynamixel's moving-speed register so all three joints finish together along the intended path.

## Where it lived

| Commit | Date | What |
|---|---|---|
| `448062c` | 2019-02-24 | Jacobian to find out joint-space velocities |
| `f982da6` | 2019-02-25 | Jacobian for straight-line motion, "not tested" |
| `d97f643` | 2019-02-25 | Joint velocity control working; "increase in time for computation" |
| `5b5b601` | 2019-02-26 | SyncWrite of positions, but velocity commands (`SetVel`) not sent |
| `bab887b` | later | `Core/interpolation.py` deleted |

Original code: `git show d97f643:src/Quadruped/Core/interpolation.py`
(`CalculateJacobianInv`, `CalculateJointVelocities`, cubic `getABCD`).

## Why it was dropped

- **Compute time.** Building and inverting a matrix every control tick on the robot's embedded
  controller slowed the loop (commit message of `d97f643`).
- **Servo bus.** Writing three speeds plus three positions per tick per leg cost more bus time than
  the positions alone. `5b5b601` backed the speed write out.
- **Never verified on hardware**, and, as found below, the Jacobian itself was wrong.

## Finding: the original Jacobian was off by the knee offset

`kinematics.getInverse` adds 90° to the knee angle (servo zero). The original code passed that
servo angle straight into the Jacobian as if it were the link angle. Checked against a finite
difference of the current IK at foot position (8, 7, -16):

| | max abs error in d(foot)/dq |
|---|---|
| original (servo angle) | 15.4 |
| with the 90° offset removed | 2e-9 |

So the formulas were right; the input angle was not. `jacobian_velocity.py` has the fix
(`fix_offset=True`; pass `False` to reproduce the original behaviour).

The three angular rows (4 to 6) are carried over unchanged and not checked. They do not matter for
a foot that only needs position.

## Run it

```shell
python3 experiments/jacobian/jacobian_velocity.py
```

Prints the finite-difference check, then servo speed commands along the 8,7,-16 → 8,-4,-16 stride
the original test used. Needs only numpy.

## If we revisit it

- Compute `J` once per waypoint, or cache it along the stride, instead of every tick.
- Near full leg extension `JᵀJ` becomes singular; use damped least squares `Jᵀ(JJᵀ+λ²I)⁻¹`.
- Only the 3×3 linear block is needed for a foot, which is cheaper and square (`J⁻¹` directly).
- In MuJoCo, `mj_jacSite` gives the same matrix for free, so this can be tried in `sim/` first.
