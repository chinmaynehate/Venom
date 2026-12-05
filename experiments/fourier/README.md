# Fourier-series foot trajectory

**Status: prototype, not used by the gaits.** The stock gaits move the foot as a box (lift, swing,
drop), each a straight move that stops at every corner.

## The idea

Describe one stride as a piecewise curve and rebuild it as a Fourier series, so the foot follows a single
smooth, periodic path that can be sampled at any rate.

- **Forward position `x(t)`:** a linear stance sweep, then a cubic swing, then a linear sweep again, with a
  small blend `dt = 0.025` at each join. The cubic coefficients are chosen so position and velocity match at the joins.
- **Height `y(t)`:** flat at -18 during the stance (duty cycle `dc = 0.8`), then a quartic lift of height `ht`
  during the swing.
- Each piece is combined with a sympy `Piecewise`, expanded with `fourier_series(..., (t, 0, 1))`, and truncated.

Parameters in the script: stride `T = 1`, stroke 12, lift 3.5, duty cycle 0.8.

## History

| Commit | Date | What |
|---|---|---|
| `7324430` to `67b3f8e` | 2019-02-25 | First `FourierSeries.py`: series generation and a test graph |
| `95ded5a`, `ace0e4c` | 2019-03-01 | `FourierX`, then the x-versus-y foot path plotted |
| `3af78b0` | 2020-03-21 | Re-added as `Core/trajectory_fourier.py` |

The file was moved here from `src/Quadruped/Core/` (use `git log --follow` to see its history).

## Run it

```shell
python3 experiments/fourier/trajectory_fourier.py     # needs sympy, numpy, matplotlib
```

Known problem: with current sympy the final `plt.scatter` fails with `Cannot convert complex to float`,
because the truncated series carries tiny imaginary parts. Wrapping the values in `float(sympy.re(...))`
should fix it. I left the script as it was written. Expanding 1000 terms symbolically is also slow, so
it is a poor fit for a real-time controller.

## See it

The [gait page](https://venom-legged.github.io/venom-web/gait.html) (section 4) reproduces this path in the browser, with the joint rates it
would need compared against the servo limit.
