# Cart-pendulum: single (swing-up + balance) and double (balance), MATLAB + Simscape Multibody

Run `run_pendulum.m` (section by section if you like). It sets up the
Simscape joints, measures the plant from `Simscape/Pendulum.slx`, designs the
controller, simulates and animates it in MATLAB, installs it in the model,
and runs the model to confirm the two agree. After that, `Pendulum.slx`
opens and runs on its own.

## Files

| File | Role |
|---|---|
| `run_pendulum.m` | The whole workflow, in order |
| `pend_params.m` | Plant (A, B, C, damping), rig limits, angle convention |
| `pend_model.m` | Nonlinear equations of motion |
| `pend_ctrl.m` | **The** controller: energy swing-up → LQR balance. The only copy — Simulink calls it too |
| `pend_design.m` | LQR gain + swing-up tuning on the given plant; returns `S` |
| `pend_sim.m` | Closed-loop simulation, controller sampled at `S.Ts`; run metrics |
| `pend_animate.m` | Animation of any run (MATLAB or Simscape), optional GIF |
| `pend_simscape.m` | Everything touching `Pendulum.slx`: `'plant'`, `'identify'`, `'install'`, `'run'` |
| **Double pendulum** | |
| `run_double.m` | The double-pendulum workflow, same steps as `run_pendulum.m` |
| `dpend_params.m` | Plant as six inertial groups (A, B1, B2, C1, C2, D), rig limits shared with `pend_params` |
| `dpend_model.m` | Nonlinear equations of motion (3 DOF) |
| `dpend_linearise.m` | Exact linearisation about upright |
| `dpend_design.m` | Structure (poles, controllability, observability, zeros), LQR, Kalman filter, checks |
| `dpend_ctrl.m` | **The** balance law: LQR on the Kalman estimate. Simulink calls it too |
| `dpend_sim.m` | Closed-loop balance run, controller sampled at `S.Ts`; noise and push options |
| `dpend_animate.m` | Animation of a run, optional MP4 / GIF |
| `dpend_simscape.m` | `DoublePendulum.slx`: `'build'`, `'identify'`, `'install'`, `'run'`, `'video'` |
| `lqr_discrete.m` | Discrete LQR of a continuous cost (what `lqrd` does), shared helper |
| `sm_video.m` | Mechanics Explorer -> MP4 (`smwritevideo`), calls back when the file is complete |
| `sm_view_box.m` | Pins invisible markers so the Mechanics Explorer view frames the whole motion |

`smwritevideo` (used by `sm_video.m`) encodes only while MATLAB is idle at
the prompt, and not at all under `matlab -batch`: record Simscape videos from
the MATLAB desktop.

`_archive/` keeps the nine-trial study and, in `_archive/pre_refactor/`, the
13 files these replace.

## The plant is three numbers

```
[ A          B cos th ] [xdd ]   [ u - b0 xd + B thd^2 sin th ]
[ B cos th   C        ] [thdd] = [ -b1 thd + g B sin th       ]

A = M + m   (kg)      B = m l   (kg m)      C = I + m l^2   (kg m^2)
```

`pend_simscape('identify')` measures them from the model with a 12 s chirp:
A = 0.031266 kg, B = 0.0026701 kg·m, C = 8.1294e-4 kg·m², fit residual
~1e-5, and re-simulating the chirp on `pend_model` matches the Simscape log to
0.01 mm / 0.001°. θ = 0 is upright; the revolute reads θ = −θ_s + π
(zero = hanging, sign measured, not assumed).

## Controller (`pend_ctrl.m`)

**Swing-up.** Energy enters through cart acceleration,
dE/dt = −B cosθ θ̇ ẍ, so a velocity change Δv adds ≈ B|θ̇|Δv — most at the
bottom of the swing. The cart velocity is driven to
`v_ref = −V·s·sign(sin θ)`, flipping as the rod passes under the pivot, with
`s` tapering it by the energy error. It pumps only while the rod is below the
pivot and coasts above it (there the same Δv would drive energy the wrong
way). A rail guard caps the outward speed at √(2·a·room) so the cart can
always stop before the end stop.

> The earlier law, `v_ref = −V sign(θ̇ cos θ)`, flipped at the *ends* of the
> swing where θ̇ ≈ 0 and relied on tracking lag to pump at all. It needed
> 1.5 m/s and 0.42 m of rail on ideal joints, and ran off the rail with
> friction. The new law does it at 0.72 m/s with friction.

**Balance.** Discrete LQR (`lqrd` at 500 Hz), Bryson weights; the gentlest
gain that still recovers the largest tilt the 1 N limit allows. Latches on
entering |θ| < 12°, |θ̇| < 3 rad/s; releases past 40° and swings back up.

## Results (measured plant, b0 = 0.01, b1 = 1e-4)

| | MATLAB | Simscape |
|---|---|---|
| Swing-up hand-off | 2.426 s | 2.424 s |
| Peak cart travel / speed / force | 0.385 m / 0.721 m/s / 1.0 N | 0.384 m / 0.721 m/s / 1.0 N |
| Balance from 10 / 20 / 25° | ok | ok (θ within 0.03° of MATLAB) |

Balance envelope 30°. The swing-up still works with masses off by ±30 % and
the equivalent length C/B off by ±5 %; the energy margin works from 0.02 to
0.20 of the upright energy and the design sits at 0.11.

## Simscape joint parameters (set by `pend_simscape('plant', p)`)

**Prismatic joint (cart)**

| Parameter | Value |
|---|---|
| Actuation | Force: Provided by Input · Motion: Automatically Computed |
| Sensing | Position, Velocity |
| Spring stiffness | 0 N/m |
| Damping coefficient b0 | 0.01 N/(m/s) |
| Limits | Lower −0.45 m, Upper +0.45 m; stiffness 1e4 N/m, damping 10 N/(m/s), transition 1e-4 m |
| State targets | Position 0 m (High), Velocity 0 m/s (High) |

**Revolute joint (pendulum)**

| Parameter | Value |
|---|---|
| Actuation | Torque: None · Motion: Automatically Computed |
| Sensing | Position, Velocity |
| Spring stiffness | 0 N·m/rad |
| Damping coefficient b1 | 1e-4 N·m/(rad/s) |
| Limits | **Off** (the swing-up goes past ±90°) |
| State targets | Position 5° (High) for swing-up — never exactly 0; 180° ± tilt for balance only · Velocity 0 (High) |

**Elsewhere in the model:** Simulink-PS converter in N; PS-Simulink
converters in m, m/s, rad, rad/s; gravity [0 0 −9.80665]; solver ode23t,
max step 1 ms, rel tol 1e-4; controller at 2 ms behind a Zero-Order Hold.

**Bodies:** the three File Solids compute mass from the STEP geometry at
1000 kg/m³ (cart 19.7 g, pendulum 11.6 g) — placeholders until real masses
are known. If you change them, rerun steps 2–5 of `run_pendulum.m`; the
design follows the measured plant.

## Limits and damping are assumptions

No rig numbers exist yet, so `pend_params.m` sets u_max = 1 N (3 g on this
cart), x_max = ±0.45 m (a 1 m rail less the cart), v_max = 1.5 m/s, and small
realistic damping. Change them there and rerun.

## Using the model

- Open `Simscape/Pendulum.slx` and press Run. On load it adds `Matlab/` to
  the path, on init it loads `S` from `Simscape/pend_S.mat` — unless the
  workspace already has an `S`, which then wins (`clear S` to reload).
- Balance only: `S.swingup = 0` and set the revolute State Target to 180 ± a
  few degrees.
- The run is logged to `sim_log` = [x v θ_s ω_s F mode] at 2 ms; there is a
  Scope on the sensors and force.
- `Pendulum_backup.slx` is the original model, untouched.

## Double inverted pendulum (balance)

`run_double.m` builds `Simscape/DoublePendulum.slx` from a copy of
`Pendulum.slx` (a second copy of the rod, hinged at the tip of the first;
`Pendulum.slx` itself is not touched), measures the plant from it, designs
the controller and runs it in MATLAB and Simscape.

**Plant.** Absolute angles th1, th2 from upright. Six inertial groups:

```
A  = M + m1 + m2          B1 = m1 l1 + m2 L1        B2 = m2 l2
C1 = I1 + m1 l1^2 + m2 L1^2                         C2 = I2 + m2 l2^2
D  = m2 L1 l2
```

Nominal (CAD, 1000 kg/m^3): link 2 = the same rod as the single pendulum,
L1 = 0.3597 m. Same rig limits as the single pendulum (1 N, +-0.45 m).

**Controller.** Discrete LQR at 500 Hz with Bryson weights (x 0.3 m, angles
3 deg, rates 0.8 m/s and 1.5 rad/s), rho chosen as for the single pendulum.
A steady-state Kalman filter reconstructs the six states from the three
encoders [x th1 th2] (0.2 mm, 0.05 deg noise); `S.observer = 0` uses the full
state instead.

**Nominal results (MATLAB, CAD plant).** Open-loop poles +10.61, +5.30,
0, -0.23, -5.47, -11.36 rad/s; non-minimum-phase zeros +4.23 and +9.82 rad/s
from force to cart position; observable from [x th1 th2] but not from the
angles alone. Recovers from both links leaning up to 14 deg (full state),
12.8 deg with the Kalman filter; the top link alone up to 12.8 deg.

The single pendulum's swing-up is not extended to the double pendulum:
balance only.
