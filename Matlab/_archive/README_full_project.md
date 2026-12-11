# Linear Control of the Inverted Pendulum on a Cart

A linear-control study of the single inverted pendulum: modelling and
linearization, open-loop structure, state feedback by pole placement and by
LQR, state estimation, LQG with loop transfer recovery, reference tracking with
integral action, and validation of the whole thing on the nonlinear plant.

Requires MATLAB with the **Control System Toolbox**. It also runs unmodified
under GNU Octave (with the `control` package), which is how every number in
this project was verified.

## How this is organized

**One file per trial.** Each `trialN_*.m` is a complete, self-contained
experiment: run it on its own, read its printout, look at the PNG it saves.
There is no ordering dependency and nothing is passed between trials through
files — the shared designs (the nominal LQR gain, the observer, the Kalman
filter) are recomputed on demand by `nominal_*.m`, which costs milliseconds.
`run_all_trials.m` runs all nine in about five minutes if you want the lot.

**Animation.** Trials 8 and 9 end by playing the motion on screen — the
recovery from the largest survivable tilt, and the full swing-up. Both use
`animate_single.m`, which draws with plain handle graphics, writes no files and
needs no toolbox.

The cart runs on an elevated rail, as a real rig does, so the rod can hang
below the track; the red blocks are the ±1.2 m end stops, drawn when they fall
inside the view. The orange arrow is the applied force, scaled so a full arrow
is 6 N — **it turns red while the actuator saturates**, which is the most
useful thing to watch, since saturation is what ends the operating envelope.
The blue arrow is cart velocity on the same scale against 1 m/s, the wheels
turn at the true rolling rate, and a faint arc at the pivot shows θ measured
from the upward vertical. Underneath, three strips (tilt, cart speed, force)
show the whole run in grey with the part already played in colour and a marker
at *now*; the speed and force strips carry shaded bands beyond their limits, so
a violation shows up as the trace entering the band.

Each trial has `ANIMATE = true` on the third line; set it to `false` to skip.
To animate any other trajectory yourself:

```matlab
animate_single(t, Z, p, 'title', 'my run', 'speed', 1, 'u', U, 'mode', M)
```

where `Z` is the `n×4` state history `[x theta xdot thetadot]`. `'u'` draws the
force as an arrow on the cart, `'mode'` colours the rod green once the linear
controller has taken over, and `'speed'` is the playback rate relative to real
time. Only enough samples are drawn to hit 30 fps, so the 1 ms integration step
does not slow playback down.

Everything they share — the plant model, the linearization, the margin
calculation — lives in a handful of library functions, so there is exactly one
definition of the plant rather than eight slightly different ones.

## The trials

| File | Question it answers |
|---|---|
| `trial1_model_and_linearization.m` | Is the model right, and **where does the linear approximation stop being honest**? |
| `trial2_openloop_analysis.m` | Poles, controllability, observability, transmission zeros |
| `trial3_pole_placement.m` | What does choosing the closed-loop poles cost? |
| `trial4_lqr_design.m` | LQR, Bryson weights, the trade-off curve, and the guaranteed margins |
| `trial5_observer_design.m` | Estimating the velocities; the separation principle |
| `trial6_lqg_kalman.m` | LQG, the margins it loses, and recovering them with LTR |
| `trial7_tracking_integral.m` | Moving the cart to a target without steady-state error |
| `trial8_nonlinear_validation.m` | Does any of it survive the real plant? |
| `trial9_swingup.m` | Getting the pendulum up there in the first place, within 1 m/s |

## Library

| File | Role |
|---|---|
| `params_single.m` | **The single source of truth** for the physical parameters |
| `dynamics_single.m` | Nonlinear equations of motion |
| `linear_model_single.m` | State-space model about upright, with selectable outputs |
| `linearize_fd.m` | Finite-difference linearization (no Symbolic Toolbox needed) |
| `energy_single.m` | Total mechanical energy (used by the model check) |
| `rk4_step.m`, `sim_openloop.m` | Fixed-step integration helpers |
| `closed_loop_single.m` | Saturated closed-loop dynamics for `ode45` |
| `loop_margins.m` | Gain/phase margin and peak sensitivity, by direct frequency sweep |
| `swingup_pump.m`, `swingup_run.m` | Speed-bounded swing-up law and its simulation harness |
| `swingup_controller_single.m` | The classical bang-bang law, kept for comparison |
| `nominal_design_single.m` | The nominal LQR balance design (Bryson weights + R sweep) |
| `nominal_observer_single.m` | The nominal Luenberger observer gain |
| `nominal_kalman_single.m` | The nominal Kalman filter gain and noise intensities |
| `kalman_gain.m` | Filter Riccati solve with fallbacks (see its header for why) |
| `animate_single.m` | On-screen animation of a cart-pendulum trajectory |
| `simscape_setup.m` | Gains + parameters for a Simscape Multibody model, and the wiring checklist |
| `simscape_controller.m` | Body of the MATLAB Function block: swing-up, catch, balance |
| `simscape_verify_plant.m` | Checks a Simscape model against this one, and finds its angle sign |
| `pick.m` | Tiny `pick(cond,a,b)` helper so the trials run in MATLAB *and* Octave |
| `setup_project.m` | No-op in MATLAB; loads the Octave package if run there |

## The plant

Cart 1.0 kg, pendulum 0.3 kg, length 0.6 m, force limit ±6 N (47% of the
system's own weight). θ is measured from the **upward vertical**: θ = 0 is
upright, θ = π is hanging.

## What the trials establish

**The open loop is unstable at +5.12 rad/s** — the tilt doubles every 135 ms.
That number sets the pace for everything else.

**Measuring only the pendulum angle leaves the cart position unobservable**
(rank 3/4). This is structural, not numerical: the first column of A is all
zeros, so nothing in the dynamics depends on where the cart is. The rig needs a
cart-position sensor, not just an angle encoder.

**The cart-position output is non-minimum phase** (zero at +4.68 rad/s).
Commanded to move +0.20 m, the closed loop first travels 6.4 mm the *wrong way*.
No choice of weights removes it, and asking for faster tracking makes it deeper
— it belongs to the plant, not the design.

**LQR's robustness guarantee is real, and verified here**: every design in the
sweep has ≥60° phase margin and peak sensitivity ≤1. Pole placement offers no
such thing — one of its designs came in at 45° and 1.9.

**That guarantee does not survive the observer.** LQG drops to 39° phase margin
and 1.55 peak sensitivity. This is Doyle's 1978 result, reproduced on this
plant. Loop transfer recovery brings it back to 59°, at 15× the RMS control
effort — the bargain in one table.

**Integral action earns its place**: a 0.5 N disturbance leaves a 79 mm
steady-state position error under plain state feedback and 0.000 mm with an
integrator, and it absorbs a 15% model error just as completely.

**The honest operating envelope is ±20° of tilt**, and what limits it is
*actuator saturation*, not the curvature of sin θ — the linear model is still
good to a few percent out there.

**Sample rate is set by phase, not by the rule of thumb.** The loop survives
down to 10 Hz, far slower than "several samples per doubling time" would
suggest, and fails at 5 Hz — precisely where the zero-order hold's phase cost
(w_c·T_s/2) exceeds the 63° of margin the design has. Run the real loop at
200 Hz, where the hold costs 2°.

**The swing-up is the one nonlinear piece, and the cart-speed limit dominates
it.** The classical Astrom-Furuta bang-bang law swings up fine but needs
1.71 m/s — 71% over the 1 m/s limit. Damping the cart to slow it down destroys
the swing-up entirely, at every setting: that term fights the very cart motion
the pump depends on.

The fix comes from the energy equation, `dE/dt = -l m cos(theta) thetadot xddot`
— energy enters through cart **acceleration**, not cart speed. Commanding the
cart *velocity* to a square wave that flips with the pendulum phase bounds the
speed by construction while still delivering a large acceleration at each flip.
That reaches upright with a peak of **1.005 m/s**.

Two things worth noting about that result. The catch gain had to be relaxed from
the trial-4 regulator (R×10 → R×300): the fast regulator catches the same
hand-off using 1.14 m/s, so the speed limit constrains the *linear* design too —
the two phases cannot be tuned independently. And the margin is nil: a 1.00 m/s
reference swings up, 0.99 does not. This plant needs essentially the entire
speed budget, so a slower cart would need a stronger motor or a longer pendulum.

## Driving a Simscape Multibody model

Three files bridge this controller to a Simscape model with a prismatic joint
(cart) and a revolute joint (pendulum).

1. **Check the plant first.** Disconnect the controller, drive the prismatic
   joint with a constant 1 N from hanging rest, log `t`, the prismatic
   position and the revolute angle for ~1.5 s, then run
   `simscape_verify_plant(t, x, th_s, 1)`. It reports the `th_sign` your model
   needs and whether the Simscape plant is numerically the same plant these
   gains were designed on. Do not skip this: a wrong angle sign drives a
   correct controller into the floor, and it cannot be determined by looking
   at the model.
2. **`simscape_setup('ideal')`** puts the gains and pump parameters in `S` and
   prints the full wiring checklist — joint actuation and sensing settings,
   state targets, converter units, solver, block sample time.
3. **`simscape_controller.m`** is the body of a MATLAB Function block taking
   `(x, v, th_s, w_s, S)` and returning `(F, mode)`. Set `S` to *Parameter*
   scope in the block's data editor.

Two things are worth knowing before you wire it up.

**Your ideal joints are the good case, not a compromise.** The balance
controller is indifferent — it recovers 20° at every rate from 1 to 10 ms with
or without friction. The swing-up is not: the law shipped in trial 9 pumps
energy without ever stopping, and on the nominal plant it is *friction* that
bleeds off the excess so the pendulum arrives at the top nearly stationary.
Remove the friction and the pendulum sails through the catch window and keeps
spinning — the cart ran to 2.7 m in test. The Simscape controller therefore
uses a tapered pump with an explicit energy target, which on ideal joints
swings up in 4.2 s at a peak 0.985 m/s and 0.49 m of travel — better than the
original on every count, and identical at every sample rate tested. The energy
margin `S.Eov` covers what friction costs on the way up: 0.015 J for ideal
joints, ≈0.10 J if you give the joints the project's damping.

**Run the controller at 500 Hz** (`0.002` block sample time). 1 ms to 10 ms
were all verified; 200 Hz is the rate trial 8 recommends for the balance loop
on its own.

## A note on scope

Trials 1–8 are linear throughout: every controller is designed on the linearized
model and validated afterwards against the nonlinear one. Trial 9 is the
exception and is explicitly nonlinear — it exists because the linear designs
have a ±20° envelope and the pendulum starts at 180°.
