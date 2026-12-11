# Simscape Multibody: swing-up and balance

The working folder is 13 files — exactly what is needed to drive `Pendulum.slx`
from the CAD data file. Nothing has been deleted: `_archive/` holds the
nine-trial linear-control study with its plots and LaTeX source
(`_archive/README_full_project.md` describes it), and the alternative routes to
the plant parameters, should you ever want them:

- `simscape_identify.m` + `swing_period.m` — measure the plant from three short
  experiments instead of taking it from CAD
- `verify_swing_period.m` — one free-swing run to check CAD-derived parameters
- `params_from_cad.m` — type SolidWorks mass properties in by hand

Copy any of them back beside the others and they work as documented.

## Files here

| File | Role |
|---|---|
| `params_from_smimport.m` | Reads the plant out of your `Pendulum_DataFile.m` |
| `params_from_model.m` | Turns `A`, `B`, `C`, `b0`, `b1` into a parameter struct |
| `simscape_setup.m` | Designs the gains for **your** plant, tunes the swing-up, prints the wiring checklist |
| `simscape_controller.m` | Body of the MATLAB Function block |
| `simscape_verify_plant.m` | Confirms the model matches, and finds your angle sign |
| `params_single.m` | The project's design plant, kept as a reference point |
| `dynamics_single.m`, `linear_model_single.m`, `linearize_fd.m`, `rk4_step.m` | Plant model and integration |
| `nominal_design_single.m` | LQR design with Bryson weights and an R sweep |
| `pick.m`, `setup_project.m` | Small helpers |
| `report.pdf` | The written study (source in `_archive/`) |

## The order to do things in

```matlab
Pendulum_DataFile                              % creates smiData
p = params_from_smimport(smiData, 0, 0, 9.80665, [1.0 0.45 1.5], 'y');
out = simscape_verify_plant(t, x, th_s, 1, p)  % checks the plant, gets th_sign
S = simscape_setup(p);                         % design + tune + verify
S.th_sign = out.th_sign;                       % then close the loop
```

The `'y'` says where you mounted the joint — rotation axis along the pendulum
solid's Y, pivot at its origin. Omit it to use the transforms in the data file
instead. The `[1.0 0.45 1.0]` are *your rig's* force, travel and speed limits;
they are not in the CAD and the defaults are for a much bigger machine.

If you would rather measure the plant than trust the CAD, `simscape_identify`
(in `_archive/`) does it from three short experiments — `simscape_setup`'s
header describes them, and it needs no CAD data at all.

Each step prints what it found and whether it is happy. `simscape_setup` ends
with the full block-by-block checklist for the model.

## What transfers from the CAD, and what does not

Mass, centre of mass and the inertia tensor are facts about a part — true
whatever frames you hang it in, so they are worth taking from the data file
even if you ignore everything else in it. **The pivot position and rotation
axis are not.** They depend on how *you* attach the joint, and both `l` and
`I_axis` follow from them. That is what the `mount` argument is for.

One consequence worth knowing for this model: the pendulum part's rod runs
along its own **Z**, and its centre of mass sits 230.2 mm out along that axis.
Attach a revolute joint directly to the solid's reference frame and the
rotation axis *is* Z — the part would spin about its own length instead of
swinging, and gravity would exert no torque at all. The joint's Z has to be
perpendicular to the rod. `params_from_smimport` refuses the degenerate case
rather than quietly returning a plant that cannot fall over.

## Three things about your model specifically

**Your bodies come from CAD at 1000 kg/m³.** All three File Solids use
*Calculate from Geometry* with density 1000, so each body's mass is whatever
its STEP volume implies — almost certainly not the 1.0 kg cart and 0.3 kg rod
the shipped gains were designed for. That is why identification comes first:
the gains have to be designed for the plant you actually built.

**Only three inertial numbers matter.** Write the equations out and `M`, `m`,
`l` and `I` never appear alone — only as

```
A = M + m        total moving mass
B = m·l          cart–pendulum coupling
C = I + m·l²     pendulum inertia about the pivot
```

Two plants with the same `A`, `B`, `C` are the same plant to any controller.
So there are three numbers to find, not four, and no need to separate the cart
mass from the rod mass at all. `params_from_model` reports the *equivalent
point-mass pendulum* — a bob of `B²/C` at `C/B` — which reproduces all three
exactly. `C/B` is the classical equivalent simple-pendulum length.

**Your rig cannot swing up within 1 m/s — it needs about 1.5.** With the CAD
masses (cart 19.7 g, pendulum 11.6 g, A = 31.3 g, pivot-to-COM 230 mm) the
pendulum stalls around 97° from upright at 1 m/s however the pump is tuned,
and reaches the top comfortably at 1.5 m/s — hand-off at 1.63 s, peak travel
0.42 m, which fits a ±0.45 m rail. The classical bang-bang law swings it up
too but wants 6–20 m/s. The 1 m/s figure was a specification for the
coursework plant, which is 42× heavier; it does not transfer. Balancing is
easy either way: a 30° envelope at 500 Hz with as little as 0.25 N.

**Pump gains scale with mass.** `kp`, `kx` and `kbrk` are force per unit of
error, so `simscape_setup` scales them by total mass against the 1.3 kg
reference plant. Unscaled, the project's `kp = 40 N/(m/s)` on a 31 g cart is a
40× stiffer velocity loop than intended and the force saturates end to end.

**The swing-up energy margin is tuned, not guessed.** The pump aims the
pendulum slightly above the upright equilibrium's energy, and the right amount
of "slightly" is whatever friction takes off it on the way up — zero on ideal
joints, ≈0.1 J with the project's damping. `simscape_setup` sweeps it on your
plant at your sample rate and takes the middle of the widest band that works,
then reports how much room the winner has on either side. On the project plant
with ideal joints that is 0.011 J in a band from 0 to 0.025, hand-off at
2.79 s, peak cart speed 0.983 m/s.
