# Swing-Up and Balance Control of a Cart–Pendulum, with an Extension to the Double Inverted Pendulum

EE 550 Linear Control Systems: course project.

Two controllers, built with the tools of linear control and run on a Simscape Multibody model made from CAD:
- **Single pendulum:** an energy-based swing-up from hanging, then LQR balance at the top.
- **Double inverted pendulum:** LQR balance with a Kalman filter, from three encoders.

## Repository layout

| Folder | Contents |
|---|---|
| [`Matlab/`](Matlab/) | All MATLAB code: model, linearisation, LQR / Kalman design, controller, simulation, animation, Simscape interface. See [`Matlab/README.md`](Matlab/README.md) for each file and for the results. `_archive/` holds the earlier nine-trial study. |
| [`Simscape/`](Simscape/) | Simulink / Simscape Multibody models `Pendulum.slx` and `DoublePendulum.slx`, the saved controller structures (`pend_S.mat`, `dpend_S.mat`), and the Simscape Multibody Link export of the CAD (`SW_LINK/`). |
| [`CAD/`](CAD/) | SolidWorks parts and assembly, with STEP files for the cart, rod and pendulum. |
| [`Media/`](Media/) | Simulation videos and stills (MATLAB animations and Simscape Mechanics Explorer). |

## Running it

Requires MATLAB R2025b with Simulink, Control System Toolbox and Simscape Multibody.

1. Open MATLAB in the `Matlab/` folder.
2. Run `run_pendulum.m` for the single pendulum (swing-up and balance). It identifies the plant from `Simscape/Pendulum.slx`, designs the controller, simulates and animates it in MATLAB, installs it in the model and runs the model.
3. Run `run_double.m` for the double inverted pendulum (balance).

Both scripts can be run section by section. After step 2, `Simscape/Pendulum.slx` also opens and runs on its own.
