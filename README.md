# 3-RRS Ball-Balancing Platform (simulation)

Modelling and control of a three-servo ball-balancing platform in MATLAB/Simulink (Simscape Multibody).
Simulation only; no physical prototype.

| Circle | Figure-eight |
|---|---|
| [video](media/traj_circle.mp4) | [video](media/traj_eight.mp4) |

## Requirements
- MATLAB R2025a with Simulink, Simscape and Simscape Multibody
- Control System Toolbox (for the scripts)

## Run
1. In MATLAB, set the **current folder to `simulink/`** (the models load CAD parts from `CAD/`).
2. Open a model and press Run.

| Model | Controller | Stop time |
|---|---|---|
| `ballancemachine.slx` | initial PID (30, 0, 20) | 10 s |
| `ballancemachine_PID.slx` | PID (60, 20, 40), Ackermann | 10 s |
| `ballancemachine_LQR.slx` | LQR gains (59.4, 20, 38.2) | 10 s |
| `ballancemachine_PID_traj.slx` | PID, trajectory tracking | 40 s |

For the trajectory model, set `mode` in the `traj` function block: 1 = circle, 2 = figure-eight.

## Results
| Test | Result |
|---|---|
| Release 60 mm off centre, PID | overshoot 10.7 mm, within 1.2 mm after 7.4 s |
| Release 60 mm off centre, LQR | overshoot 11.8 mm, within 1.2 mm after 7.3 s |
| Circle, R = 50 mm, 0.5 rad/s, PID | RMSE 2.2 mm |
| Figure-eight, PID | RMSE 3.5 mm |

## Folders
- `simulink/` models and STEP parts
- `scripts/` controller design (`design_pid_lqr.m`, `simulate_lqr.m`) and plots (`plot_report_figures.m`)
- `python/` geometry visualisation (`pip install -r requirements.txt`, then `python balancer.py`)
- `geogebra/` inverse kinematics construction
- `docs/` LaTeX report and block diagrams

## Credits
- Servo model `simulink/CAD/mg996R_v2.step`: based on "MG996R Servo" from the GrabCAD Community Library,
  https://grabcad.com/library/mg996r-servo-3. Author: PENNEL Patrice. It belongs to the author and is used here
  for non-commercial, educational purposes.
