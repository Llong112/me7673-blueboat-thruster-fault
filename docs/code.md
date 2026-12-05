# Code

| File | Purpose |
| --- | --- |
| [generate_blueboat_dynamics.py](assets/blueboat-source/generate_blueboat_dynamics.py.txt) | Defines and compiles the nonlinear surge, sway and yaw plant used by the runner. |
| [blueboat.json](assets/blueboat-source/blueboat.json.txt) | Supplies the scored inertia, damping and thruster geometry. |
| [blueboat.py](assets/blueboat-source/blueboat.py.txt) | BlueBoatSurfaceController is the PD baseline (line 16). BlueBoatWallIOFLController implements the nonlinear wall controller (line 117). |
| [blueboat_allocator.hpp](assets/blueboat-source/blueboat_allocator.hpp.txt) | Allocates force and yaw moment, clips each motor command, then applies the selected shaft-power fault. |
| [blueboat_surface_pybind.cpp](assets/blueboat-source/blueboat_surface_pybind.cpp.txt) | Exposes the C++ allocator to the headless experiment. |
| [run.py](assets/blueboat-source/run.py.txt) | Runs one controller case or the complete calibrated suite against the compiled plant. |
| [defaults.json](assets/blueboat-source/defaults.json.txt) | Sets initial state, target distances, power fractions, fault time and integration rate. |
| [measure.py](assets/blueboat-source/measure.py.txt) | Computes RMS error, sustained settling time and squared-thrust effort. |
| [figures.py](assets/blueboat-source/figures.py.txt) | Plots the saved trajectories, scores and motor histories. |
| [report.py](assets/blueboat-source/report.py.txt) | Rebuilds all results tables, figures and CSVs from the saved logs. |

The scored simulator and SimLab revisions are public. The downloadable reproduction kit also includes the patches against their recorded parent revisions. [Simulator commit](https://github.com/Llong112/uvms-simulator_coral/commit/487b427065fdd4335318fa48890211fc5c8bd7d4) · [SimLab commit](https://github.com/Llong112/uvms-simlab_coral/commit/a6025b40690dba4426d5f28a476954ac64909da8) · [Reproduction kit](assets/blueboat-results/reproduction.zip) · [Scored manifest and file hashes](assets/blueboat-results/manifest.json)
