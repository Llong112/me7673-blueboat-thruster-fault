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
