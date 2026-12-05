# Code

| File | Purpose |
| --- | --- |
| [generate_blueboat_dynamics.py](assets/blueboat-source/generate_blueboat_dynamics.py.txt) | Defines and compiles the nonlinear equations for surge, sway, and yaw used in the runs. |
| [blueboat.json](assets/blueboat-source/blueboat.json.txt) | Gives the inertia, damping, and thruster geometry used in the scored runs. |
| [blueboat.py](assets/blueboat-source/blueboat.py.txt) | Implements the PD baseline in `BlueBoatSurfaceController` (line 16) and the nonlinear wall controller in `BlueBoatWallIOFLController` (line 117). |
| [blueboat_allocator.hpp](assets/blueboat-source/blueboat_allocator.hpp.txt) | Splits the force and yaw moment between the motors, clips each request, then applies the power loss on the selected side. |
| [blueboat_surface_pybind.cpp](assets/blueboat-source/blueboat_surface_pybind.cpp.txt) | Lets the Python experiment call the C++ thrust allocator. |
| [run.py](assets/blueboat-source/run.py.txt) | Runs one case or the full suite, including calibration, with the compiled boat model. |
| [defaults.json](assets/blueboat-source/defaults.json.txt) | Sets the initial state, target distances, motor power fractions, fault time, and integration rate. |
| [measure.py](assets/blueboat-source/measure.py.txt) | Calculates RMS error, settling time, and squared-thrust effort from each run. |
