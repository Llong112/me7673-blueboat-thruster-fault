# Reproducing the BlueBoat wall-inspection comparison

The experiment runs the installed Surface (PD) and WallIOFL controller classes, the C++ BlueBoat allocator, and the installed CasADi function BlueBoatNext_reg. The batch process advances simulation time directly. ROS transport, RViz and rendering are outside the scored loop. The active interactive planner chooses exactly one controller and publishes its body wrench. The simulator inputs are north–east coordinates and forward–starboard body velocities.

## On the configured machine

Use Bash. In each terminal, activate the same environment and overlay. The commands below use the website checkout containing this file.

```bash
source /opt/ros/jazzy/setup.bash
source ~/uvms_venv/bin/activate
source ~/ros_ws/install/setup.bash
cd ~/me7673-blueboat-pages
```

To open the normal interactive workflow with one simulated BlueBoat:

```bash
ros2 launch ros2_control_blue_reach_5 robot_system_multi_interface.launch.py \
  task:=interactive sim_robot_count:=1 sim_robot_types:=blueboat \
  use_vehicle_hardware:=false use_manipulator_hardware:=false
```

In a second sourced terminal select one controller. The sole boat has backend index 0 and prefix robot_1_. The same choices are in the RViz vehicle marker’s Robot Control → Controller menu.

```bash
ros2 service call /backend/robot_command simlab/srv/BackendRobotCommand \
  "{robot_index: 0, command: set_controller, name: WallIOFL}"
# Or select the existing PD controller:
ros2 service call /backend/robot_command simlab/srv/BackendRobotCommand \
  "{robot_index: 0, command: set_controller, name: Surface}"
```

The wall controller uses a fixed wall. It reads the north/east coordinates of a point on the wall, the water-to-wall heading in radians clockwise from north, and a positive stopping distance in metres. Set these on the interactive node, then enable feedback. For PD, place its stationary target on the wall normal through the boat’s initial position at the desired gap using the normal vehicle target workflow. Use Plan & Execute for a planned reference. The batch comparison gives PD the final stationary waypoint directly. For the wall controller, release-and-hold enables its feedback on the configured wall.

```bash
ros2 param set /interactive_controller robot_1_wall_iofl.wall_north 0.0
ros2 param set /interactive_controller robot_1_wall_iofl.wall_east 0.0
ros2 param set /interactive_controller robot_1_wall_iofl.wall_heading 0.0
ros2 param set /interactive_controller robot_1_wall_iofl.distance 2.0
ros2 service call /backend/robot_command simlab/srv/BackendRobotCommand \
  "{robot_index: 0, command: set_controller, name: WallIOFL}"
ros2 service call /backend/robot_command simlab/srv/BackendRobotCommand \
  "{robot_index: 0, command: release_and_hold}"
```

Interactive defaults are the documented PD gains and the theoretical IOFL gains. The suite supplies calibrated gains to the very same classes. To launch with a motor fault, set BLUEBOAT_PORT_POWER=0.5 or BLUEBOAT_STARBOARD_POWER=0.5 in the launch environment. The other motor defaults to 1. BLUEBOAT_FAULT_ONSET defaults to 1 simulation second after the surface profile starts integrating, including held time; a hardware simulation reset restarts this clock. BLUEBOAT_POWER_EXPONENT defaults to 2/3. Leave both powers at 1 for healthy operation. Power means modeled shaft power at the same signed, clipped command.

## One specified run and all scored runs

Run one 2 m IOFL trial with the port motor at 50% modeled shaft power. Scale 0.85 reproduces the frozen scored gains. Use PD for the identical comparison. Keep single cases and the suite in separate output directories.

```bash
python experiments/blueboat/run.py case --controller IOFL --target 2 --condition port50 \
  --scale 0.85 --out /tmp/blueboat-single
python experiments/blueboat/run.py suite --out /tmp/blueboat-suite
python experiments/blueboat/report.py --from /tmp/blueboat-suite --docs docs
```

The editable defaults are in defaults.json. Use --config PATH to supply a different run configuration. The publication template describes the specified experiment design; review its interpretation when running a different design. Single-case condition names are healthy, port75, port50, starboard75 and starboard50. Trials begin from independently initialized hull and controller states. The speed, current and external load baseline is zero. Integration and control use 1/150 s. The virtual wall is inspection geometry; it applies no contact force.

## Regenerate from existing logs

These commands do not run either controller. They regenerate the scored and calibration metrics, paired contrasts, all three PNGs, downloads and the results page. Activate the simulation environment first for NumPy and Matplotlib. Launch the preview only if its existing service is stopped.

```bash
python experiments/blueboat/report.py --from docs/assets/blueboat-results --docs docs
.venv/bin/python -m mkdocs build --strict
.venv/bin/python -m mkdocs serve --dev-addr 127.0.0.1:8000
```

Open http://127.0.0.1:8000/me7673-blueboat-thruster-fault/results-and-comparison/ . For a standalone reproduction kit, run its scripts from the extracted directory and pass the desired docs directory explicitly.

## Inputs and provenance on a fresh checkout

Build the simulator forks using the simulator README prerequisites for ROS Jazzy, CasADi, the Python planner dependencies and Git LFS. Use the pinned base revisions below. The kit contains the exact local source patches because the simulator and controller live in separate repositories. Apply the patches only to clean checkouts at those base revisions. The configured workspace above already includes these changes.

```bash
KIT="$PWD/experiments/blueboat"
WS=~/blueboat_ws
mkdir -p "$WS/src"
git clone https://github.com/Llong112/uvms-simulator_coral.git "$WS/src/uvms-simulator"
git clone https://github.com/Llong112/uvms-simlab_coral.git "$WS/src/uvms-simlab"
git -C "$WS/src/uvms-simulator" checkout 5a70a33e49f7e342523591385f95a5394f35442a
git -C "$WS/src/uvms-simlab" checkout fa66d0c59564528aafda4bed54fdf2097a760276
git -C "$WS/src/uvms-simulator" lfs pull
gzip -dc "$KIT/simulator.patch.gz" | git -C "$WS/src/uvms-simulator" apply -
gzip -dc "$KIT/simlab.patch.gz" | git -C "$WS/src/uvms-simlab" apply -
cd "$WS"
colcon build --packages-up-to simlab ros2_control_blue_reach_5 --cmake-args -DUVMS_BUILD_DOCS=OFF
source install/setup.bash
```

Use the Python environment used to build the overlay, with NumPy and Matplotlib available. The original local commits are 487b427 (simulator) and a6025b4 (SimLab). The manifest includes the installed profile, plant and allocator hashes, controller source hash, runner and configuration hashes, versions and run parameters.

## Logs and scoring

logs.zip contains one NumPy archive per trial under scored/, calibration/ or diagnostics/. Each archive contains a float64 samples matrix plus a JSON metadata string describing its columns, controller, gains, settings and fallback reasons. Read it with numpy.load and allow_pickle=False. The left-endpoint controls apply until the next timestamp. The terminal row records the final state and carries the last held input; its timing is undefined. Every measured controller update has one timing observation. A valid stationary waypoint reference is supplied to both classes. IOFL uses its configured wall. PD retains its native course guidance, force/moment caps and stationary-waypoint switch.

- t is simulation time in seconds. x and y are north/east metres. psi and theta are heading and wrapped heading error in radians. u and v are m/s in the body frame and r is rad/s. distance and ed are metres.
- fx_cmd and mz_cmd are the controller body requests in N and N·m. req, lim and del are requested, clipped and delivered signed newtons with p/s for port/starboard. rho is the modeled remaining shaft-power fraction and gamma is the delivered-thrust fraction. fx and mz are the applied body force and moment.
- clip_p and clip_s record demand beyond a motor limit on each interval. fallback indexes the reason in the metadata (zero means normal). update_us is wall-clock microseconds for the controller call alone. Hardware, system load, and library versions influence timing.
- Settling is measured from the 1 s marker and requires the distance, heading, planar speed and yaw-rate tolerances to persist through the last sample, with at least 2 s remaining. Unreached is retained in the denominator. RMS uses trapezoidal time integration of squared error from 1–30 s. Effort and clipping use exact left-held interval lengths over 0–30 s. Final signed errors and minimum wall distance use the simulated reference point. Paired CSV differences are the named run minus the comparison run.
- Calibration considers scales 1, 0.85 and 1.15. For PD, position and speed gains and yaw damping scale linearly; heading gain scales quadratically. For IOFL both stiffness gains scale quadratically and both damping gains linearly. Both controllers use the same healthy calibration starts, tolerance test and effort tiebreaker. Diagnostics check healthy allocator/plant equivalence, signed one-sided delivery, the 1 m analytic sign check, mirrored fault histories, and logged zero-command fallback at a 90° heading error.
