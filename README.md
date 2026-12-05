# Injecting Virtual Motor Faults into a 3-Degree-of-Freedom Surface Vessel

This submission compares a PD waypoint controller and a nonlinear wall controller under matched healthy and single-motor fault conditions. All 30 scored approaches settled. At the 2 m target with port power at 50%, PD settled in 21.15 s and the nonlinear controller in 13.97 s.

[Results table](docs/results-and-comparison.md#matched-runs-at-2-m) · [Error versus time, Figure 1](docs/assets/blueboat-results/wall-approach.png) · [Per-run metrics](docs/assets/blueboat-results/metrics.csv) · [References](https://llong112.github.io/me7673-blueboat-thruster-fault/references/) · [References in this checkout](docs/references.md)

## Quick Start

### Regenerate the figures and tables from saved logs

Run in Bash on Ubuntu 24.04 (Python 3.12). The report uses NumPy 1.26.4 and Ubuntu’s Matplotlib 3.6.3. It reads the archived samples and manifest and writes all three figures, CSV tables and the Results page to a separate directory. This path requires no ROS installation.

```bash
sudo apt-get update
sudo apt-get install -y git python3-venv python3-matplotlib
git clone --depth 1 https://github.com/Llong112/me7673-blueboat-thruster-fault.git submission
cd submission
SUBMISSION="$PWD"
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install numpy==1.26.4 -r requirements-docs.txt
python experiments/blueboat/report.py --from docs/assets/blueboat-results --docs reproduced
python -m mkdocs build --strict
```

Open `reproduced/results-and-comparison.md` for the tables and `reproduced/assets/blueboat-results/` for the PNGs and CSVs. The website uses MkDocs 1.6.1 and markdown-katex 202406.1035. [Site dependency manifest](requirements-docs.txt)

### Build the workspace for new simulations

Start from the checkout and activated environment above on an x86-64 Ubuntu 24.04 machine with ROS 2 Jazzy Desktop and the ROS development tools installed. The scored run used Python 3.12.3 and CasADi 3.8.1. Use a new workspace for this checkout. The submission branches contain the scored changes, including the allocator’s Python binding. [ROS setup and simulator prerequisites](https://github.com/Llong112/uvms-simulator_coral/blob/487b427065fdd4335318fa48890211fc5c8bd7d4/README.md#step-2-install-ros-2-jazzy-desktop)

```bash
source /opt/ros/jazzy/setup.bash
source "$SUBMISSION/.venv/bin/activate"
WS="$HOME/me7673_ws"
mkdir -p "$WS/src" "$WS/tools"
sudo apt-get install -y git-lfs cmake build-essential pkg-config pybind11-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev ros-jazzy-tf-transformations
git lfs install
git clone --depth 1 --branch me7673-submission https://github.com/Llong112/uvms-simulator_coral.git "$WS/src/uvms-simulator"
git clone --depth 1 --branch me7673-submission https://github.com/Llong112/uvms-simlab_coral.git "$WS/src/uvms-simlab"
git -C "$WS/src/uvms-simulator" checkout --detach 487b427065fdd4335318fa48890211fc5c8bd7d4
git -C "$WS/src/uvms-simlab" checkout --detach a6025b40690dba4426d5f28a476954ac64909da8
git -C "$WS/src/uvms-simulator" lfs pull
git clone --depth 1 --branch 3.8.1 https://github.com/casadi/casadi.git "$WS/tools/casadi"
cmake -S "$WS/tools/casadi" -B "$WS/tools/casadi-build" -DCMAKE_BUILD_TYPE=Release -DWITH_EXAMPLES=OFF
cmake --build "$WS/tools/casadi-build" --parallel 2
sudo cmake --install "$WS/tools/casadi-build"
sudo ldconfig
python -m pip install casadi==3.8.1 scipy==1.14.1
cd "$WS"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update
rosdep install --from-paths src --ignore-src -y --skip-keys "casadi uvms_controller tf2_broadcaster"
colcon build --base-paths src --packages-up-to simlab ros2_control_blue_reach_5 --cmake-args -DUVMS_BUILD_DOCS=OFF
source "$WS/install/setup.bash"
cd "$SUBMISSION"
```

### Run the healthy comparison or the full suite

The batch runner uses the sourced ROS packages and advances the plant directly. Both healthy runs start at rest 5 m from the wall with a 10° heading error and use the scored gain scale of 0.85. Separate output directories preserve each controller’s logs.

```bash
python experiments/blueboat/run.py case --controller PD --target 2 --condition healthy --scale 0.85 --out runs/healthy-PD
python experiments/blueboat/run.py case --controller IOFL --target 2 --condition healthy --scale 0.85 --out runs/healthy-IOFL
python experiments/blueboat/run.py suite --out runs/suite
python experiments/blueboat/report.py --from runs/suite --docs reproduced-suite
```

## AI use and contributions

I used ChatGPT and OpenAI Codex to help build the project page, generate the LaTeX code for my equations, automate the simulation runs, and generate graphs from the simulation logs. I specified the wall-inspection objective, chose to vary the desired stopping distance, and selected separate port and starboard fault cases at 75% and 50% remaining motor power.

## Original project proposal

## Goal

**When one BlueBoat thruster loses effectiveness, how does the choice of controller affect inspection accuracy, recovery time, and required thrust?**

I’ll have the boat approach a straight virtual wall, stop at a chosen gap, and keep its bow facing the wall.

## Simulator

BlueBoat’s two thrusters push the surface boat forward when their thrusts add and turn it when their thrusts differ. Neither points sideways, but the hull can drift sideways.

$(x,y,\psi)$ gives position and heading. The body velocities are forward speed $u$, sideways speed $v$, and yaw rate $r$. I use this simulated state and a known wall to design the controllers and test the fault.

## Two Errors

- **Distance error** is the shortest distance from the boat’s position to the wall. Positive means too far away.
- **Heading error** is the shortest signed angle from the desired direction to the bow. Counterclockwise is positive when viewed from above.

**How do I know $\psi_{\mathrm{face}}$?** I choose the wall and approach side. If the wall is at $x=0$ and I approach from $x<0$, I face it by pointing along $+x$, perpendicular to the wall, so $\psi_{\mathrm{face}}=0$. At any point along $x=-d^*$.


## Lyapunov candidate

“The boat can pass through the correct distance while it is still moving toward the wall.” As in the spring example from the lecture, I need both displacement and speed.

$$
V_d = \tfrac12 k_d e_d^2 + \tfrac12 \dot e_d^2
$$

“The bow can pass through the correct heading while the boat is still turning.” As in the pendulum example, I need both angle and angular speed.

$$
V_\psi = k_\psi(1-\cos e_\psi) + \tfrac12 r^2
$$

The term $1-\cos e_\psi$ is zero when aligned, including after a full turn. The weight $w$ sets heading’s share of the candidate.

$$
V = V_d + w V_\psi, \qquad k_d,k_\psi,w > 0
$$

## Controller Testing 

With **input–output feedback linearization**, I’ll use the boat model to choose forward force and yaw torque so each error behaves like a damped system. A simpler **proportional–derivative (PD) controller** will request force and torque directly from the same errors and their rates.

I’ll first check the healthy case. Near the wall-facing heading and within motor limits, can I show that $V$ decreases during the approach and that both errors settle to zero?

I’ll inject the fault after the simulator splits the force and torque requests between the motors and limits each command. Port will deliver its limited thrust times $\alpha$. Starboard will deliver its full limited thrust.

**Fault-rule illustration.** If both motors are asked for 5 N and $\alpha=0.5$, port will deliver 2.5 N and starboard will deliver 5 N. Forward push will fall from 10 N to 7.5 N, and the imbalance will create an unintended turn.

## What evidence will answer my question?

| Port effectiveness | Starts I’ll test with both controllers |
| --- | --- |
| 1.00 (healthy) | Near the target facing the wall, and farther away at an angle |
| 0.75 (partial loss) | Same two starts |
| 0.50 (partial loss) | Same two starts |

Both controllers will get the same starting pose and velocity, target, motor limits, and run duration. For each start, I’ll pick one fault time during powered approach and mark that instant in every run.

- **Path.** I’ll plot the top-down boat path with the wall and the target-gap line.
- **Accuracy and recovery.** I’ll plot both errors over time with the fault instant marked and compare the post-fault RMS error for each. I’ll time recovery from the fault until both errors stay within my proposed tolerances (5 cm and 5°) for the rest of the run. If a controller never recovers, I’ll report that explicitly.
- **Thrust demand.** I’ll plot commanded and delivered thrust for each motor and compare peak absolute commanded thrust between controllers.
