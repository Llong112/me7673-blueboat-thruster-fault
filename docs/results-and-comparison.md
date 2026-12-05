# Results and Comparison

I tested both controllers at each target gap (1, 2, 3 m). **30 of 30 scored runs settled.** The matched table and the time histories show the 2 m runs. Figure 2 compares settling time and overshoot across all tested distances.

The boat had to come to rest at the selected perpendicular gap with its bow facing the wall. It could stop anywhere along the wall. With healthy motors at 2 m, the nonlinear controller (input–output feedback linearization, IOFL) settled sooner and finished closer to the target than the proportional–derivative (PD) controller. IOFL requested **1.95 times as much squared-thrust effort** as PD.

## Matched runs at 2 m

With the port motor at 50% power, IOFL settled in 13.97 s and PD in 21.15 s. Each pair started at the same position, heading, and velocity. I measured root-mean-square (RMS) error from 1 to 30 s, including the approach. I counted settling time from the 1 s marker and integrated squared requested thrust over the full run. [Error versus time, Figure 1](assets/blueboat-results/wall-approach.png) · [Complete scored metrics (CSV)](assets/blueboat-results/metrics.csv)

| Motor condition | Controller | Distance RMS (m) | Heading RMS (°) | Settling (s) | Requested effort (N²·s) |
| --- | --- | ---: | ---: | ---: | ---: |
| Healthy | PD | 1.081 | 1.79 | 14.45 | 43.37 |
| Healthy | IOFL | 0.785 | 2.62 | 11.30 | 84.38 |
| Port 50% | PD | 1.132 | 8.72 | 21.15 | 73.39 |
| Port 50% | IOFL | 0.829 | 6.19 | 13.97 | 97.70 |
| Starboard 50% | PD | 1.130 | 9.37 | 21.11 | 72.73 |
| Starboard 50% | IOFL | 0.830 | 8.94 | 14.39 | 99.92 |

With healthy motors, switching from PD to IOFL reduced distance RMS error from 1.081 to 0.785 m and increased heading RMS error from 1.79° to 2.62°. With port power at 50%, IOFL reduced heading RMS error from 8.72° to 6.19° and increased requested effort from 73.39 to 97.70 N²·s.

## Experiment setup

I compared the controllers in **15 matched pairs**. At each target distance I tested the five motor conditions in the table. Every scored approach began at rest 5 m from the wall. The bow pointed 10° clockwise from the wall normal, and the initial along-wall displacement was zero. In north–east coordinates, the wall was at north = 0 and the desired heading was north. I put the PD waypoint on the wall normal through the starting position.

| Motor condition | Port power remaining | Starboard power remaining |
|---|---:|---:|
| Healthy | 100% | 100% |
| Port at 75% | 75% | 100% |
| Port at 50% | 50% | 100% |
| Starboard at 75% | 100% | 75% |
| Starboard at 50% | 100% | 50% |

The percentages describe **modeled shaft power remaining** relative to a healthy motor at the same signed, clipped thrust command. The allocator takes thrust in newtons. In the fixed-coefficient propeller model, thrust magnitude scales with shaft speed squared and shaft power with shaft speed cubed. I therefore multiplied the affected motor’s clipped thrust by the power fraction raised to the two-thirds power. The multipliers were **0.8255 at 75% power** and **0.6300 at 50% power**. The sign stays the same in forward and reverse. The model has no calibrated electrical-power measurement.

Each fault began at 1 s and stayed on through 30 s. I used the same 1 s marker to score the healthy runs.

I ran the installed BlueBoat plant with the selected SimLab controller and the C++ thrust allocator used by ROS. The headless runner updated the controller and physics at 150 Hz. Both controllers read the simulated pose and body velocity in still water, with zero external load and no added measurement noise. Neither controller had access to the motor condition. The allocator split each force and moment request between the motors, clipped each request at ±10 N, applied the loss to the affected side, and used the two delivered thrusts to calculate the force and yaw moment on the hull. [BlueBoat force balances](theory-and-methods.md#deriving-the-equations-of-motion)

**Calibration selected gain scale 0.85 for PD and 0.85 for IOFL.** I tried three scales per controller on two separate healthy approaches. One went from 4.5 m to 1.5 m with an initial heading error of −6°. The other went from 5.5 m to 2.5 m at +12°. Scale 1 used the documented PD gains or the IOFL design gains from the proof. I ranked each scale by the number of sustained stops, then by the lowest mean squared-thrust effort among ties. I fixed the winning gains before the scored runs. [Calibration scores (CSV)](assets/blueboat-results/calibration.csv)

| Gain scale | PD stops / mean effort | IOFL stops / mean effort |
| --- | --- | --- |
| 1 | 2/2 · 49.7 N²·s | 2/2 · 115.2 N²·s |
| 0.85 | 2/2 · 43.3 N²·s | 2/2 · 84.2 N²·s |
| 1.15 | 2/2 · 56.0 N²·s | 2/2 · 154.3 N²·s |

PD used gains of 0.425 for position, 17 for speed, 2.89 for heading, and 1.7 for yaw-rate damping. It steers toward the waypoint and reduces its requested forward speed as heading error increases, with a speed cap of 0.4 m/s. Within 0.10 m of the stationary waypoint, including the boundary, PD requests zero forward speed and the final bow heading. IOFL regulates the perpendicular gap directly and leaves along-wall position free. Its scored gains were 0.180625 s⁻² for stiffness and 0.85 s⁻¹ for damping in both channels. [Controller design](theory-and-methods.md#controller-design)

To rerun the experiments, first [build and source the ROS 2 Jazzy workspace](https://github.com/Llong112/me7673-blueboat-thruster-fault/blob/main/README.md#build-the-workspace-for-new-simulations). Then open [Run the healthy comparison or the full suite](https://github.com/Llong112/me7673-blueboat-thruster-fault/blob/main/README.md#run-the-healthy-comparison-or-the-full-suite). Use the two `case` commands to compare the controllers at a 2 m stopping distance with healthy motors. Use the `suite` command to run both controllers at all three stopping distances with healthy motors and separate port and starboard faults.

## Stopping performance

**0 scored runs were marked “unreached.”** To count as settled, the boat had to keep its absolute gap error within 0.10 m and its absolute heading error within 5°. At the same time, planar speed had to stay at or below 0.05 m/s and absolute yaw rate at or below 2°/s. I measured from the 1 s marker to the first sample after which all four limits held through 30 s, with at least 2 s left. The counts below include every scored run.

| Target | PD stops | IOFL stops |
| --- | --- | --- |
| 1 m | 5/5 | 5/5 |
| 2 m | 5/5 | 5/5 |
| 3 m | 5/5 | 5/5 |

[![Wall distance and heading error for both controllers under healthy, port and starboard conditions](assets/blueboat-results/wall-approach.png)](assets/blueboat-results/wall-approach.png)

*Figure 1. Wall distance (top) and wrapped heading error (bottom) during the 2 m approaches. PD reached 23.5° clockwise with port at 50% power and 25.8° counterclockwise with starboard at 50%. Both controllers settled in each condition. The columns use the same scales. The dotted line marks fault onset or the matching time in the healthy run. Shading marks the distance and heading tolerances.*

I measured distance overshoot **O** by how far the boat’s reference point traveled inside the target gap during the full run. A positive distance error <strong>e<sub>d</sub></strong> means the boat is still too far from the wall. If it never crosses the target gap, overshoot is zero.

~~~math
e_d(t)=d(t)-d_\star,\qquad O=\max\!\left(0,\ d_\star-\min_{0\le t\le T}d(t)\right).
~~~

[![Settling time and distance overshoot for every scored run](assets/blueboat-results/performance.png)](assets/blueboat-results/performance.png)

*Figure 2. Settling time (top) and distance overshoot in centimetres (bottom) for all 30 scored runs. Each marker is one approach. P and S identify the weakened motor, and the number is its percent shaft power remaining. An X at the top of a settling panel would mark an unreached stop. The largest overshoot was 0.000 m.*

At 2 m, either 50% fault delayed both controllers more than the 75% fault on the same side. The last two columns give each controller’s change in seconds from its own healthy run. In the paired CSV, I also compare each run to the other controller at the same target and motor condition for every metric. [Complete scored metrics (CSV)](assets/blueboat-results/metrics.csv) · [Paired differences (CSV)](assets/blueboat-results/paired-contrasts.csv)

| Modeled power | PD stop (s) | IOFL stop (s) | PD change (s) | IOFL change (s) |
| --- | --- | --- | --- | --- |
| Healthy | 14.45 | 11.30 | +0.00 | +0.00 |
| Port 75% | 18.39 | 12.12 | +3.93 | +0.82 |
| Port 50% | 21.15 | 13.97 | +6.69 | +2.67 |
| Starboard 75% | 18.58 | 12.12 | +4.13 | +0.82 |
| Starboard 50% | 21.11 | 14.39 | +6.66 | +3.09 |

## Thrust demand and delivered thrust

I measured what the controller requested and what each motor delivered after clipping and power loss. The requested effort <strong>J<sub>req</sub></strong> adds the squared port and starboard requests over the full 30 s. I applied the same integral to the delivered thrusts to measure delivered effort. Both efforts have units of N²·s.

~~~math
J_{\mathrm{req}}=\int_0^T\left(T_{P,\mathrm{req}}^2+T_{S,\mathrm{req}}^2\right)\,dt.
~~~

[![Requested and delivered thrust by motor and controller during half-power faults](assets/blueboat-results/motor-thrust.png)](assets/blueboat-results/motor-thrust.png)

*Figure 3. Requested and delivered motor thrust at the 2 m target. Each column shows a different motor at 50% shaft power. From the fault marker onward, the weak motor delivered 0.630 times its clipped request. The other motor’s request and delivery overlap. The horizontal dotted lines mark the ±10 N limits.*

| Controller / fault | Peak request (N) | Requested (N²·s) | Delivered (N²·s) |
| --- | --- | --- | --- |
| PD / Healthy | 4.20 | 43.37 | 43.37 |
| IOFL / Healthy | 5.71 | 84.38 | 84.38 |
| PD / Port 50% | 4.20 | 73.39 | 46.53 |
| IOFL / Port 50% | 5.71 | 97.70 | 76.92 |
| PD / Starboard 50% | 4.20 | 72.73 | 46.77 |
| IOFL / Starboard 50% | 5.71 | 99.92 | 77.25 |

I timed the controller calls on the same machine, excluding plant integration, thrust allocation, logging, and rendering. Across the scored runs, the median and 95th-percentile times were **PD 85.8/109.8 µs and IOFL 27.9/39.0 µs**. The metrics CSV also gives both times for each run.

## Interpretation

**Healthy motors at 2 m.** IOFL settled in 11.30 s and left a gap 0.12 mm wider than requested. PD settled in 14.45 s and left a gap 72.76 mm too wide. The residual PD gap is consistent with its 0.10 m stationary-waypoint radius, where it requests zero forward speed. IOFL used 84.38 N²·s of requested thrust effort. PD used 43.37 N²·s.

**Side and severity of the fault.** At 2 m, both 75% faults delayed settling relative to healthy motors, and both 50% faults delayed it further. With port at 50% power, heading RMS was 8.72° for PD and 6.19° for IOFL. With starboard at 50%, those errors were 9.37° and 8.94°. At 3 m, PD settled in 10.91 s with port at 75% power and 12.85 s with healthy motors. [Paired differences (CSV)](assets/blueboat-results/paired-contrasts.csv)

The scored runs all started with the same +10° heading error. To check the effect of the faulty side, I swapped port and starboard and reversed the starting heading in separate diagnostic runs. For each controller, the wall-distance trace matched the original, and the heading and yaw-rate traces matched with their signs reversed, to within 2 × 10⁻⁸ in the logged units.

**What the local proof covers.** Both scored IOFL channels have positive stiffness and damping, so the nominal local stability result still applies. The proof’s exact factorization for partial thrust loss used the original design gains. With the calibrated gains, the motor-coordinate polynomial below has positive coefficients for any fixed thrust fraction <strong>0 &lt; γ<sub>i</sub> ≤ 1</strong>. Here **δ** = 0.5 s⁻¹ is the natural decay rate. Both poles have negative real parts, so nearby errors decay while both thrust requests are feasible. [Partial-thrust-loss derivation](theory-and-methods.md#partial-thrust-loss)

~~~math
\lambda^2+\big[\delta(1-\gamma_i)+\gamma_i c\big]\lambda+\gamma_i k=0.
~~~

The motor logs show that the loss of delivered thrust in these trials came from the power fault. The smallest gap measured at the boat’s reference point was 1.000 m. Hull clearance would require checking the hull boundary against the wall. All scored approaches used the same initial pose and velocity. To estimate the region of attraction, I would vary the initial errors and velocities independently.
