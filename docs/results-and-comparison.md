# Results and Comparison

The inspection task is to stop at a selected perpendicular distance from a straight wall with the bow facing it. The final position along the wall is free. **30 of 30 scored runs settled.** At the 2 m target in healthy operation, input–output feedback linearization (IOFL) reached the stopping band sooner and finished closer to the selected distance. It requested **1.95 times** the PD controller’s squared-thrust effort.

## Matched runs at 2 m

The pairs below began from the same position, heading and velocity. RMS covers 1–30 s, settling time starts at the 1 s marker, and effort integrates squared requested motor thrust over the full run. [Error versus time, Figure 1](assets/blueboat-results/wall-approach.png) · [Complete scored metrics (CSV)](assets/blueboat-results/metrics.csv)

| Motor condition | Controller | Distance RMS (m) | Heading RMS (°) | Settling (s) | Requested effort (N²·s) |
| --- | --- | ---: | ---: | ---: | ---: |
| Healthy | PD | 1.081 | 1.79 | 14.45 | 43.37 |
| Healthy | IOFL | 0.785 | 2.62 | 11.30 | 84.38 |
| Port 50% | PD | 1.132 | 8.72 | 21.15 | 73.39 |
| Port 50% | IOFL | 0.829 | 6.19 | 13.97 | 97.70 |
| Starboard 50% | PD | 1.130 | 9.37 | 21.11 | 72.73 |
| Starboard 50% | IOFL | 0.830 | 8.94 | 14.39 | 99.92 |

With healthy motors, IOFL reduced distance RMS from 1.081 to 0.785 m, while heading RMS increased from 1.79° to 2.62°. With port power at 50%, IOFL also reduced heading RMS from 8.72° to 6.19° and used 97.70 N²·s of requested effort against 73.39 N²·s for PD.

## Experiment setup

Each approach began at rest 5 m from the wall with a 10° clockwise heading error and zero along-wall displacement. The selected stopping distances were 1, 2, 3 m. Each distance used five independent motor conditions, giving **15 matched controller pairs**. In north–east coordinates the wall was at north = 0 and the desired bow heading was north. The PD waypoint lay on the wall normal through the starting position.

| Motor condition | Port power remaining | Starboard power remaining |
|---|---:|---:|
| Healthy | 100% | 100% |
| Port at 75% | 75% | 100% |
| Port at 50% | 50% | 100% |
| Starboard at 75% | 100% | 75% |
| Starboard at 50% | 100% | 50% |

**Modeled shaft power remaining** is relative to healthy operation at the same signed, limited motor command. BlueBoat’s surface allocator accepts thrust in newtons. The experiment approximates a fixed-coefficient propeller with thrust magnitude proportional to shaft speed squared and shaft power proportional to speed cubed. Affected thrust is multiplied by the remaining power fraction raised to the two-thirds power, preserving forward or reverse direction. The thrust multipliers were **0.8255** and **0.6300**. The model has no calibrated electrical-power measurement. The fault began at 1 s and remained active to 30 s. Healthy runs used the same analysis marker.

The headless runner called the installed BlueBoat plant, the selected SimLab feedback controller and the C++ surface allocator used by ROS. Control and physics both stepped at 150 Hz. Both controllers received the same simulated pose and body velocity, with still water, zero external load and no added measurement noise. Neither received the motor condition. The allocator solved for port and starboard requests, clipped each independently at ±10 N, reduced the selected motor’s thrust, and recomputed the force and yaw moment from the two delivered thrusts. [BlueBoat force balances](theory-and-methods.md#deriving-the-equations-of-motion)

**Calibration.** Each controller received three gain candidates and two separate healthy approaches: 4.5 m to 1.5 m at −6°, and 5.5 m to 2.5 m at +12°. The common selection rule maximized the number of sustained stops, then minimized mean squared-thrust effort among ties. Scale 1 used the documented PD gains and the proof-based IOFL gains. The winning scales were **0.85 for PD** and **0.85 for IOFL**. These gains were frozen before the scored runs. [Calibration scores (CSV)](assets/blueboat-results/calibration.csv)

| Gain scale | PD stops / mean effort | IOFL stops / mean effort |
| --- | --- | --- |
| 1 | 2/2 · 49.7 N²·s | 2/2 · 115.2 N²·s |
| 0.85 | 2/2 · 43.3 N²·s | 2/2 · 84.2 N²·s |
| 1.15 | 2/2 · 56.0 N²·s | 2/2 · 154.3 N²·s |

The selected PD position, speed, heading and yaw-rate gains were 0.425, 17, 2.89 and 1.7. The native guidance points toward the waypoint, reduces forward speed with heading error and caps it at 0.4 m/s. At or inside the 0.10 m radius of the stationary waypoint it requests zero forward speed and switches to the final bow heading. The selected IOFL stiffness in both channels was 0.180625 s⁻² and damping was 0.85 s⁻¹. It controls wall-normal distance directly and leaves along-wall position free. [Controller design](theory-and-methods.md#controller-design)

## Stopping performance

A stop required all four conditions simultaneously: absolute distance error ≤ 0.10 m, absolute heading error ≤ 5°, planar speed ≤ 0.05 m/s, and absolute yaw rate ≤ 2°/s. Settling time starts at the 1 s marker and ends at the first sample after which all four conditions hold through 30 s, with at least 2 s remaining. The success counts include every scored run. **0 runs were unreached.**

| Target | PD stops | IOFL stops |
| --- | --- | --- |
| 1 m | 5/5 | 5/5 |
| 2 m | 5/5 | 5/5 |
| 3 m | 5/5 | 5/5 |

[![Wall distance and heading error for both controllers under healthy, port and starboard conditions](assets/blueboat-results/wall-approach.png)](assets/blueboat-results/wall-approach.png)

*Figure 1. Wall distance and wrapped heading error at the 2 m target. The vertical dotted line marks fault onset, and the shaded bands mark the distance and heading tolerances. Each column uses the same axes. The heading excursion changes with the faulty side even when both controllers ultimately stop.*

Distance overshoot **O** is the largest incursion of the boat’s reference point inside the selected distance over the full run. Positive distance error <strong>e<sub>d</sub></strong> means the boat is too far from the wall.

~~~math
e_d(t)=d(t)-d_\star,\qquad O=\max\!\left(0,\ d_\star-\min_{0\le t\le T}d(t)\right).
~~~

[![Settling time and distance overshoot for every scored run](assets/blueboat-results/performance.png)](assets/blueboat-results/performance.png)

*Figure 2. Each marker is one scored approach. P and S identify the reduced motor, and the number gives modeled shaft power remaining in percent. The lower panels show overshoot in centimetres. The maximum across these runs was 0.000 m. An X at the top of a settling panel denotes an unreached stop.*

At the **2 m target**, the last two columns give the change from the same controller’s healthy run. The paired CSV applies both comparisons to every distance, motor condition and metric: each run against its healthy baseline and against the other controller under the identical condition. [Complete scored metrics (CSV)](assets/blueboat-results/metrics.csv) · [Paired differences (CSV)](assets/blueboat-results/paired-contrasts.csv)

| Modeled power | PD stop (s) | IOFL stop (s) | PD change (s) | IOFL change (s) |
| --- | --- | --- | --- | --- |
| Healthy | 14.45 | 11.30 | +0.00 | +0.00 |
| Port 75% | 18.39 | 12.12 | +3.93 | +0.82 |
| Port 50% | 21.15 | 13.97 | +6.69 | +2.67 |
| Starboard 75% | 18.58 | 12.12 | +4.13 | +0.82 |
| Starboard 50% | 21.11 | 14.39 | +6.66 | +3.09 |

## Thrust demand and delivered thrust

Requested thrust measures the correction the controller asks of the motors. Delivered thrust measures the force reaching the vessel after clipping and the fault. Requested effort <strong>J<sub>req</sub></strong> integrates squared thrust over the full 30 s. Delivered effort uses the same integral with delivered thrust. Both quantities are in N²·s.

~~~math
J_{\mathrm{req}}=\int_0^T\left(T_{P,\mathrm{req}}^2+T_{S,\mathrm{req}}^2\right)\,dt.
~~~

[![Requested and delivered thrust by motor and controller during half-power faults](assets/blueboat-results/motor-thrust.png)](assets/blueboat-results/motor-thrust.png)

*Figure 3. Port and starboard requests and deliveries at the 2 m target. Each column weakens one motor to 50% modeled shaft power. After the marker, the affected motor delivers 0.630 times its request while it is within limits. Coincident traces on the other motor show full delivery. The horizontal dotted lines are the ±10 N limits.*

| Controller / fault | Peak request (N) | Requested (N²·s) | Delivered (N²·s) |
| --- | --- | --- | --- |
| PD / Healthy | 4.20 | 43.37 | 43.37 |
| IOFL / Healthy | 5.71 | 84.38 | 84.38 |
| PD / Port 50% | 4.20 | 73.39 | 46.53 |
| IOFL / Port 50% | 5.71 | 97.70 | 76.92 |
| PD / Starboard 50% | 4.20 | 72.73 | 46.77 |
| IOFL / Starboard 50% | 5.71 | 99.92 | 77.25 |

Peak request is the largest absolute request on either motor. The maximum fraction of time any individual motor clipped in a scored run was **0%**. The scored controllers logged **0 fallback updates**. On the same machine, pooled median/95th-percentile time per controller call was **PD 85.8/109.8 µs; IOFL 27.9/39.0 µs**, excluding plant integration, allocation, logging and rendering. The metrics CSV also gives timing per run.

## Interpretation

**Healthy accuracy and cost.** At 2 m, PD settled in 14.45 s and finished 72.76 mm beyond the requested gap. IOFL settled in 11.30 s and finished 0.12 mm beyond it. Post-marker distance RMS fell from 1.081 to 0.785 m, while heading RMS rose from 1.79° to 2.62°. IOFL spent 84.38 N²·s of requested effort versus 43.37 N²·s for PD. The residual PD gap is consistent with its waypoint radius.

**Side and severity.** At 2 m, both 75% faults delayed the stop relative to healthy delivery, and both 50% faults delayed it further. At 50% port power the post-marker heading RMS was 8.72° for PD and 6.19° for IOFL. With starboard weakened it was 9.37° and 8.94°. In separate diagnostics, reversing the initial heading and swapping the faulty side reproduced each controller’s wall-distance trace and reversed its heading and yaw-rate traces to within 2 × 10⁻⁸ in their native units. The +10° start breaks the symmetry between the two scored approaches. The per-distance contrasts also show where a fault shortened settling, including the mild port fault for PD at 3 m. [Paired differences (CSV)](assets/blueboat-results/paired-contrasts.csv)

**What the proof explains.** Both selected channels have positive stiffness and damping, so the nominal local stability argument still applies. The exact partial-loss pole factorization on the theory page used the original gains. For the selected common gains, the faulted motor-coordinate polynomial below still has positive coefficients for a fixed positive thrust fraction <strong>γ<sub>i</sub></strong> up to one. The natural decay rate **δ** is 0.5 s⁻¹. This gives local convergence while commands are feasible. [Partial-thrust-loss derivation](theory-and-methods.md#partial-thrust-loss)

~~~math
\lambda^2+\big[\delta(1-\gamma_i)+\gamma_i c\big]\lambda+\gamma_i k=0.
~~~

The motor logs separate loss of delivery from command clipping. The smallest reference-point distance was 1.000 m; this metric does not measure hull contact. These starts establish performance for the tested approaches. Determining a region of attraction would require varying initial states independently.

[Commands to select a controller, rerun a case and regenerate the page](assets/blueboat-results/reproduce.txt) · [Reproduction scripts, instructions and source patches](assets/blueboat-results/reproduction.zip)

[Timestamped logs and per-run gains](assets/blueboat-results/logs.zip) · [Run manifest](assets/blueboat-results/manifest.json) · [Complete scored metrics (CSV)](assets/blueboat-results/metrics.csv)
