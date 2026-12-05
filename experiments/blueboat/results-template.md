# Results and Comparison

I tested both controllers at multiple stopping distances from the wall ({{targets}} m). The table below and the time histories show the {{target}} m runs. Figure 2 compares settling time and overshoot across all tested distances.

The inspection task is to stop at a selected perpendicular distance from a straight wall with the bow facing it. The final position along the wall is free. **{{success}} of {{n}} scored runs settled.** At the {{target}} m target in healthy operation, input–output feedback linearization (IOFL) reached the stopping band sooner and finished closer to the selected distance. It requested **{{efrac:.2f}} times** the PD controller’s squared-thrust effort.

## Matched runs at {{target}} m

The pairs below began from the same position, heading and velocity. RMS covers {{onset}}–{{end}} s, settling time starts at the {{onset}} s marker, and effort integrates squared requested motor thrust over the full run. [Error versus time, Figure 1](assets/blueboat-results/wall-approach.png) · {{metrics}}

| Motor condition | Controller | Distance RMS (m) | Heading RMS (°) | Settling (s) | Requested effort (N²·s) |
| --- | --- | ---: | ---: | ---: | ---: |
| Healthy | PD | {{hp[rms_distance_m]:.3f}} | {{hp[rms_heading_deg]:.2f}} | {{hp[settling_s]:.2f}} | {{hp[requested_N2s]:.2f}} |
| Healthy | IOFL | {{hi[rms_distance_m]:.3f}} | {{hi[rms_heading_deg]:.2f}} | {{hi[settling_s]:.2f}} | {{hi[requested_N2s]:.2f}} |
| Port 50% | PD | {{op[rms_distance_m]:.3f}} | {{op[rms_heading_deg]:.2f}} | {{op[settling_s]:.2f}} | {{op[requested_N2s]:.2f}} |
| Port 50% | IOFL | {{oi[rms_distance_m]:.3f}} | {{oi[rms_heading_deg]:.2f}} | {{oi[settling_s]:.2f}} | {{oi[requested_N2s]:.2f}} |
| Starboard 50% | PD | {{sp[rms_distance_m]:.3f}} | {{sp[rms_heading_deg]:.2f}} | {{sp[settling_s]:.2f}} | {{sp[requested_N2s]:.2f}} |
| Starboard 50% | IOFL | {{si[rms_distance_m]:.3f}} | {{si[rms_heading_deg]:.2f}} | {{si[settling_s]:.2f}} | {{si[requested_N2s]:.2f}} |

With healthy motors, IOFL reduced distance RMS from {{hp[rms_distance_m]:.3f}} to {{hi[rms_distance_m]:.3f}} m, while heading RMS increased from {{hp[rms_heading_deg]:.2f}}° to {{hi[rms_heading_deg]:.2f}}°. With port power at 50%, IOFL also reduced heading RMS from {{op[rms_heading_deg]:.2f}}° to {{oi[rms_heading_deg]:.2f}}° and used {{oi[requested_N2s]:.2f}} N²·s of requested effort against {{op[requested_N2s]:.2f}} N²·s for PD.

## Experiment setup

Each approach began at rest {{initial}} m from the wall with a {{angle}}° clockwise heading error and zero along-wall displacement. The selected stopping distances were {{targets}} m. Each distance used five independent motor conditions, giving **{{pairs}} matched controller pairs**. In north–east coordinates the wall was at north = 0 and the desired bow heading was north. The PD waypoint lay on the wall normal through the starting position.

| Motor condition | Port power remaining | Starboard power remaining |
|---|---:|---:|
| Healthy | 100% | 100% |
| Port at 75% | 75% | 100% |
| Port at 50% | 50% | 100% |
| Starboard at 75% | 100% | 75% |
| Starboard at 50% | 100% | 50% |

**Modeled shaft power remaining** is relative to healthy operation at the same signed, limited motor command. BlueBoat’s surface allocator accepts thrust in newtons. The experiment approximates a fixed-coefficient propeller with thrust magnitude proportional to shaft speed squared and shaft power proportional to speed cubed. Affected thrust is multiplied by the remaining power fraction raised to the two-thirds power, preserving forward or reverse direction. The thrust multipliers were **{{rho75:.4f}}** and **{{rho50:.4f}}**. The model has no calibrated electrical-power measurement. The fault began at {{onset}} s and remained active to {{end}} s. Healthy runs used the same analysis marker.

The headless runner called the installed BlueBoat plant, the selected SimLab feedback controller and the C++ surface allocator used by ROS. Control and physics both stepped at {{hz}} Hz. Both controllers received the same simulated pose and body velocity, with still water, zero external load and no added measurement noise. Neither received the motor condition. The allocator solved for port and starboard requests, clipped each independently at ±10 N, reduced the selected motor’s thrust, and recomputed the force and yaw moment from the two delivered thrusts. [BlueBoat force balances](theory-and-methods.md#deriving-the-equations-of-motion)

**Calibration.** Each controller received three gain candidates and two separate healthy approaches: 4.5 m to 1.5 m at −6°, and 5.5 m to 2.5 m at +12°. The common selection rule maximized the number of sustained stops, then minimized mean squared-thrust effort among ties. Scale 1 used the documented PD gains and the proof-based IOFL gains. The winning scales were **{{scale_pd}} for PD** and **{{scale_io}} for IOFL**. These gains were frozen before the scored runs. {{cal_csv}}

{{calibration}}

The selected PD position, speed, heading and yaw-rate gains were {{kp:g}}, {{ku:g}}, {{kh:g}} and {{kr:g}}. The native guidance points toward the waypoint, reduces forward speed with heading error and caps it at 0.4 m/s. At or inside the 0.10 m radius of the stationary waypoint it requests zero forward speed and switches to the final bow heading. The selected IOFL stiffness in both channels was {{k:g}} s⁻² and damping was {{c:g}} s⁻¹. It controls wall-normal distance directly and leaves along-wall position free. [Controller design](theory-and-methods.md#controller-design)

## Stopping performance

A stop required all four conditions simultaneously: absolute distance error ≤ 0.10 m, absolute heading error ≤ 5°, planar speed ≤ 0.05 m/s, and absolute yaw rate ≤ 2°/s. Settling time starts at the {{onset}} s marker and ends at the first sample after which all four conditions hold through {{end}} s, with at least 2 s remaining. The success counts include every scored run. **{{failed}} runs were unreached.**

{{counts}}

{{fig1}}

*Figure 1. Wall distance and wrapped heading error at the {{target}} m target. The vertical dotted line marks fault onset, and the shaded bands mark the distance and heading tolerances. Each column uses the same axes. The heading excursion changes with the faulty side even when both controllers ultimately stop.*

Distance overshoot **O** is the largest incursion of the boat’s reference point inside the selected distance over the full run. Positive distance error <strong>e<sub>d</sub></strong> means the boat is too far from the wall.

~~~math
e_d(t)=d(t)-d_\star,\qquad O=\max\!\left(0,\ d_\star-\min_{0\le t\le T}d(t)\right).
~~~

{{fig2}}

*Figure 2. Each marker is one scored approach. P and S identify the reduced motor, and the number gives modeled shaft power remaining in percent. The lower panels show overshoot in centimetres. The maximum across these runs was {{maxover:.3f}} m. An X at the top of a settling panel denotes an unreached stop.*

At the **{{target}} m target**, the last two columns give the change from the same controller’s healthy run. The paired CSV applies both comparisons to every distance, motor condition and metric: each run against its healthy baseline and against the other controller under the identical condition. {{metrics}} · {{pairs_csv}}

{{detail}}

## Thrust demand and delivered thrust

Requested thrust measures the correction the controller asks of the motors. Delivered thrust measures the force reaching the vessel after clipping and the fault. Requested effort <strong>J<sub>req</sub></strong> integrates squared thrust over the full {{end}} s. Delivered effort uses the same integral with delivered thrust. Both quantities are in N²·s.

~~~math
J_{\mathrm{req}}=\int_0^T\left(T_{P,\mathrm{req}}^2+T_{S,\mathrm{req}}^2\right)\,dt.
~~~

{{fig3}}

*Figure 3. Port and starboard requests and deliveries at the {{target}} m target. Each column weakens one motor to 50% modeled shaft power. After the marker, the affected motor delivers {{rho50:.3f}} times its request while it is within limits. Coincident traces on the other motor show full delivery. The horizontal dotted lines are the ±10 N limits.*

{{effort}}

Peak request is the largest absolute request on either motor. The maximum fraction of time any individual motor clipped in a scored run was **{{clip}}%**. The scored controllers logged **{{fallback}} fallback updates**. On the same machine, pooled median/95th-percentile time per controller call was **{{timing}}**, excluding plant integration, allocation, logging and rendering. The metrics CSV also gives timing per run.

## Interpretation

**Healthy accuracy and cost.** At {{target}} m, PD settled in {{hp[settling_s]:.2f}} s and finished {{pdmm:.2f}} mm beyond the requested gap. IOFL settled in {{hi[settling_s]:.2f}} s and finished {{iomm:.2f}} mm beyond it. Post-marker distance RMS fell from {{hp[rms_distance_m]:.3f}} to {{hi[rms_distance_m]:.3f}} m, while heading RMS rose from {{hp[rms_heading_deg]:.2f}}° to {{hi[rms_heading_deg]:.2f}}°. IOFL spent {{hi[requested_N2s]:.2f}} N²·s of requested effort versus {{hp[requested_N2s]:.2f}} N²·s for PD. The residual PD gap is consistent with its waypoint radius.

**Side and severity.** At {{target}} m, both 75% faults delayed the stop relative to healthy delivery, and both 50% faults delayed it further. At 50% port power the post-marker heading RMS was {{op[rms_heading_deg]:.2f}}° for PD and {{oi[rms_heading_deg]:.2f}}° for IOFL. With starboard weakened it was {{sp[rms_heading_deg]:.2f}}° and {{si[rms_heading_deg]:.2f}}°. In separate diagnostics, reversing the initial heading and swapping the faulty side reproduced each controller’s wall-distance trace and reversed its heading and yaw-rate traces to within 2 × 10⁻⁸ in their native units. The +10° start breaks the symmetry between the two scored approaches. The per-distance contrasts also show where a fault shortened settling, including the mild port fault for PD at 3 m. {{pairs_csv}}

**What the proof explains.** Both selected channels have positive stiffness and damping, so the nominal local stability argument still applies. The exact partial-loss pole factorization on the theory page used the original gains. For the selected common gains, the faulted motor-coordinate polynomial below still has positive coefficients for a fixed positive thrust fraction <strong>γ<sub>i</sub></strong> up to one. The natural decay rate **δ** is 0.5 s⁻¹. This gives local convergence while commands are feasible. [Partial-thrust-loss derivation](theory-and-methods.md#partial-thrust-loss)

~~~math
\lambda^2+\big[\delta(1-\gamma_i)+\gamma_i c\big]\lambda+\gamma_i k=0.
~~~

The motor logs separate loss of delivery from command clipping. The smallest reference-point distance was {{mind:.3f}} m; this metric does not measure hull contact. These starts establish performance for the tested approaches. Determining a region of attraction would require varying initial states independently.
