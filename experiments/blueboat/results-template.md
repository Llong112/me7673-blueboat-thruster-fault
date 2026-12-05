# Results and Comparison

I tested both controllers at each target gap ({{targets}} m). **{{success}} of {{n}} scored runs settled.** The matched table and the time histories show the {{target}} m runs. Figure 2 compares settling time and overshoot across all tested distances.

The boat had to come to rest at the selected perpendicular gap with its bow facing the wall. It could stop anywhere along the wall. With healthy motors at {{target}} m, the nonlinear controller (input–output feedback linearization, IOFL) settled sooner and finished closer to the target than the proportional–derivative (PD) controller. IOFL requested **{{efrac:.2f}} times as much squared-thrust effort** as PD.

## Matched runs at {{target}} m

With the port motor at 50% power, IOFL settled in {{oi[settling_s]:.2f}} s and PD in {{op[settling_s]:.2f}} s. Each pair started at the same position, heading, and velocity. I measured root-mean-square (RMS) error from {{onset}} to {{end}} s, including the approach. I counted settling time from the {{onset}} s marker and integrated squared requested thrust over the full run. [Error versus time, Figure 1](assets/blueboat-results/wall-approach.png) · {{metrics}}

| Motor condition | Controller | Distance RMS (m) | Heading RMS (°) | Settling (s) | Requested effort (N²·s) |
| --- | --- | ---: | ---: | ---: | ---: |
| Healthy | PD | {{hp[rms_distance_m]:.3f}} | {{hp[rms_heading_deg]:.2f}} | {{hp[settling_s]:.2f}} | {{hp[requested_N2s]:.2f}} |
| Healthy | IOFL | {{hi[rms_distance_m]:.3f}} | {{hi[rms_heading_deg]:.2f}} | {{hi[settling_s]:.2f}} | {{hi[requested_N2s]:.2f}} |
| Port 50% | PD | {{op[rms_distance_m]:.3f}} | {{op[rms_heading_deg]:.2f}} | {{op[settling_s]:.2f}} | {{op[requested_N2s]:.2f}} |
| Port 50% | IOFL | {{oi[rms_distance_m]:.3f}} | {{oi[rms_heading_deg]:.2f}} | {{oi[settling_s]:.2f}} | {{oi[requested_N2s]:.2f}} |
| Starboard 50% | PD | {{sp[rms_distance_m]:.3f}} | {{sp[rms_heading_deg]:.2f}} | {{sp[settling_s]:.2f}} | {{sp[requested_N2s]:.2f}} |
| Starboard 50% | IOFL | {{si[rms_distance_m]:.3f}} | {{si[rms_heading_deg]:.2f}} | {{si[settling_s]:.2f}} | {{si[requested_N2s]:.2f}} |

With healthy motors, switching from PD to IOFL reduced distance RMS error from {{hp[rms_distance_m]:.3f}} to {{hi[rms_distance_m]:.3f}} m and increased heading RMS error from {{hp[rms_heading_deg]:.2f}}° to {{hi[rms_heading_deg]:.2f}}°. With port power at 50%, IOFL reduced heading RMS error from {{op[rms_heading_deg]:.2f}}° to {{oi[rms_heading_deg]:.2f}}° and increased requested effort from {{op[requested_N2s]:.2f}} to {{oi[requested_N2s]:.2f}} N²·s.

## Experiment setup

I compared the controllers in **{{pairs}} matched pairs**. At each target distance I tested the five motor conditions in the table. Every scored approach began at rest {{initial}} m from the wall. The bow pointed {{angle}}° clockwise from the wall normal, and the initial along-wall displacement was zero. In north–east coordinates, the wall was at north = 0 and the desired heading was north. I put the PD waypoint on the wall normal through the starting position.

| Motor condition | Port power remaining | Starboard power remaining |
|---|---:|---:|
| Healthy | 100% | 100% |
| Port at 75% | 75% | 100% |
| Port at 50% | 50% | 100% |
| Starboard at 75% | 100% | 75% |
| Starboard at 50% | 100% | 50% |

The percentages describe **modeled shaft power remaining** relative to a healthy motor at the same signed, clipped thrust command. The allocator takes thrust in newtons. In the fixed-coefficient propeller model, thrust magnitude scales with shaft speed squared and shaft power with shaft speed cubed. I therefore multiplied the affected motor’s clipped thrust by the power fraction raised to the two-thirds power. The multipliers were **{{rho75:.4f}} at 75% power** and **{{rho50:.4f}} at 50% power**. The sign stays the same in forward and reverse. The model has no calibrated electrical-power measurement.

Each fault began at {{onset}} s and stayed on through {{end}} s. I used the same {{onset}} s marker to score the healthy runs.

I ran the installed BlueBoat plant with the selected SimLab controller and the C++ thrust allocator used by ROS. The headless runner updated the controller and physics at {{hz}} Hz. Both controllers read the simulated pose and body velocity in still water, with zero external load and no added measurement noise. Neither controller had access to the motor condition. The allocator split each force and moment request between the motors, clipped each request at ±10 N, applied the loss to the affected side, and used the two delivered thrusts to calculate the force and yaw moment on the hull. [BlueBoat force balances](theory-and-methods.md#deriving-the-equations-of-motion)

**Calibration selected gain scale {{scale_pd}} for PD and {{scale_io}} for IOFL.** I tried three scales per controller on two separate healthy approaches. One went from 4.5 m to 1.5 m with an initial heading error of −6°. The other went from 5.5 m to 2.5 m at +12°. Scale 1 used the documented PD gains or the IOFL design gains from the proof. I ranked each scale by the number of sustained stops, then by the lowest mean squared-thrust effort among ties. I fixed the winning gains before the scored runs. {{cal_csv}}

{{calibration}}

PD used gains of {{kp:g}} for position, {{ku:g}} for speed, {{kh:g}} for heading, and {{kr:g}} for yaw-rate damping. It steers toward the waypoint and reduces its requested forward speed as heading error increases, with a speed cap of 0.4 m/s. Within 0.10 m of the stationary waypoint, including the boundary, PD requests zero forward speed and the final bow heading. IOFL regulates the perpendicular gap directly and leaves along-wall position free. Its scored gains were {{k:g}} s⁻² for stiffness and {{c:g}} s⁻¹ for damping in both channels. [Controller design](theory-and-methods.md#controller-design)

To rerun the experiments, first [build and source the ROS 2 Jazzy workspace](https://github.com/Llong112/me7673-blueboat-thruster-fault/blob/main/README.md#build-the-workspace-for-new-simulations). Then open [Run the healthy comparison or the full suite](https://github.com/Llong112/me7673-blueboat-thruster-fault/blob/main/README.md#run-the-healthy-comparison-or-the-full-suite). Use the two `case` commands to compare the controllers at a 2 m stopping distance with healthy motors. Use the `suite` command to run both controllers at all three stopping distances with healthy motors and separate port and starboard faults.

## Stopping performance

**{{failed}} scored runs were marked “unreached.”** To count as settled, the boat had to keep its absolute gap error within 0.10 m and its absolute heading error within 5°. At the same time, planar speed had to stay at or below 0.05 m/s and absolute yaw rate at or below 2°/s. I measured from the {{onset}} s marker to the first sample after which all four limits held through {{end}} s, with at least 2 s left. The counts below include every scored run.

{{counts}}

{{fig1}}

*Figure 1. Wall distance (top) and wrapped heading error (bottom) during the {{target}} m approaches. PD reached {{port_peak_cw:.1f}}° clockwise with port at 50% power and {{starboard_peak_ccw:.1f}}° counterclockwise with starboard at 50%. Both controllers settled in each condition. The columns use the same scales. The dotted line marks fault onset or the matching time in the healthy run. Shading marks the distance and heading tolerances.*

I measured distance overshoot **O** by how far the boat’s reference point traveled inside the target gap during the full run. A positive distance error <strong>e<sub>d</sub></strong> means the boat is still too far from the wall. If it never crosses the target gap, overshoot is zero.

~~~math
e_d(t)=d(t)-d_\star,\qquad O=\max\!\left(0,\ d_\star-\min_{0\le t\le T}d(t)\right).
~~~

{{fig2}}

*Figure 2. Settling time (top) and distance overshoot in centimetres (bottom) for all {{n}} scored runs. Each marker is one approach. P and S identify the weakened motor, and the number is its percent shaft power remaining. An X at the top of a settling panel would mark an unreached stop. The largest overshoot was {{maxover:.3f}} m.*

At {{target}} m, either 50% fault delayed both controllers more than the 75% fault on the same side. The last two columns give each controller’s change in seconds from its own healthy run. In the paired CSV, I also compare each run to the other controller at the same target and motor condition for every metric. {{metrics}} · {{pairs_csv}}

{{detail}}

## Thrust demand and delivered thrust

I measured what the controller requested and what each motor delivered after clipping and power loss. The requested effort <strong>J<sub>req</sub></strong> adds the squared port and starboard requests over the full {{end}} s. I applied the same integral to the delivered thrusts to measure delivered effort. Both efforts have units of N²·s.

~~~math
J_{\mathrm{req}}=\int_0^T\left(T_{P,\mathrm{req}}^2+T_{S,\mathrm{req}}^2\right)\,dt.
~~~

{{fig3}}

*Figure 3. Requested and delivered motor thrust at the {{target}} m target. Each column shows a different motor at 50% shaft power. From the fault marker onward, the weak motor delivered {{rho50:.3f}} times its clipped request. The other motor’s request and delivery overlap. The horizontal dotted lines mark the ±10 N limits.*

{{effort}}

I timed the controller calls on the same machine, excluding plant integration, thrust allocation, logging, and rendering. Across the scored runs, the median and 95th-percentile times were **{{timing}}**. The metrics CSV also gives both times for each run.

## Interpretation

**Healthy motors at {{target}} m.** IOFL settled in {{hi[settling_s]:.2f}} s and left a gap {{iomm:.2f}} mm wider than requested. PD settled in {{hp[settling_s]:.2f}} s and left a gap {{pdmm:.2f}} mm too wide. The residual PD gap is consistent with its 0.10 m stationary-waypoint radius, where it requests zero forward speed. IOFL used {{hi[requested_N2s]:.2f}} N²·s of requested thrust effort. PD used {{hp[requested_N2s]:.2f}} N²·s.

**Side and severity of the fault.** At {{target}} m, both 75% faults delayed settling relative to healthy motors, and both 50% faults delayed it further. With port at 50% power, heading RMS was {{op[rms_heading_deg]:.2f}}° for PD and {{oi[rms_heading_deg]:.2f}}° for IOFL. With starboard at 50%, those errors were {{sp[rms_heading_deg]:.2f}}° and {{si[rms_heading_deg]:.2f}}°.{{distance_comparison}} {{pairs_csv}}

The scored runs all started with the same +{{angle}}° heading error. To check the effect of the faulty side, I swapped port and starboard and reversed the starting heading in separate diagnostic runs. For each controller, the wall-distance trace matched the original, and the heading and yaw-rate traces matched with their signs reversed, to within 2 × 10⁻⁸ in the logged units.

**What the local proof covers.** Both scored IOFL channels have positive stiffness and damping, so the nominal local stability result still applies. The proof’s exact factorization for partial thrust loss used the original design gains. With the calibrated gains, the motor-coordinate polynomial below has positive coefficients for any fixed thrust fraction <strong>0 &lt; γ<sub>i</sub> ≤ 1</strong>. Here **δ** = 0.5 s⁻¹ is the natural decay rate. Both poles have negative real parts, so nearby errors decay while both thrust requests are feasible. [Partial-thrust-loss derivation](theory-and-methods.md#partial-thrust-loss)

~~~math
\lambda^2+\big[\delta(1-\gamma_i)+\gamma_i c\big]\lambda+\gamma_i k=0.
~~~

The motor logs show that the loss of delivered thrust in these trials came from the power fault. The smallest gap measured at the boat’s reference point was {{mind:.3f}} m. Hull clearance would require checking the hull boundary against the wall. All scored approaches used the same initial pose and velocity. To estimate the region of attraction, I would vary the initial errors and velocities independently.
