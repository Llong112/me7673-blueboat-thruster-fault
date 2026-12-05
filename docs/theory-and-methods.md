# Theory and Methods

The BlueBoat is a twin-thruster surface vessel approaching a straight wall for inspection. Its objective is to **stop at a given distance from the wall, with its bow facing the wall**. Its final position can be anywhere along the wall. The port and starboard thrusters provide both propulsion and steering, so a loss of thrust on one side changes how quickly the boat approaches the wall and which direction it turns. This project compares an input–output feedback linearizing controller with a PD controller under the same thruster faults.

The boat has **three degrees of freedom** in the horizontal plane. It can move forward or backward (*surge*), move sideways (*sway*), and turn (*yaw*). Describing both its pose and its velocity gives six states. The simulator uses a north–east map frame and a forward–starboard body frame, with positive yaw clockwise when viewed from above.

| State | Physical meaning (frame) | Unit |
|---|---|---|
| **x** | North position (map frame) | m |
| **y** | East position (map frame) | m |
| **ψ** | Heading of the bow, measured clockwise from north (map frame) | rad |
| **u** | Surge velocity, positive forward (body frame) | m/s |
| **v** | Sway velocity, positive to starboard (body frame) | m/s |
| **r** | Yaw rate, positive when the bow turns to starboard (body frame) | rad/s |

The pose vector **η** and the velocity vector **ν** are stacked to form the six-state vector **X**.

~~~math
\eta =
\begin{bmatrix}
x \\ y \\ \psi
\end{bmatrix},
\qquad
\nu =
\begin{bmatrix}
u \\ v \\ r
\end{bmatrix},
\qquad
X =
\begin{bmatrix}
\eta \\ \nu
\end{bmatrix}
=
\begin{bmatrix}
x \\ y \\ \psi \\ u \\ v \\ r
\end{bmatrix}.
~~~

The body frame describes motion relative to the boat, while the map frame tells us where the boat is relative to the wall.

_For example, moving straight forward increases **x** when the bow points north and increases **y** when the bow points east._

The heading **ψ** lets us convert surge and sway into north and east velocities. Integrating those velocities over time gives the boat’s position from its starting point.

## Model Derivation

### Planar equations of motion

Gravity and buoyancy act vertically and contribute no restoring term in this plane. The horizontal forces and yaw moment balance according to Fossen’s planar marine craft equation [\[1\]](references.md#ref-1).

~~~math
M\dot{\nu} + C(\nu)\nu + D\nu = \tau,
\qquad
\tau =
\begin{bmatrix}
F_x \\
0 \\
M_z
\end{bmatrix}.
~~~

The three rows describe surge, sway, and yaw, respectively. The first term gives the force or yaw moment required to accelerate the vessel. The second term, with matrix **C** evaluated at the body velocity **ν**, captures the coupling between translation and rotation. The third term represents hydrodynamic drag.

On the right, **τ** contains the forward force <strong>F<sub>x</sub></strong>, sideways force <strong>F<sub>y</sub></strong>, and yaw moment <strong>M<sub>z</sub></strong> delivered by the thrusters. The thruster arrangement determines the zero in the second row and the signs of the other two entries.

### Applied force and yaw moment from the thrusters

The subscripts **P** and **S** denote the port and starboard thrusters, respectively. The thrusts <strong>T<sub>P</sub></strong> and <strong>T<sub>S</sub></strong> are the forces actually delivered by those thrusters, measured in newtons and taken as positive forward. In the simulation model, each thruster is a lateral distance **ℓ** from the vessel centerline. Since the body-frame lateral axis points toward starboard, the thruster positions <strong>y<sub>P</sub></strong> and <strong>y<sub>S</sub></strong> have opposite signs:

~~~math
\ell = 0.295\,\mathrm{m},
\qquad
y_P = -\ell,
\qquad
y_S = +\ell.
~~~

The two thrusts add in surge and produce zero sideways force.

~~~math
F_x = T_P + T_S,
\qquad
F_y = 0.
~~~

Each thruster pushes forward or backward along a line offset from the boat’s centerline. This offset produces a yaw moment that turns the boat about its **z**-axis. For thruster **i**, the yaw moment is given by

~~~math
(\mathbf{r}_i \times \mathbf{F}_i)_z
= x_i F_{y,i} - y_i F_{x,i}.
~~~

Each thruster acts along the boat’s forward axis, so its sideways force is zero. The first term therefore drops out. The remaining term uses the thruster’s signed distance from the centerline and its forward force. Substituting the port and starboard offsets gives

~~~math
\begin{aligned}
M_z
&= -y_P T_P - y_S T_S \\
&= -(-\ell)T_P - (+\ell)T_S \\
&= \ell(T_P - T_S).
\end{aligned}
~~~

The two thruster forces determine the forward force and yaw moment as follows.

~~~math
\begin{bmatrix}
F_x \\
M_z
\end{bmatrix}
=
\begin{bmatrix}
1 & 1 \\
\ell & -\ell
\end{bmatrix}
\begin{bmatrix}
T_P \\
T_S
\end{bmatrix}.
~~~

The first row shows that the thrusts add to drive the boat forward. The second shows that equal thrusts produce zero yaw moment.

_For example, suppose both thrusters initially deliver equal forward thrust. If the starboard thruster loses thrust while the port thruster maintains its thrust, the total forward force decreases and the yaw moment becomes positive, turning the bow toward starboard. The boat can also develop sway velocity through the coupling in its equations of motion, even though neither thruster pushes sideways._

### Deriving the equations of motion

The forward force and yaw moment produced by the two thrusters enter Fossen’s equation as inputs and determine the boat’s accelerations together with its inertia, velocity coupling, and drag.

**Model assumptions**

- The hull stays level at constant draft. Its three degrees of freedom are surge, sway, and yaw.
- Both thrusters act parallel to the forward axis. Positive thrust points toward the bow.
- The effective inertia matrix **M** is diagonal and includes the modeled added inertia of the surrounding water.
- The damping matrix **D** is diagonal. Drag is linear in surge velocity, sway velocity, and yaw rate. The active profile sets the quadratic drag coefficients to zero.

**Model parameters**

The provisional numerical coefficients below come from the BlueBoat simulation profile. [Profile values used in the scored runs](assets/blueboat-results/manifest.json)

| Symbol | Physical meaning | Simulation value | Unit |
|---|---|---:|---|
| <strong>m<sub>u</sub></strong> | Effective surge mass | 20 | kg |
| <strong>m<sub>v</sub></strong> | Effective sway mass | 30 | kg |
| <strong>I<sub>z</sub></strong> | Effective yaw inertia | 4 | kg·m² |
| <strong>d<sub>u</sub></strong> | Surge damping | 10 | N·s/m |
| <strong>d<sub>v</sub></strong> | Sway damping | 15 | N·s/m |
| <strong>d<sub>r</sub></strong> | Yaw damping | 2 | N·m·s/rad |
| **ℓ** | Centerline to each thruster | 0.295 | m |

- The simulator applies signed drag coefficients −10, −15, and −2 on the right side of the equation. Moving those terms to the left gives the positive damping entries in **D** shown above.

**Input and state constraints**

- The inputs <strong>T<sub>P</sub></strong> and <strong>T<sub>S</sub></strong> are the delivered port and starboard thrusts in newtons. The allocator clips each motor command to a provisional range of −10 N to +10 N. In the healthy simulation, each thruster delivers its clipped command.
- The planar model enforces no explicit bounds on position (**x**, **y**), heading (**ψ**), or body velocities (**u**, **v**, **r**).
- **Inspection objective.** The boat must stop at the selected distance from the wall with its bow facing the wall. The desired stopping distance varies across trials, and the final position along the wall is unrestricted.

**Disturbances and uncertainties**

The baseline model assumes still water, no wind or waves, and two healthy thrusters. Planned experiments will reduce the power of either the port or starboard motor, one motor per run, to compare the two controllers.

The inertia matrix **M** contains the effective surge and sway masses <strong>m<sub>u</sub></strong> and <strong>m<sub>v</sub></strong> and the effective yaw inertia <strong>I<sub>z</sub></strong>.

~~~math
M =
\begin{bmatrix}
m_u & 0 & 0 \\
0 & m_v & 0 \\
0 & 0 & I_z
\end{bmatrix}
=
\begin{bmatrix}
20 & 0 & 0 \\
0 & 30 & 0 \\
0 & 0 & 4
\end{bmatrix}.
~~~

The Coriolis matrix **C** uses the surge and sway velocities **u** and **v** to couple translation and yaw.

~~~math
C(\nu) =
\begin{bmatrix}
0 & 0 & -m_v v \\
0 & 0 & m_u u \\
m_v v & -m_u u & 0
\end{bmatrix}
=
\begin{bmatrix}
0 & 0 & -30v \\
0 & 0 & 20u \\
30v & -20u & 0
\end{bmatrix}.
~~~

The diagonal entries <strong>d<sub>u</sub></strong>, <strong>d<sub>v</sub></strong>, and <strong>d<sub>r</sub></strong> of **D** represent linear damping in surge, sway, and yaw, respectively.

~~~math
D =
\begin{bmatrix}
d_u & 0 & 0 \\
0 & d_v & 0 \\
0 & 0 & d_r
\end{bmatrix}
=
\begin{bmatrix}
10 & 0 & 0 \\
0 & 15 & 0 \\
0 & 0 & 2
\end{bmatrix}.
~~~

Multiplying each matrix by its corresponding vector gives the surge, sway, and yaw balances row by row.

~~~math
\begin{bmatrix}
m_u\dot{u} \\
m_v\dot{v} \\
I_z\dot{r}
\end{bmatrix}
+
\begin{bmatrix}
-m_v v r \\
m_u u r \\
(m_v-m_u)uv
\end{bmatrix}
+
\begin{bmatrix}
d_u u \\
d_v v \\
d_r r
\end{bmatrix}
=
\begin{bmatrix}
T_P+T_S \\
0 \\
\ell(T_P-T_S)
\end{bmatrix}.
~~~

Substituting the simulation values and solving each row for acceleration gives

~~~math
\begin{aligned}
\text{Surge}\quad \dot{u} &= \frac{T_P+T_S+30vr-10u}{20}, \\[4pt]
\text{Sway}\quad \dot{v} &= \frac{-20ur-15v}{30}, \\[4pt]
\text{Yaw}\quad \dot{r} &= \frac{0.295(T_P-T_S)-10uv-2r}{4}.
\end{aligned}
~~~

Even with zero applied sideways force, forward motion combined with turning can produce sway acceleration through the product of surge velocity **u** and yaw rate **r**.

## Stability Analysis

**With the input–output feedback linearizing controller, the desired inspection set is locally exponentially stable.** Starting close enough to the target, the boat comes to rest at the desired distance with its bow facing the wall. Its final position along the wall can vary.

The distance controller relies on forward thrust having a component toward or away from the wall. When the bow points parallel to the wall, that component is zero, and large errors can also demand more thrust than the motors can deliver.

**Conditions for the nominal proof**

- I hold the target distance fixed and positive. The initial distance and heading errors must be sufficiently small, as must the initial forward speed, sideways speed, and yaw rate.
- The proof uses the continuous-time model with the assumed inertia and damping, accurate state feedback, and still water with no external load.
- Both stiffness gains <strong>k<sub>d</sub></strong> and <strong>k<sub>ψ</sub></strong> and both damping gains <strong>c<sub>d</sub></strong> and <strong>c<sub>ψ</sub></strong> must be strictly positive. The Lyapunov function can use any weight **w > 0**.
- Both healthy motors must deliver their requested thrust. Each command must stay strictly between −10 N and +10 N. [BlueBoat thrust allocator](assets/blueboat-source/blueboat_allocator.hpp.txt)

### 1. Open-loop equilibria and classification

At equilibrium, position, heading, and body velocity are constant. In Fossen’s model, a constant pose requires zero body velocity **ν** because the rotation matrix **J** is invertible. [\[1\]](references.md#ref-1) · [Fossen’s marine craft model](https://www.fossen.biz/html/marineCraftModel.html)

~~~math
\dot{\eta}=J(\psi)\nu=0,\qquad
J(\psi)=\begin{bmatrix}
\cos\psi&-\sin\psi&0\\
\sin\psi& \cos\psi&0\\
0&0&1
\end{bmatrix},\qquad
\det J(\psi)=1 \ \Longrightarrow\ \nu=0.
~~~

At zero velocity and zero delivered thrust, the force and moment equations also give zero acceleration. The equilibrium set is

~~~math
\mathcal E_0=\{(x,y,\psi,0,0,0):\ (x,y)\in\mathbb R^2,\ \psi\in S^1\}.
~~~

With both motors off in still water, drag slows the boat to rest. Any resting position and heading is an equilibrium, so the boat has no tendency to return to a particular pose.

### 2. Wall-inspection stability question

I measure the gap **d** along the unit normal **n**, which points toward the wall. Here **p** is the boat’s position, <strong>p<sub>w</sub></strong> is any point on the wall, and <strong>ψ<sub>f</sub></strong> is the heading of the normal, measured clockwise from north. A positive distance error <strong>e<sub>d</sub></strong> means the boat is farther from the wall than the target <strong>d<sub>⋆</sub></strong>. A positive heading error **θ** means the bow points clockwise from the normal.

~~~math
d=n^\top(p_w-p),\qquad e_d=d-d_\star,\qquad
\theta=\operatorname{wrap}_{(-\pi,\pi]}(\psi-\psi_f).
~~~

The inspection set includes every along-wall position where both errors, the forward and sideways velocities **u** and **v**, and the yaw rate **r** are zero.

~~~math
\mathcal E_{\mathrm{insp}}=\{X:e_d=0,\ \theta=0,\ u=v=r=0\}.
~~~

### 3. Lyapunov proof and controller structure

The controller sets two accelerations. It uses forward force to correct the distance error and yaw moment to correct the heading error. With the nominal commands applied, the errors obey these equations. [Force and moment commands](#2-how-the-lyapunov-function-determines-the-control-law)

~~~math
\ddot e_d=\mu_d=-k_d e_d-c_d\dot e_d,\qquad
\dot\theta=r,\qquad
\dot r=\mu_\psi=-k_\psi\sin\theta-c_\psi r.
~~~

I use a Lyapunov function **V** that is positive for any nonzero combination of the two errors and their rates near the desired heading.

~~~math
V=\tfrac12 k_d e_d^2+\tfrac12\dot e_d^2+
w\left[k_\psi(1-\cos\theta)+\tfrac12 r^2\right].
~~~

Substituting the error equations into its time derivative cancels the restoring terms. Only damping remains.

~~~math
\begin{aligned}
\dot V&=\dot e_d(k_de_d+\ddot e_d)+w r(k_\psi\sin\theta+\dot r)\\
&=-c_d\dot e_d^2-wc_\psi r^2\le 0.
\end{aligned}
~~~

LaSalle’s invariance principle gives convergence of the two errors and their rates. To see this, take a small closed sublevel set of **V** around the target in these four coordinates. Trajectories stay inside because **V** cannot increase. To stay where **V̇ = 0**, both rates and then both accelerations must remain zero. [\[2\]](references.md#ref-2)

~~~math
\begin{aligned}
\dot V=0 &\ \Longrightarrow\ \dot e_d=r=0,\\
\ddot e_d=0 &\ \Longrightarrow\ -k_d e_d=0 \ \Longrightarrow\ e_d=0,\\
\dot r=0 &\ \Longrightarrow\ -k_\psi\sin\theta=0
\ \Longrightarrow\ \theta=0 \quad (|\theta|<\pi/2).
\end{aligned}
~~~

<strong id="sway-and-transverse-stability">The sideways speed also decays.</strong> The gap rate is the projection of body velocity onto the wall normal, with a minus sign because motion toward the wall reduces the gap. When both errors and both rates vanish, the forward speed and yaw rate are zero. The boat can still slide along the wall, but drag slows that motion.

~~~math
\begin{aligned}
\dot e_d&=-u\cos\theta+v\sin\theta,\\
\dot v&=-\frac{d_v}{m_v}v,\qquad
v(t)=v(0)e^{-(d_v/m_v)t},\qquad d_v/m_v=0.5\,\mathrm{s}^{-1}.
\end{aligned}
~~~

For nearby trajectories, I solve the gap-rate equation for forward velocity and substitute it into the sway equation.

~~~math
u=\frac{v\sin\theta-\dot e_d}{\cos\theta},\qquad
\dot v=-\frac{d_v}{m_v}v-\frac{m_u}{m_v}r\,\frac{v\sin\theta-\dot e_d}{\cos\theta}.
~~~

**The linearization establishes exponential convergence.** The last term in the sway equation is second order near rest. Linearizing in the five deviations from the inspection set gives the characteristic polynomial

~~~math
\chi_\perp(\lambda)=
(\lambda^2+c_d\lambda+k_d)
(\lambda^2+c_\psi\lambda+k_\psi)
(\lambda+d_v/m_v).
~~~

Both quadratic factors have roots with negative real parts, and the sway pole is negative. The five deviations in this smooth system therefore decay exponentially near the set. The expression for **u** gives the same decay for forward velocity. The along-wall speed <strong>ṡ<sub>∥</sub></strong> then has a finite integral, so the boat approaches a finite position along the wall.

~~~math
\dot s_\parallel=u\sin\theta+v\cos\theta.
~~~

### 4. Scope, conditions, and robustness

One sufficient bound keeps the boat’s reference point on the water side of the wall and the bow within 90° of the wall normal during the nominal maneuver.

~~~math
|\theta(0)|<\pi/2,\qquad
V(0)<\min\left\{\tfrac12 k_d d_\star^2,\;w k_\psi\right\}.
~~~

At the wall, the distance term in **V** reaches the first threshold. At a 90° heading error, the heading term reaches the second. Since **V** cannot increase, neither threshold can be reached from below. Motor feasibility and physical hull clearance need separate checks.

<strong id="partial-thrust-loss">A weakened motor still gives local exponential stability under additional assumptions.</strong> At fault onset the boat must be sufficiently close to the inspection set, with each thrust request still feasible throughout the maneuver. One motor remains healthy. The weakened motor delivers a fixed fraction of its requested thrust, greater than zero and at most one, with zero thrust at zero command. For a smooth actuator the corresponding local gain is its thrust slope at zero. The experiments specify remaining shaft power and convert it to a delivered-thrust fraction before applying the fault. [Power-to-thrust model](results-and-comparison.md#experiment-setup)

This calculation uses the BlueBoat profile’s common surge and yaw decay rate **δ** and matches stiffness and damping across the two channels. In the linearization at rest, **q** holds the distance and heading errors. The matrix **G** maps port and starboard thrust to output acceleration. The diagonal entries of **Γ** are the two delivered-thrust fractions. [BlueBoat dynamics profile](assets/blueboat-source/blueboat.json.txt)

~~~math
\begin{aligned}
\delta&=d_u/m_u=d_r/I_z=0.5\,\mathrm{s}^{-1},\qquad
k_d=k_\psi=k,\quad c_d=c_\psi=c,\\
q&=(e_d,\theta)^\top,\qquad \dot q=(-u,r)^\top,\\
G&=\begin{bmatrix}-1/m_u&-1/m_u\\ \ell/I_z&-\ell/I_z\end{bmatrix},\qquad
\Gamma=\operatorname{diag}(\gamma_P,\gamma_S),\\
\ddot q&=-\delta\dot q+G t^a,\qquad t^a=\Gamma t^c.
\end{aligned}
~~~

The controller requests thrust <strong>t<sup>c</sup></strong> using the healthy model. Substituting the thrust actually delivered, <strong>t<sup>a</sup></strong>, and changing coordinates to **z** gives one equation per motor.

~~~math
G t^c=-kq-(c-\delta)\dot q,\qquad z=G^{-1}q,\qquad
\ddot z=-\delta\dot z-\Gamma[kz+(c-\delta)\dot z].
~~~

For each motor, the characteristic polynomial has positive damping and stiffness for every allowed thrust fraction. With the original design gains it factors exactly.

~~~math
\begin{aligned}
p_i(\lambda)&=\lambda^2+[\delta(1-\gamma_i)+\gamma_i c]\lambda+\gamma_i k,\qquad 0<\gamma_i\le 1,\\
k&=\delta^2=0.25\,\mathrm{s}^{-2},\qquad c=2\delta=1.0\,\mathrm{s}^{-1},\\
p_i(\lambda)&=(\lambda+\delta)(\lambda+\gamma_i\delta)\qquad\text{(design gains)}.
\end{aligned}
~~~

For the design gains, one pole stays at **−δ** and the other moves toward zero as the motor weakens. The calibrated gains used in the scored runs also give both poles negative real parts. The sway pole stays negative in either case. At complete thrust loss one pole reaches zero, so this proof gives no exponential guarantee. [Scored gain selection](results-and-comparison.md#experiment-setup)

**The PD baseline can stop with a gap error.** Inside its 0.1 m stationary-waypoint radius, including the boundary, it requests zero forward speed and the final heading. A boat already at rest there facing the wall can stay at that gap. [PD waypoint logic](assets/blueboat-source/blueboat.py.txt)

## Controller Design

The nonlinear controller requests a forward force to close the gap error and a yaw moment to turn the bow toward the wall. The allocator turns those two requests into one thrust command per motor.

### 1. Controller structure and choice of outputs

I use input–output feedback linearization to control the gap and the bow heading. The motors produce forward force when their thrusts add and yaw moment when their thrusts differ. I hold the target gap fixed during each run and change it between runs. [\[2\]](references.md#ref-2)

To measure the gap **d**, I project the displacement from the boat’s north–east position **p** to a point <strong>p<sub>w</sub></strong> on the wall onto the wall normal **n**. The normal points from the water toward the wall. Its heading <strong>ψ<sub>f</sub></strong> is clockwise from north. The other measurements are the boat’s heading **ψ**, surge velocity **u**, sway velocity **v**, and yaw rate **r**.

~~~math
p=\begin{bmatrix}x\\y\end{bmatrix},\qquad
n=\begin{bmatrix}\cos\psi_f\\\sin\psi_f\end{bmatrix},\qquad
d=n^\top(p_w-p).
~~~

A positive distance error <strong>e<sub>d</sub></strong> means the boat is farther from the wall than its target <strong>d<sub>⋆</sub></strong>. A positive heading error **θ** means the bow points clockwise from the wall normal. Wrapping the angle gives the signed heading error within half a turn.

~~~math
e_d=d-d_\star,\qquad
\theta=\operatorname{wrap}_{(-\pi,\pi]}(\psi-\psi_f).
~~~

Forward motion toward the wall reduces **d**. Projecting the surge and sway velocities onto the wall normal gives the distance rate. The desired heading is fixed, so the heading error changes at the yaw rate **r**.

~~~math
\dot e_d=-u\cos\theta+v\sin\theta,\qquad
\dot\theta=r.
~~~

To find where the inputs enter, I differentiate once more. Turning the boat changes how much of each body velocity points toward the wall, which gives the two terms multiplied by yaw rate.

~~~math
\begin{aligned}
\ddot e_d
&=-\dot u\cos\theta+u\sin\theta\,\dot\theta
  +\dot v\sin\theta+v\cos\theta\,\dot\theta\\
&=-\dot u\cos\theta+\dot v\sin\theta
  +(u\sin\theta+v\cos\theta)r,\\
\ddot\theta&=\dot r.
\end{aligned}
~~~

I first calculate what the boat would do with zero thrust. Its surge, sway, and yaw accelerations are <strong>a<sub>u</sub></strong>, <strong>a<sub>v</sub></strong>, and <strong>a<sub>r</sub></strong>, respectively. [Force and moment balances](#deriving-the-equations-of-motion)

~~~math
a_u=\frac{m_vvr-d_u u}{m_u},\qquad
a_v=\frac{-m_u ur-d_v v}{m_v},\qquad
a_r=\frac{(m_u-m_v)uv-d_r r}{I_z}.
~~~

I then add the forward force <strong>F<sub>x</sub></strong> and yaw moment <strong>M<sub>z</sub></strong>. Combining the terms that would remain at zero thrust gives the distance acceleration <strong>a<sub>d</sub></strong>.

~~~math
\begin{aligned}
\ddot e_d
&=-\left(a_u+\frac{F_x}{m_u}\right)\cos\theta
  +a_v\sin\theta+(u\sin\theta+v\cos\theta)r\\
&=a_d-\frac{\cos\theta}{m_u}F_x,\\
a_d&=-a_u\cos\theta+a_v\sin\theta
       +(u\sin\theta+v\cos\theta)r,\\
\ddot\theta&=a_r+\frac{M_z}{I_z}.
\end{aligned}
~~~

Both outputs have relative degree two wherever **cos θ** is nonzero. Forward force first appears in the second derivative of gap error, and yaw moment first appears in the second derivative of heading error. I can set those accelerations independently in the wall-facing region <strong>|θ| &lt; π/2</strong>.

### 2. How the Lyapunov function determines the control law

The Lyapunov function **V** weights heading and yaw rate by **w** and also accounts for distance error and distance rate. For control design, I need the two brackets in its derivative. They tell me which accelerations the motors should produce. [Derivation and convergence proof](#3-lyapunov-proof-and-controller-structure)

~~~math
\begin{aligned}
V&=\tfrac12 k_d e_d^2+\tfrac12\dot e_d^2
  +w\left[k_\psi(1-\cos\theta)+\tfrac12r^2\right],\\
\dot V
&=k_de_d\dot e_d+\dot e_d\ddot e_d
  +wk_\psi\sin\theta\,r+wr\dot r\\
&=\dot e_d(k_de_d+\ddot e_d)
  +wr(k_\psi\sin\theta+\dot r).
\end{aligned}
~~~

For the distance channel, I command an acceleration that corrects the gap error and damps the approach speed. For yaw, I correct the angular error and damp the turn. These choices give the target accelerations <strong>μ<sub>d</sub></strong> and <strong>μ<sub>ψ</sub></strong>.

~~~math
\mu_d=-k_de_d-c_d\dot e_d,\qquad
\mu_\psi=-k_\psi\sin\theta-c_\psi r.
~~~

I solve for the forward force and yaw moment that give those two accelerations. The superscript **c** means commanded. The minus sign in the distance equation comes from the reduction in gap when the boat pushes toward the wall.

~~~math
\begin{aligned}
a_d-\frac{\cos\theta}{m_u}F_x^c&=\mu_d\\
\frac{\cos\theta}{m_u}F_x^c&=a_d-\mu_d\\
F_x^c&=\frac{m_u}{\cos\theta}
       (a_d+k_de_d+c_d\dot e_d),\\[3pt]
a_r+\frac{M_z^c}{I_z}&=\mu_\psi\\
M_z^c&=I_z(-k_\psi\sin\theta-c_\psi r-a_r).
\end{aligned}
~~~

At a heading error of 90°, forward thrust points along the wall. The controller formula divides by **cos θ**, which is zero at that angle.

Within the wall-facing region, the model terms cancel the predicted drag and velocity coupling. The error terms restore the gap and heading, and the rate terms damp the approach and turn.

### 3. Gain selection and the two motor commands

I choose positive stiffness gains <strong>k<sub>d</sub></strong> and <strong>k<sub>ψ</sub></strong>, positive damping gains <strong>c<sub>d</sub></strong> and <strong>c<sub>ψ</sub></strong>, and a positive weight **w**. Near alignment, **sin θ** has slope one. Using the same stiffness **k** and damping **c** in both channels gives them the same local characteristic polynomial. For the design gains, I put the repeated pole at **−δ**, where **δ** is the profile’s natural surge and yaw decay rate.

~~~math
\begin{aligned}
\delta&=\frac{d_u}{m_u}=\frac{d_r}{I_z}
       =\frac{10}{20}=\frac{2}{4}=0.5\ \mathrm{s}^{-1},\\
\lambda^2+c\lambda+k&=(\lambda+\delta)^2
=\lambda^2+2\delta\lambda+\delta^2,\\
k_d=k_\psi&=\delta^2=0.25\ \mathrm{s}^{-2},\\
c_d=c_\psi&=2\delta=1.0\ \mathrm{s}^{-1}.
\end{aligned}
~~~

Substituting these design gains and the provisional inertia and damping gives the commands below in newtons and newton-metres. The inputs are the two errors, the distance rate, and the measured body velocities. I used this law at gain scale 1 for the design calculation and calibrated the scale before the scored runs. [Calibration results](results-and-comparison.md#experiment-setup)

~~~math
\begin{aligned}
a_d
&=\tfrac12(u\cos\theta-v\sin\theta)
  -\tfrac12vr\cos\theta+\tfrac13ur\sin\theta\\
&=-\tfrac12\dot e_d-\tfrac12vr\cos\theta+\tfrac13ur\sin\theta,\\[2pt]
F_x^c
&=\frac{20}{\cos\theta}
  \left(0.25e_d+0.50\dot e_d
        -0.50vr\cos\theta+\tfrac13ur\sin\theta\right),\\
M_z^c
&=4\left[-0.25\sin\theta-r-\frac{-10uv-2r}{4}\right]\\
&=10uv-\sin\theta-2r.
\end{aligned}
~~~

Each motor sits **ℓ** = 0.295 m from the centerline. The two thrusts must add to the requested forward force. Their port-minus-starboard difference must equal the yaw moment divided by **ℓ**. Solving gives the individual port and starboard requests, <strong>T<sub>P</sub><sup>c</sup></strong> and <strong>T<sub>S</sub><sup>c</sup></strong>.

~~~math
\begin{aligned}
T_P^c+T_S^c&=F_x^c,&
T_P^c-T_S^c&=\frac{M_z^c}{\ell},\\
T_P^c&=\tfrac12\left(F_x^c+\frac{M_z^c}{\ell}\right),&
T_S^c&=\tfrac12\left(F_x^c-\frac{M_z^c}{\ell}\right).
\end{aligned}
~~~

The controller sends the force and moment to the allocator. It clips each motor request independently to ±10 N. A healthy motor delivers its clipped request. With a fault, the allocator reduces the affected motor’s delivery after clipping. The sum of the delivered thrusts <strong>T<sub>P</sub></strong> and <strong>T<sub>S</sub></strong> gives the hull’s forward force, and their signed difference times **ℓ** gives its yaw moment.

_As a sign check, I placed the boat at rest, facing the wall, 1 m farther away than the target gap. The design gains gave a 5 N forward force request and zero yaw moment. Both motors were asked for 2.5 N forward._

### 4. Stability guarantee and robustness

To check the commands, I substitute the accelerations they produce into **V̇**. When both motors deliver the requested force and moment, only damping remains.

~~~math
\begin{aligned}
\dot V
&=\dot e_d(-c_d\dot e_d)+wr(-c_\psi r)\\
&=-c_d\dot e_d^2-wc_\psi r^2\le0.
\end{aligned}
~~~

The invariance argument shows that only zero distance and heading errors can keep both rates at zero on the wall-facing branch. That is why I use restoring terms for both errors as well as damping for both rates. [Lyapunov proof](#3-lyapunov-proof-and-controller-structure)

The controller needs no sideways thrust command. At zero output errors and rates, surge velocity **u** and yaw rate **r** vanish. Only the damping term remains in the equation for sideways velocity **v**.

~~~math
\dot v=-\frac{d_v}{m_v}v.
~~~

The positive sway damping brings the sideways speed to zero without a sideways motor command. With accurate feedback and feasible thrust, the nominal continuous-time model therefore settles locally to the inspection set. Its final along-wall position is free. [Proof of local exponential stability](#sway-and-transverse-stability)

I tested the nonlinear and PD controllers in pairs with the same initial state, target distance, fault time, and motor limits. I compared distance error, heading error, settling time, and requested thrust effort. [Measured comparisons](results-and-comparison.md#matched-runs-at-2-m)

| Effect | What it changes | How I tested it or would test it |
|---|---|---|
| Motor fault | A one-sided loss changes both the forward force and yaw moment delivered to the hull. | I tested port and starboard separately at 75% and 50% remaining shaft power at each target distance. The simulator converts remaining power to delivered thrust. The local proof uses the resulting positive thrust gain and assumes feasible commands. [Fault derivation](#partial-thrust-loss) |
| Saturation | Forward force and yaw moment share the two motor limits. If either request clips, the delivered force and yaw moment can differ from the commands. | I logged each motor’s requested and delivered thrust and measured the fraction of time its request exceeded either limit. |
| Parameter error or external loads | Errors in inertia or damping leave acceleration that the controller did not cancel. If the boat’s actual inertia or drag differs from the model, the proof no longer guarantees that distance and heading errors converge to zero. An external force or moment also changes the output accelerations. | I used the provisional profile in still water with no wind, waves, or external load. In a sensitivity test, I would vary the coefficients or apply a known load. |
| Measurement noise | Heading and body-velocity errors affect the computed distance rate and motor requests. | I used ideal simulated state feedback. I computed distance rate from **u**, **v**, and **θ** and used measured **r** for yaw rate. This avoids differentiating distance or heading measurements. In a noise test, I would add measurement noise before computing the commands. |
