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

**With the nonlinear controller, the inspection set is locally exponentially stable under nominal conditions.** If the boat starts near the desired stopping distance, nearly faces the wall, and moves slowly enough, its distance error, heading error, and velocity decay to zero. It can stop anywhere along the wall.

### 1. Open-loop equilibria and classification

**With the motors off, drag brings the boat to rest.** Every resting pose is an equilibrium, so the boat can stop at a different distance or heading from the one we want.

I set both delivered thrusts to zero and assume still water with no external load. At equilibrium, all six state derivatives must be zero. The first three give the condition on position and heading below.

~~~math
\dot{\eta}=J(\psi)\nu=0,\qquad
J(\psi)=
\begin{bmatrix}
\cos\psi&-\sin\psi&0\\
\sin\psi& \cos\psi&0\\
0&0&1
\end{bmatrix},\qquad
\det J(\psi)=1.
~~~

The rotation matrix **J** has determinant one, so a constant pose requires zero body velocity **ν**. With zero velocity and zero thrust, all three accelerations also vanish. This gives the full set of open-loop equilibria.

~~~math
\mathcal E_0=\{(x,y,\psi,0,0,0):\ (x,y)\in\mathbb R^2,\ \psi\in S^1\}.
~~~

To see what happens near a resting pose, I linearize at its heading <strong>ψ<sub>e</sub></strong>. The Coriolis terms are products of velocities, so they drop out at first order. The linearized matrix <strong>A<sub>e</sub></strong> is block triangular. Its two diagonal blocks give the factors of the characteristic polynomial.

~~~math
\begin{aligned}
A_e&=
\begin{bmatrix}0_{3\times3}&J(\psi_e)\\0_{3\times3}&-M^{-1}D\end{bmatrix},\\
\det(\lambda I-A_e)
&=\lambda^3
\left(\lambda+\frac{d_u}{m_u}\right)
\left(\lambda+\frac{d_v}{m_v}\right)
\left(\lambda+\frac{d_r}{I_z}\right).
\end{aligned}
~~~

The three velocity eigenvalues are **−0.5 s⁻¹** because the profile gives the same damping-to-inertia ratio in all three directions (**10/20 = 15/30 = 2/4 = 0.5 s⁻¹**). The three zero eigenvalues correspond to shifts in resting position or heading. To check stability in the nonlinear model, I multiply each force or moment equation by its velocity and add. The coupling terms cancel, and drag removes kinetic energy **K**. [BlueBoat dynamics profile](assets/blueboat-source/blueboat.json.txt)

~~~math
\begin{aligned}
K&=\tfrac12(m_u u^2+m_v v^2+I_zr^2),\\
\dot K
&=m_u u\dot u+m_v v\dot v+I_zr\dot r\\
&=u(m_vvr-d_u u)+v(-m_u ur-d_v v)+r((m_u-m_v)uv-d_r r)\\
&=\underbrace{[m_v-m_u+(m_u-m_v)]}_{0}uvr-d_u u^2-d_v v^2-d_r r^2\\
&=-10u^2-15v^2-2r^2=-(1\,\mathrm{s}^{-1})K.
\end{aligned}
~~~

The common damping-to-inertia ratio **δ** sets the decay rate. Integrating the energy equation gives both the kinetic energy and the size of the body velocity measured with the inertia matrix **M**.

~~~math
\begin{aligned}
K(t)&=K(0)e^{-2\delta t},\qquad\delta=0.5\,\mathrm{s}^{-1},\\
\|\nu(t)\|_M&=\sqrt{2K(t)}=e^{-\delta t}\|\nu(0)\|_M.
\end{aligned}
~~~

The boat travels a finite distance and turns through a finite angle before it comes to rest in the limit. Rotating into the map frame preserves horizontal speed. I bound that speed and the yaw rate by decaying exponentials, then integrate the remaining motion from time **t** onward.

~~~math
\begin{aligned}
\sqrt{\dot x^2+\dot y^2}&=\sqrt{u^2+v^2}
\le \sqrt{\frac{2K(0)}{\min(m_u,m_v)}}e^{-\delta t},\\
|\dot\psi|&=|r|\le\sqrt{\frac{2K(0)}{I_z}}e^{-\delta t},\\
\int_t^\infty e^{-\delta \sigma}\,d\sigma&=\frac{e^{-\delta t}}{\delta}.
\end{aligned}
~~~

**The rest set is globally exponentially stable in velocity for the unconstrained model.** A smaller initial velocity gives less total drift, so each resting pose is Lyapunov stable. A boat released at a neighboring resting pose stays there. A single resting pose therefore cannot attract all nearby trajectories. [Fossen’s marine craft model](https://www.fossen.biz/html/marineCraftModel.html)

### 2. Wall-inspection stability question

For inspection, I want the boat to stop at the selected gap and face the wall. I measure the gap along the unit normal **n**, which points from the water toward the wall. Here **p** is the boat’s map position, <strong>p<sub>w</sub></strong> is any point on the straight wall, and <strong>ψ<sub>f</sub></strong> is the clockwise heading of **n** from north. I choose a positive target distance <strong>d<sub>⋆</sub></strong> and hold it fixed for each run. The equations give the gap **d**, distance error <strong>e<sub>d</sub></strong>, and wrapped heading error **θ**.

~~~math
d=n^\top(p_w-p),\qquad e_d=d-d_\star,\qquad
\theta=\operatorname{wrap}_{(-\pi,\pi]}(\psi-\psi_f).
~~~

The inspection set contains every state with zero distance error, zero heading error, and zero surge, sway, and yaw rate. The along-wall coordinate is free.

~~~math
\mathcal E_{\mathrm{insp}}=\{X:e_d=0,\ \theta=0,\ u=v=r=0\}.
~~~

### 3. Lyapunov proof and controller structure

I use a Lyapunov function **V** to track distance error <strong>e<sub>d</sub></strong>, distance rate <strong>ė<sub>d</sub></strong>, heading error **θ**, and yaw rate **r**. The gains <strong>k<sub>d</sub></strong> and <strong>k<sub>ψ</sub></strong> are positive. The positive weight **w** sets how much the angular terms count relative to the distance terms.

~~~math
V=\tfrac12 k_d e_d^2+\tfrac12\dot e_d^2+
w\left[k_\psi(1-\cos\theta)+\tfrac12 r^2\right].
~~~

Near the desired heading, **1 − cos θ** is positive for every nonzero heading error. This makes **V** positive definite in the four variables. Using the fixed wall heading, I differentiate **V** and group the terms by distance rate and yaw rate.

~~~math
\begin{aligned}
\dot\theta&=r,\\
\dot V
&=k_de_d\dot e_d+\dot e_d\ddot e_d+
w k_\psi\sin\theta\,r+w r\dot r\\
&=\dot e_d(k_d e_d+\ddot e_d)+w r(k_\psi\sin\theta+\dot r).
\end{aligned}
~~~

I choose a restoring term and a positive damping gain for each output. The target distance acceleration <strong>μ<sub>d</sub></strong> and target yaw acceleration <strong>μ<sub>ψ</sub></strong> leave only damping in the two brackets of **V̇**.

~~~math
\mu_d=-k_de_d-c_d\dot e_d,\qquad
\mu_\psi=-k_\psi\sin\theta-c_\psi r,\qquad c_d,c_\psi>0.
~~~

To find the required thrust, I first project the body velocity onto the wall normal. Moving toward the wall reduces the gap. Differentiating this projection with the target distance and wall heading fixed gives the distance acceleration.

~~~math
\begin{aligned}
\dot e_d&=-u\cos\theta+v\sin\theta,\\
\ddot e_d&=-\dot u\cos\theta+\dot v\sin\theta+
(u\sin\theta+v\cos\theta)r.
\end{aligned}
~~~

With zero thrust, the model gives the surge, sway, and yaw accelerations <strong>a<sub>u</sub></strong>, <strong>a<sub>v</sub></strong>, and <strong>a<sub>r</sub></strong>. These include drag and coupling between the three motions.

~~~math
a_u=\frac{m_vvr-d_u u}{m_u},\qquad
a_v=\frac{-m_u ur-d_v v}{m_v},\qquad
a_r=\frac{(m_u-m_v)uv-d_r r}{I_z}.
~~~

I collect the distance acceleration at zero thrust in <strong>a<sub>d</sub></strong>. On the wall-facing branch <strong>|θ| &lt; π/2</strong>, the forward force has a component along the wall normal. I solve for that force and the yaw moment by setting both output accelerations to their targets. The superscript **c** marks a command.

~~~math
\begin{aligned}
a_d&=-a_u\cos\theta+a_v\sin\theta+(u\sin\theta+v\cos\theta)r,\\
\ddot e_d&=a_d-\frac{\cos\theta}{m_u}F_x,\qquad
\dot r=a_r+\frac{M_z}{I_z},\\
\ddot e_d=\mu_d&\quad\Longrightarrow\quad
F_x^c=\frac{m_u}{\cos\theta}(a_d-\mu_d),\\
\dot r=\mu_\psi&\quad\Longrightarrow\quad M_z^c=I_z(\mu_\psi-a_r).
\end{aligned}
~~~

If both motors deliver these commands, the restoring terms cancel in **V̇**. The remaining terms are minus a positive gain times each squared rate, so **V** can only decrease or stay constant.

~~~math
\begin{aligned}
\dot V
&=\dot e_d(k_de_d-k_de_d-c_d\dot e_d)
+w r(k_\psi\sin\theta-k_\psi\sin\theta-c_\psi r)\\
&=-c_d\dot e_d^2-wc_\psi r^2\le0.
\end{aligned}
~~~

**LaSalle’s invariance principle** asks which motions can stay in the set where **V̇ = 0**. Both rates can be zero at one instant while the boat still has a distance or heading error. To keep the rates at zero, both accelerations must also be zero. [\[2\]](references.md#ref-2)

~~~math
\begin{aligned}
\dot V=0&\ \Longrightarrow\ \dot e_d=r=0,\\
\ddot e_d=0&\ \Longrightarrow\ -k_de_d=0\ \Longrightarrow\ e_d=0,\\
\dot r=0&\ \Longrightarrow\ -k_\psi\sin\theta=0
\ \Longrightarrow\ \theta=0\quad (|\theta|<\pi/2).
\end{aligned}
~~~

On the wall-facing branch, only zero distance and heading errors can keep both rates at zero. In a sufficiently small compact, invariant sublevel set of **V**, the origin is therefore the largest invariant subset of **V̇ = 0** in the four output coordinates. LaSalle’s principle gives convergence of all four.

<strong id="sway-and-transverse-stability">The sideways speed also decays.</strong> Holding the gap still allows the boat to slide along the wall. I measure the along-wall coordinate <strong>s<sub>∥</sub></strong> toward starboard when the bow faces the wall. Once both errors and their rates are zero, the kinematics give **u = r = 0**. The sway equation then gives the sideways velocity **v** and the speed along the wall.

~~~math
\dot v=-\frac{d_v}{m_v}v,\qquad v(t)=v(0)e^{-d_vt/m_v},\qquad
\dot s_\parallel=u\sin\theta+v\cos\theta=v.
~~~

To check nearby trajectories, I solve the distance-rate equation for surge velocity **u** and substitute it into the sway equation.

~~~math
\begin{aligned}
u&=\frac{v\sin\theta-\dot e_d}{\cos\theta},\\
\dot v&=-\frac{d_v}{m_v}v
-\frac{m_u}{m_v}r\,\frac{v\sin\theta-\dot e_d}{\cos\theta}.
\end{aligned}
~~~

The coupling term in the sway equation is a product of small quantities, so it drops out at first order about rest. Linearizing the distance, heading, and sway equations gives the five poles that govern motion toward the inspection set.

~~~math
\chi_\perp(\lambda)=
(\lambda^2+c_d\lambda+k_d)
(\lambda^2+c_\psi\lambda+k_\psi)
(\lambda+d_v/m_v).
~~~

Each quadratic has positive damping and stiffness, so its two roots have negative real parts. The remaining pole is the negative sway damping rate. All five deviations from the inspection set therefore decay exponentially for sufficiently small initial errors in this smooth model. The along-wall speed also decays fast enough to have a finite integral, so the boat comes to rest at a finite position along the wall.

### 4. Scope, conditions, and robustness

The proof assumes a continuous-time model, still water, no external forces, and accurate state feedback. Both motors must stay below their 10 N thrust limit in either direction.

For any fixed positive target distance, the local proof uses small initial errors and the two strict thrust bounds below. The allocator clips each request at ±10 N. [BlueBoat thrust allocator](assets/blueboat-source/blueboat_allocator.hpp.txt)

~~~math
\left|\tfrac12(F_x^c+M_z^c/\ell)\right|<10\,\mathrm N,\qquad
\left|\tfrac12(F_x^c-M_z^c/\ell)\right|<10\,\mathrm N.
~~~

With nominal thrust delivery, the following bound on initial **V** keeps the boat’s reference point on the water side of the wall and its bow within 90° of the desired heading.

~~~math
|\theta(0)|<\pi/2,\qquad
V(0)<\min\left\{\tfrac12 k_d d_\star^2,\; w k_\psi\right\}.
~~~

At the wall (**d = 0**), the distance term alone reaches the first energy threshold. At **|θ| = π/2**, the heading term alone reaches the second. Starting below both is sufficient because **V** cannot increase. I still have to check the motor limits and the clearance of the physical hull separately.

<strong id="partial-thrust-loss">How does a weak motor change stability?</strong> I use <strong>γ<sub>i</sub></strong> for the fraction of motor **i**’s requested thrust that it delivers within the thrust limits. The healthy motor has gain one. For a smooth actuator that delivers zero thrust at zero command, the local gain is the slope of delivered thrust versus requested thrust at zero. The trials reduced modeled shaft power on one side at a time. The allocator converted each power fraction to a thrust fraction before applying it. [Power-to-thrust model](results-and-comparison.md#experiment-setup)

For the proof, I use the profile’s common surge and yaw decay rate **δ** to place both nominal output poles in each channel at **−δ**. Matching the coefficients gives the design gains below. The scored runs used calibrated gains. [Scored gain selection](results-and-comparison.md#experiment-setup)

~~~math
\begin{aligned}
\lambda^2+c\lambda+k&=(\lambda+\delta)^2
=\lambda^2+2\delta\lambda+\delta^2,\\
k_d=k_\psi=k&=\delta^2=0.25\,\mathrm{s}^{-2},\\
c_d=c_\psi=c&=2\delta=1.0\,\mathrm{s}^{-1}.
\end{aligned}
~~~

I linearize at rest, where both motor commands are within their limits. The vector **q** holds the distance and heading errors. The vectors <strong>t<sup>c</sup></strong> and <strong>t<sup>a</sup></strong> hold commanded and applied thrust in port, starboard order. The matrix **G** maps thrust to output acceleration, and **Γ** applies the individual motor gains.

~~~math
\begin{aligned}
q&=(e_d,\theta)^\top,\qquad \dot q=(-u,r)^\top,\\
\ddot q&=-\delta\dot q+G t^a,\qquad
G=\begin{bmatrix}-1/m_u&-1/m_u\\ \ell/I_z&-\ell/I_z\end{bmatrix},\\
t^a&=\Gamma t^c,\qquad \Gamma=\operatorname{diag}(\gamma_P,\gamma_S).
\end{aligned}
~~~

The nominal controller requests the acceleration **−kq − c q̇**. I set it equal to the acceleration of the healthy linearized plant and solve for the commanded thrust.

~~~math
-\delta\dot q+G t^c=-kq-c\dot q
\quad\Longrightarrow\quad
G t^c=-kq-(c-\delta)\dot q.
~~~

The nonzero thruster spacing makes **G** invertible. In motor coordinates **z**, each equation contains only its own motor’s thrust gain. This lets me find the effect of weakening one side.

~~~math
\begin{aligned}
z&=G^{-1}q,\qquad t^c=-kz-(c-\delta)\dot z,\\
\ddot z&=-\delta\dot z+\Gamma t^c
=-\delta\dot z-\Gamma[kz+(c-\delta)\dot z].
\end{aligned}
~~~

With the proof gains, the characteristic polynomial for motor **i** factors into two terms. One pole stays fixed and the other scales with the delivered-thrust gain.

~~~math
\begin{aligned}
0&=\lambda^2+[\delta+\gamma_i(c-\delta)]\lambda+\gamma_i k\\
&=\lambda^2+\delta(1+\gamma_i)\lambda+\gamma_i\delta^2\\
&=(\lambda+\delta)(\lambda+\gamma_i\delta).
\end{aligned}
~~~

For a constant <strong>0 &lt; γ<sub>i</sub> ≤ 1</strong>, the poles **−δ** and <strong>−γ<sub>i</sub>δ</strong> are both negative. Together with the decaying sway mode, they give local exponential convergence if the boat is close enough to the inspection set when the fault begins. As the motor weakens, the second pole moves toward zero. At complete thrust loss it reaches zero. The proof requires feasible thrust, zero persistent external load, and a known local thrust response to the motor power setting.

**The PD controller can stop with a small gap error.** At or inside its 0.1 m stationary-waypoint radius, it requests zero forward speed and the final heading. A boat already at rest there, with that heading, can stay at its current gap. I report the final distance error separately so this shows up in the comparison. [PD waypoint logic](assets/blueboat-source/blueboat.py.txt)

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
