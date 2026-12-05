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

### 1. Open-loop equilibria and classification

Set both delivered thruster forces to zero and assume still water with no external load. At equilibrium all six state derivatives vanish. The pose equation gives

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

Since **J** is invertible, **ν** must be zero. Substituting zero velocity and zero thrust into the force balances also gives zero acceleration. The equilibrium set therefore contains every pose at rest.

~~~math
\mathcal E_0=\{(x,y,\psi,0,0,0):\ (x,y)\in\mathbb R^2,\ \psi\in S^1\}.
~~~

At rest, the velocity products in the Coriolis term are second order. The linearization about any heading <strong>ψ<sub>e</sub></strong> is block triangular. Its characteristic polynomial is the product of the determinants of the two diagonal blocks of <strong>λI − A<sub>e</sub></strong>.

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

The ratios of linear damping to effective inertia are **10/20 = 15/30 = 2/4 = 0.5 s⁻¹** for the provisional BlueBoat profile. The three velocity eigenvalues are **−0.5 s⁻¹**. The three zero eigenvalues correspond to changing the resting position or heading. To classify these equilibria, consider the kinetic energy **K**. Multiplying the surge, sway, and yaw equations by their respective velocities gives the energy balance below. [BlueBoat dynamics profile](https://github.com/Llong112/uvms-simlab_coral/blob/lance/blueboat/resource/dynamics_profiles/blueboat.json)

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

Writing the common damping-to-inertia ratio as **δ**, integration gives

~~~math
\begin{aligned}
K(t)&=K(0)e^{-2\delta t},\qquad\delta=0.5\,\mathrm{s}^{-1},\\
\|\nu(t)\|_M&=\sqrt{2K(t)}=e^{-\delta t}\|\nu(0)\|_M.
\end{aligned}
~~~

The map-frame rotation preserves speed. Integrating the bounds on speed and yaw rate gives a finite change in pose.

~~~math
\begin{aligned}
\sqrt{\dot x^2+\dot y^2}&=\sqrt{u^2+v^2}
\le \sqrt{\frac{2K(0)}{\min(m_u,m_v)}}e^{-\delta t},\\
|\dot\psi|&=|r|\le\sqrt{\frac{2K(0)}{I_z}}e^{-\delta t},\\
\int_t^\infty e^{-\delta \sigma}\,d\sigma&=\frac{e^{-\delta t}}{\delta}.
\end{aligned}
~~~

The total drift shrinks with the initial velocity, so each trajectory approaches a resting pose. **The rest set is globally exponentially stable in velocity for the unconstrained model. Each individual rest pose is Lyapunov stable and fails to attract neighboring rest poses.** A boat released at rest retains its initial distance from the wall. [Fossen’s marine craft model](https://www.fossen.biz/html/marineCraftModel.html)

### 2. Wall-inspection stability question

**Will the boat stop at the selected perpendicular distance from the wall with its bow facing the wall, starting near that condition?** Let **p** be the boat’s map position, <strong>p<sub>w</sub></strong> any point on the straight wall, and **n** the unit normal pointing from the water toward the wall. The heading of **n**, measured clockwise from north, is the desired bow heading <strong>ψ<sub>f</sub></strong>. The selected stopping distance <strong>d<sub>⋆</sub></strong> is positive and fixed within a run. It can vary across trials.

~~~math
d=n^\top(p_w-p),\qquad e_d=d-d_\star,\qquad
\theta=\operatorname{wrap}_{(-\pi,\pi]}(\psi-\psi_f).
~~~

The target is a **set** because a stopped boat may finish anywhere along the wall.

~~~math
\mathcal E_{\mathrm{insp}}=\{X:e_d=0,\ \theta=0,\ u=v=r=0\}.
~~~

### 3. Lyapunov proof and controller structure

The candidate **V** depends on distance error <strong>e<sub>d</sub></strong>, distance rate <strong>ė<sub>d</sub></strong>, heading error **θ**, and yaw rate **r**. The gains <strong>k<sub>d</sub></strong> and <strong>k<sub>ψ</sub></strong> and the weight **w** are positive. The weight scales the angular terms relative to the distance terms.

~~~math
V=\tfrac12 k_d e_d^2+\tfrac12\dot e_d^2+
w\left[k_\psi(1-\cos\theta)+\tfrac12 r^2\right].
~~~

Since **1 − cos θ** is positive for every nonzero heading error near zero, **V** is positive definite in these four variables. Differentiating and using the heading kinematics gives

~~~math
\begin{aligned}
\dot\theta&=r,\\
\dot V
&=k_de_d\dot e_d+\dot e_d\ddot e_d+
w k_\psi\sin\theta\,r+w r\dot r\\
&=\dot e_d(k_d e_d+\ddot e_d)+w r(k_\psi\sin\theta+\dot r).
\end{aligned}
~~~

Choose the desired distance and yaw accelerations so that each bracket in the derivative supplies damping.

~~~math
\mu_d=-k_de_d-c_d\dot e_d,\qquad
\mu_\psi=-k_\psi\sin\theta-c_\psi r,\qquad c_d,c_\psi>0.
~~~

**How the thrusters realize these accelerations.** Project the body velocity onto the wall normal. Differentiating for a fixed target distance and fixed wall heading gives

~~~math
\begin{aligned}
\dot e_d&=-u\cos\theta+v\sin\theta,\\
\ddot e_d&=-\dot u\cos\theta+\dot v\sin\theta+
(u\sin\theta+v\cos\theta)r.
\end{aligned}
~~~

The preceding model gives the accelerations <strong>a<sub>u</sub></strong>, <strong>a<sub>v</sub></strong>, and <strong>a<sub>r</sub></strong> when the applied thrust is zero.

~~~math
a_u=\frac{m_vvr-d_u u}{m_u},\qquad
a_v=\frac{-m_u ur-d_v v}{m_v},\qquad
a_r=\frac{(m_u-m_v)uv-d_r r}{I_z}.
~~~

Substitute the surge, sway, and yaw equations into the output derivatives, then solve for the commanded force and moment. The superscript **c** denotes a command.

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

When the motors deliver the requested force and moment, substituting their accelerations into **V̇** cancels the distance and heading terms.

~~~math
\begin{aligned}
\dot V
&=\dot e_d(k_de_d-k_de_d-c_d\dot e_d)
+w r(k_\psi\sin\theta-k_\psi\sin\theta-c_\psi r)\\
&=-c_d\dot e_d^2-wc_\psi r^2\le0.
\end{aligned}
~~~

**LaSalle’s invariance principle** [\[2\]](references.md#ref-2) applies because the derivative is negative semidefinite on the invariant neighborhood considered below. The derivative can vanish at an instant with a nonzero distance or heading error. Staying in the zero-derivative set requires both rates and their derivatives to remain zero.

~~~math
\begin{aligned}
\dot V=0&\ \Longrightarrow\ \dot e_d=r=0,\\
\ddot e_d=0&\ \Longrightarrow\ -k_de_d=0\ \Longrightarrow\ e_d=0,\\
\dot r=0&\ \Longrightarrow\ -k_\psi\sin\theta=0
\ \Longrightarrow\ \theta=0\quad (|\theta|<\pi/2).
\end{aligned}
~~~

On a sufficiently small compact invariant sublevel of **V** in the four output coordinates, the origin is the largest invariant subset where **V̇** vanishes. LaSalle’s principle therefore gives convergence of all four regulated variables. [LaSalle’s invariance principle](https://underactuated.csail.mit.edu/lyapunov.html)

<strong id="sway-and-transverse-stability">Why sway also decays.</strong> A zero distance rate can coexist with motion parallel to the wall. Measure the along-wall coordinate <strong>s<sub>∥</sub></strong> toward starboard when the bow faces the wall. At zero output errors and rates, the kinematics give **u = r = 0**. The remaining equations reduce to

~~~math
\dot v=-\frac{d_v}{m_v}v,\qquad v(t)=v(0)e^{-d_vt/m_v},\qquad
\dot s_\parallel=u\sin\theta+v\cos\theta=v.
~~~

For nearby states, solve the distance-rate equation for **u** and substitute it into the sway equation.

~~~math
\begin{aligned}
u&=\frac{v\sin\theta-\dot e_d}{\cos\theta},\\
\dot v&=-\frac{d_v}{m_v}v
-\frac{m_u}{m_v}r\,\frac{v\sin\theta-\dot e_d}{\cos\theta}.
\end{aligned}
~~~

The last product has no first-order term at rest. Linearizing the two output equations and sway gives the characteristic polynomial for the five deviations from the target set.

~~~math
\chi_\perp(\lambda)=
(\lambda^2+c_d\lambda+k_d)
(\lambda^2+c_\psi\lambda+k_\psi)
(\lambda+d_v/m_v).
~~~

Each quadratic has positive damping and stiffness, so both its roots have negative real part. The sway root is also negative. The smooth nonlinear system is therefore **locally exponentially stable relative to the inspection set**. Surge, sway, and yaw rate decay. The along-wall speed is integrable, so the boat settles at a finite along-wall position.

### 4. Scope, conditions, and robustness

**Nominal guarantee.** For any fixed positive stopping distance, the proof applies to sufficiently small initial errors under the continuous-time planar model, accurate state feedback, still water, and zero external load. At a heading error of 90°, forward thrust has zero projection onto the wall normal and the distance-control inversion is singular. The allocator clips each motor command to ±10 N. The proof applies locally where both requested thrusts lie strictly inside these limits. [BlueBoat thrust allocator](https://github.com/Llong112/uvms-simulator_coral/blob/lance/blueboat/hardware/sim_vehicle_system_multi_interface.cpp#L1527-L1539)

~~~math
\left|\tfrac12(F_x^c+M_z^c/\ell)\right|<10\,\mathrm N,\qquad
\left|\tfrac12(F_x^c-M_z^c/\ell)\right|<10\,\mathrm N.
~~~

Under nominal thrust delivery, a sufficient bound on initial energy keeps the boat’s reference point on the water side of the wall and its bow on the wall-facing branch.

~~~math
|\theta(0)|<\pi/2,\qquad
V(0)<\min\left\{\tfrac12 k_d d_\star^2,\; w k_\psi\right\}.
~~~

Reaching **d = 0** requires at least the first energy level. Reaching **|θ| = π/2** requires at least the second. **V** cannot increase. Feasibility of the individual thrusts and clearance of the physical hull require separate checks.

<strong id="partial-thrust-loss">Partial loss of delivered thrust.</strong> Let <strong>γ<sub>i</sub></strong> be the fraction of the affected motor’s commanded thrust that it delivers. For a smooth nonlinear actuator with zero thrust at zero command, the same local calculation uses the slope of delivered versus commanded thrust at zero. The healthy motor has gain one. The planned trials reduce the remaining **motor power** on either port or starboard, one motor per run. Applying this proof to a power setting requires the simulator’s power-to-thrust relationship.

The provisional profile gives the same decay rate **δ** in surge and yaw. The following **proposed design gains** place the distance and heading channels’ repeated nominal poles at **−δ**. They specify the input–output feedback linearizing controller analyzed here.

~~~math
\begin{aligned}
\lambda^2+c\lambda+k&=(\lambda+\delta)^2
=\lambda^2+2\delta\lambda+\delta^2,\\
k_d=k_\psi=k&=\delta^2=0.25\,\mathrm{s}^{-2},\\
c_d=c_\psi=c&=2\delta=1.0\,\mathrm{s}^{-1}.
\end{aligned}
~~~

To test the same controller with a weak motor, linearize at rest and within the motor limits. Let **q** collect distance and heading errors, and let <strong>t<sup>c</sup></strong> and <strong>t<sup>a</sup></strong> collect the commanded and applied port/starboard thrusts in that order. To first order,

~~~math
\begin{aligned}
q&=(e_d,\theta)^\top,\qquad \dot q=(-u,r)^\top,\\
\ddot q&=-\delta\dot q+G t^a,\qquad
G=\begin{bmatrix}-1/m_u&-1/m_u\\ \ell/I_z&-\ell/I_z\end{bmatrix},\\
t^a&=\Gamma t^c,\qquad \Gamma=\operatorname{diag}(\gamma_P,\gamma_S).
\end{aligned}
~~~

The nominal controller requests accelerations **−kq − c q̇**. Equating them to the nominal linearized plant and solving gives

~~~math
-\delta\dot q+G t^c=-kq-c\dot q
\quad\Longrightarrow\quad
G t^c=-kq-(c-\delta)\dot q.
~~~

Since the thruster spacing is nonzero, **G** is invertible. Expressing the errors in motor coordinates **z** separates the effects of the two thrust gains.

~~~math
\begin{aligned}
z&=G^{-1}q,\qquad t^c=-kz-(c-\delta)\dot z,\\
\ddot z&=-\delta\dot z+\Gamma t^c
=-\delta\dot z-\Gamma[kz+(c-\delta)\dot z].
\end{aligned}
~~~

Substituting the chosen gains into each motor coordinate’s characteristic polynomial gives its poles.

~~~math
\begin{aligned}
0&=\lambda^2+[\delta+\gamma_i(c-\delta)]\lambda+\gamma_i k\\
&=\lambda^2+\delta(1+\gamma_i)\lambda+\gamma_i\delta^2\\
&=(\lambda+\delta)(\lambda+\gamma_i\delta).
\end{aligned}
~~~

For a fixed <strong>0 &lt; γ<sub>i</sub> ≤ 1</strong>, the poles are **−δ** and <strong>−γ<sub>i</sub>δ</strong>. Together with the decaying sway mode, this proves **local exponential convergence after a constant partial thrust loss** when the state at fault onset lies in the faulted system’s local operating region. A weaker motor slows one mode. At complete loss one pole reaches zero. Clipping, persistent external loads, and an unverified power-to-thrust response fall outside this guarantee.

**PD comparison.** For a stationary final waypoint, the PD controller requests zero forward speed and the final heading at or within its default 0.1 m waypoint radius. A boat already at rest there with the requested heading can remain at a small distance error. This explains why final distance error is worth reporting separately for the PD controller. [PD controller settings and waypoint logic](https://github.com/Llong112/uvms-simlab_coral/blob/lance/blueboat/simlab/controllers/blueboat.py#L22-L85)

## Controller Design

### 1. Controller structure and choice of outputs

The controller uses input–output feedback linearization [\[2\]](references.md#ref-2) to regulate the boat’s perpendicular distance from the wall and the heading of its bow. Forward thrust changes the approach speed, and the difference between port and starboard thrust produces the turning moment. The desired stopping distance is fixed during each run and can change between runs.

Start with the measured north–east position **p**, heading **ψ**, surge velocity **u**, sway velocity **v**, and yaw rate **r**. Choose a point <strong>p<sub>w</sub></strong> on the wall. The unit normal **n** points from the water toward the wall, and its heading <strong>ψ<sub>f</sub></strong> is measured clockwise from north. Project the displacement to the wall onto this normal to get the perpendicular distance **d**:

~~~math
p=\begin{bmatrix}x\\y\end{bmatrix},\qquad
n=\begin{bmatrix}\cos\psi_f\\\sin\psi_f\end{bmatrix},\qquad
d=n^\top(p_w-p).
~~~

The outputs are distance error <strong>e<sub>d</sub></strong> and heading error **θ**. Positive distance error means the boat is farther from the wall than the selected distance <strong>d<sub>⋆</sub></strong>. Positive heading error means the bow has turned clockwise from the wall-facing direction.

~~~math
e_d=d-d_\star,\qquad
\theta=\operatorname{wrap}_{(-\pi,\pi]}(\psi-\psi_f).
~~~

Forward motion toward the wall decreases **d**. Projecting the body velocities onto the fixed wall normal gives the distance rate, and the fixed normal makes the heading rate equal to **r**:

~~~math
\dot e_d=-u\cos\theta+v\sin\theta,\qquad
\dot\theta=r.
~~~

Differentiating each velocity and its heading-dependent projection gives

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

Let <strong>a<sub>u</sub></strong>, <strong>a<sub>v</sub></strong>, and <strong>a<sub>r</sub></strong> denote the surge, sway, and yaw accelerations at zero applied thrust. They follow from the [force and moment balances in Model Derivation](#deriving-the-equations-of-motion).

~~~math
a_u=\frac{m_vvr-d_u u}{m_u},\qquad
a_v=\frac{-m_u ur-d_v v}{m_v},\qquad
a_r=\frac{(m_u-m_v)uv-d_r r}{I_z}.
~~~

Forward force <strong>F<sub>x</sub></strong> adds surge acceleration, and yaw moment <strong>M<sub>z</sub></strong> adds yaw acceleration. Collecting the zero-thrust contributions to distance acceleration into <strong>a<sub>d</sub></strong> gives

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

Both outputs have relative degree two wherever **cos θ** is nonzero. The inputs first appear in the second derivatives, where each can set one output acceleration independently. At a 90° heading error, forward thrust has zero projection onto the wall normal. The design therefore operates in the wall-facing neighborhood <strong>|θ| &lt; π/2</strong>.

### 2. How the Lyapunov function determines the control law

The candidate **V** penalizes distance error, distance rate, heading error, and yaw rate. The weight **w** scales the heading and yaw-rate terms. Differentiating and collecting terms by rate gives the form used in [Stability Analysis](#3-lyapunov-proof-and-controller-structure).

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

Choose the target accelerations <strong>μ<sub>d</sub></strong> and <strong>μ<sub>ψ</sub></strong> so the first bracket damps the distance rate and the second damps the yaw rate:

~~~math
\mu_d=-k_de_d-c_d\dot e_d,\qquad
\mu_\psi=-k_\psi\sin\theta-c_\psi r.
~~~

Set the two output accelerations equal to their targets and solve for force and moment. The superscript **c** means “commanded.” The negative projection of forward force onto the distance coordinate determines the sign in the second line.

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

The model terms compensate for drag and velocity coupling. The distance and heading terms restore the selected gap and bow direction, while the rate terms damp the approach and turn.

### 3. Gain selection and the two motor commands

The gains <strong>k<sub>d</sub></strong>, <strong>k<sub>ψ</sub></strong>, <strong>c<sub>d</sub></strong>, <strong>c<sub>ψ</sub></strong>, and the weight **w** are positive. Near the desired heading, **sin θ** has slope one. With common stiffness **k** and damping **c**, both local error equations have the same characteristic polynomial. Choose a repeated pole at **−δ**, where **δ** is the provisional model’s natural surge and yaw decay rate:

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

These are analytically selected gains for the proposed nonlinear controller. With the provisional inertia and damping from Model Derivation, the numerical law uses only the two errors, the distance rate, and the measured body velocities. The force command is in newtons and the yaw moment command is in newton-metres:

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

Each thruster lies **ℓ** = 0.295 m from the centerline. Dividing the yaw moment by this offset gives the port-minus-starboard thrust difference. Adding and subtracting that difference from the force sum gives the port request <strong>T<sub>P</sub><sup>c</sup></strong> and starboard request <strong>T<sub>S</sub><sup>c</sup></strong>:

~~~math
\begin{aligned}
T_P^c+T_S^c&=F_x^c,&
T_P^c-T_S^c&=\frac{M_z^c}{\ell},\\
T_P^c&=\tfrac12\left(F_x^c+\frac{M_z^c}{\ell}\right),&
T_S^c&=\tfrac12\left(F_x^c-\frac{M_z^c}{\ell}\right).
\end{aligned}
~~~

At the simulator interface the controller sends the commanded body force and yaw moment. The downstream allocator computes these two thrust requests and clips each one independently to the interval from −10 N to +10 N. In the healthy model each motor delivers its clipped thrust. Under a fault, <strong>T<sub>P</sub></strong> and <strong>T<sub>S</sub></strong> denote the thrusts actually delivered after the loss. Their sum and signed difference determine the force and yaw moment on the hull.

_Sign check. With the boat at rest, facing the wall, and 1 m farther away than the selected stopping distance, the nominal law requests 5 N forward and zero yaw moment. Each motor is asked for 2.5 N forward._

### 4. Stability guarantee and robustness

When the motors deliver the requested force and yaw moment, substituting the target accelerations into **V̇** gives

~~~math
\begin{aligned}
\dot V
&=\dot e_d(-c_d\dot e_d)+wr(-c_\psi r)\\
&=-c_d\dot e_d^2-wc_\psi r^2\le0.
\end{aligned}
~~~

Remaining in the set where **V̇** vanishes requires both the distance rate and yaw rate to stay zero. The closed-loop equations then require zero distance error and zero heading error in the wall-facing neighborhood.

With both output errors and rates zero, surge velocity **u** and yaw rate **r** vanish. The remaining sway velocity **v** obeys

~~~math
\dot v=-\frac{d_v}{m_v}v.
~~~

The sway damping is positive, so motion parallel to the wall also decays. For the nominal continuous-time model with accurate state feedback and feasible thrust commands, the inspection set is locally exponentially stable. From sufficiently small initial errors in the full vessel state, the boat comes to rest at the selected distance with its bow toward the wall. Its final position along the wall is free. [Transverse linearization in Stability Analysis](#sway-and-transverse-stability)

The planned comparisons pair the nonlinear controller and the PD controller at the same initial state, target distance, fault time, and motor limits. The comparison measures distance error, heading error, time to come to rest within tolerance, and requested thrust. [Results and Comparison](results-and-comparison.md)

| Effect | How it affects the controller | How it is addressed or tested |
|---|---|---|
| Motor fault | Losing thrust on one side changes both the applied force and yaw moment. | Test port and starboard separately at 75% and 50% remaining **motor power**, across multiple stopping distances. Each setting needs a verified power-to-thrust mapping in the simulator’s actuator model. The local proof assumes a fixed positive **thrust gain** and feasible commands. [Partial-thrust-loss proof](#partial-thrust-loss) |
| Saturation | Both motors share the surge and yaw demands. Nominal cancellation holds while the requested force and moment are delivered. | Log requested and delivered thrust for each motor and the time each spends at its forward or reverse limit. |
| Parameter error or external loads | Incorrect inertia or damping leaves residual acceleration after cancellation. An external force or moment also changes the output accelerations. | The baseline fixes the provisional inertia and drag values and assumes still water with no wind, waves, or external load. Varying the coefficients or applying a known load are proposed sensitivity tests. |
| Measurement noise | Errors in heading or body velocity affect the computed distance rate and motor commands. | The baseline uses ideal state feedback from simulated pose and body velocity. Compute distance rate from **u**, **v**, and **θ**, and use measured **r** for yaw rate. This avoids differentiating noisy distance or heading samples. Adding measurement noise is a proposed test. |
