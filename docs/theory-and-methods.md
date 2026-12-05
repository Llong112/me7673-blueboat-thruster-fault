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

Fossen’s planar equation balances the horizontal forces and the yaw moment. Gravity and buoyancy act vertically and contribute no restoring term in this plane.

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
- The terminal objective is to stop at the desired wall distance with the bow facing the wall. The boat’s final position along the wall is free.

**Disturbances and uncertainties**

- The baseline uses still water with zero current and omits wind and wave loads.
- The implemented baseline delivers 100% of each clipped motor command. The planned loss-of-effectiveness tests reduce port thrust to 75% or 50% of its clipped command during the approach. Starboard stays at 100%.
- The baseline holds the provisional inertia and damping parameters fixed.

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

## Controller Design
