# Theory and Methods

The BlueBoat is a twin-thruster surface vessel approaching a straight wall for inspection. Its objective is to **stop at a given distance from the wall, with its bow facing the wall**. Its final position can be anywhere along the wall. The port and starboard thrusters provide both propulsion and steering, so a loss of thrust on one side changes how quickly the boat approaches the wall and which direction it turns. This project compares an input–output feedback linearizing controller with a PD controller under the same thruster faults.

The boat has **three degrees of freedom** in the horizontal plane. It can move forward or backward (*surge*), move sideways (*sway*), and turn (*yaw*). Describing both its pose and its velocity gives six states. The simulator uses a north–east map frame and a forward–starboard body frame, with positive yaw clockwise when viewed from above.

| State | Physical meaning (frame) | Unit |
|---|---|---|
| x | North position (map frame) | m |
| y | East position (map frame) | m |
| ψ | Heading of the bow, measured clockwise from north (map frame) | rad |
| u | Surge velocity, positive forward (body frame) | m/s |
| v | Sway velocity, positive to starboard (body frame) | m/s |
| r | Yaw rate, positive when the bow turns to starboard (body frame) | rad/s |

The pose vector η and the velocity vector ν are stacked to form the six-state vector X.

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

The body frame describes motion relative to the boat, while the map frame tells us where the boat is relative to the wall. For example, moving straight forward increases x when the bow points north and increases y when the bow points east. The heading ψ lets us convert surge and sway into north and east velocities. Integrating those velocities over time gives the boat’s position from its starting point.

## Model Derivation

### Planar equations of motion

For a level BlueBoat operating in still water, we use the three-degree-of-freedom form of Fossen’s marine craft equation with linear damping:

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

The three rows describe surge, sway, and yaw, respectively. The first term gives the force or moment required to accelerate the vessel, including the effect of added mass from the surrounding water. The second term captures the coupling between translation and rotation. The third term represents linear hydrodynamic drag. In this planar model, the effective inertia matrix M and the linear damping matrix D are diagonal.

On the right, τ contains the forward force, sideways force, and yaw moment delivered by the thrusters. The thruster arrangement determines the zero in the second row and the signs of the other two entries.

### Applied force and yaw moment from the thrusters

Let the subscripts P and S denote the port and starboard thrusters. Each thrust is the force actually delivered by that thruster, measured in newtons and taken as positive forward. In the simulation model, each thruster is a lateral distance ℓ from the vessel centerline. Since the body-frame lateral axis points toward starboard, the thruster positions have opposite signs:

~~~math
\ell = 0.295\,\mathrm{m},
\qquad
y_P = -\ell,
\qquad
y_S = +\ell.
~~~

Both thrusters act along the boat’s forward axis. Their thrusts therefore add in surge, and neither thruster applies a direct sway force:

~~~math
F_x = T_P + T_S,
\qquad
F_y = 0.
~~~

Each thruster also produces a yaw moment because its line of action is offset from the centerline. For thruster i, the vertical component of the moment is

~~~math
(\mathbf{r}_i \times \mathbf{F}_i)_z
= x_i F_{y,i} - y_i F_{x,i}.
~~~

The lateral force component is zero, so only the second term contributes. Substituting the port and starboard offsets gives

~~~math
\begin{aligned}
M_z
&= -y_P T_P - y_S T_S \\
&= -(-\ell)T_P - (+\ell)T_S \\
&= \ell(T_P - T_S).
\end{aligned}
~~~

Together, these relations map the two delivered thrusts to the forward force and yaw moment. Denote this force–moment pair by U and the thrust allocation matrix by B:

~~~math
\underbrace{
\begin{bmatrix}
F_x \\
M_z
\end{bmatrix}
}_{U}
=
\underbrace{
\begin{bmatrix}
1 & 1 \\
\ell & -\ell
\end{bmatrix}
}_{B}
\begin{bmatrix}
T_P \\
T_S
\end{bmatrix}.
~~~

The first row shows that the thrusts add to drive the boat forward. The second shows that equal thrusts produce zero yaw moment. For example, if the starboard thruster loses thrust while the port thruster maintains its forward thrust, the total forward force decreases and the yaw moment becomes positive, turning the bow toward starboard. The boat can still develop sway velocity through the coupling in its equations of motion, even though the thrusters apply no direct sideways force.

## Stability Analysis

## Controller Design
