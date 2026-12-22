# Kinematic Modelling and Control of a Five-Axis Servo-Driven Robot Arm

This repository documents the kinematics of a five-axis articulated robot arm with a parallel gripper, built from six MG996R hobby servos and controlled by an STM32F407 microcontroller. It covers the Denavit–Hartenberg (DH) model, forward kinematics, orientation representation, the manipulator Jacobian, inverse kinematics, differential kinematics and trajectory generation. Every result is evaluated at the reference configuration HOME. The C source of the algorithms, as executed on the controller, is included with the corresponding equations.

<p align="center">
  <img src="robot/robot_at_home.png" width="620" alt="Robot arm at HOME">
  <br><em>Figure 1. CAD model of the robot arm in the HOME configuration (SolidWorks).</em>
</p>

## Contents

1. [System Description](#1-system-description)
2. [Kinematic Model (Denavit–Hartenberg)](#2-kinematic-model-denavithartenberg)
3. [Forward Kinematics](#3-forward-kinematics)
4. [Orientation Representation: Euler Angles](#4-orientation-representation-euler-angles)
5. [Manipulator Jacobian](#5-manipulator-jacobian)
6. [Inverse Kinematics](#6-inverse-kinematics)
7. [Differential Kinematics](#7-differential-kinematics)
8. [Trajectory Generation](#8-trajectory-generation)
9. [Firmware Implementation](#9-firmware-implementation)
10. [Control Hardware](#10-control-hardware)
11. [Repository Structure](#11-repository-structure)
12. [References](#12-references)

## 1. System Description

The manipulator has five revolute joints: base yaw (J1), shoulder pitch (J2), elbow pitch (J3), wrist roll (J4) and wrist pitch (J5). A sixth servo drives the gripper. Because the arm has five joints, the end-effector task is five-dimensional: the three components of the tool-centre-point (TCP) position plus the two-degree-of-freedom direction of the gripper axis $a = z_6$. Rotation about the gripper axis itself is not independently controllable.

*Table 1. Main characteristics of the system.*

| Item | Value |
|---|---|
| Joints | 5 revolute + 1 gripper |
| Actuators | 6 × MG996R servo, PWM (TIM4: J1–J4, TIM2: J5 and gripper) |
| Controller | STM32F407VGT6 (Cortex-M4F, single-precision FPU) |
| Control period | 10 ms (100 Hz trajectory interpolation) |
| Main link lengths | $a_2 = 200$ mm (upper arm), $d_4 = 180$ mm (forearm), $d_6 = 78.75$ mm (wrist to TCP) |
| Joint limits | $\pm 90^\circ$ on every joint |
| Task space | TCP position $p \in \mathbb{R}^3$ and gripper-axis direction $a \in S^2$ |

## 2. Kinematic Model (Denavit–Hartenberg)

The standard DH convention is used. The homogeneous transformation from frame $i-1$ to frame $i$ is

$$
A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i) =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix},
$$

where the DH joint angle is related to the joint variable $q_i$ by a constant offset, $\theta_i = q_i + \theta_{0i}$. The offsets make $q = 0$ coincide with the configuration modelled in CAD. Frame 6 is a fixed tool frame located at the TCP.

*Table 2. DH parameters (lengths in mm, angles in rad).*

| $i$ | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ |
|---|---|---|---|---|
| 1 | $q_1$ | 40.2765 | 13.9185 | $+\pi/2$ |
| 2 | $q_2 + 1.394111$ | 0 | 200.000 | 0 |
| 3 | $q_3 - 0.127714$ | −15.175 | 6.374 | $-\pi/2$ |
| 4 | $q_4 - \pi$ | 180.000 | −8.871 | $-\pi/2$ |
| 5 | $q_5$ | 30.074 | 18.438 | $+\pi/2$ |
| 6 (TCP) | 0 | 78.750 | 0 | 0 |

The same table is given as an image in [`DH_Table/bang_DH.png`](DH_Table/bang_DH.png).

The reference configuration is

$$
q_{\text{HOME}} = (0,\ 0.1,\ 22.2,\ 0,\ 85.2)^\circ ,
$$

for which the TCP lies at $p = (-113.40,\ -14.90,\ 158.44)$ mm with the gripper pointing vertically downwards.

<p align="center">
  <img src="DH_Table/sketch_DH_HOME.png" width="420" alt="DH frames at HOME">
  <br><em>Figure 2. DH coordinate frames at HOME. Joint i rotates about axis z<sub>i−1</sub> by θ<sub>i</sub>. Axis directions are computed from the forward kinematics; the short offsets a<sub>1</sub>, d<sub>3</sub>, a<sub>3</sub>, a<sub>4</sub>, d<sub>5</sub>, a<sub>5</sub> are drawn enlarged for legibility.</em>
</p>

## 3. Forward Kinematics

The pose of the tool frame relative to the base frame is the product of the link transformations,

$$
T_{06}(q) = A_1A_2A_3A_4A_5A_6 = \begin{bmatrix} R_{06} & p_{06} \\ 0 & 1 \end{bmatrix}.
$$

With the abbreviations $c_i = \cos\theta_i$, $s_i = \sin\theta_i$, $c_{23} = \cos(\theta_2 + \theta_3)$ and $s_{23} = \sin(\theta_2 + \theta_3)$, the individual link matrices take the form shown in Figure 3.

<p align="center">
  <img src="Kinematics/ma%20tr%E1%BA%ADn%20bi%E1%BA%BFn%20%C4%91%E1%BB%95i/links_transf.png" width="460" alt="Link transformations">
  <br><em>Figure 3. Link transformations A<sub>1</sub> … A<sub>6</sub> in symbolic form.</em>
</p>

**Orientation.** Multiplying the rotational parts gives the closed-form rotation matrix of Figure 4.

<p align="center">
  <img src="Kinematics/Rotation/Screenshot%202026-12-22%20102720.png" width="800" alt="R06 general form">
  <br><em>Figure 4. Elements of R<sub>06</sub> in closed form.</em>
</p>

**Position.** Define the intermediate quantities

$$
\begin{aligned}
u &= a_3 + a_4c_4 + a_5c_4c_5 + d_6c_4s_5 - d_5s_4, \qquad
w = a_5s_5 - d_6c_5 - d_4, \\
v &= a_4s_4 + a_5s_4c_5 + d_6s_4s_5 + d_5c_4, \qquad
r = a_1 + a_2c_2 + c_{23}u + s_{23}w, \qquad e = d_3 - v .
\end{aligned}
$$

The TCP position is then

$$
p_{06} = \begin{bmatrix} c_1 r + s_1 e \\ s_1 r - c_1 e \\ d_1 + a_2s_2 + s_{23}u - c_{23}w \end{bmatrix}.
$$

**Evaluation at HOME.** Substituting $q_{\text{HOME}}$ gives the matrices of Figures 5 and 6. The third column of $R_{06}$, $z_6 = (0.001033,\ 0,\ -0.999999)$, confirms that the gripper points downwards, inclined by $0.059^\circ$ from the vertical.

<p align="center">
  <img src="Kinematics/ma%20tr%E1%BA%ADn%20bi%E1%BA%BFn%20%C4%91%E1%BB%95i/Transformation_Matrix.png" width="440" alt="T06 at HOME">
  <br><em>Figure 5. Homogeneous transformation T<sub>06</sub> at HOME (mm).</em>
</p>

<p align="center">
  <img src="Kinematics/Rotation/Rotation_Matrix.png" width="340" alt="R06 at HOME">
  <br><em>Figure 6. Rotation matrix R<sub>06</sub> at HOME.</em>
</p>

## 4. Orientation Representation: Euler Angles

The rotation matrix $R_{06} = [r_{ij}]$ is expressed with two Euler-angle conventions.

**ZYZ convention.** $R = R_z(\varphi)\,R_y(\theta)\,R_z(\psi)$. For $\sin\theta > 0$,

$$
\theta = \operatorname{atan2}\!\left(\sqrt{r_{13}^2 + r_{23}^2},\ r_{33}\right), \qquad
\varphi = \operatorname{atan2}(r_{23},\ r_{13}), \qquad
\psi = \operatorname{atan2}(r_{32},\ -r_{31}).
$$

The angles $(\varphi, \theta)$ give the direction of the gripper axis, and $\psi$ is the rotation about it. The representation is singular for $\theta = 0$ or $\pi$, where only $\varphi \pm \psi$ is defined.

**ZYX (yaw–pitch–roll) convention.** $R = R_z(\alpha)\,R_y(\beta)\,R_x(\gamma)$, equivalent to roll $\gamma$ about $x_0$, then pitch $\beta$ about $y_0$, then yaw $\alpha$ about $z_0$ (fixed axes). For $\cos\beta > 0$,

$$
\beta = \operatorname{atan2}\!\left(-r_{31},\ \sqrt{r_{11}^2 + r_{21}^2}\right), \qquad
\alpha = \operatorname{atan2}(r_{21},\ r_{11}), \qquad
\gamma = \operatorname{atan2}(r_{32},\ r_{33}).
$$

This representation is singular for $\beta = \pm\pi/2$.

At HOME (Figure 7) the ZYZ angles are $(0.019^\circ,\ 179.941^\circ,\ -179.981^\circ)$. Since $\theta$ is within $0.06^\circ$ of $180^\circ$, the configuration lies close to the ZYZ singularity, and only $\theta$ and $\varphi - \psi = 180^\circ$ are well conditioned. The ZYX angles $(0^\circ,\ -0.059^\circ,\ -180^\circ)$ are far from their singularity and give a direct interpretation: a $180^\circ$ roll about $x_0$ turns the gripper downwards, and the small pitch is the same $0.059^\circ$ inclination observed in $z_6$.

<p align="center">
  <img src="Kinematics/euler%20ZYZ%26ZYX.png" width="340" alt="Euler angles at HOME">
  <br><em>Figure 7. Euler angles of R<sub>06</sub> at HOME (degrees).</em>
</p>

## 5. Manipulator Jacobian

The geometric Jacobian relates joint velocities to the linear and angular velocity of the tool frame, $[\,v;\ \omega\,] = J(q)\,\dot q$. For revolute joints its $i$-th column is

$$
J_i = \begin{bmatrix} z_{i-1} \times (p_{06} - o_{i-1}) \\ z_{i-1} \end{bmatrix}, \qquad i = 1, \dots, 5,
$$

where $z_{i-1}$ and $o_{i-1}$ are the $z$-axis and origin of frame $i-1$, both expressed in the base frame. The first three rows equal the partial derivatives $\partial p_{06}/\partial \theta_i$ of the position equations in Section 3.

<p align="center">
  <img src="Kinematics/Jacobian_Matrix.png" width="560" alt="Jacobian at HOME">
  <br><em>Figure 8. Jacobian J (6 × 5) at HOME. Rows 1–3 in mm/rad, rows 4–6 dimensionless.</em>
</p>

At HOME the Jacobian has full rank 5. The singular values of the position block $J_v$ are 211.41, 161.19 and 132.57 mm/rad, so its condition number is 1.59 and the arm is well away from a kinematic singularity.

## 6. Inverse Kinematics

Inverse kinematics is solved geometrically, and each candidate solution is then refined numerically.

**Arm sub-problem.** The wrist point $W$ lies on the axis of J4 and is first estimated as $W = p - d_6\,a$. Joints 1–3 follow from

$$
A = s_A\sqrt{W_x^2 + W_y^2 - d_3^2}, \qquad
\theta_1 = \operatorname{atan2}(W_y, W_x) + \operatorname{atan2}(d_3, A),
$$

$$
r = A - a_1,\quad h = W_z - d_1,\quad R_4 = \sqrt{a_3^2 + d_4^2},\quad \gamma = \operatorname{atan2}(d_4, a_3),
$$

$$
\cos\delta = \frac{r^2 + h^2 - a_2^2 - R_4^2}{2a_2R_4},\quad \delta = s_E\arccos(\cdot),\quad
\theta_2 = \operatorname{atan2}(h, r) - \operatorname{atan2}(R_4\sin\delta,\ a_2 + R_4\cos\delta),\quad
\theta_3 = \delta - \gamma .
$$

**Wrist sub-problem.** With frame 3 known, the DH structure gives $a = \sin\theta_5\,x_4 + \cos\theta_5\,z_3$. Therefore

$$
\theta_5 = s_W\operatorname{atan2}\!\left(\lVert a - (a\cdot z_3)z_3\rVert,\ a\cdot z_3\right), \qquad
x_4 = s_W\,\frac{a - (a\cdot z_3)z_3}{\lVert a - (a\cdot z_3)z_3\rVert}, \qquad
\theta_4 = \operatorname{atan2}(x_4\cdot y_3,\ x_4\cdot x_3).
$$

The joint variables follow as $q_i = \theta_i - \theta_{0i}$.

**Wrist offset.** Because $a_4$, $d_5$ and $a_5$ are non-zero, the true wrist point depends on $q_4$ and $q_5$. The estimate is corrected by the fixed-point iteration $W \leftarrow W + 0.5\,(p - p_{06}(q))$ until the position error falls below 0.01 mm.

**Solution branches.** The signs $s_A, s_E, s_W \in \{-1, +1\}$ (shoulder, elbow, wrist) give up to eight solutions. Branches violating the joint limits are discarded. The remaining ones are refined with the numerical method below, and the solution closest to the current configuration (minimum $\max_j |q_j - q_{j,\text{now}}|$) is selected. For the HOME pose, only one of the eight branches lies within the joint limits, and it reproduces $q_{\text{HOME}}$.

**Numerical refinement.** A damped Gauss–Newton iteration uses the differential-kinematics step of Section 7 with $K = 1$ and no feed-forward term. The step is limited to 0.15 rad and joints are clamped to their limits. The iteration terminates at 0.05 mm position error and $10^{-3}$ rad orientation error.

## 7. Differential Kinematics

Joint velocities are computed by closed-loop inverse kinematics (CLIK) with damped least squares (DLS). Let $b_1, b_2$ be unit vectors orthogonal to the gripper axis $a$, and let $L = 100$ mm scale the orientation rows to the units of the position rows. The $5 \times 5$ task Jacobian and task error are

$$
J_t = \begin{bmatrix} J_v \\ L\,b_1^{T}J_\omega \\ L\,b_2^{T}J_\omega \end{bmatrix}, \qquad
e = \begin{bmatrix} p_d - p \\ L\,b_1^{T}e_\omega \\ L\,b_2^{T}e_\omega \end{bmatrix}, \qquad
e_\omega = \frac{a \times a_d}{\lVert a \times a_d\rVert}\operatorname{atan2}\!\left(\lVert a \times a_d\rVert,\ a\cdot a_d\right).
$$

The joint velocity is

$$
\dot q = J_t^{T}\left(J_tJ_t^{T} + \lambda^2 I\right)^{-1}\left(\dot x_d + K e\right), \qquad K = 10\ \text{s}^{-1},
$$

with a damping factor that depends on the smallest singular value $\sigma_{\min}$ of $J_t$:

$$
\lambda = \begin{cases} \lambda_{\max}\sqrt{1 - (\sigma_{\min}/\varepsilon)^2}, & \sigma_{\min} < \varepsilon, \\ 0, & \text{otherwise}, \end{cases}
\qquad \varepsilon = 8,\quad \lambda_{\max} = 12 .
$$

Away from singularities $\lambda = 0$ and the expression reduces to the pseudo-inverse solution. Near a singularity the gain along the singular direction is $\sigma/(\sigma^2 + \lambda^2) \le 1/(2\lambda)$, so the joint velocities remain bounded at the cost of a small tracking error.

## 8. Trajectory Generation

All motions use quintic time scaling, which gives zero velocity and acceleration at both ends of the motion:

$$
s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5, \qquad \tau = t/T, \qquad \max s' = 1.875, \quad \max s'' = 5.7735 .
$$

**Joint-space motion (MoveJ).** Each joint follows $q_j(t) = q_{0j} + (q_{1j} - q_{0j})\,s(t/T)$. All joints share the duration

$$
T = \max_j\left(T_{\min},\ \frac{1.875\,|\Delta q_j|}{\dot q_{\max,j}\,v},\ \sqrt{\frac{5.7735\,|\Delta q_j|}{\ddot q_{\max,j}\,v}}\right),
$$

where $v \in (0, 1]$ is the speed override. All joints therefore start and stop together.

**Linear motion (MoveL).** The TCP follows a straight line, and the gripper axis is interpolated by spherical linear interpolation (slerp):

$$
p(s) = p_0 + s\,(p_1 - p_0), \qquad
a(s) = \frac{\sin\big((1-s)\varphi\big)\,a_0 + \sin(s\varphi)\,a_1}{\sin\varphi}, \qquad \varphi = \arccos(a_0\cdot a_1).
$$

At every 10 ms cycle the desired velocity $\dot x_d = [\,p'(s);\ a'(s)\,]\,\dot s$ is passed to the CLIK law of Section 7, and the joints are integrated as $q \leftarrow q + \dot q\,\Delta t$. Before execution, the complete motion is simulated. It is rejected if the target is unreachable, if the path deviates by more than 1 mm or $1^\circ$ (indicating a singular region), or if a joint limit would be exceeded. If a joint is too fast, the duration is extended and the simulation is repeated.

**Circular motion (MoveC).** For a start point $p_0$, via point $p_v$ and end point $p_1$, with $u = p_v - p_0$, $w = p_1 - p_0$ and $n = u \times w$, the centre of the circle through the three points is

$$
c = p_0 + \frac{\lVert u\rVert^2\,(w \times n) + \lVert w\rVert^2\,(n \times u)}{2\lVert n\rVert^2},
$$

and the path is $p(s) = c + R\,(\cos(s\Theta)\,e_1 + \sin(s\Theta)\,e_2)$. Orientation and joint computation are the same as for MoveL.

**Multi-point motion (spline).** For a sequence of taught joint configurations, a natural cubic spline ($M_0 = M_n = 0$) is fitted to each joint by solving the tridiagonal system

$$
h_{i-1}M_{i-1} + 2(h_{i-1} + h_i)M_i + h_iM_{i+1} = 6\left(\frac{y_{i+1} - y_i}{h_i} - \frac{y_i - y_{i-1}}{h_{i-1}}\right).
$$

The spline parameter is then time-warped by $s(\tau)$. The motion starts and stops at rest and has continuous velocity through the intermediate points.

## 9. Firmware Implementation

The algorithms above run on the STM32F407 in single precision. The source files are in [`Kinematics/algorithms/c_firmware`](Kinematics/algorithms/c_firmware).

*Table 3. Correspondence between algorithms and source code.*

| Algorithm | Source file | Functions |
|---|---|---|
| Forward kinematics | `kinematics.c` | `kin_fk_frames`, `kin_fk` |
| Geometric Jacobian | `kinematics.c` | `kin_jacobian` |
| Inverse kinematics, geometric | `kinematics.c` | `geo_arm`, `geo_wrist`, `kin_ik_geometric_seeds`, `kin_ik_geometric` |
| Inverse kinematics, numerical | `kinematics.c` | `kin_ik`, `kin_ik_multi` |
| Differential kinematics (CLIK + DLS) | `kinematics.c` | `dls_step`, `kin_clik_qdot` |
| Quintic polynomial | `axis.c` | `axis_quintic_coef`, `axis_quintic_eval` |
| MoveJ | `traj.c` | `movej_plan`, `traj_movej` |
| MoveL, MoveC | `traj.c` | `path_eval`, `cart_step`, `cart_precheck`, `traj_movel`, `traj_movec` |
| Spline | `traj.c` | `spline_solve`, `spline_eval`, `traj_spline` |
| 100 Hz interpolation loop | `traj.c` | `traj_tick` |

## 10. Control Hardware

<p align="center">
  <img src="hardware/schematic.png" width="760" alt="Schematic">
  <br><em>Figure 9. Wiring schematic of the controller (STM32F407VGT6, servos, TFT touch display, SD card, power stage).</em>
</p>

The pin assignment, derived from the CubeMX configuration [`Robot_Controller.ioc`](hardware/Robot_Controller.ioc), is listed in [`hardware/README.md`](hardware/README.md). A vector version of the schematic is provided in [`hardware/schematic.pdf`](hardware/schematic.pdf).

## 11. Repository Structure

```
robot-6DOF/
├── DH_Table/                  DH parameter table and DH frame sketch at HOME
├── Kinematics/
│   ├── ma trận biến đổi/      link transformations A1…A6 and T06 at HOME
│   ├── Rotation/              R06 in closed form and at HOME
│   ├── euler ZYZ&ZYX.png      Euler angles at HOME
│   ├── Jacobian_Matrix.png    Jacobian at HOME
│   └── algorithms/c_firmware/ kinematics.c/.h, traj.c/.h, axis.c/.h
├── hardware/                  schematic, pin map, CubeMX configuration
└── robot/                     CAD view at HOME
```

## 12. References

1. M. W. Spong, S. Hutchinson and M. Vidyasagar, *Robot Modeling and Control*, 2nd ed. Hoboken, NJ: Wiley, 2020.
2. B. Siciliano, L. Sciavicco, L. Villani and G. Oriolo, *Robotics: Modelling, Planning and Control*. London: Springer, 2009.
3. J. J. Craig, *Introduction to Robotics: Mechanics and Control*, 4th ed. Pearson, 2017.
4. K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press, 2017.
5. C. W. Wampler, "Manipulator inverse kinematic solutions based on vector formulations and damped least-squares methods," *IEEE Transactions on Systems, Man, and Cybernetics*, vol. 16, no. 1, pp. 93–101, 1986.
6. Y. Nakamura and H. Hanafusa, "Inverse kinematic solutions with singularity robustness for robot manipulator control," *Journal of Dynamic Systems, Measurement, and Control*, vol. 108, no. 3, pp. 163–171, 1986.
7. K. Shoemake, "Animating rotation with quaternion curves," *Computer Graphics (Proc. SIGGRAPH '85)*, vol. 19, no. 3, pp. 245–254, 1985.
