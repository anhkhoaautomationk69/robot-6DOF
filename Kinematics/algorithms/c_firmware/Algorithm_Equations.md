# Kinematics of the MG996R Arm: Equations Used in the Firmware

Lecture slides. One slide per step of each algorithm: what is given, what is computed, the equations, and the C function that evaluates them on the STM32 (`algorithms/c_firmware`).

| Part | Slides |
|---|---|
| A. Model | [1 Robot model](#slide-1--robot-model) |
| B. Forward kinematics | [2 Link transform](#slide-2--dh-link-transform) · [3 Frames and TCP](#slide-3--frames-tcp-and-gripper-axis) · [4 Jacobian](#slide-4--geometric-jacobian) |
| C. Differential kinematics | [5 5-D task](#slide-5--five-dimensional-task) · [6 Task error](#slide-6--task-error-and-feed-forward) · [7 DLS](#slide-7--damped-least-squares) · [8 Damping](#slide-8--adaptive-damping) · [9 CLIK](#slide-9--closed-loop-inverse-kinematics) |
| D. Inverse kinematics | [10 Numerical IK](#slide-10--numerical-ik) · [11 Wrist point](#slide-11--geometric-ik-wrist-point) · [12 Joints 1–3](#slide-12--geometric-ik-joints-1-to-3) · [13 Joints 4–5](#slide-13--geometric-ik-joints-4-and-5) · [14 Branches](#slide-14--geometric-ik-offset-correction-and-branches) |
| E. Trajectories | [15 Quintic](#slide-15--quintic-time-scaling) · [16 Quintic from a moving state](#slide-16--quintic-from-a-moving-state) · [17 MoveJ](#slide-17--movej) · [18 MoveL](#slide-18--movel-line-and-slerp) · [19 MoveC](#slide-19--movec-circle-through-three-points) · [20 Cartesian execution](#slide-20--cartesian-execution-and-pre-simulation) · [21 Spline](#slide-21--joint-spline-construction) · [22 Spline timing](#slide-22--joint-spline-timing) |
| F. Summary | [23 Constants and code](#slide-23--constants-and-code) |

---

## Slide 1 · Robot model

Five revolute joints and a gripper. Standard DH, $\theta_i = q_i + \theta_{0i}$.

| $i$ | $\theta_{0i}$ [rad] | $d_i$ [mm] | $a_i$ [mm] | $\alpha_i$ |
|---|---|---|---|---|
| 1 | 0 | 40.2765 | 13.9185 | $+\pi/2$ |
| 2 | 1.394111 | 0 | 200.000 | 0 |
| 3 | −0.127714 | −15.175 | 6.374 | $-\pi/2$ |
| 4 | $-\pi$ | 180.000 | −8.871 | $-\pi/2$ |
| 5 | 0 | 30.074 | 18.438 | $+\pi/2$ |
| 6 (TCP) | 0 | 78.750 | 0 | 0 |

$$
q_{\text{HOME}} = (0,\ 0.1,\ 22.2,\ 0,\ 85.2)^\circ \quad\Rightarrow\quad p = (-113.40,\ -14.90,\ 158.44)\ \text{mm},\quad a \approx (0, 0, -1)
$$

Task space has **5 dimensions**: TCP position $p \in \mathbb{R}^3$ and gripper axis $a = z_6 \in S^2$. Rotation about $a$ is not controlled.

Limits: $\lvert q_j \rvert \le 90^\circ$, $\dot q_{\max} = (1.0,\ 0.8,\ 1.0,\ 2.5,\ 3.0)$ rad/s, $\ddot q_{\max} = (2,\ 3,\ 4,\ 8,\ 10)$ rad/s². Control period $\Delta t = 10$ ms.

---

## Slide 2 · DH link transform

**Given** $q_i$ **Find** $A_i$

$$
A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i) =
\begin{bmatrix}
c_{\theta_i} & -s_{\theta_i}c_{\alpha_i} & s_{\theta_i}s_{\alpha_i} & a_ic_{\theta_i} \\
s_{\theta_i} & c_{\theta_i}c_{\alpha_i} & -c_{\theta_i}s_{\alpha_i} & a_is_{\theta_i} \\
0 & s_{\alpha_i} & c_{\alpha_i} & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
= \begin{bmatrix} R_{A_i} & p_{A_i} \\ 0 & 1 \end{bmatrix}
$$

- $c_x = \cos x$, $s_x = \sin x$
- Frame 6 is the TCP: $\theta_6 = 0$, $d_6 = 78.75$ mm

Code: `compose` (kinematics.c)

---

## Slide 3 · Frames, TCP and gripper axis

**Given** $q$ **Find** $T_{01}, \dots, T_{06}$, $p$, $a$

Recursion from $T_{00} = I$:

$$
R_{0i} = R_{0,i-1}R_{A_i}, \qquad o_i = R_{0,i-1}\,p_{A_i} + o_{i-1}, \qquad p_{A_i} = (a_ic_{\theta_i},\ a_is_{\theta_i},\ d_i)^T
$$

$$
T_{06} = A_1A_2A_3A_4A_5A_6, \qquad p = o_6, \qquad a = z_6 = R_{06}\,e_3
$$

Gripper axis from pitch $\beta$ and yaw $\psi$ (Coord screen, SD programs):

$$
a = \begin{bmatrix} \cos\beta\cos\psi \\ \cos\beta\sin\psi \\ \sin\beta \end{bmatrix}, \qquad
\beta = \arcsin a_z, \qquad \psi = \mathrm{atan2}(a_y, a_x)
$$

- $\beta = -90^\circ$: gripper vertical, pointing down
- All frames are kept: the Jacobian and the geometric IK reuse $z_{i-1}$, $o_{i-1}$

Code: `kin_fk_frames`, `kin_fk`, `kin_dir_from_pitch_yaw`

---

## Slide 4 · Geometric Jacobian

**Given** frames of Slide 3 **Find** $J \in \mathbb{R}^{6 \times 5}$

$$
\begin{bmatrix} \dot p \\ \omega \end{bmatrix} = J\dot q, \qquad
J_i = \begin{bmatrix} z_{i-1} \times (p - o_{i-1}) \\ z_{i-1} \end{bmatrix}, \qquad i = 1, \dots, 5
$$

- Upper block $J_v$ [mm/rad], lower block $J_\omega$ [–]
- One cross product per joint, no symbolic derivative needed
- At HOME: singular values of $J_v$ = 211.4, 161.2, 132.6 mm/rad

Code: `jacobian_from_frames`, `kin_jacobian`

---

## Slide 5 · Five-dimensional task

$\dot a = \omega \times a$: the component of $\omega$ along $a$ has no effect. Keep the two components perpendicular to $a$.

Basis perpendicular to $a$:

$$
h = \begin{cases} e_x, & \lvert a_z \rvert > 0.9 \\ e_z, & \text{otherwise} \end{cases}, \qquad
b_1 = \frac{h \times a}{\lVert h \times a \rVert}, \qquad b_2 = a \times b_1
$$

Task Jacobian:

$$
J_t = \begin{bmatrix} J_v \\ L\,b_1^TJ_\omega \\ L\,b_2^TJ_\omega \end{bmatrix} \in \mathbb{R}^{5 \times 5}, \qquad L = 100\ \text{mm}
$$

- $L$ makes 0.01 rad of direction error weigh as much as 1 mm of position error
- $h$ switches to $e_x$ near the vertical so that $h \times a \ne 0$

Code: `task_basis`, `dls_step`

---

## Slide 6 · Task error and feed-forward

**Position error**

$$
e_p = p_d - p
$$

**Direction error** (rotation vector turning $a$ into $a_d$)

$$
c = a \times a_d, \qquad \phi = \mathrm{atan2}\big(\lVert c \rVert,\ a \cdot a_d\big), \qquad e_\omega = \frac{\phi}{\lVert c \rVert}\,c
$$

Special cases: $e_\omega = 0$ if $a = a_d$; $e_\omega = \pi\,b_1$ if $a = -a_d$.

**Feed-forward** from the path generator $(\dot p_d, \dot a_d)$:

$$
\omega_d = a_d \times \dot a_d
$$

**Right-hand side** with gain $K$:

$$
r = \begin{bmatrix} \dot p_d + K e_p \\ L\,b_1^T(\omega_d + K e_\omega) \\ L\,b_2^T(\omega_d + K e_\omega) \end{bmatrix}
$$

Code: `dir_error`, `dls_step`

---

## Slide 7 · Damped least squares

**Given** $J_t$, $r$ **Find** $\dot q$

$$
\dot q = \arg\min\ \lVert J_t\dot q - r \rVert^2 + \lambda^2\lVert \dot q \rVert^2
\quad\Rightarrow\quad
\dot q = J_t^T\left(J_tJ_t^T + \lambda^2I\right)^{-1} r
$$

Computed as

$$
\left(M + (\lambda^2 + 10^{-6})I\right)y = r, \qquad M = J_tJ_t^T, \qquad \dot q = J_t^Ty
$$

with a $5 \times 5$ Cholesky factorisation $LL^T$, then $Lz = r$, $L^Ty = z$.

Why it is safe near a singularity ($J_t = \sum \sigma_iu_iv_i^T$):

$$
\dot q = \sum_i \frac{\sigma_i}{\sigma_i^2 + \lambda^2}\,(u_i^Tr)\,v_i, \qquad \frac{\sigma}{\sigma^2 + \lambda^2} \le \frac{1}{2\lambda}
$$

Code: `dls_step`, `chol5`, `chol5_solve`

---

## Slide 8 · Adaptive damping

**Smallest singular value** by inverse power iteration on $\tilde M = M + 10^{-6}I$:

$$
x_{k+1} = \frac{\tilde M^{-1}x_k}{\lVert \tilde M^{-1}x_k \rVert}, \quad k = 0, \dots, 11, \qquad
\sigma_{\min} \approx \sqrt{x_{12}^T M\, x_{12}}
$$

$x_0 = (1,\ 0.7,\ -0.5,\ 0.3,\ 0.9)$. Eigenvalues of $M$ are $\sigma_i^2$.

**Damping law**

$$
\lambda = \begin{cases} \lambda_{\max}\sqrt{1 - (\sigma_{\min}/\varepsilon)^2}, & \sigma_{\min} < \varepsilon \\ 0, & \sigma_{\min} \ge \varepsilon \end{cases}
\qquad \varepsilon = 8,\quad \lambda_{\max} = 12
$$

- Far from singularities $\lambda = 0$: exact solution $\dot q = J_t^{-1}r$
- $\lambda$ rises continuously to $\lambda_{\max}$ as $\sigma_{\min} \to 0$

Code: `sigma_min_est`, `dls_step`

---

## Slide 9 · Closed-loop inverse kinematics

**Control law** (every 10 ms on MoveL and MoveC)

$$
\dot q = J_t^T\left(J_tJ_t^T + \lambda^2I\right)^{-1}
\begin{bmatrix} \dot p_d + K e_p \\ L\,b_1^T(\omega_d + K e_\omega) \\ L\,b_2^T(\omega_d + K e_\omega) \end{bmatrix},
\qquad q_{k+1} = q_k + \dot q_k\,\Delta t, \qquad K = 10\ \text{s}^{-1}
$$

**Error dynamics** for $\lambda = 0$ ($J_t\dot q = r$):

$$
\dot p = \dot p_d + K e_p \quad\Rightarrow\quad \dot e_p = -K e_p \quad\Rightarrow\quad e_p(t) = e_p(0)\,e^{-Kt}
$$

- Time constant $1/K = 0.1$ s; same decay for the direction error to first order
- Discrete: error $\times (1 - K\Delta t) = 0.9$ per cycle, stable
- $q$ is the **commanded** joint vector (servos give no feedback): the loop removes integration drift and DLS error

Code: `kin_clik_qdot`

---

## Slide 10 · Numerical IK

**Given** $(p_d, a_d)$ and a seed $q_0$ **Find** $q$ with $x(q) = x_d$

Same step with $K = 1$ and no feed-forward (damped Gauss–Newton):

$$
\Delta q_k = J_t^T\left(J_tJ_t^T + \lambda^2I\right)^{-1} e_k, \qquad
e_k = \begin{bmatrix} e_p \\ L\,b_1^Te_\omega \\ L\,b_2^Te_\omega \end{bmatrix}
$$

$$
\alpha_k = \min\!\left(1,\ \frac{0.15}{\lVert \Delta q_k \rVert_\infty}\right), \qquad
q_{k+1} = \mathrm{clamp}\big(q_k + \alpha_k\Delta q_k,\ q_{\min},\ q_{\max}\big)
$$

| Stop | Condition |
|---|---|
| converged | $\lVert e_p \rVert < 0.05$ mm and $\lVert e_\omega \rVert < 10^{-3}$ rad |
| failed | 150 iterations |

Code: `kin_ik`

---

## Slide 11 · Geometric IK: wrist point

Point $W$ on the J4 axis at the end of the forearm:

$$
W = o_3 + d_4z_3 \qquad\text{first estimate:}\qquad W^{(0)} = p_d - d_6\,a_d
$$

Frame 1 ($\alpha_1 = +\pi/2$):

$$
x_1 = (c_1,\ s_1,\ 0), \qquad y_1 = e_z, \qquad z_1 = (s_1,\ -c_1,\ 0), \qquad o_1 = a_1x_1 + d_1e_z
$$

Joints 2 and 3 turn about $z_1$, so the arm moves in the plane $(x_1, y_1)$, shifted by $d_3$ along $z_1$. With $u(\beta) = \cos\beta\,x_1 + \sin\beta\,y_1$:

$$
W = o_1 + a_2\,u(\theta_2) + R_4\,u(\theta_2 + \theta_3 + \gamma) + d_3z_1
$$

$$
R_4 = \sqrt{a_3^2 + d_4^2} = 180.113\ \text{mm}, \qquad \gamma = \mathrm{atan2}(d_4, a_3) = 1.53540\ \text{rad}
$$

($a_3x_3 + d_4z_3 = R_4\,u(\theta_2 + \theta_3 + \gamma)$, since $z_3 = u(\theta_2 + \theta_3 + \pi/2)$.)

Code: `geo_arm`

---

## Slide 12 · Geometric IK: joints 1 to 3

**Joint 1.** $A$ = distance of $W$ from the J1 axis along $x_1$:

$$
W_x = Ac_1 + d_3s_1, \quad W_y = As_1 - d_3c_1 \quad\Rightarrow\quad W_x^2 + W_y^2 = A^2 + d_3^2
$$

$$
A = s_A\sqrt{W_x^2 + W_y^2 - d_3^2}, \qquad \theta_1 = \mathrm{atan2}(W_y, W_x) + \mathrm{atan2}(d_3, A)
$$

**Joints 2, 3.** In the arm plane, with the elbow angle $\delta = \theta_3 + \gamma$:

$$
r = A - a_1 = a_2c_2 + R_4\cos(\theta_2 + \delta), \qquad h = W_z - d_1 = a_2s_2 + R_4\sin(\theta_2 + \delta)
$$

Law of cosines:

$$
\cos\delta = \frac{r^2 + h^2 - a_2^2 - R_4^2}{2a_2R_4}, \qquad \delta = s_E\arccos(\cos\delta)
$$

$$
\theta_2 = \mathrm{atan2}(h, r) - \mathrm{atan2}\big(R_4\sin\delta,\ a_2 + R_4\cos\delta\big), \qquad \theta_3 = \delta - \gamma
$$

- $s_A, s_E \in \lbrace -1, +1 \rbrace$: shoulder and elbow branches
- $\lvert\cos\delta\rvert > 1.05$: out of reach; $1 < \lvert\cos\delta\rvert \le 1.05$: clamped to $\pm1$, fixed later by Slide 10

Code: `geo_arm`

---

## Slide 13 · Geometric IK: joints 4 and 5

Frame 3 depends only on $q_1, q_2, q_3$ (FK with $q_4 = q_5 = 0$). From the DH table:

$$
\alpha_4 = -\tfrac{\pi}{2}:\ y_4 = -z_3, \qquad
x_4 = c_4x_3 + s_4y_3, \qquad
\alpha_5 = +\tfrac{\pi}{2}:\ z_5 = s_5x_4 - c_5y_4, \qquad a = z_6 = z_5
$$

$$
\Rightarrow\quad a = \sin\theta_5\,x_4 + \cos\theta_5\,z_3
$$

Split $a$ along $z_3$ and perpendicular to it:

$$
\theta_5 = s_W\,\mathrm{atan2}\big(\lVert a - (a\cdot z_3)z_3 \rVert,\ a\cdot z_3\big), \qquad
x_4 = s_W\frac{a - (a\cdot z_3)z_3}{\lVert a - (a\cdot z_3)z_3 \rVert}
$$

$$
\theta_4 = \mathrm{atan2}(x_4\cdot y_3,\ x_4\cdot x_3), \qquad q_i = \mathrm{wrap}_{(-\pi,\pi]}(\theta_i - \theta_{0i})
$$

- $s_W \in \lbrace -1, +1 \rbrace$: wrist branch
- Straight wrist ($\theta_5 = 0$ or $\pi$): $\theta_4$ undetermined, set to 0

Code: `geo_wrist`

---

## Slide 14 · Geometric IK: offset correction and branches

$a_4$, $d_5$, $a_5 \ne 0$: the wrist is not spherical, so $W^{(0)}$ is approximate.

**Fixed-point correction** (up to 20 iterations, stop at 0.01 mm):

$$
W^{(k+1)} = W^{(k)} + 0.5\,\big(p_d - p(q^{(k)})\big)
$$

**Branches:** $(s_A, s_E, s_W) \in \lbrace \pm1 \rbrace^3$ gives up to 8 seeds, plus the current $q_{\text{now}}$.

**Selection** for each seed:

1. drop it if a joint exceeds its limit by more than 0.26 rad (15°)
2. refine with the numerical IK (Slide 10), keep it if converged and within limits
3. score $d = \max_j \lvert q_j - q_{\text{now},j} \rvert$

$$
q^\ast = \arg\min_{\text{valid seeds}}\ \max_j \lvert q_j - q_{\text{now},j} \rvert
$$

**Fallback:** numerical IK from $q_{\text{now}}$, then from 9 fixed postures.

Code: `kin_ik_geometric_seeds`, `kin_ik_geometric`, `kin_ik_multi`

---

## Slide 15 · Quintic time scaling

$$
s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5, \qquad
s'(\tau) = 30\tau^2(1-\tau)^2, \qquad
s''(\tau) = 60\tau(1-\tau)(1-2\tau), \qquad \tau = \frac{t}{T}
$$

Boundary values: $s(0) = 0$, $s(1) = 1$, $s' = s'' = 0$ at both ends.

**Peaks**

$$
\max s' = s'\!\left(\tfrac12\right) = \frac{15}{8} = 1.875, \qquad
s''' = 0 \Rightarrow \tau = \frac{3 \mp \sqrt3}{6}, \qquad \max\lvert s'' \rvert = \frac{10}{\sqrt3} = 5.7735
$$

**Shortest duration** for a move of length $h$ with limits $v_{\text{lim}}$, $a_{\text{lim}}$:

$$
T \ge \frac{1.875\,h}{v_{\text{lim}}}, \qquad T \ge \sqrt{\frac{5.7735\,h}{a_{\text{lim}}}}
$$

Code: `quintic_s` (traj.c)

---

## Slide 16 · Quintic from a moving state

Needed when the goal changes during a motion. **Given** $(q_0, v_0, a_0)$ at $t = 0$ and rest at $q_1$ at $t = T$:

$$
q(t) = \sum_{k=0}^{5} c_kt^k, \qquad h = q_1 - q_0
$$

$$
c_0 = q_0, \quad c_1 = v_0, \quad c_2 = \frac{a_0}{2}, \quad
c_3 = \frac{20h - 12v_0T - 3a_0T^2}{2T^3}, \quad
c_4 = \frac{-30h + 16v_0T + 3a_0T^2}{2T^4}, \quad
c_5 = \frac{12h - 6v_0T - a_0T^2}{2T^5}
$$

- $v_0 = a_0 = 0$ gives back $q(t) = q_0 + h\,s(t/T)$
- Controlled stop = the same polynomial with $c_5 = 0$, i.e. stopping distance $h = \dfrac{v_0T}{2} + \dfrac{a_0T^2}{12}$

Code: `axis_quintic_coef`, `axis_quintic_eval` (axis.c)

---

## Slide 17 · MoveJ

**Given** current state, target $q_1 = \mathrm{IK}(p_d, a_d)$, speed $v \in [0.05, 1]$

**Common duration** (all joints start and stop together):

$$
T = \max_j\left(0.2,\ \frac{1.875\,\lvert \Delta q_j \rvert}{v\,\dot q_{\max,j}},\ \sqrt{\frac{5.7735\,\lvert \Delta q_j \rvert}{v\,\ddot q_{\max,j}}},\ \frac{2\,\lvert v_{0j} \rvert}{v\,\ddot q_{\max,j}}\right)
$$

Checked on 20 samples: if $\lvert \dot q_j \rvert > 1.05\max(v\,\dot q_{\max,j}, \lvert v_{0j} \rvert)$ then $T \leftarrow 1.2\,T$.

**Each joint, every 10 ms** (Slide 16):

$$
q_j(t) = \sum_{k=0}^{5} c_{jk}t^k, \qquad \dot q_j(t) = \sum_{k=1}^{5} kc_{jk}t^{k-1}, \qquad \ddot q_j(t) = \sum_{k=2}^{5} k(k-1)c_{jk}t^{k-2}
$$

- No Jacobian during the motion: the TCP path is a curve, the end pose is exact
- Overshoot beyond $v_{0j}^2 / (2\ddot q_{\max,j})$ when re-targeting: stop first, then move from rest

Code: `movej_plan`, `traj_movej`

---

## Slide 18 · MoveL: line and slerp

**Position**, from the current TCP $p_0$ to $p_1$:

$$
p(s) = p_0 + s\,(p_1 - p_0), \qquad p'(s) = p_1 - p_0, \qquad \ell = \lVert p_1 - p_0 \rVert
$$

**Gripper axis**, spherical linear interpolation from $a_0$ to $a_1$:

$$
\varphi = \arccos(a_0\cdot a_1), \qquad
a(s) = \frac{\sin\big((1-s)\varphi\big)\,a_0 + \sin(s\varphi)\,a_1}{\sin\varphi}
$$

$$
a'(s) = \frac{\varphi}{\sin\varphi}\Big(-\cos\big((1-s)\varphi\big)\,a_0 + \cos(s\varphi)\,a_1\Big)
$$

- Constant rotation rate about $a_0 \times a_1$
- $\varphi < 10^{-4}$: normalised linear interpolation; $\varphi > 3.1$ rad: rejected (axis undefined)

Code: `path_eval`, `set_orient`, `traj_movel`

---

## Slide 19 · MoveC: circle through three points

**Given** start $p_0$, via $p_v$, end $p_1$:

$$
u = p_v - p_0, \qquad w = p_1 - p_0, \qquad n = u \times w \quad (n \ne 0)
$$

**Centre** ($y = c - p_0$ satisfies $y\cdot u = \tfrac12\lVert u \rVert^2$, $y\cdot w = \tfrac12\lVert w \rVert^2$, $y\cdot n = 0$):

$$
c = p_0 + \frac{\lVert u \rVert^2\,(w \times n) + \lVert w \rVert^2\,(n \times u)}{2\lVert n \rVert^2}
$$

**Arc frame and angle**

$$
R = \lVert p_0 - c \rVert, \qquad e_1 = \frac{p_0 - c}{R}, \qquad e_2 = \hat n \times e_1, \qquad
\vartheta(x) = \mathrm{atan2}\big((x - c)\cdot e_2,\ (x - c)\cdot e_1\big) \in [0, 2\pi)
$$

If $\vartheta(p_v) > \vartheta(p_1)$: $e_2 \leftarrow -e_2$, $\Theta = 2\pi - \vartheta(p_1)$; else $\Theta = \vartheta(p_1)$.

$$
p(s) = c + R\big(\cos(s\Theta)\,e_1 + \sin(s\Theta)\,e_2\big), \qquad
p'(s) = R\Theta\big(-\sin(s\Theta)\,e_1 + \cos(s\Theta)\,e_2\big), \qquad \ell = R\Theta
$$

Gripper axis: slerp as on Slide 18.

Code: `traj_movec`, `path_eval`

---

## Slide 20 · Cartesian execution and pre-simulation

**Duration** ($v_{\max} = 120$ mm/s, $a_{\max} = 300$ mm/s², $\omega_{\max} = 1.5$ rad/s):

$$
T = \max\!\left(0.2,\ \frac{1.875\,\ell}{v\,v_{\max}},\ \sqrt{\frac{5.7735\,\ell}{v\,a_{\max}}},\ \frac{1.875\,\varphi}{v\,\omega_{\max}}\right)
$$

**Every 10 ms**

$$
s = s\!\left(\tfrac{t}{T}\right), \quad \dot s = \frac{s'(t/T)}{T}, \quad
x_d = \big(p(s),\ a(s)\big), \quad \dot x_d = \big(p'(s)\,\dot s,\ a'(s)\,\dot s\big)
$$

then CLIK (Slide 9) and $q \leftarrow \mathrm{clamp}(q + \dot q\,\Delta t)$.

**Settling**, 15 cycles after $t = T$: $\dot q \leftarrow (1 - k/15)\,\dot q$, $k = 1 \dots 15$.

**Pre-simulation** of all $\lceil T/\Delta t \rceil + 15$ cycles before moving:

| Check | Result |
|---|---|
| target pose has no IK solution (Slide 14) | out of reach |
| $\lVert e_p \rVert > 1$ mm or $\lVert e_\omega \rVert > 1^\circ$ at any cycle | singular region |
| a joint outside its limits | joint limit |
| $\rho = \max \lvert \dot q_j \rvert / \dot q_{\max,j} > 1$ | $T \leftarrow T\max(1.1,\ 1.05\rho)$, simulate again |

Code: `cart_step`, `cart_precheck`, `cart_start`

---

## Slide 21 · Joint spline: construction

**Given** knots $y_0 = q_{\text{now}}, y_1, \dots, y_{m-1}$ (joint space, $m \le 49$; Cartesian points converted by IK)

**Interval** = time of the slowest joint at full speed:

$$
h_k = \max\!\left(0.05,\ \max_j \frac{\lvert y_{k+1,j} - y_{k,j} \rvert}{\dot q_{\max,j}}\right), \qquad U = \sum_k h_k
$$

**Natural cubic spline** per joint, $M_0 = M_{m-1} = 0$:

$$
h_{i-1}M_{i-1} + 2(h_{i-1} + h_i)M_i + h_iM_{i+1} = 6\left(\frac{y_{i+1} - y_i}{h_i} - \frac{y_i - y_{i-1}}{h_{i-1}}\right), \quad i = 1, \dots, m-2
$$

solved by the Thomas algorithm (tridiagonal).

**Segment $k$**, local $t \in [0, h]$, $\bar t = h - t$:

$$
q = \frac{M_k\bar t^{\,3} + M_{k+1}t^3}{6h} + \Big(\frac{y_k}{h} - \frac{M_kh}{6}\Big)\bar t + \Big(\frac{y_{k+1}}{h} - \frac{M_{k+1}h}{6}\Big)t
$$

Position, velocity and acceleration continuous at every knot ($C^2$).

Code: `spline_solve`, `spline_eval`

---

## Slide 22 · Joint spline: timing

**Time warp** with the quintic, so the motion starts and ends at rest:

$$
u(t) = U\,s\!\left(\tfrac{t}{T}\right), \qquad \dot u = \frac{U s'}{T}, \qquad \ddot u = \frac{U s''}{T^2}
$$

$$
\dot q = \frac{dq}{du}\,\dot u, \qquad \ddot q = \frac{d^2q}{du^2}\,\dot u^2 + \frac{dq}{du}\,\ddot u
$$

**Duration**: start at $T = \max(0.2,\ 1.875\,U/v)$, sample $40m$ points, then

$$
\rho_v = \max \frac{\lvert \dot q_j \rvert}{v\,\dot q_{\max,j}}, \qquad
\rho_a = \max \frac{\lvert \ddot q_j \rvert}{v\,\ddot q_{\max,j}}, \qquad
k = \max\!\big(\rho_v,\ \sqrt{\rho_a}\big)
$$

$$
k > 1:\quad T \leftarrow 1.02\,k\,T
$$

- $\dot q \propto 1/T$, $\ddot q \propto 1/T^2$: scaling $T$ by $k$ divides $\rho_v$ by $k$ and $\rho_a$ by $k^2$

Code: `spline_time_eval`, `traj_spline`

---

## Slide 23 · Constants and code

| Constant | Value | Slide |
|---|---|---|
| $L$ | 100 mm | 5 |
| $\varepsilon$, $\lambda_{\max}$ | 8, 12 | 8 |
| $K$ (CLIK) | 10 s⁻¹ | 9 |
| IK tolerance, step, iterations | 0.05 mm / $10^{-3}$ rad, 0.15 rad, 150 | 10 |
| $\max s'$, $\max\lvert s''\rvert$ | 1.875, 5.7735 | 15 |
| $T_{\min}$ | 0.2 s | 17, 20, 22 |
| path tolerance | 1 mm, 1° | 20 |
| $v_{\max}$, $a_{\max}$, $\omega_{\max}$ | 120 mm/s, 300 mm/s², 1.5 rad/s | 20 |
| $\Delta t$ | 10 ms | 9, 17, 20 |

| Algorithm | Slides | Functions |
|---|---|---|
| Forward kinematics | 2–3 | `compose`, `kin_fk_frames`, `kin_fk` |
| Jacobian | 4 | `jacobian_from_frames`, `kin_jacobian` |
| 5-D task, errors | 5–6 | `task_basis`, `dir_error` |
| DLS, damping | 7–8 | `dls_step`, `sigma_min_est`, `chol5`, `chol5_solve` |
| CLIK | 9 | `kin_clik_qdot` |
| Numerical IK | 10 | `kin_ik` |
| Geometric IK | 11–14 | `geo_arm`, `geo_wrist`, `kin_ik_geometric_seeds`, `kin_ik_geometric`, `kin_ik_multi` |
| Quintic | 15–16 | `quintic_s`, `axis_quintic_coef`, `axis_quintic_eval` |
| MoveJ | 17 | `movej_plan`, `traj_movej` |
| MoveL, MoveC | 18–20 | `path_eval`, `cart_step`, `cart_precheck`, `cart_start`, `traj_movel`, `traj_movec` |
| Spline | 21–22 | `spline_solve`, `spline_eval`, `spline_time_eval`, `traj_spline` |

`kinematics.c`: Slides 2–14 · `traj.c`: Slides 15, 17–22 · `axis.c`: Slide 16

**References.** Siciliano et al., *Robotics: Modelling, Planning and Control* (2009). Nakamura and Hanafusa, singularity-robust inverse (1986). Wampler, damped least squares (1986). Maciejewski and Klein, damping from the smallest singular value (1988). Shoemake, slerp (1985). Lynch and Park, *Modern Robotics* (2017). Burden and Faires, *Numerical Analysis* (2011).
