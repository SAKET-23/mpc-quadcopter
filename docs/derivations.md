# Controller equations and derivations

This document derives the equations behind the three controllers in this repository, matching the code symbol for symbol. Each section ends with a pointer to the function that implements it.

- **Part I — LPV-MPC** (the thesis controller): quadrotor model, feedback-linearising position loop, LPV attitude model, incremental MPC and its condensed QP, the shrinking vs constant horizon, the **constrained** variant, and the additions needed to fly it on the PX4 X500.
- **Part II — Nonlinear MPC**: 13-state quaternion model, optimal control problem, SQP-RTI solution, delay compensation, and the interface to PX4.

Frames throughout: world ENU (z up), body FLU, unless stated otherwise. PX4 uses NED/FRD; conversions happen only at the ROS boundary (Part II §1).

## Contents

**Part I — LPV-MPC (unconstrained and constrained)**
1. Notation and frames · 2. Nonlinear plant and rotor model · 3. Outer loop: feedback linearisation · 4. Inner loop: the LPV attitude model · 5. MPC with input increments · 6. Shrinking horizon (thesis) vs constant horizon (X500) · 7. Constrained LPV-MPC · 8. Deployment additions for the X500 · 9. Code vs thesis · 10. Symbol table

**Part II — Nonlinear MPC**
1. Notation and frames · 2. Model · 3. Discretisation · 4. Optimal control problem · 5. Solution method · 6. Delay compensation and reference handling · 7. Interface to PX4 · 8. Comparison with the LPV-MPC · Numerical checks · Symbol table

Section numbers restart in each part; "§" references refer to the same part unless marked otherwise.

## Part I — LPV-MPC (unconstrained and constrained)

This note derives, step by step, every equation used by the LPV-MPC controllers in this repository (`lpv` and `lpv_constrained`). It follows the **code** symbol for symbol; the algorithm itself is the cascade of Misin's thesis (outer feedback-linearising position loop, inner LPV-MPC attitude loop). The derivations are written from scratch and each section ends with a pointer to the implementing function.

Contents

1. [Notation and frames](#1-notation-and-frames)
2. [Nonlinear plant and rotor model](#2-nonlinear-plant-and-rotor-model)
3. [Outer loop: feedback linearisation](#3-outer-loop-feedback-linearisation)
4. [Inner loop: the LPV attitude model](#4-inner-loop-the-lpv-attitude-model)
5. [MPC with input increments](#5-mpc-with-input-increments)
6. [Shrinking horizon (thesis) vs constant horizon (X500)](#6-shrinking-horizon-thesis-vs-constant-horizon-x500)
7. [Constrained LPV-MPC](#7-constrained-lpv-mpc)
8. [Deployment additions for the X500](#8-deployment-additions-for-the-x500)
9. [Where the code differs from the thesis text](#9-where-the-code-differs-from-the-thesis-text)
10. [Symbol table](#10-symbol-table)

Control structure (one outer period $T_o = n_i T_s$ contains $n_i$ inner steps):

```
reference (x,y,z, derivatives, psi) --> [outer: feedback linearisation] --> phi_ref, theta_ref, U1
                                                                                   |
state, Omega  --> [LPV model A(rho)] --> [condensed QP over h steps] --> du --> U2,U3,U4 --> mixer --> omega_i
```

---

### 1. Notation and frames

**Frames.** World frame: ENU, $z$ up, gravity $-g\,\mathbf e_z$. Body frame: origin at the centre of mass, $x$ forward, $y$ left, $z$ up (FLU). Attitude is ZYX Euler: first yaw $\psi$ about $z$, then pitch $\theta$ about $y$, then roll $\phi$ about $x$.

**Rotation** (body to world), $R = R_z(\psi)R_y(\theta)R_x(\phi)$:

$$
R=\begin{bmatrix}
c_\theta c_\psi & s_\phi s_\theta c_\psi - c_\phi s_\psi & c_\phi s_\theta c_\psi + s_\phi s_\psi\\
c_\theta s_\psi & s_\phi s_\theta s_\psi + c_\phi c_\psi & c_\phi s_\theta s_\psi - s_\phi c_\psi\\
-s_\theta & s_\phi c_\theta & c_\phi c_\theta
\end{bmatrix},
\qquad c_\bullet=\cos\bullet,\; s_\bullet=\sin\bullet .
$$

**Euler rates.** The body rates $\omega_b=(p,q,r)$ relate to the Euler rates by the kinematic equation $\dot\eta = T\omega_b$, $\eta=(\phi,\theta,\psi)$:

$$
T=\begin{bmatrix}
1 & s_\phi \tan\theta & c_\phi \tan\theta\\
0 & c_\phi & -s_\phi\\
0 & s_\phi/c_\theta & c_\phi/c_\theta
\end{bmatrix}.
$$

**State** (12) and **inputs** (4), in the order used by `plant.py`:

$$
X=[\,u,\;v,\;w,\;p,\;q,\;r,\;x,\;y,\;z,\;\phi,\;\theta,\;\psi\,]^\top,\qquad
U=[\,U_1,\;U_2,\;U_3,\;U_4\,]^\top .
$$

$(u,v,w)$ is the body-frame velocity, $(x,y,z)$ the world position. $U_1$ is the collective thrust along body $z$; $U_2,U_3,U_4$ are the roll, pitch and yaw torques.

**Parameters** (`params.py`).

| Symbol | Hummingbird (thesis) | X500 (PX4 SDF) | Meaning |
|---|---|---|---|
| $m$ | 0.698 kg | 2.0643 kg | mass |
| $I_x,\,I_y,\,I_z$ | 0.0034, 0.0034, 0.006 | 0.02384, 0.02394, 0.04400 kg m$^2$ | principal inertias |
| $J_{tp}$ | $1.302\cdot10^{-6}$ | $2.650\cdot10^{-5}$ | rotor inertia about its spin axis |
| $c_t$ | $6.947\cdot10^{-6}$ | $8.54858\cdot10^{-6}$ | thrust coefficient, $F_i=c_t\omega_i^2$ |
| $c_q$ | $2.447\cdot10^{-7}$ | $1.3678\cdot10^{-7}$ ($=0.016\,c_t$) | drag-torque coefficient, $\tau_i=c_q\omega_i^2$ |
| $l$ | 0.171 m (arm) | $0.174\sqrt2=0.2461$ m | arm length (X500: $l=a\sqrt2$, stored but unused; the X mixer uses $a$) |
| $\omega_{\min},\,\omega_{\max}$ | $110\pi/3$, $860\pi/3$ rad/s | 150, 1000 rad/s | rotor speed limits |
| layout | plus | X | rotor arrangement |
| $T_s$, $n_i$, $h$ | 0.1 s, 4, 4 (shrinking) | 0.02 s, 20, 20 (constant) | inner step, inner steps per outer period, horizon |
| $Q=S=R$ | $10\,I_3$ | $10\,I_3$ | MPC weights |

The Hummingbird $c_t,c_q$ are the datasheet values per RPM$^2$ multiplied by $(60/2\pi)^2$ to get per (rad/s)$^2$. $g=9.81$ m/s$^2$.

**X500 composite inertia.** The SDF gives a base link (mass $m_b=2.0$ kg, inertia $I_b$ about its origin) and four rotor links (mass $m_r$, inertia $I_r$ in the rotor frame) at $(\pm a,\pm a,z_r)$ with $a=0.174$ m, $z_r=0.06$ m. The composite model is the base plus four rotors, with the parallel-axis theorem about the composite centre of mass, which sits above the base origin by

$$
M=m_b+4m_r,\qquad z_c=\frac{4\,m_r z_r}{M}.
$$

For each rotor with offset $d=(\pm a,\;\pm a,\;z_r-z_c)$:

$$
\begin{aligned}
I_x&=I_{b,x}+m_b z_c^2+\sum_{\text{rotors}}\bigl(I_{r,x}+m_r(d_y^2+d_z^2)\bigr),\\
I_y&=I_{b,y}+m_b z_c^2+\sum_{\text{rotors}}\bigl(I_{r,y}+m_r(d_x^2+d_z^2)\bigr),\\
I_z&=I_{b,z}\phantom{{}+m_b z_c^2}+\sum_{\text{rotors}}\bigl(I_{r,z}+m_r(d_x^2+d_y^2)\bigr).
\end{aligned}
$$

$J_{tp}$ for the X500 is taken as $I_{r,z}$ of one rotor. Implemented in `params.py::_x500_inertia`.

---

### 2. Nonlinear plant and rotor model

#### 2.1 Rigid-body equations

Newton–Euler in the body frame, with $\omega_b\times v$ Coriolis terms and gravity rotated into the body:

$$
\begin{aligned}
\dot u &= v r - w q + g\sin\theta,\\
\dot v &= w p - u r - g\cos\theta\sin\phi,\\
\dot w &= u q - v p - g\cos\theta\cos\phi + U_1/m,
\end{aligned}
$$

$$
\begin{aligned}
\dot p &= qr\,\frac{I_y-I_z}{I_x} - \frac{J_{tp}}{I_x}\,q\,\Omega + \frac{U_2}{I_x},\\
\dot q &= pr\,\frac{I_z-I_x}{I_y} + \frac{J_{tp}}{I_y}\,p\,\Omega + \frac{U_3}{I_y},\\
\dot r &= pq\,\frac{I_x-I_y}{I_z} + \frac{U_4}{I_z},
\end{aligned}
$$

$$
\begin{bmatrix}\dot x\\\dot y\\\dot z\end{bmatrix}=R\begin{bmatrix}u\\v\\w\end{bmatrix},\qquad
\begin{bmatrix}\dot\phi\\\dot\theta\\\dot\psi\end{bmatrix}=T\begin{bmatrix}p\\q\\r\end{bmatrix}.
$$

The $(I_i-I_j)/I_k$ terms are the Euler equations $I\dot\omega_b+\omega_b\times I\omega_b=\tau$. The $J_{tp}\,\Omega$ terms are the rotor gyroscopic torque; $\Omega$ ("`omega_total`") is the signed sum of rotor speeds (Section 2.2). The sign convention is exactly the one in `plant.py`. One simulation step integrates these ODEs with RK45 over $T_s$ with $U$ and $\Omega$ held constant (zero-order hold).

Implemented in `src/mpc_quad/plant.py::dynamics` and `::step`.

#### 2.2 Rotor model and mixer

Each rotor produces thrust $c_t\omega_i^2$ and a reaction torque $\pm c_q\omega_i^2$. The inputs are linear in $\omega^2=[\omega_1^2,\dots,\omega_4^2]^\top$:

$$
U = M\,\omega^2 .
$$

For a rotor at body position $(x_i,y_i)$ with spin direction $s_i=\pm1$ ($+1$ = counter-clockwise seen from above), the rows of $M$ are thrust $c_t$, roll torque $c_t\,y_i$ (thrust at positive $y$ rolls the vehicle about $+x$), pitch torque $-c_t\,x_i$, and yaw torque $-c_q s_i$ (a CCW rotor reacts with a clockwise torque on the body). This is `mixer.x_allocation`.

**Plus layout (thesis).** Rotors 1..4 at $(l,0),(0,l),(-l,0),(0,-l)$ with spins $(+,-,+,-)$:

$$
\begin{bmatrix}U_1\\U_2\\U_3\\U_4\end{bmatrix}=
\begin{bmatrix}
c_t&c_t&c_t&c_t\\
0&c_t l&0&-c_t l\\
-c_t l&0&c_t l&0\\
-c_q&c_q&-c_q&c_q
\end{bmatrix}
\begin{bmatrix}\omega_1^2\\\omega_2^2\\\omega_3^2\\\omega_4^2\end{bmatrix},
\qquad \Omega=\omega_1-\omega_2+\omega_3-\omega_4 .
$$

**X layout (X500).** Rotors at $a\,(1,-1),\,a\,(-1,1),\,a\,(1,1),\,a\,(-1,-1)$ with spins $(+,+,-,-)$ (this is PX4's motor ordering):

$$
\begin{bmatrix}U_1\\U_2\\U_3\\U_4\end{bmatrix}=
\begin{bmatrix}
c_t&c_t&c_t&c_t\\
-c_t a&c_t a&c_t a&-c_t a\\
-c_t a&c_t a&-c_t a&c_t a\\
-c_q&-c_q&c_q&c_q
\end{bmatrix}
\begin{bmatrix}\omega_1^2\\\omega_2^2\\\omega_3^2\\\omega_4^2\end{bmatrix},
\qquad \Omega=\omega_1+\omega_2-\omega_3-\omega_4 .
$$

**Inverse.** $M$ is square and invertible, so the rotor speeds that realise a commanded $U$ are

$$
\omega_i=\sqrt{\max\bigl((M^{-1}U)_i,\,0\bigr)} .
$$

The $\max(\cdot,0)$ guards against negative $\omega^2$ (the MATLAB original would return complex numbers). $\Omega$ is recomputed from the resulting speeds after every step.

Implemented in `src/mpc_quad/mixer.py` (`x_allocation`, `inputs_from_speeds`, `speeds_from_inputs`, `omega_total`).

---

### 3. Outer loop: feedback linearisation

The outer loop turns a position reference into the attitude references $(\phi_{ref},\theta_{ref})$ and the thrust $U_1$ that the inner loop and mixer realise. It runs once per outer period $T_o=n_iT_s$.

#### 3.1 Inertial accelerations

The inertial acceleration is $R(\dot v_b+\omega_b\times v_b)$. From Section 2.1 the bracket equals gravity expressed in the body plus the thrust, i.e. $R^\top(0,0,-g)^\top+(0,0,U_1/m)^\top$. Rotating back, with the third column of $R$ giving the thrust direction:

$$
\begin{aligned}
\ddot x&=(\cos\phi\sin\theta\cos\psi+\sin\phi\sin\psi)\,\frac{U_1}{m},\\
\ddot y&=(\cos\phi\sin\theta\sin\psi-\sin\phi\cos\psi)\,\frac{U_1}{m},\\
\ddot z&=-g+\cos\phi\cos\theta\,\frac{U_1}{m}.
\end{aligned}
$$

#### 3.2 Virtual inputs and error dynamics

Treat $(v_x,v_y,v_z)=(\ddot x,\ddot y,\ddot z)$ as virtual inputs. For each axis, with tracking error $e=x_{ref}-x$, demand the stable second-order error dynamics with poles $p_1,p_2$ (default $-1,-2$):

$$
\ddot e - (p_1+p_2)\,\dot e + p_1p_2\,e = 0 .
$$

In the code's convention, $\ddot e = k_2\dot e + k_1 e$ with

$$
k_2=p_1+p_2,\qquad k_1=-p_1p_2 .
$$

(`_gains` computes $k_1$ as $(p_1-\tfrac{p_1+p_2}{2})^2-\tfrac{(p_1+p_2)^2}{4}$, which simplifies to $-p_1p_2$.) For poles $-1,-2$: $k_1=-2$, $k_2=-3$, so $\ddot e+3\dot e+2e=0$. Since $\ddot e=\ddot x_{ref}-\ddot x$, the virtual input that achieves this is

$$
v_x=\ddot x_{ref}-k_1\,(x_{ref}-x)-k_2\,(\dot x_{ref}-\dot x),
$$

and likewise $v_y,v_z$. The acceleration feed-forward $\ddot x_{ref}$ makes the error dynamics above hold (so the error decays to zero, given an exact model) for any twice-differentiable reference, not only for constant ones. The inertial velocity is $(\dot x,\dot y,\dot z)=R\,(u,v,w)^\top$ with the **measured** angles.

#### 3.3 Inversion for $\theta_{ref},\phi_{ref},U_1$

Set $\ddot x=v_x$ etc. in Section 3.1 and divide the $x,y$ equations by $\ddot z+g=v_z+g=\cos\phi\cos\theta\,U_1/m$:

$$
a=\frac{v_x}{v_z+g}=\tan\theta\cos\psi+\frac{\tan\phi}{\cos\theta}\sin\psi,\qquad
b=\frac{v_y}{v_z+g}=\tan\theta\sin\psi-\frac{\tan\phi}{\cos\theta}\cos\psi .
$$

The yaw used here is the reference $\psi_{ref}$ (the yaw loop tracks it). Write $c=\cos\psi_{ref}$, $d=\sin\psi_{ref}$. Then $ac+bd=\tan\theta\,(c^2+d^2)=\tan\theta$, so

$$
\theta_{ref}=\arctan(a\,c+b\,d).
$$

To get $\phi$, solve either equation for $\tan\phi$:

$$
\tan\phi_{ref}=\cos\theta_{ref}\,\frac{\tan\theta_{ref}\,d-b}{c}
\quad\text{or}\quad
\tan\phi_{ref}=\cos\theta_{ref}\,\frac{a-\tan\theta_{ref}\,c}{d}.
$$

**Why two branches.** The first divides by $\cos\psi_{ref}$, the second by $\sin\psi_{ref}$; each is ill-conditioned when its divisor is near zero. The code reduces $|\psi_{ref}|$ modulo $2\pi$ to $s\in[0,2\pi)$ (MATLAB `rem` semantics; the test is symmetric in the sign of $\psi_{ref}$) and uses the first form when $|\cos\psi_{ref}|>|\sin\psi_{ref}|$, i.e. $s<\pi/4$, $s>7\pi/4$ or $3\pi/4<s<5\pi/4$, and the second otherwise. They are algebraically identical once $\tan\theta_{ref}=ac+bd$ is substituted: $\tan\theta_{ref}\,d-b=(ac+bd)d-b=c\,(ad-bc)$ and $a-\tan\theta_{ref}\,c=d\,(ad-bc)$, so both equal $\cos\theta_{ref}\,(ad-bc)$. The branch choice is purely numerical. Finally

$$
\phi_{ref}=\arctan(\tan\phi_{ref}),\qquad
U_1=\frac{(v_z+g)\,m}{\cos\phi_{ref}\cos\theta_{ref}} .
$$

#### 3.4 Reference derivatives

The trajectory is sampled on the outer grid (period $T_o$). The derivatives are backward finite differences scaled by $1/T_o$, with the first sample duplicated:

$$
\dot x_i=\frac{x_i-x_{i-1}}{T_o},\qquad
\ddot x_i=\frac{\dot x_i-\dot x_{i-1}}{T_o},\qquad
\dot x_0:=\dot x_1,\;\ddot x_0:=\ddot x_1,
$$

(rounded to 8 decimals, as in the MATLAB source). The reference yaw is the heading of the path, unwrapped so consecutive samples differ by less than $\pi$. At outer step $i$ the controller uses the reference sample $i+1$, i.e. the target at the **end** of the period.

Implemented in `src/mpc_quad/position_controller.py::position_control` and `src/mpc_quad/trajectory.py::generate`.

---

### 4. Inner loop: the LPV attitude model

The inner loop controls the three Euler angles with the three torques, once per $T_s$.

#### 4.1 Small-angle reduction

For small tilt, $T\approx I$, so $(p,q,r)\approx(\dot\phi,\dot\theta,\dot\psi)$. Substituting into the rotational equations of Section 2.1 (and using $\dot p\approx\ddot\phi$ etc.):

$$
\begin{aligned}
\ddot\phi&=\dot\theta\dot\psi\,\frac{I_y-I_z}{I_x}-\frac{J_{tp}}{I_x}\,\dot\theta\,\Omega+\frac{U_2}{I_x},\\
\ddot\theta&=\dot\phi\dot\psi\,\frac{I_z-I_x}{I_y}+\frac{J_{tp}}{I_y}\,\dot\phi\,\Omega+\frac{U_3}{I_y},\\
\ddot\psi&=\dot\phi\dot\theta\,\frac{I_x-I_y}{I_z}+\frac{U_4}{I_z}.
\end{aligned}
$$

The right-hand sides are **bilinear**: products of two state derivatives (or a state derivative and $\Omega$). The model is therefore nonlinear in $x$ but linear in $x$ if one factor of each product is treated as a parameter.

#### 4.2 State-dependent form

Take the state $x=[\phi,\dot\phi,\theta,\dot\theta,\psi,\dot\psi]^\top$, input $u=[U_2,U_3,U_4]^\top$, output $y=[\phi,\theta,\psi]^\top$. Choose the scheduling vector $\rho=(\dot\phi,\dot\theta,\Omega)$ and write each product as one measured factor times one state:

$$
\dot x=A(\rho)\,x+B\,u,\qquad y=Cx,
$$

$$
A(\rho)=\begin{bmatrix}
0&1&0&0&0&0\\
0&0&0&-\dfrac{\Omega J_{tp}}{I_x}&0&\dfrac{\dot\theta\,(I_y-I_z)}{I_x}\\
0&0&0&1&0&0\\
0&\dfrac{\Omega J_{tp}}{I_y}&0&0&0&\dfrac{\dot\phi\,(I_z-I_x)}{I_y}\\
0&0&0&0&0&1\\
0&\dfrac{\dot\theta}{2}\dfrac{I_x-I_y}{I_z}&0&\dfrac{\dot\phi}{2}\dfrac{I_x-I_y}{I_z}&0&0
\end{bmatrix},
$$

$$
B=\begin{bmatrix}0&0&0\\ \tfrac1{I_x}&0&0\\0&0&0\\0&\tfrac1{I_y}&0\\0&0&0\\0&0&\tfrac1{I_z}\end{bmatrix},\qquad
C=\begin{bmatrix}1&0&0&0&0&0\\0&0&1&0&0&0\\0&0&0&0&1&0\end{bmatrix}.
$$

Row 2 reproduces $\ddot\phi$ exactly: $-\tfrac{\Omega J_{tp}}{I_x}\dot\theta+\tfrac{\dot\theta(I_y-I_z)}{I_x}\dot\psi+\tfrac{U_2}{I_x}$. Row 4 does the same for $\ddot\theta$. Row 6 splits the single product $\dot\phi\dot\theta$ into two halves, $\tfrac{\dot\theta}{2}\dot\phi+\tfrac{\dot\phi}{2}\dot\theta=\dot\phi\dot\theta$, so $A(\rho)x$ is exact (this is the "half-split" $A_{62},A_{64}$ terms; any split summing to one would do).

#### 4.3 Why LPV

If $\rho$ were a known function of time, $\dot x=A(\rho(t))x+Bu$ would be a linear time-varying system. Here $\rho$ depends on the state ($\dot\phi,\dot\theta$) and on the previous mixer output ($\Omega$), so strictly it is **quasi-LPV**: the scheduling variables are **measured at every inner step** and the model is **frozen** over the whole prediction horizon, $A(\rho_k)$ for all $h$ steps. The error from freezing is small because the angular rates and $\Omega$ change slowly relative to the horizon (0.4 s in the thesis). The benefit is that every step solves a *linear-model* MPC, a convex QP, with no nonlinear programming. The code takes $\dot\phi,\dot\theta,\dot\psi=T(p,q,r)$ from the measured rates (so the small-angle assumption is used only inside the dynamics), and $\Omega$ from the **previous** step (`omega_total` before it is updated).

#### 4.4 Discretisation

Forward Euler with step $T_s$:

$$
A_d=I_6+T_sA(\rho_k),\qquad B_d=T_sB,\qquad C_d=C .
$$

This is first order and keeps the structure of $A$ (no matrix exponential). It also has a consequence for the attitude-to-torque delay that dominates Section 6.

Implemented in `src/mpc_quad/lpv_model.py::attitude_lpv`.

---

### 5. MPC with input increments

#### 5.1 Augmented model

To penalise the *change* of the input and to get integral action, define $\Delta u_k=u_k-u_{k-1}$ and augment the state with the previous input, $\tilde x_k=[x_k;\,u_{k-1}]\in\mathbb R^{9}$. Then $x_{k+1}=A_dx_k+B_d(u_{k-1}+\Delta u_k)$ and $u_k=u_{k-1}+\Delta u_k$, i.e.

$$
\tilde x_{k+1}=\underbrace{\begin{bmatrix}A_d&B_d\\0&I_3\end{bmatrix}}_{\tilde A}\tilde x_k+\underbrace{\begin{bmatrix}B_d\\I_3\end{bmatrix}}_{\tilde B}\Delta u_k,\qquad
y_k=\underbrace{\begin{bmatrix}C_d&0\end{bmatrix}}_{\tilde C}\tilde x_k .
$$

In the code, $\tilde x=[\phi,\dot\phi,\theta,\dot\theta,\psi,\dot\psi,U_2,U_3,U_4]$ and $u_{k-1}$ is the torque triple currently applied.

#### 5.2 Prediction over the horizon

Stack the next $h$ augmented states and increments, $\tilde X=[\tilde x_{k+1};\dots;\tilde x_{k+h}]$, $\Delta U=[\Delta u_k;\dots;\Delta u_{k+h-1}]$. Unrolling the recursion,

$$
\tilde x_{k+i}=\tilde A^{i}\tilde x_k+\sum_{j=0}^{i-1}\tilde A^{\,i-1-j}\tilde B\,\Delta u_{k+j},
$$

so

$$
\tilde X=\bar A\,\tilde x_k+\bar C\,\Delta U,\qquad
\bar A=\begin{bmatrix}\tilde A\\\tilde A^2\\\vdots\\\tilde A^h\end{bmatrix},\qquad
\bar C=\begin{bmatrix}
\tilde B&0&\cdots&0\\
\tilde A\tilde B&\tilde B&\cdots&0\\
\vdots&&\ddots&\\
\tilde A^{h-1}\tilde B&\tilde A^{h-2}\tilde B&\cdots&\tilde B
\end{bmatrix},
$$

that is, block $\bar C_{ij}=\tilde A^{\,i-j}\tilde B$ for $i\ge j$ (0-based block indices), zero above the diagonal. In the code $\bar A$ is `Adc` and $\bar C$ is `Cdb`.

#### 5.3 Cost and condensing

With reference samples $r_1,\dots,r_h\in\mathbb R^3$ for the predicted angles and $e_i=r_i-\tilde C\tilde x_{k+i}$,

$$
J=\tfrac12\,e_h^\top S\,e_h+\tfrac12\sum_{i=1}^{h-1}e_i^\top Q\,e_i+\tfrac12\sum_{i=0}^{h-1}\Delta u_{k+i}^\top R\,\Delta u_{k+i},
$$

the terminal error being weighted with $S$ instead of $Q$. Stack $r=[r_1;\dots;r_h]$, $E=r-\bar{\mathcal C}\tilde X$ with $\bar{\mathcal C}=I_h\otimes\tilde C$, and the block-diagonal weights

$$
\bar W=\mathrm{blkdiag}(Q,\dots,Q,S),\quad
\bar Q=\bar{\mathcal C}^\top\bar W\bar{\mathcal C}=\mathrm{blkdiag}(\tilde C^\top Q\tilde C,\dots,\tilde C^\top S\tilde C),\quad
\bar T=\bar W\bar{\mathcal C},\quad
\bar R=I_h\otimes R .
$$

(`Qdb`, `Tdb`, `Rdb` in `mpc.py`; $S$ sits in the **last** block.) Then $J=\tfrac12E^\top\bar WE+\tfrac12\Delta U^\top\bar R\,\Delta U$ and

$$
E^\top\bar WE=\tilde X^\top\bar Q\tilde X-2\,r^\top\bar T\tilde X+r^\top\bar Wr .
$$

Substitute $\tilde X=\bar A\tilde x_k+\bar C\Delta U$ and drop terms independent of $\Delta U$:

$$
J=\tfrac12\Delta U^\top\underbrace{\bigl(\bar C^\top\bar Q\bar C+\bar R\bigr)}_{H}\Delta U
+\underbrace{\bigl(\tilde x_k^\top\bar A^\top\bar Q\bar C-r^\top\bar T\bar C\bigr)}_{f^\top}\Delta U+\text{const}.
$$

Collect the two coefficient matrices in

$$
F=\begin{bmatrix}\bar A^\top\bar Q\,\bar C\\[2pt]-\bar T\,\bar C\end{bmatrix},\qquad
f^\top=\begin{bmatrix}\tilde x_k^\top & r^\top\end{bmatrix}F .
$$

$F$ is `Fdbt`, $H$ is `Hdb`, and `ft_vector` evaluates $f$. $H$ depends on $(A_d,B_d)$, so it is rebuilt every step; $f$ is linear in the current state and the reference.

#### 5.4 Unconstrained optimum

$\bar Q\succeq0$ (each block is $\tilde C^\top W\tilde C$ with $W\succ0$) and $\bar R\succ0$, so $H=\bar C^\top\bar Q\bar C+\bar R\succeq\bar R\succ0$: the QP is strictly convex with a unique minimiser. Setting the gradient $H\Delta U+f=0$:

$$
\Delta U^\star=-H^{-1}f .
$$

**Receding horizon.** Only the first block $\Delta u_k^\star$ (the first three entries) is applied, $[U_2,U_3,U_4]\leftarrow[U_2,U_3,U_4]+\Delta u^\star_k$; at the next step the model, state and reference are refreshed and the QP is solved again.

Implemented in `src/mpc_quad/mpc.py::build_qp` (builds $H,F,\bar C,\bar A$) and `::solve` (unconstrained branch: `-np.linalg.solve(Hdb, ft)`).

---

### 6. Shrinking horizon (thesis) vs constant horizon (X500)

#### 6.1 The reference stack and how it is sliced

At the start of each outer period, the outer loop produces constant $\phi_{ref},\theta_{ref}$ and a linear ramp of $\psi_{ref}$ from the previous to the next trajectory sample. They are stacked into `refSignals` with $n_i+1$ samples of $(\phi,\theta,\psi)$ (sample 0 is the period start, sample $n_i$ its end). At inner step $j=0,\dots,n_i-1$, the QP's reference is $r=[r_1;\dots;r_h]$ with $r_i=$ sample $j+i$.

**Thesis (shrinking horizon).** With $n_i=4$ and nominal $h=4$ the stack has only 5 samples, so the window cannot extend beyond the end of the period. `sim.horizon_plan` reproduces the MATLAB bookkeeping: at step $j$ the slice starts at sample $j+1$ and the horizon is cut so the slice fits,

| inner step $j$ | 0 | 1 | 2 | 3 |
|---|---|---|---|---|
| samples used | 1..4 | 2..4 | 3..4 | 4 |
| horizon $h$ | 4 | 3 | 2 | 1 |

The horizon shrinks toward the period end, where the next outer period takes over.

#### 6.2 Why $h=1,2$ have (almost) no authority

With forward Euler the angle rows of $\tilde C$ see an input only after two steps. Angle $\phi_{k+1}=\phi_k+T_s\dot\phi_k$ contains no torque, because the torque enters the *rate* row. Concretely, $B$ has non-zero entries only in the rate rows and $C$ picks only angle rows, hence

$$
\tilde C\tilde B=C_dB_d=T_s\,CB=0 .
$$

One step later,

$$
\tilde C\tilde A\tilde B=C_dA_dB_d+C_dB_d=C(I+T_sA)\,T_sB+T_sCB=T_s^2\,CAB=T_s^2\,\mathrm{diag}\!\Bigl(\tfrac1{I_x},\tfrac1{I_y},\tfrac1{I_z}\Bigr),
$$

using $CB=0$ and that $CA$ is the set of rows of $A$ that select $\dot\phi,\dot\theta,\dot\psi$ (the identity-like entries $A_{12}=A_{34}=A_{56}=1$), so $CAB=\mathrm{diag}(1/I)$. In the predicted angles, the entries of $\bar{\mathcal C}\bar C$ are therefore: zero on the block diagonal, $T_s^2\,\mathrm{diag}(1/I)$ one block below it, and so on.

Consequences:

* **$h=1$.** Predicted angles do not depend on $\Delta u$ at all, so $f=0$ and $\Delta u^\star=0$: the controller is blind, whatever the error.
* **$h=2$.** Only $\Delta u_k$ acts, through the single gain $T_s^2/I$ onto the second predicted angle; $\Delta u_{k+1}$ never affects any predicted angle and is exactly $0$.
* **Any $h$.** The *last* increment $\Delta u_{k+h-1}$ is always exactly zero for the same reason, and $\lambda_{\min}(H)=\lambda_{\min}(R)=10$ comes from it.

(Verified numerically against `build_qp`: for $h=1,2,4$ the last increment block is exactly zero and $\lambda_{\min}(H)=10$, for both parameter sets.) With the thesis numbers the last two inner steps of every outer period thus run with little or no feedback on the angle error. The two-step gain $T_s^2/I$ sets how much angle one unit of torque increment buys:

| | $T_s^2/I_x$ at 10 Hz ($T_s=0.1$) | at 50 Hz ($T_s=0.02$) |
|---|---|---|
| Hummingbird, $I_x=0.0034$ | $2.94$ | $0.118$ |
| X500, $I_x=0.0238$ | $0.42$ | $0.0168$ |

At the same rate the X500 has about $7\times$ less two-step angle authority per N m than the Hummingbird.

#### 6.3 Constant horizon at 50 Hz (X500)

The X500 configuration uses $T_s=0.02$ s, $n_i=20$ (outer period $0.4$ s as in the thesis) and a fixed $h=20$ (horizon $0.4$ s) at **every** inner step, so the two-step delay is just $2\cdot0.02=0.04$ s and a long window remains to act on. To keep the window full near the end of the period, the reference stack is extended by $h$ copies of its last sample (`np.repeat(sig[-1:], hz, 0)`): $r_i=$ sample $\min(j+i,\,n_i)$, i.e. the last reference is held. Each slice starts at sample $j+1$, so $r_1$ is the reference one step ahead as in the shrinking case.

Implemented in `src/mpc_quad/sim.py::horizon_plan` (shrinking plan) and `src/mpc_quad/controller.py::LPVMPCController.step` (ref stack, padding when `shrinking_horizon=False`).

---

### 7. Constrained LPV-MPC

#### 7.1 Input bounds from rotor limits

The torques are limited because each $\omega_i\in[\omega_{\min},\omega_{\max}]$, i.e. $\omega_i^2\in[\omega_{\min}^2,\omega_{\max}^2]$. Each input is a linear function $U_k=\sum_iM_{ki}\omega_i^2$ so its extremes are attained at the box corners: the max puts $\omega_{\max}^2$ where $M_{ki}>0$ and $\omega_{\min}^2$ where $M_{ki}<0$ (and the reverse for the min). That is `mixer.input_bounds`. With $\Delta_\omega=\omega_{\max}^2-\omega_{\min}^2$:

| Input | Plus layout (Hummingbird) | X layout (X500) |
|---|---|---|
| $U_1$ | $[\,4c_t\omega_{\min}^2,\;4c_t\omega_{\max}^2\,]$ | same |
| $U_2$ | $\pm\,c_t\,l\,\Delta_\omega$ | $\pm\,2c_t\,a\,\Delta_\omega=\pm\sqrt2\,c_t\,l\,\Delta_\omega$ |
| $U_3$ | $\pm\,c_t\,l\,\Delta_\omega$ | $\pm\,2c_t\,a\,\Delta_\omega$ |
| $U_4$ | $\pm\,2c_q\,\Delta_\omega$ | $\pm\,2c_q\,\Delta_\omega$ |

Numerically: Hummingbird $U_1\in[0.369,\,22.54]$ N, $|U_{2,3}|\le0.948$ N m, $|U_4|\le0.391$ N m; X500 $U_1\in[0.769,\,34.19]$ N, $|U_{2,3}|\le2.908$ N m, $|U_4|\le0.267$ N m.

#### 7.2 Constraint on the predicted absolute inputs

The augmented state carries $u_{k-1}$, so the absolute input at predicted step $i$ is a selection of the augmented state, $u_{k+i-1}=C_{cm}\tilde x_{k+i}$ with $C_{cm}=[\,0_{3\times6}\;\;I_3\,]$. For the stack, $C_{cm,g}=I_h\otimes C_{cm}$. Using the prediction $\tilde X=\bar A\tilde x_k+\bar C\Delta U$,

$$
U_{\min}\le C_{cm,g}\tilde X\le U_{\max}
\iff
\underbrace{\begin{bmatrix}C_{cm,g}\bar C\\-C_{cm,g}\bar C\end{bmatrix}}_{G}\Delta U\le
\underbrace{\begin{bmatrix}U_{\max}-C_{cm,g}\bar A\tilde x_k\\-U_{\min}+C_{cm,g}\bar A\tilde x_k\end{bmatrix}}_{h_c},
$$

where $U_{\min},U_{\max}$ are the bounds of Section 7.1 for $(U_2,U_3,U_4)$, tiled $h$ times. The constrained problem is the QP

$$
\min_{\Delta U}\;\tfrac12\Delta U^\top H\Delta U+f^\top\Delta U\quad\text{s.t.}\quad G\,\Delta U\le h_c .
$$

#### 7.3 Solver form

OSQP solves $\min\tfrac12x^\top Px+q^\top x$ s.t. $l\le Ax\le u$. The stacked inequality above is exactly a two-sided one with

$$
P=H\;(\text{upper triangle passed}),\quad q=f,\quad A=C_{cm,g}\bar C,\quad
l=U_{\min}-C_{cm,g}\bar A\tilde x_k,\quad u=U_{\max}-C_{cm,g}\bar A\tilde x_k,
$$

because $G\Delta U\le h_c$ splits into $A\Delta U\le u$ (top half) and $-A\Delta U\le-l$ (bottom half). The code uses this form (it halves the number of rows), with `eps_abs=eps_rel=1e-8` and polishing. If OSQP reports neither solved nor solved-inaccurate, a warning is issued and the unconstrained $-H^{-1}f$ is used.

#### 7.4 What is and is not constrained

* $U_1$ is **not** in the QP (it comes from the outer loop). It is saturated afterwards, $U_1\leftarrow\mathrm{clip}(U_1,U_{1,\min},U_{1,\max})$, only in the constrained controller.
* The bounds hold on the predicted absolute torques over the whole horizon, not only the first one.
* The box is per input. The feasible set of $(U_2,U_3,U_4)$ given a fixed $U_1$ is a polytope in $\omega^2$-space smaller than the box, so the bounds are necessary, not sufficient: the mixer inverse can still ask for a speed outside $[\omega_{\min},\omega_{\max}]$. Section 8.3 handles that on the X500.
* Not constrained: $\Delta u$ (slew rate), the angles and rates, and the position.

Implemented in `src/mpc_quad/mpc.py::solve` (`u_bounds` branch) and `src/mpc_quad/mixer.py::input_bounds`; the $U_1$ clip is in `controller.py::LPVMPCController.step`.

---

### 8. Deployment additions for the X500

The first four are optional fields of `MPCConfig`, off by default (thesis behaviour); the latency predictor is set up by the ROS node from its `delay_steps` parameter. All are enabled in `ros2_ws/src/mpc_quad_ros/config/x500_lpv.yaml`: `tilt_max: 0.5`, `thrust_max_frac: 0.85`, `anti_windup: true`, `pos_err_max: 1.0`, `delay_steps: 2`.

#### 8.1 Tilt and thrust limits on the outer-loop outputs

$$
\phi_{ref},\theta_{ref}\leftarrow\mathrm{clip}(\cdot,-\vartheta_{\max},\vartheta_{\max}),\qquad
U_1\leftarrow\min\bigl(U_1,\;\kappa\,U_{1,\max}\bigr),
$$

with $\vartheta_{\max}=0.5$ rad and $\kappa=0.85$. *Why:* a large position error would otherwise demand a large tilt and near-full thrust at once, leaving no torque headroom for the attitude loop (the rotors saturate). The clips are per axis, not a cone, and do not re-compute $\phi_{ref},\theta_{ref}$ consistently with the clipped $U_1$.

#### 8.2 Position-error cap

Let $e=r_{pos}-p$ be the position error at the start of an outer period. If $\lVert e\rVert>e_{\max}$, the measured position fed to the outer loop is replaced by its projection onto the sphere of radius $e_{\max}$ around the reference:

$$
\hat p=r_{pos}-e\,\frac{e_{\max}}{\lVert e\rVert}\quad\text{if }\lVert e\rVert>e_{\max},\qquad\hat p=p\text{ otherwise},
$$

with $e_{\max}=1$ m. Velocities are not altered. *Why:* the position loop is linear in the error, so a start-up or after-reset offset of several metres would saturate tilt and thrust; the cap bounds the demanded acceleration to what the vehicle can deliver, while the loop still pulls in the full direction of the error.

#### 8.3 Anti-windup for the incremental form

The augmented state carries the *commanded* $u_{k-1}$. If the mixer inverse asks for speeds outside the limits and the motors clip them, the controller's $u_{k-1}$ would drift away from the torques actually delivered (the increments integrate), and recovery lags. After the mixer:

$$
\omega\leftarrow\mathrm{clip}\bigl(\omega,\;\omega_{\min},\omega_{\max}\bigr),\qquad
[U_2,U_3,U_4]\leftarrow\bigl[M\,\omega^2\bigr]_{2:4},\qquad
\Omega\leftarrow\Omega(\omega),
$$

so the next QP starts from what the rotors really produce. $U_1$ is left as commanded (it is not part of the incremental state).

#### 8.4 Latency predictor

Sensing, computation and actuation delay the command by $n_d$ inner steps (here $n_d=2$, measured). The commands $U_{k-n_d},\dots,U_{k-1}$ are already in flight when the measurement $x_k$ is acted on, so the controller is given the *predicted* state

$$
\hat x_k=\Phi(\,\cdot\,;U_{k-1},\Omega_{k-1})\circ\cdots\circ\Phi(\,x_k;\,U_{k-n_d},\Omega_{k-n_d}),
$$

where $\Phi(x;U,\Omega)$ is the plant step of Section 2.1 over $T_s$ with held $U,\Omega$ (oldest command first). The history stores the inputs as actually applied (after rotor-speed clipping). The QP of Section 5 is then solved from $\hat x_k$, so its first increment is aimed at the state at the time it will take effect. With $n_d=0$ the predictor is the identity.

Implemented in `src/mpc_quad/latency.py::LatencyPredictor` (`predict`, `push`).

#### 8.5 Thrust setpoint for the land detector

In direct-actuator mode PX4 gets no thrust setpoint, and its land detector then declares "landed" in flight. The node therefore also publishes `vehicle_thrust_setpoint` $=[0,0,-\overline{c}]$ with $\overline c$ the mean of the four normalised motor commands. This is bookkeeping for PX4, not a controller equation (`ros2_ws/src/mpc_quad_ros/mpc_quad_ros/lpv_mpc_node.py::publish_motors`).

Implemented in `src/mpc_quad/controller.py::LPVMPCController.step` (8.1 to 8.3) and `src/mpc_quad/latency.py` (8.4).

---

### 9. Where the code differs from the thesis text

Checked against the thesis text, its Appendix B code listing, and the shipped `.m` files. The shipped MATLAB files agree with the code in items 1 to 6. Items 4 and 5 are not differences (the code matches the thesis); they are listed because they are easy to get wrong.

1. **Weights.** Code and MATLAB use $Q=S=R=10\,I_3$; the thesis text (simulation set-up) and its listing of `initial_constants.m` use $I_3$.
2. **Acceleration feed-forward.** $v_x=\ddot x_{ref}-\dots$ includes the reference acceleration in the code (and MATLAB); the thesis text assumes the reference velocity constant over a sample and has no $\ddot x_{ref}$ term.
3. **Discretisation.** Forward Euler ($A_d=I+T_sA$), as in the shipped MATLAB. The thesis text says both forward Euler and zero-order hold were used, and its listing of `LPV_cont_discrete.m` has ZOH (`c2d`) active with forward Euler commented out.
4. **Gyroscopic sign.** $-\tfrac{J_{tp}}{I_x}q\Omega$ in roll and $+\tfrac{J_{tp}}{I_y}p\Omega$ in pitch, as in the thesis plant equations, `plant.py` and `LPV_cont_discrete.m`.
5. **$A_{62},A_{64}$.** The product $\dot\phi\dot\theta$ is split in half between the two entries (Section 4.2), as in the thesis LPV model.
6. **Pole-gain sign.** The thesis text writes $v=-k_1e-k_2\dot e$ with $v$ the error acceleration and gives no formula for $k_1,k_2$. The code (and MATLAB) uses $k_1=-p_1p_2$, $k_2=p_1+p_2$ with $v=\ddot x_{ref}-k_1e-k_2\dot e$ the commanded acceleration, i.e. $k_1=-2,\;k_2=-3$ for poles $-1,-2$, giving $\ddot e+3\dot e+2e=0$.
7. **Rotor speeds.** $\omega^2$ is clipped at 0 before the square root instead of becoming complex (MATLAB only prints a warning when the state turns complex).

---

### 10. Symbol table

| Symbol | Meaning | Where |
|---|---|---|
| $\phi,\theta,\psi$ | roll, pitch, yaw (ZYX Euler) | all |
| $p,q,r$ | body angular rates | 2 |
| $u,v,w$ | body velocities | 2 |
| $x,y,z$ | world position | 2, 3 |
| $R$, $T$ | rotation matrix, Euler-rate matrix | 1 |
| $U_1\dots U_4$ | thrust, roll/pitch/yaw torque | 2 |
| $M$ | mixer matrix, $U=M\omega^2$ | 2.2 |
| $\Omega$ | signed rotor-speed sum (gyroscopic) | 2.2 |
| $\omega_i$ | rotor speed | 2.2 |
| $c_t,c_q,l,a$ | thrust coeff., drag coeff., arm, X500 rotor offset | 1 |
| $J_{tp}$ | rotor inertia | 1 |
| $I_x,I_y,I_z$, $m$, $g$ | inertias, mass, gravity | 1 |
| $p_1,p_2$ | desired error-dynamics poles | 3.2 |
| $k_1,k_2$ | error gains, $k_1=-p_1p_2$, $k_2=p_1+p_2$ | 3.2 |
| $v_x,v_y,v_z$ | virtual accelerations | 3.2 |
| $a,b,c,d$ | $v_x/(v_z+g)$, $v_y/(v_z+g)$, $\cos\psi_{ref}$, $\sin\psi_{ref}$ | 3.3 |
| $T_s$, $T_o=n_iT_s$, $n_i$ | inner step, outer period, inner steps per outer | 3.4 |
| $\rho$ | scheduling vector $(\dot\phi,\dot\theta,\Omega)$ | 4.2 |
| $A(\rho),B,C$ | continuous attitude model | 4.2 |
| $A_d,B_d,C_d$ | forward-Euler discrete model | 4.4 |
| $x$ | attitude state $[\phi,\dot\phi,\theta,\dot\theta,\psi,\dot\psi]$ | 4.2 |
| $u,\Delta u$ | torque input $[U_2,U_3,U_4]$ and its increment | 5.1 |
| $\tilde x,\tilde A,\tilde B,\tilde C$ | augmented state and matrices | 5.1 |
| $h$ | prediction horizon (steps) | 5 |
| $\tilde X,\Delta U$ | stacked predicted states / increments | 5.2 |
| $\bar A,\bar C$ | prediction matrices (`Adc`, `Cdb`) | 5.2 |
| $Q,S,R$ | stage, terminal and increment weights | 5.3 |
| $\bar W,\bar Q,\bar T,\bar R$ | stacked weights (`Qdb`, `Tdb`, `Rdb`) | 5.3 |
| $r,e_i$ | stacked angle reference, prediction error | 5.3 |
| $H,f,F$ | QP Hessian, linear term, $F=$ `Fdbt` | 5.3 |
| $U_{\min},U_{\max}$ | rotor-limit input bounds | 7.1 |
| $C_{cm}$ | selector of absolute inputs from $\tilde x$ | 7.2 |
| $G,h_c$ | inequality $G\Delta U\le h_c$ | 7.2 |
| $\vartheta_{\max},\kappa,e_{\max},n_d$ | tilt limit, thrust fraction, position cap, delay steps | 8 |
| $\hat x_k$ | latency-predicted state | 8.4 |

---

## Part II — Nonlinear MPC

This note derives every equation used by the nonlinear MPC (NMPC) and points to the code that implements it. The code is the source of truth. Where `docs/design-doc.md` disagrees with it, this note follows the code and says so.

The NMPC is a 13-state, 4-input controller: collective thrust plus body-rate commands go to PX4's inner rate loop. It is solved with acados (SQP-RTI, HPIPM) at 50 Hz.

Contents: [1 Notation and frames](#1-notation-and-frames-1) · [2 Model](#2-model) · [3 Discretisation](#3-discretisation) · [4 Optimal control problem](#4-optimal-control-problem) · [5 Solution method](#5-solution-method) · [6 Delay compensation and references](#6-delay-compensation-and-reference-handling) · [7 PX4 interface](#7-interface-to-px4) · [8 vs LPV-MPC](#8-comparison-with-the-lpv-mpc) · [Symbols](#symbol-table)

---

### 1. Notation and frames

Code: `src/mpc_quad/frames.py` (`quat_ned_frd_to_enu_flu`, `nmpc_state`, `rates_flu_to_frd`).

#### 1.1 Controller frames

* World frame **ENU**: $x$ east, $y$ north, $z$ up. Gravity is $-g\,e_z$.
* Body frame **FLU**: $x$ forward, $y$ left, $z$ up. Rotor thrust acts along $+e_z$ of the body.
* Attitude is a unit quaternion $q=[q_w,q_x,q_y,q_z]^\top$ (Hamilton convention, scalar first) rotating **body into world**: $v_W = R(q)\,v_B$.

$$
R(q)=\begin{bmatrix}
1-2(q_y^2+q_z^2) & 2(q_xq_y-q_zq_w) & 2(q_xq_z+q_yq_w)\\
2(q_xq_y+q_zq_w) & 1-2(q_x^2+q_z^2) & 2(q_yq_z-q_xq_w)\\
2(q_xq_z-q_yq_w) & 2(q_yq_z+q_xq_w) & 1-2(q_x^2+q_y^2)
\end{bmatrix}
$$

Only the third column, $R(q)e_z$ (the thrust direction in the world frame), enters the dynamics:

$$
R(q)e_z=\begin{bmatrix}2(q_xq_z+q_wq_y)\\ 2(q_yq_z-q_wq_x)\\ 1-2(q_x^2+q_y^2)\end{bmatrix}.
$$

#### 1.2 PX4 frames

PX4 publishes odometry in **NED** (world) and **FRD** (body: forward, right, down). Its quaternion rotates FRD into NED. The two frame changes are fixed matrices:

$$
M=\begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix}\ (\text{NED}\to\text{ENU}),\qquad
F=\begin{bmatrix}1&0&0\\0&-1&0\\0&0&-1\end{bmatrix}\ (\text{FRD}\to\text{FLU}).
$$

Both are symmetric, orthogonal and satisfy $M^2=F^2=I$, so each is its own inverse. The same matrix converts in both directions (this is why `rates_flu_to_frd` has the same body as the forward flip). Also $\det M=\det F=+1$, so both are proper rotations, not reflections:

* $F$ is a rotation by $\pi$ about the body $x$ axis, with quaternion $q_F=[0,1,0,0]$.
* $M$ is a rotation by $\pi$ about the axis $(1,1,0)/\sqrt2$ (it swaps $x$ and $y$ and flips $z$), with quaternion $q_M=\tfrac1{\sqrt2}[0,1,1,0]$.

#### 1.3 Closed-form quaternion conversion

A vector in FLU is mapped to FRD by $F$, rotated into NED by $R_{\rm NED,FRD}(q)$, then mapped to ENU by $M$. So the FLU-to-ENU rotation is

$$
R_{\rm ENU,FLU}=M\,R(q)\,F .
$$

Rotation matrices compose like quaternion products, $R(a\otimes b)=R(a)R(b)$, so the converted quaternion is $q'=q_M\otimes q\otimes q_F$. Using the Hamilton product $a\otimes b=[a_0b_0-\vec a\cdot\vec b,\;a_0\vec b+b_0\vec a+\vec a\times\vec b]$ with $q=[w,x,y,z]$:

$$
q_M\otimes q=\tfrac1{\sqrt2}\bigl[-(x+y),\;w+z,\;w-z,\;y-x\bigr]
$$

(since $(1,1,0)\times(x,y,z)=(z,-z,y-x)$). Right-multiplying by $q_F$ (a pure quaternion along $x$) gives, with $a=q_M\otimes q$, $q'=[-a_1,\;a_0,\;a_3,\;-a_2]$:

$$
q'=-\tfrac1{\sqrt2}\,[\,w+z,\;x+y,\;x-y,\;w-z\,].
$$

Since $q$ and $-q$ are the same rotation, the code drops the overall sign:

$$
\boxed{\,q_{\rm ENU,FLU}=\tfrac1{\sqrt2}\,[\,w+z,\;x+y,\;x-y,\;w-z\,]\,}
$$

Properties:

* **No singularity.** The map is linear in $q$ with matrix $\tfrac1{\sqrt2}\begin{bmatrix}1&0&0&1\\0&1&1&0\\0&1&-1&0\\1&0&0&-1\end{bmatrix}$, which is orthogonal (rows are orthogonal with norm 1). It preserves $\|q\|$ and is invertible at every attitude and yaw. Converting through Euler angles instead would hit gimbal lock (`odometry_to_state` in the same file does this for the older LPV state).
* **Involution.** Applying it twice returns $\pm q$, because $q_M\otimes q_M=-1$ and $q_F\otimes q_F=-1$, which are the two matrix identities $M^2=F^2=I$ lifted to quaternions.
* **Design-doc discrepancy.** The ENU-to-NED quaternion formula in `docs/design-doc.md` (§3) is wrong; the formula above is the one in the code and is checked against $MR(q)F$ numerically (see the end of this note).

#### 1.4 Other signals

$$
p_{\rm ENU}=M\,p_{\rm NED}+p_{\rm off},\qquad v_{\rm ENU}=M\,v_{\rm NED},\qquad \omega_{\rm FLU}=F\,\omega_{\rm FRD}.
$$

Positions and velocities are world-frame vectors, so only $M$ applies. Body rates are body-frame vectors, so only $F$ applies, giving $\omega_{\rm FLU}=[p,-q,-r]$ for $\omega_{\rm FRD}=[p,q,r]$. `spawn_offset` ($p_{\rm off}$, `[0,-1,0]` in `x500_nmpc.yaml`) is the ENU position of PX4's local origin in the thesis world frame. The whole conversion is `nmpc_state`.

---

### 2. Model

Code: `src/mpc_quad/nmpc.py::_model`, exposed as the CasADi function `NMPC.f`.

State and input:

$$
x=[\,p\ (3),\ v\ (3),\ q\ (4),\ \omega\ (3)\,]\in\mathbb R^{13},\qquad u=[\,T,\ \omega_{\rm cmd}\,]\in\mathbb R^4,
$$

plus a 3-vector parameter $d_{\rm ext}$ (an external force in newtons, always zero in the deployed node).

$$
\begin{aligned}
\dot p &= v\\
\dot v &= \tfrac{T}{m}\,R(q)e_z-g\,e_z+\tfrac1m d_{\rm ext}\\
\dot q &= \tfrac12\,q\otimes[0,\omega]=\tfrac12\,\Omega(\omega)\,q\\
\dot\omega &= \tfrac1\tau(\omega_{\rm cmd}-\omega)
\end{aligned}
$$

with

$$
\Omega(\omega)=\begin{bmatrix}0&-\omega_x&-\omega_y&-\omega_z\\ \omega_x&0&\omega_z&-\omega_y\\ \omega_y&-\omega_z&0&\omega_x\\ \omega_z&\omega_y&-\omega_x&0\end{bmatrix}.
$$

**Translation.** Newton's law for a point mass with rotor thrust $T$ along the body $z$ axis and gravity. The model has **no drag term**: the design doc lists $-\tfrac1mD_vv$ but the code does not implement it.

**Rotation kinematics.** For body rates $\omega$ (expressed in the body frame) the quaternion derivative is $\dot q=\tfrac12 q\otimes[0,\omega]$. Because the Hamilton product is linear in each factor, this is a matrix times $q$: the matrix of "right-multiplication by $[0,\omega]$" is exactly $\Omega(\omega)$ above. Expanding $\tfrac12\Omega q$ row by row gives the four expressions in `qd`, for instance $\dot q_w=-\tfrac12(q_x\omega_x+q_y\omega_y+q_z\omega_z)$. The identity is checked numerically against `NMPC.f`.

**Rate dynamics.** The NMPC does not model torques, rotor speeds or inertia. PX4's inner loop tracks a body-rate setpoint with a fast PID, so the closed-loop response from $\omega_{\rm cmd}$ to $\omega$ looks like a first-order lag with time constant $\tau$. This replaces three inertia-dependent moment equations with one parameter. The deployed value is $\tau=0.07$ s (`x500_nmpc.yaml`, `NMPCConfig.tau`), inside the range 0.055 to 0.08 s identified against PX4 (the range is given in the yaml comment). The offline simulator `nmpc_sim.py` uses the same lag as its plant. The lag is applied per axis: `tau` is a 3-tuple (all equal in practice).

**Quaternion norm.** The ODE preserves $\|q\|$ in continuous time ($q^\top\Omega(\omega)q=0$ because $\Omega$ is skew), but RK4 does not. Over a 1 s horizon the drift is negligible and the solver treats $q$ as an ordinary 4-vector with no norm constraint. In the offline simulator and the latency predictor the state is renormalised after each step (`x[6:10] /= np.linalg.norm(...)`).

---

### 3. Discretisation

Code: `NMPC.__init__`: `integrator_type="ERK"`, `sim_method_num_stages=4`, `sim_method_num_steps=1`.

Each shooting interval of length $\Delta t=0.05$ s is integrated with **one explicit RK4 step** (4 stages):

$$
\begin{aligned}
k_1&=f(x_k,u_k),\quad k_2=f(x_k+\tfrac{\Delta t}{2}k_1,u_k),\\
k_3&=f(x_k+\tfrac{\Delta t}{2}k_2,u_k),\quad k_4=f(x_k+\Delta t\,k_3,u_k),\\
x_{k+1}&=x_k+\tfrac{\Delta t}{6}(k_1+2k_2+2k_3+k_4)=:\phi(x_k,u_k).
\end{aligned}
$$

The input $u_k$ is held constant (zero-order hold) over the interval. The fastest dynamics are the rate lag ($1/\tau\approx14$ s$^{-1}$, so $\Delta t/\tau\approx0.7$), well inside RK4's stability region, and one step is accurate enough at this ratio.

**Multiple shooting.** The states $x_0,\dots,x_N$ are all decision variables, linked by the equality constraints $x_{k+1}=\phi(x_k,u_k)$. Compared with single shooting (eliminating the states), this keeps the problem sparse and the linearisations well conditioned over a nonlinear horizon, and lets the warm start supply a state guess at every node.

---

### 4. Optimal control problem

Code: `NMPC.__init__`. Horizon $N=20$, $\Delta t=0.05$ s, so $t_f=N\Delta t=1$ s.

#### 4.1 Cost

acados `NONLINEAR_LS` cost: $\tfrac12\|y(x,u)-y_{\rm ref}\|_W^2$ per stage. The residual is

$$
y_k=[\,p,\ v,\ q,\ \omega,\ T,\ \omega_{\rm cmd}\,]\in\mathbb R^{17},\qquad
y_{{\rm ref},k}=[\,p_{\rm ref},\ v_{\rm ref},\ q_{\rm ref}(\psi_{\rm ref}),\ 0,\ mg,\ 0\,].
$$

The stage weight is diagonal, $W=\mathrm{diag}(\cdot)$, with the values in `NMPCConfig`:

| Residual | Weight | Value |
|---|---|---|
| position $p$ (3) | `w_p` | 100 |
| velocity $v$ (3) | `w_v` | 10 |
| quaternion $(q_w,q_x,q_y,q_z)$ | `w_q` | (1, 20, 20, 20) |
| body rate $\omega$ (3) | `w_w` | 0.1 |
| thrust $T$ | `w_T`/$(mg)^2$ | $1/(mg)^2\approx2.44\cdot10^{-3}$ N$^{-2}$ |
| rate command $\omega_{\rm cmd}$ (3) | `w_wcmd` | 1 |

The thrust weight is normalised by $(mg)^2$ so that "thrust error of one hover weight" costs about 1. There is no $\Delta u$ cost (the design doc's $R_\Delta$ term is not in the code).

The terminal cost uses only the first ten residuals $[p,v,q]$ with weight $W_e=w_{\rm term}\,\mathrm{diag}(w_p,w_v,w_q)$, $w_{\rm term}=10$:

$$
J=\sum_{k=0}^{N-1}\tfrac12\|y_k-y_{{\rm ref},k}\|_W^2+\tfrac12\|y^e_N-y^e_{{\rm ref},N}\|_{W_e}^2+\text{slack terms}.
$$

(acados additionally multiplies each stage cost, including that stage's slack penalty, by the interval length $\Delta t$ by default (`cost_scaling`), while the terminal cost is scaled by 1; this rescales the stage terms relative to the terminal cost, and the weights in the table are the numbers handed to acados.)

#### 4.2 Why a linear cost on $q$ works

The reference attitude is level flight with the reference yaw, a pure-yaw quaternion:

$$
q_{\rm ref}(\psi)=[\cos\tfrac\psi2,\ 0,\ 0,\ \sin\tfrac\psi2]
$$

(`quat_from_euler(0, 0, psi)`). The cost $\|q-q_{\rm ref}\|^2_{W_q}$ is quadratic in $q$, so it needs no Euler angles (no gimbal lock, no wrapping at $\pm\pi$) and its Gauss-Newton Hessian is constant in $q$. For unit quaternions $\|q-q_{\rm ref}\|^2=2-2\,q\cdot q_{\rm ref}$, which is a smooth, monotone function of the rotation angle between the two attitudes. With the weights above, $q_x,q_y$ penalise roll and pitch and $q_z$ penalises yaw. $q_w$ gets a weight of only 1: for small tilt $q_w\approx\cos(\text{half-angle})$, which encodes tilt only at second order, so a large weight on it would add little near the reference.

**Hemisphere flip.** $q$ and $-q$ are the same attitude but are far apart in the cost. In `NMPC.solve`, if $q_0\cdot q_{{\rm ref},0}<0$ the measured quaternion is negated (`x0[6:10] *= -1`) before it is used as initial state. This puts the initial state in the reference's hemisphere, so the optimiser takes the short way round rather than a 360-degree rotation. The converter in section 1.3 drops its sign without regard for this, so the flip is what makes the pipeline consistent.

#### 4.3 Constraints

**Initial state:** $x_0=\hat x$, enforced by setting `lbx = ubx = x0` at node 0 (the solver's `constraints.x0`).

**Thrust.** From $T_{\rm per\ motor}=c_t\omega^2$ and four motors:

$$
T_{\min}=4c_t\omega_{\min}^2=0.769\ \text{N},\qquad
T_{\max}=0.85\cdot4c_t\omega_{\max}^2=29.07\ \text{N},
$$

with X500 values $c_t=8.54858\cdot10^{-6}$ N s$^2$/rad$^2$, $\omega_{\min}=150$, $\omega_{\max}=1000$ rad/s (PX4 `SIM_GZ_EC_MIN/MAX`). The factor `thrust_max_frac` $=0.85$ leaves 15 % of the maximum collective thrust for the inner loop's attitude torques: if the collective sits at full thrust, the rate loop cannot add differential thrust. For comparison the vehicle weighs $mg=20.25$ N ($m=2.064$ kg), so hover uses 70 % of $T_{\max}$.

**Rate commands:** $|\omega_{{\rm cmd},i}|\le(4,\,4,\,2)$ rad/s (`rate_max`; yaw is slower).

**Tilt.** The tilt angle $\theta$ is the angle between the body $z$ axis and the world $z$ axis. Their dot product is the $(3,3)$ element of $R$:

$$
\cos\theta=e_z^\top R(q)e_z=1-2(q_x^2+q_y^2).
$$

Requiring $\theta\le\theta_{\max}=0.6$ rad ($\approx34^\circ$) is therefore a smooth polynomial constraint in the state:

$$
h(x)=1-2(q_x^2+q_y^2)\in[\cos\theta_{\max},\,1]=[0.8253,\,1].
$$

The upper bound 1 is never active (it is the maximum of $h$ for a unit quaternion) but acados needs a two-sided bound. Because tilt can exceed the limit transiently (disturbances, initial condition), $h$ is a **soft** constraint with slack variables $s_l,s_u\ge0$:

$$
\cos\theta_{\max}-s_l\le h(x)\le1+s_u,
$$

and the slack penalty added to the stage cost is, in acados form,

$$
\ell_s=z_l\,s_l+z_u\,s_u+\tfrac12 Z_l\,s_l^2+\tfrac12 Z_u\,s_u^2,\qquad z_l=z_u=Z_l=Z_u=10^3
$$

(`tilt_slack`, applied to both the linear terms $z$ and the quadratic terms $Z$). The linear term makes the penalty exact once $z$ exceeds the constraint's Lagrange multiplier (then a violation is chosen only when the constraint cannot be met), and the quadratic term keeps the QP strictly convex in the slack.

---

### 5. Solution method

Code: `NMPC.__init__` (solver options), `NMPC.solve`.

#### 5.1 SQP-RTI with Gauss-Newton

The OCP is a nonlinear program (NLP). The solver is `SQP_RTI`: **real-time iteration**. Each control cycle performs exactly **one** SQP step instead of iterating to convergence:

1. Linearise the dynamics and constraints around the current iterate (the shifted previous solution).
2. Build the QP. The Hessian uses the **Gauss-Newton** approximation of the NLS cost: with residual Jacobian $J_y=\partial y/\partial(x,u)$,

$$
H\approx J_y^\top W J_y,\qquad g=J_y^\top W\,(y-y_{\rm ref}).
$$

   This is positive semidefinite by construction and drops second-derivative terms, which are small when the residual is small near the reference.
3. Solve the QP once with HPIPM (interior point) with **partial condensing** (`PARTIAL_CONDENSING_HPIPM`), which condenses blocks of stages to shrink the QP while keeping the horizon structure.
4. Apply the first control $u_0^\star$ and discard the rest (the shifted solution becomes the next iterate).

The measured state enters only through the initial-state bound, so the solve is cheap and the feedback latency is a single QP. Because the previous solution is a good linearisation point, one SQP step per cycle tracks the optimum of a smoothly varying problem closely (the RTI idea of Diehl et al.).

#### 5.2 Warm start with a fractional shift

The controller runs at $T_s=0.02$ s (50 Hz) but the model grid is $\Delta t=0.05$ s. Classical RTI shifts the trajectory by one node per cycle, which is only correct when $T_s=\Delta t$. Here the previous solution sampled at node times $t_k=k\Delta t$ must be re-sampled $T_s$ later, at times $t_k+T_s$. Linear interpolation between neighbouring nodes gives

$$
a=\mathrm{clip}\!\left(\tfrac{T_s}{\Delta t},0,1\right),\qquad
x_k\leftarrow(1-a)\,x_k+a\,x_{k+1},\quad k=0,\dots,N-1,
$$

$$
u_k\leftarrow(1-a)\,u_k+a\,u_{k+1},\quad k=0,\dots,N-2.
$$

For $T_s=0.02$: $a=0.4$ (`Ts=None` means $a=1$, the classical one-node shift). The last state $x_N$ and last input $u_{N-1}$ are left as they were (they are the ends of the horizon and have no successor to interpolate with). Quaternion interpolation is linear (not slerp), which is accurate because adjacent nodes differ by small rotations; norm error is second order in the angle.

On the first call, or after a failure, there is no previous solution. The solver is initialised with $x_k=\hat x_0$ for all $k$ and $u_k=[mg,0,0,0]$ (hover).

#### 5.3 Failure handling

After `solve()`:

* **Non-finite measured state.** The solver is not called. The warm start is invalidated and the failure command is returned with `status = -1`.
* **Solver status** $\notin\{0,2\}$ (acados codes: 0 success, the normal RTI return; 2 maximum iterations, also accepted) **or non-finite output.** The warm start is dropped (`_warm = False`), the solver is `reset()` to clear the failed iterate and QP memory, and the failure command is returned.

The failure command is $u=[\,T_{\rm last\ good},\,0,\,0,\,0\,]$: hold the last good thrust and **zero the body rates**. Repeating the last rate command would keep rotating the vehicle; commanding zero rate makes PX4 stop rotating and hold the current attitude. Otherwise `_u_last` is updated with every successful solution.

---

### 6. Delay compensation and reference handling

Code: `src/mpc_quad/latency.py` (`NmpcLatencyPredictor`, `cap_reference`), `src/mpc_quad/nmpc.py::reference_window`, used by `nmpc_sim.py` and `ros2_ws/src/mpc_quad_ros/mpc_quad_ros/nmpc_node.py`.

#### 6.1 Latency predictor

The odometry is measured, then a command is computed, sent and applied later. With a loop delay of $d=2$ control steps (`delay_steps: 2`, $d\,T_s=40$ ms), the command computed now takes effect after the last $d$ commands already in flight. The state the new command will actually act on is therefore not $\hat x_t$ but

$$
\tilde x_t=\Phi_{u_{t-1}}\circ\Phi_{u_{t-2}}\,(\hat x_t),\qquad
\Phi_u(x)=x+\tfrac{h}{6}(k_1+2k_2+2k_3+k_4)\ \text{ repeated over } T_s,
$$

with $f(\cdot,u,0)$ the same model as the NMPC and $h=T_s/4$ (4 RK4 substeps per $T_s$, `substeps=4`; $d_{\rm ext}$ is set to zero). The quaternion is renormalised after each step. The history is a fixed-length queue of the last $d$ commands (`push(u)` after each solve), initialised with hover. The NMPC is then solved from $\tilde x_t$ instead of $\hat x_t$. `delay_steps: 0` disables the predictor.

This is exact if the model is exact; with model error it removes the dominant (deterministic) part of the delay rather than all of it.

#### 6.2 Reference window

Node $k$ of the horizon looks ahead by $k\Delta t$ in time:

$$
y_{{\rm ref},k}=\mathrm{ref}(t_{\rm ref}+k\,\Delta t),\qquad k=0,\dots,N,
$$

linearly interpolated from the trajectory table (`np.interp`), which holds the final value after the trajectory ends (`reference_window`). The window contains $[p_{\rm ref},v_{\rm ref},\psi_{\rm ref}]$ and $\psi_{\rm ref}$ is converted to $q_{\rm ref}$ in `solve`.

Because the predictor moves the starting state $d\,T_s$ ahead, the window is shifted by the same amount so that node 0 corresponds to the time at which the command takes effect:

$$
t_{\rm ref}=t+d\,T_s .
$$

(`reference_window(tr, t + pred_steps * DT, ...)` in `nmpc_sim.py`.)

#### 6.3 Reference cap

After a start-up transient or an estimator jump, $p_{\rm ref,0}-p$ can be large (metres), which would command aggressive acceleration and saturate the tilt constraint. `cap_reference` translates the **whole** window so that the first point is within $e_{\max}$ of the (predicted) position:

$$
e=p_{{\rm ref},0}-p,\qquad
p_{{\rm ref},k}\leftarrow p_{{\rm ref},k}-e\left(1-\tfrac{e_{\max}}{\|e\|}\right)\quad\text{if }\|e\|>e_{\max}.
$$

After the shift $\|p_{{\rm ref},0}-p\|=e_{\max}$ exactly. The translation keeps the reference **shape** (relative displacements and velocities $v_{\rm ref}$) so the vehicle still sees the right feed-forward while it closes the gap. `pos_err_max: 1.0` m is deployed; $e_{\max}\le0$ disables the cap.

---

### 7. Interface to PX4

Code: `src/mpc_quad/frames.py` (`rates_flu_to_frd`, `thrust_to_norm`), `src/mpc_quad/mixer.py::omega_to_actuator`.

**Body rates.** The NMPC computes $\omega_{\rm cmd}$ in FLU. PX4's rate setpoint is FRD, so $\omega_{\rm cmd,FRD}=F\omega_{\rm cmd,FLU}=[\omega_x,-\omega_y,-\omega_z]$.

**Thrust.** PX4 takes a normalised collective thrust $u_n\in[0,1]$. In the Gazebo X500 model each motor's rotor speed is a linear function of its normalised command (`SIM_GZ_EC_MIN/MAX`), and with `THR_MDL_FAC = 0` PX4's thrust-to-command map is linear, so the same $u_n$ goes to all four motors:

$$
\omega=\omega_{\min}+(\omega_{\max}-\omega_{\min})\,u_n,\qquad
\frac T4=c_t\omega^2
\ \Longrightarrow\
\boxed{\,u_n=\frac{\sqrt{T/(4c_t)}-\omega_{\min}}{\omega_{\max}-\omega_{\min}}\,}
$$

clipped to $[0,1]$ (`thrust_to_norm`, `T` floored at zero). The constraint limits map to $u_n(T_{\min})=0$ and $u_n(T_{\max})=0.908$. At hover, $T=mg=20.25$ N:

$$
u_n^{\rm hover}=\frac{\sqrt{20.25/(4\cdot8.54858\cdot10^{-6})}-150}{850}=\frac{769.6-150}{850}\approx0.729 .
$$

The map is monotone, so the NMPC's thrust bounds carry through to the actuator command unchanged.

---

### 8. Comparison with the LPV-MPC

The LPV-MPC (Part I) uses a linear parameter-varying attitude model frozen at the current operating point, and its MPC controls the attitude loop only. What the NMPC keeps:

| | LPV-MPC | NMPC |
|---|---|---|
| Model over the horizon | linear in the state, parameters frozen from the current/previous state | full nonlinear: $R(q)e_z\,T$ coupling, quaternion kinematics, rate lag, re-linearised every cycle |
| Translation vs rotation | cascade: an outer loop turns position into attitude references; the MPC plans attitude | translation and rotation planned **jointly**: tilt is an optimisation variable that produces acceleration |
| Preview | 0.4 s, attitude only | 1.0 s ($20\times0.05$ s), position, velocity and attitude |
| Attitude representation | Euler angles | quaternion, singularity-free, linear cost |
| Constraints | torque bounds in the attitude QP (`lpv_constrained` only); tilt and thrust clipped on the outer-loop outputs (Part I §7, §8.1) | thrust, rate and tilt $\cos\theta\ge\cos\theta_{\max}$ (soft) on the coupled dynamics |
| Delay handling | predictor on the state + position-error cap in the outer loop, no reference shift (Part I §8.2, §8.4) | predictor + reference-window shift + cap (section 6) |

**Cost.** The price is a larger NLP. Measured: median solve **0.3 to 0.5 ms** offline (`results/nmpc_offline/`) on the host, and about **3 ms** per full step in the Gazebo/ROS 2 container, well inside the 20 ms control period.

---

### Numerical checks

The following were verified with a scratch script (not committed) against the code:

* $\tfrac12\Omega(\omega)q$ and $\tfrac TmR(q)e_z$ reproduce `NMPC.f` for 200 random inputs: max abs error $1.8\cdot10^{-15}$.
* Closed-form conversion vs $M\,R(q)\,F$ for 200 random $q$: max abs error $6.7\cdot10^{-16}$.
* $1-2(q_x^2+q_y^2)=R(q)_{33}$: error $1.3\cdot10^{-15}$.
* $T_{\min}=0.7694$ N, $T_{\max}=29.065$ N, $mg=20.251$ N, $u_n^{\rm hover}=0.7289$ ($=$ `thrust_to_norm(mg)`, same as the closed form), $u_n(T_{\max})=0.908$.

---

### Symbol table

| Symbol | Meaning | Code / value |
|---|---|---|
| $p,v$ | position, velocity (ENU) | `x[0:3]`, `x[3:6]` |
| $q=[q_w,q_x,q_y,q_z]$ | unit quaternion, FLU to ENU | `x[6:10]` |
| $\omega$ | body rates (FLU) | `x[10:13]` |
| $T$ | collective thrust [N] | `u[0]` |
| $\omega_{\rm cmd}$ | body-rate command (FLU) [rad/s] | `u[1:4]` |
| $d_{\rm ext}$ | external force [N] (zero deployed) | solver parameter `p` |
| $R(q)$ | body-to-world rotation | section 1.1 |
| $\Omega(\omega)$ | quaternion rate matrix | section 2 |
| $M,\ F$ | NED to ENU, FRD to FLU | `_NED2ENU`, `_FRD2FLU` |
| $m,\ g$ | mass, gravity | 2.064 kg, 9.81 m/s$^2$ (`X500`) |
| $c_t$ | rotor thrust coefficient | $8.54858\cdot10^{-6}$ |
| $\omega_{\min},\omega_{\max}$ | rotor speed limits | 150, 1000 rad/s |
| $\tau$ | rate-loop lag | 0.07 s |
| $N,\ \Delta t$ | horizon length, node spacing | 20, 0.05 s |
| $T_s$ | control period | 0.02 s |
| $d$ | loop delay [control steps] | 2 (`delay_steps`) |
| $a$ | warm-start shift fraction | $\mathrm{clip}(T_s/\Delta t,0,1)=0.4$ |
| $W,\ W_e$ | stage / terminal NLS weights | section 4.1 |
| $w_{\rm term}$ | terminal multiplier | 10 |
| $q_{\rm ref}(\psi)$ | pure-yaw reference quaternion | `quat_from_euler(0,0,psi)` |
| $\theta_{\max}$ | tilt limit | 0.6 rad |
| $s_l,s_u$ | tilt slack variables | penalty $10^3$ (linear and quadratic) |
| $T_{\min},T_{\max}$ | thrust bounds | 0.769 N, 29.07 N |
| $\omega_{\rm cmd}^{\max}$ | rate-command bounds | (4, 4, 2) rad/s |
| $e_{\max}$ | reference cap | 1.0 m (`pos_err_max`) |
| $u_n$ | PX4 normalised thrust | hover $\approx0.729$ |
