# **3D Quadcopter Nonlinear MPC Design Doc**

## **ROS 2 \+ PX4 SITL \+ Gazebo Harmonic Optimization Stack**

# **1\. Executive Summary & System Architecture**

## **Objective**

This document outlines the architectural design, mathematical formulation, and phased implementation plan for a high-frequency (50–100 Hz) 6-DoF Nonlinear Model Predictive Controller (NMPC) tailored for an X500 quadrotor platform. The target runtime execution environment is 100% local on Apple Silicon (Mac mini M4 Pro, ARM64 architecture) using containerized ROS 2 Jazzy, PX4 SITL (Software-in-the-Loop), and Gazebo Harmonic simulation. The control framework utilizes C-code generation powered by acados and the HPIPM interior-point QP solver to achieve solver latencies below 3 ms per receding-horizon iteration without relying on cloud infrastructure.

## **Hybrid Control Architecture**

The system adopts a cascaded control paradigm. The outer-loop ROS 2 NMPC node solves an Optimal Control Problem (OCP) over a receding horizon (\$N \= 20\$, \$\\Delta t \= 0.05\\text{ s}\$, total horizon length \$T \= 1.0\\text{ s}\$). The OCP yields optimal collective thrust and normalized body angular rates (or direct rotor thrusts in full-authority mode).

Communication between ROS 2 and PX4 is mediated by the **Micro XRCE-DDS Agent/Client** bridge over UDP port 8888\. The NMPC node computes control actions based on real-time state estimates sourced from PX4's Extended Kalman Filter (EKF2) via `/fmu/out/vehicle_odometry`. Commands are dispatched to `/fmu/in/vehicle_rates_setpoint` or `/fmu/in/actuator_motors`. High-rate visual diagnostics and 3D trajectory tracking performance are monitored through a native **Foxglove Studio** instance connected via a WebSocket bridge on port 8765\.

```
+---------------------------------------------------------------------------------------------------------+

| HOST ENVIRONMENT: macOS (Apple Silicon M4 Pro)                                                          |
|                                                                                                         |
|  +---------------------------------------------------------------------------------------------------+  |
|  | Native Visualization: Foxglove Studio (macOS native app)                                        |  |
|  +--------------------------------------------------^------------------------------------------------+  |
|                                                     | WebSocket (port 8765)                             |
| ====================================================|================================================== |
|  ARM64 DOCKER CONTAINER (px4io/px4-sitl-gazebo-ros2)|                                                   |
|                                                     |                                                   |
|  +--------------------------------------------------+------------------------------------------------+  |
|  | ROS 2 Jazzy Environment                                                                           |  |
|  |                                                                                                   |  |
|  |  +---------------------------+       Trajectory Targets     +----------------------------------+  |
|  |  | Trajectory Generator      |----------------------------->| 3D Nonlinear MPC Node            |  |
|  |  | (Minimum-Snap/Lissajous)  |                              | (acados C-solver + HPIPM QP)     |  |
|  |  +---------------------------+                              +--------+------------------^------+  |
|  |                                                                      |                  |         |  |
|  |  +---------------------------+       d_ext estimate                  | u_opt            | x_est   |  |
|  |  | Disturbance Observer      |---------------------------------------+                  |         |  |
|  |  | (Momentum/EKF Estimator)  |                                                          |         |  |
|  |  +---------------------------+                                                          |         |  |
|  |                                                                                         |         |  |
|  |  +----------------------------------------------------------------------------------+   |         |  |
|  |  | Foxglove Bridge Node (ros-jazzy-foxglove-bridge)                                 |<--+---------+  |
|  |  +----------------------------------------------------------------------------------+   |         |  |
|  +-----------------------------------------------------------------------------------------|---------+  |
|                                                                                            |         |  |
|  +-----------------------------------------------------------------------------------------v---------+  |
|  | PX4 SITL & Gazebo Harmonic Stack                                                                  |  |
|  |                                                                                                   |  |
|  |  +---------------------------+     Micro XRCE-DDS Bridge      +--------------------------------+  |
|  |  | PX4 Autopilot SITL        |<==============================>| Micro XRCE-DDS Agent           |  |
|  |  | (X500 Airframe + EKF2)    |       (UDP Port 8888)          | (v2.4.3)                       |  |
|  |  +-------------+-------------+                                +--------------------------------+  |
|  |                |                                                                                  |  |
|  |                | Lockstep Physics Integration                                                     |  |
|  |                v                                                                                  |  |
|  |  +---------------------------+                                                                    |  |
|  |  | Gazebo Harmonic           |                                                                    |  |
|  |  | (Multirotor Physics Model)|                                                                    |  |
|  |  +---------------------------+                                                                    |  |
|  +---------------------------------------------------------------------------------------------------+  |
+---------------------------------------------------------------------------------------------------------+
```

# **2\. Local Apple Silicon Infrastructure & Setup**

To execute the computational stack natively on ARM64 without binary emulation, the following hardware and software parameters are defined:

| System Subsystem | Technical Component | Specification & Configuration |
| :---- | :---- | :---- |
| **Host Hardware** | Apple Mac mini M4 Pro | 12-Core CPU (8 Performance, 4 Efficiency), 24 GB Unified Memory, macOS 15+ |
| **Container Engine** | OrbStack / Docker Engine | Native `linux/arm64` container execution; Rosetta 2 translation explicitly disabled |
| **Base Base Image** | `px4io/px4-sitl-gazebo-ros2` | Ubuntu 24.04 (Noble Numbat) base containing ROS 2 Jazzy Jalisco, PX4 SITL v1.15+, Gazebo Harmonic |
| **DDS Middleware** | Micro XRCE-DDS Agent | Native C++ Agent v2.4.3 operating over UDP port 8888; translation for `px4_msgs` |
| **Optimization Stack** | acados C Framework | Compiled from source targeting `aarch64`; embedded `HPIPM` solver with BLASFEO acceleration; CasADi Python binding v3.6+ |
| **Telemetry & Visuals** | Foxglove Studio | Native macOS client interfacing via `ros-jazzy-foxglove-bridge` (WebSocket port 8765\) |

# **3\. Mathematical Formulation & Coordinate Frame Rigor**

## **Coordinate Frame Conventions**

A primary cause of failure in offboard multirotor control is frame mismatch between robotics standards (ROS 2/Gazebo) and aerospace conventions (PX4). The transformations implemented across the bridge are defined below.

```
       ROS 2 / Gazebo World Frame (ENU)              PX4 World Frame (NED)
                   +Z (Up)                                   +X (North)
                      ^                                         ^
                      |                                         |
                      |                                         |
                      +-----> +Y (North)                        +-----> +Y (East)
                     /                                         /
                    /                                         /
               +X (East)                                 +Z (Down)

       ROS 2 Body Frame (FLU)                        PX4 Body Frame (FRD)
                  +Z_b (Up)                                 +X_b (Forward)
                      ^                                         ^
                      |                                         |
                      |                                         |
                      +-----> +Y_b (Left)                       +-----> +Y_b (Right)
                     /                                         /
                    /                                         /
              +X_b (Forward)                            +Z_b (Down)
```

The deterministic state conversions between ENU and NED frames are defined as:

\$\$\\begin{aligned}  
p\_{\\text{NED}} &= \\begin{bmatrix} y\_{\\text{ENU}} \\ x\_{\\text{ENU}} \\ \-z\_{\\text{ENU}} \\end{bmatrix}, \\quad v\_{\\text{NED}} \= \\begin{bmatrix} v\_{y,\\text{ENU}} \\ v\_{x,\\text{ENU}} \\ \-v\_{z,\\text{ENU}} \\end{bmatrix} \\  
q\_{\\text{NED}} &= \\begin{bmatrix} q\_w \\ q\_x \\ q\_y \\ q\_z \\end{bmatrix}*{\\text{NED}} \= \\begin{bmatrix} \\frac{1}{\\sqrt{2}} (q\_w \+ q\_x) \\ \\frac{1}{\\sqrt{2}} (q\_y \+ q\_z) \\ \\frac{1}{\\sqrt{2}} (q\_w \- q\_x) \\ \\frac{1}{\\sqrt{2}} (q\_y \- q\_z) \\end{bmatrix}*{\\text{ENU}} \\  
\\begin{bmatrix} p \\ q \\ r \\end{bmatrix}*{\\text{FRD}} &= \\begin{bmatrix} \\omega*{x,\\text{FLU}} \\ \-\\omega\_{y,\\text{FLU}} \\ \-\\omega\_{z,\\text{FLU}} \\end{bmatrix}  
\\end{aligned}\$\$

Thrust is mapped such that collective normalized thrust \$T\_{\\text{norm}} \\in \[0, 1\]\$ maps directly to PX4's internal thrust vector along the body Z-axis:

\$\$\\mathbf{T}*{\\text{body, FRD}} \= \\begin{bmatrix} 0 \\ 0 \\ \-T*{\\text{norm}} \\end{bmatrix}\$\$

## **13-State Nonlinear Quadrotor Dynamics**

The plant model is represented by a 13-dimensional state vector \$\\mathbf{x} \\in \\mathbb{R}^{13}\$ and control input \$\\mathbf{u} \\in \\mathbb{R}^4\$:

\$\$\\mathbf{x} \= \\begin{bmatrix} p\_x & p\_y & p\_z & v\_x & v\_y & v\_z & q\_w & q\_x & q\_y & q\_z & \\omega\_x & \\omega\_y & \\omega\_z \\end{bmatrix}^T\$\$

### **Control Modes**

* **Mode A (Cascaded Body-Rate Control):**  
  \$\$\\mathbf{u} \= \\begin{bmatrix} T\_{\\text{coll}} & \\omega\_{x,\\text{cmd}} & \\omega\_{y,\\text{cmd}} & \\omega\_{z,\\text{cmd}} \\end{bmatrix}^T\$\$  
  Targeted via `/fmu/in/vehicle_rates_setpoint`.  
* **Mode B (Direct Motor Allocation):**  
  \$\$\\mathbf{u} \= \\begin{bmatrix} f\_1 & f\_2 & f\_3 & f\_4 \\end{bmatrix}^T\$\$  
  Targeted via `/fmu/in/actuator_motors`.

## **Continuous-Time Equations of Motion**

The continuous nonlinear dynamic system \$\\dot{\\mathbf{x}} \= f(\\mathbf{x}, \\mathbf{u}, \\mathbf{d}\_{\\text{ext}})\$ is given by:

\$\$\\begin{aligned}  
\\dot{\\mathbf{p}} &= \\mathbf{v} \\  
\\dot{\\mathbf{v}} &= \\frac{1}{m} \\mathbf{R}(\\mathbf{q}) \\begin{bmatrix} 0 \\ 0 \\ T\_{\\text{coll}} \\end{bmatrix} \+ \\begin{bmatrix} 0 \\ 0 \\ \-g \\end{bmatrix} \- \\frac{1}{m} \\mathbf{D}*{v} \\mathbf{v} \+ \\frac{1}{m} \\mathbf{d}*{\\text{ext}} \\  
\\dot{\\mathbf{q}} &= \\frac{1}{2} \\mathbf{\\Omega}(\\boldsymbol{\\omega}) \\mathbf{q} \= \\frac{1}{2} \\begin{bmatrix} 0 & \-\\omega\_x & \-\\omega\_y & \-\\omega\_z \\ \\omega\_x & 0 & \\omega\_z & \-\\omega\_y \\ \\omega\_y & \-\\omega\_z & 0 & \\omega\_x \\ \\omega\_z & \\omega\_y & \-\\omega\_x & 0 \\end{bmatrix} \\begin{bmatrix} q\_w \\ q\_x \\ q\_y \\ q\_z \\end{bmatrix} \\  
\\dot{\\boldsymbol{\\omega}} &= \\boldsymbol{\\tau}*{\\text{lag}}^{-1} \\left( \\boldsymbol{\\omega}*{\\text{cmd}} \- \\boldsymbol{\\omega} \\right)  
\\end{aligned}\$\$

where:

* \$\\mathbf{R}(\\mathbf{q}) \\in S O(3)\$ is the unit quaternion rotation matrix mapping body-frame vectors to world-frame vectors.  
* \$\\mathbf{D}\_v \= \\text{diag}(d\_x, d\_y, d\_z)\$ represents linear aerodynamic drag coefficients.  
* \$\\mathbf{d}\_{\\text{ext}} \\in \\mathbb{R}^3\$ represents external force disturbances (e.g., wind, unmodeled payload mass).  
* \$\\boldsymbol{\\tau}*{\\text{lag}} \= \\text{diag}(\\tau*{p}, \\tau\_{q}, \\tau\_{r})\$ models the closed-loop rotational bandwidth of PX4's rate inner loop as a first-order lag.

## **Optimal Control Problem (OCP) & Constraints**

The receding-horizon NMPC minimizes the following cost function subject to state and input path constraints over time steps \$k \= 0, \\dots, N\$:

\$\$\\min\_{\\mathbf{x}*{0:N}, \\mathbf{u}*{0:N-1}} \\sum\_{k=0}^{N-1} \\left( \|\\mathbf{x}*k \- \\mathbf{x}*{k,\\text{ref}}\|*{\\mathbf{Q}}^2 \+ \|\\mathbf{u}k \- \\mathbf{u}{k,\\text{ref}}\|*{\\mathbf{R}}^2 \+ \|\\Delta \\mathbf{u}*k\|*{\\mathbf{R}*{\\Delta}}^2 \\right) \+ \|\\mathbf{x}N \- \\mathbf{x}{N,\\text{ref}}\|*{\\mathbf{P}}^2\$\$

\$\$\\text{subject to:}\$\$

\$\$\\begin{aligned}  
\\mathbf{x}*0 &= \\mathbf{x}*{\\text{current}} \\quad &&\\text{(Initial condition matching)} \\  
\\mathbf{x}*{k+1} &= f*{\\text{disc}}(\\mathbf{x}*k, \\mathbf{u}k, \\mathbf{d}{\\text{ext}, k}) \\quad &&\\text{(RK4 dynamic consistency)} \\*  
*T*{\\text{min}} &\\le T\_{\\text{coll}, k} \\le T\_{\\text{max}} \\quad &&\\text{(Collective thrust constraints)} \\  
\\boldsymbol{\\omega}*{\\text{min}} &\\le \\boldsymbol{\\omega}*{\\text{cmd}, k} \\le \\boldsymbol{\\omega}\_{\\text{max}} \\quad &&\\text{(Body rate saturation)} \\  
1 \- 2(q\_{x,k}^2 \+ q\_{y,k}^2) &\\ge \\cos(\\theta\_{\\text{max}}) \\quad &&\\text{(Tilt angle safety boundary)} \\  
\|\\mathbf{p}*k \- \\mathbf{p}*{\\text{obs}, j}\|*2^2 &\\ge (r*{\\text{drone}} \+ r\_{\\text{obs}, j} \+ d\_{\\text{margin}})^2 \\quad &&\\text{(Spherical obstacle keep-out constraints)}  
\\end{aligned}\$\$

# **4\. PX4 Offboard Protocol, Safety & Disturbance Estimation**

## **Offboard Arming & Heartbeat State Machine**

PX4 requires a continuous handshake before accepting external offboard commands. If commands drop below a 2 Hz frequency threshold, the vehicle triggers an internal Offboard Loss Failsafe (defaulting to Position Hold or Land).

```
   +------------------------------------------------------------------------+
   | INITIALIZATION                                                         |
   | Establish Micro XRCE-DDS connection on UDP 8888                        |
   | Subscribe to /fmu/out/vehicle_odometry & /fmu/out/vehicle_status       |
   +-----------------------------------+------------------------------------+
                                       |
                                       v
   +------------------------------------------------------------------------+
   | HEARTBEAT WARMUP (>= 10 Cycles)                                        |
   | Stream /fmu/in/offboard_control_mode (body_rates = true) at 50 Hz      |
   | Stream /fmu/in/vehicle_rates_setpoint (zero baseline) at 50 Hz         |
   +-----------------------------------+------------------------------------+
                                       |
                                       v  [Warmup verified]
   +------------------------------------------------------------------------+
   | MODE SWITCH & ARMING COMMAND                                           |
   | Publish VehicleCommand: VEHICLE_CMD_DO_SET_MODE (param1=1, param2=6)   |
   | Publish VehicleCommand: VEHICLE_CMD_COMPONENT_ARM_DISARM (param1=1)    |
   +-----------------------------------+------------------------------------+
                                       |
                                       v  [Vehicle Status == ARMED & OFFBOARD]
   +------------------------------------------------------------------------+
   | ACTIVE NMPC CONTROL LOOP (50-100 Hz)                                   |
   | Evaluate acados dynamic OCP step                                       |
   | Publish updated rate/thrust setpoints to /fmu/in/vehicle_rates_setpoint|
   +-----------------------------------+------------------------------------+
                                       |
                                       +---> [Heartbeat loss > 200 ms] ----+
                                                                            |
                                                                            v
                                                          +-------------------+
                                                          | FAILSAFE          |
                                                          | PX4 Auto-Land     |
                                                          +-------------------+
```

### **Essential SITL Parameter Tuning**

To eliminate latency artifacts in simulation, configure the parameter below inside the PX4 startup script or via ROS 2 parameters:

* `EKF2_GPS_DELAY = 0`: Removes the default artificial 110 ms GPS observation delay in SITL, matching internal state estimates with ground truth and reducing baseline trajectory tracking error.

## **Momentum-Based / EKF External Disturbance Observer**

To counteract unmodeled aerodynamic forces and payload mass changes, a continuous-discrete momentum observer runs parallel to the controller:

\$\$\\dot{\\hat{\\mathbf{p}}}*d \= m \\mathbf{a}*{\\text{measured}} \- \\mathbf{R}(\\mathbf{q}) \\mathbf{T}\_{\\text{model}} \- m \\mathbf{g} \+ \\mathbf{D}\_v \\mathbf{v}\$\$

The estimated disturbance force \$\\hat{\\mathbf{d}}\_{\\text{ext}}\$ is integrated into the system state model:

\$\$\\hat{\\mathbf{d}}*{\\text{ext}, k+1} \= \\hat{\\mathbf{d}}*{\\text{ext}, k} \+ \\mathbf{K}*{\\text{obs}} \\left( m \\mathbf{v}k \- \\int (\\mathbf{R}(\\mathbf{q}) \\mathbf{T}{\\text{model}} \+ m \\mathbf{g} \+ \\hat{\\mathbf{d}}*{\\text{ext}, k}) dt \\right)\$\$

This estimated vector is passed directly into acados as a runtime real-time parameter vector \$\\mathbf{p} \= \\hat{\\mathbf{d}}\_{\\text{ext}}\$, compensating for steady-state offset during sustained wind conditions.

# **5\. Agile Trajectory Generation & Research Extensions**

## **Trajectory Library**

The reference module provides three continuous trajectory generation modes:

1. **Minimum-Snap Polynomial Splines:** Formulated via a 7th-order polynomial formulation to enforce continuous derivative constraints (position, velocity, acceleration, jerk, snap).  
2. **3D Lissajous Curve:** Parameterized trajectory for evaluating cross-axis dynamic coupling:  
   \$\$x\_r(t) \= A \\sin(a t \+ \\delta), \\quad y\_r(t) \= B \\sin(b t), \\quad z\_r(t) \= z\_0 \+ C \\cos(c t)\$\$  
3. **Inclined Helix:** High-speed climb-and-turn profile ensonifying all state dimensions simultaneously.

## **Portfolio-Differentiating Research Extensions**

```
                 +-------------------------------------------------------+
                 |             ADVANCED RESEARCH EXTENSIONS              |
                 +-------------------------------------------------------+
                                             |
        +------------------------------------+------------------------------------+
        |                                    |                                    |
        v                                    v                                    v
+-------------------------------+  +-------------------------------+  +-------------------------------+
| Extension 1:                  |  | Extension 2:                  |  | Extension 3:                  |
| Dynamic Obstacle Avoidance    |  | Online Parameter Adaptation   |  | Comparative Ablation Study    |
| - Hard nonlinear constraints  |  | - Feedforward disturbance     |  | - Mode A (Cascaded Rates) vs  |
| - Moving obstacle predictions |  |   injection to NMPC           |  |   Mode B (Direct Motors)      |
| - Slack variable fallbacks    |  | - Real-time mass parameter updates| - Tracking vs control effort |
+-------------------------------+  +-------------------------------+  +-------------------------------+
```

1. **Dynamic Moving-Obstacle Avoidance:** Integration of real-time point-obstacle constraints within acados using non-linear path inequalities. Incorporates soft-slack penalty variables to preserve solver convergence guarantees even under tight feasibility constraints.  
2. **Online Wind & Payload Mass Adaptation:** Real-time adaptation layer that updates the quadrotor's internal mass coefficient \$m\_{\\text{eff}} \= m\_{\\text{nominal}} \+ \\Delta m\$ and applies estimated forces directly to the predictive model, eliminating altitude drop under sudden weight changes.  
3. **Cascaded Rate Control vs. Direct Motor Allocation Ablation:** Comparative evaluation between Mode A (cascaded control using PX4's internal rate loops) and Mode B (direct motor speed allocation overriding PX4 control loops), evaluating tracking accuracy against control effort.

# **6\. Phased 4-Week Execution Roadmap**

| Milestone Phase | Primary Deliverables & Objectives | Key Validation Milestones |
| :---- | :---- | :---- |
| **Week 1: Infrastructure Setup** | Setup Docker target container, install ROS 2 Jazzy, build PX4 SITL \+ Gazebo Harmonic environment. Establish DDS transport. | PX4 Offboard hover confirmed; Foxglove displaying stable `/fmu/out/vehicle_odometry` stream at 50 Hz. |
| **Week 2: NMPC Engine & Controls** | Compile acados for `aarch64`. Write 13-state nonlinear model in CasADi. Implement coordinate frame transformations (ENU \$\\leftrightarrow\$ NED). | NMPC solver running natively under 3 ms; target tracking verified in isolated hover/step tests. |
| **Week 3: Trajectory & Constraints** | Implement Minimum-Snap profile generator. Embed obstacle distance equations into acados OCP. Integrate disturbance estimator. | Zero-collision navigation past moving obstacles; zero steady-state droop under 2.0 N simulated wind force. |
| **Week 4: Benchmarking & Docs** | Conduct Mode A vs Mode B ablation study. Profile execution latency. Capture video demos and document API specs. | Publication of technical repository with quantitative performance plots and build scripts. |

# **7\. Evaluation Metrics & Day 1 Quick-Start Commands**

## **Quantitative Evaluation Metrics**

* **3D Position RMSE:** Tracking precision defined by:  
  \$\$\\text{RMSE}*p \= \\sqrt{\\frac{1}{N*{\\text{eval}}} \\sum\_{k=1}^{N\_{\\text{eval}}} \|\\mathbf{p}*k \- \\mathbf{p}*{k,\\text{ref}}\|\_2^2}\$\$  
* **Solver Latency Target:** acados execution time per iteration \$t\_{\\text{solve}} \< 3.0\\text{ ms}\$ on M4 Pro.  
* **Disturbance Recovery Time:** Time elapsed from force injection until recovery to within 0.05 m of reference path.

## **Day 1 Quick-Start Commands**

### **Step 1: Launch Micro XRCE-DDS Agent**

Inside the running ARM64 Docker container terminal:h

# **Source the ROS 2 workspace**

source /opt/ros/jazzy/setup.bash

# **Run Micro XRCE-DDS Agent bridging PX4 to ROS 2 over UDP**

MicroXRCEAgent udp4 \--port 8888

````

#### Step 2: Launch PX4 SITL with Gazebo Harmonic (Headless)
In a secondary container terminal:

```bash
cd /root/PX4-Autopilot
HEADLESS=1 ./build/px4_sitl_default/bin/px4 -i 0
````

### **Step 3: Verify Telemetry Stream and PX4 Bridge**

In a tertiary terminal, confirm active topics and check motor status data:

```
# List active PX4 DDS topics
ros2 topic list | grep fmu

# Inspect output vehicle odometry (Verify frame: NED, Rate >= 50Hz)
ros2 topic echo /fmu/out/vehicle_odometry --hz

# Echo rate setpoint structure to verify payload schema
ros2 topic echo /fmu/in/vehicle_rates_setpoint
```

