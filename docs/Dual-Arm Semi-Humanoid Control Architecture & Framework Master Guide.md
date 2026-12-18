# **Dual-Arm Semi-Humanoid Control Architecture & Framework Master Guide**

**Target Platform:** Dual-Arm Semi-Humanoid Robot (2 x 6-DoF DaMiao QDD Arms \+ Dual Feetech Grippers)  
Operating System & Middleware: Ubuntu 22.04 LTS \+ ROS 2 Humble Hawksbill (LTS supported through May 2027\)  
**Purpose:** Establish a framework-agnostic foundation for robotic arm control, map MoveIt 2 coursework directly to the general manipulation pipeline, compare every viable framework across all pipeline layers (impedance, bimanual, teleoperation, and VLA), and consolidate verified hardware/software decisions into an end-to-end engineering roadmap.

# **1\. System Hardware & Networking Baseline (Rev 5 Architecture)**

Before selecting software frameworks, every control choice must respect the physical compute, bus bandwidth, and latency boundaries of the verified Rev 5 robot architecture.

## **1.1 Compute & Network Topology**

The robot uses a wired Gigabit Ethernet star topology centered on an ASUS RT-BE58U Router (192.168.50.1) with a native USB 3.2 4G WAN uplink and built-in WireGuard VPN server (or Tailscale fallback if behind CGNAT).

| Node | IP Address | Hardware / Compute | Primary Responsibilities | Key Constraints |
| :---- | :---- | :---- | :---- | :---- |
| **Jetson Orin Nano 8 GB** | 192.168.50.10 | ARM \+ 8 GB shared GPU/RAM | Local Vision (Intel RealSense D435i over USB 3.0), object pose estimation, compressed video streaming | **Edge Isolation Rule:** Raw RGB-D (300-600+ Mbps) stays local; only goal poses \+ 1-2 Mbps compressed video leave over LAN. Do NOT run MoveIt 2 here. |
| **Torso Mini PC** | 192.168.50.11 | HP ProDesk 600 G4 Mini (Intel CPU, integrated GPU) | ROS 2 Humble arm stack: MoveIt 2, MoveIt Servo, `ros2_control` (200 Hz), bimanual QP, 4x USB ESP32 bridges | **No NVIDIA GPU** (rules out local CUDA frameworks like cuRobo/Isaac on Torso PC). Soft real-time Linux kernel. |
| **VLA Laptop (GPU)** | 192.168.50.13 | Laptop with discrete GPU (Wired 2.5GbE) | Vision-Language-Action (VLA) inference on robot LAN (\< 1 ms RTT) | Receives compressed camera frames from Jetson; sends goal poses/action chunks to Torso PC. Never crosses 4G. Can optionally host GPU simulation or GPU planning. |
| **Base Mini PC** | 192.168.50.12 | HP ProDesk 600 G4 Mini | SLAM, Nav2, RPLiDAR A1M8, Base ESP32 (100 Hz wheel PID), 300 ms WAN watchdog | Independent mobile base compute; shares LAN with Torso PC. |
| **Remote Operator** | WireGuard VPN | Remote PC / App over 4G WAN (\~65 ms RTT, \~1% loss) | 1-time ACKed autonomous tasks or continuous heartbeat teleop (\>= 16.7 Hz) | High latency/jitter: strictly for high-level goals or low-rate heartbeat teleop with dead-man watchdog. Never close servo or force loops over 4G. |

## **1.2 Arm Actuation, Sensing & Embedded Bus Chain**

Each arm is an identical 6-DoF anthropomorphic manipulator with a dedicated ESP32 controller:

| Subsystem | Hardware Specification | Rates & Bus Budget | Architectural Implications |
| :---- | :---- | :---- | :---- |
| **Kinematics (per arm)** | 6-DoF: Shoulder Pitch, Roll, Yaw; Elbow Pitch; Wrist Pitch, Roll \+ 2x Feetech STS gripper servos | 6 arm DoF \+ 1 effective gripper DoF per side (12 arm DoF total) | **Non-redundant arm (6-DoF):** No runtime elbow nullspace for arbitrary posture optimization; elbow configuration is chosen at IK seeding time. 2-DoF wrist has orientation singularities near wrist-pitch/shoulder-yaw alignment. |
| **Motors** | 6x DaMiao QDD (Quasi-Direct-Drive) motors per arm (CAN IDs 0x01-0x06, MST IDs 0x11-0x16) | Drive internal loop \~20 kHz; MIT mode: (q\_d, dq\_d, kp, kd, tau\_ff) | Low gear ratio and backdrivable \-\> ideal for **impedance control**. Reflected rotor inertia (armature) and friction must be modeled. |
| **Arm ESP32 (x2)** | ESP32 DevKitC 38-pin (classic ESP32-WROOM-32) for Arm-L and Arm-R | USB-Serial (CP2102) @ 921,600 bps (200 Hz PC \<-\> ESP32); TWAI CAN @ 1 Mbps (400 Hz, 69.6% bus load) | Safety-critical 400 Hz inner loop, command ramping, and local safety reflex live below the PC and below the network. Gripper torque stays ON after an arm fault so held objects are not dropped. |
| **Sensing** | Motor encoders \+ current-estimated torque (via CAN); MPU-6050 IMU per arm (I2C @ 100 Hz); Feetech gripper pos/load (UART2 @ 50/25 Hz) | No dedicated joint torque sensors; no wrist 6-axis F/T sensor | Torque control is model/current-based rather than direct F/T closed-loop; favors **impedance control** over sensor-dependent admittance control. |
| **Auxiliary ESP32s** | PDB ESP32 (50 Hz power monitor via ADC) & Head ESP32-S3 (native USB-CDC 1 MB/s, pan/tilt servos, LCD, audio) | Connected to Torso Mini PC via USB | 4 total USB bridges on Torso PC; isolate arm USB links onto dedicated rear root USB ports. |

# **2\. The General Arm Control Pipeline (Framework-Agnostic Foundation)**

A common mistake in robotics projects is treating a single tool (like MoveIt) as "the arm controller." In reality, every robotic manipulation system—whether industrial, humanoid, or AI-driven—consists of six stacked layers governed by a strict Bandwidth Separation Law: each outer layer should operate at least 5x slower than the layer beneath it to avoid limit cycles and fighting controllers.

## **2.1 The Six Architectural Layers & Bandwidth Cascade**

* **Layer 5 — Task, Skill & Policy (0.2-10 Hz):** Decides *what* the robot should do next (human command, Behavior Tree, teleoperator, or VLA model).  
* **Layer 4 — Motion Generation, IK & Smoothing (0.5-100 Hz):** Turns goals into collision-free joint paths, real-time differential IK commands, and jerk-limited trajectories.  
* **Layer 3 — Whole-Body, Bimanual & Compliant Control (100-200 Hz on PC):** Coordinates both arms, resolves task-space/bimanual constraints, shapes stiffness profiles, and computes dynamic feedforward terms.  
* **Layer 2 — Hardware Abstraction & Real-Time Bus (200 Hz PC \<-\> 400 Hz ESP32):** Standardized software-to-hardware interface (`ros2_control`), binary USB framing, CAN transport, gravity compensation, and safety reflexes.  
* **Layer 1 — Actuator / Drive Servo (\~20 kHz on DaMiao Drives):** Closes the high-frequency motor current and MIT-mode joint impedance loop directly on the motor controller.  
* **Layer 0 — Offline Modeling, Control Design & Simulation:** URDF/MJCF modeling, system identification, gain synthesis, contact simulation, and embedded C code generation.

**Critical Consequence of the Bandwidth Law:** A VLA running at 2-10 Hz (or a remote operator over 4G at \~65 ms RTT) **cannot** close a hard contact force loop. High-level policies issue target poses/trajectories (and optionally stiffness modes); the fast 400 Hz ESP32 \+ 20 kHz DaMiao impedance layer absorbs contact errors safely.

## **2.2 End-to-End 11-Stage Runtime Pipeline**

| Stage | Name | Core Function | Input \-\> Output | Target Rate | Latency Budget | Runs On |
| :---- | :---- | :---- | :---- | :---- | :---- | :---- |
| **0** | **Intent / Policy** | Human, teleop, BT, or VLA chooses task goal or action chunk | Vision/Task \-\> Goal pose(s) or action chunk | 0.2-10 Hz | 100-500 ms | VLA Laptop / Operator |
| **1** | **Scene & State** | Perception (3D objects/obstacles) \+ joint states \+ TF tree | RGB-D, encoders \-\> SE(3) poses, q, dq | 30-60 Hz (cam) / 200 Hz (joints) | 30 ms | Jetson \+ Torso PC |
| **2** | **Goal Formulation** | Translate intent into Cartesian poses, grasp command, & stiffness profile | Goal \-\> Task specification \+ mode | 2-20 Hz | 50 ms | Torso PC |
| **3** | **Motion Generation** | Global collision-free planning, real-time IK, or reactive servoing | Task spec \-\> Joint path or joint velocities | 0.5-2 Hz (plan) / 50-100 Hz (servo) | 10-500 ms | Torso PC (MoveIt / Servo / QP) |
| **4** | **Time Parameterization** | Apply velocity, acceleration, & jerk limits; synchronize dual arms | Path / targets \-\> Smooth trajectory | 10-100 Hz | \< 10 ms | Torso PC (Ruckig / TOTG) |
| **5** | **Reference Streaming & Bimanual Control** | Sample trajectory at control tick, enforce bimanual QP & collision bounds | Trajectory / velocities \-\> q\_d, dq\_d, mode | **200 Hz** | **5 ms** | Torso PC (`ros2_control`) |
| **6** | **Impedance & Gravity Law** | Compute local gravity compensation tau\_g(q), ramp targets, pack MIT gains | q\_d, dq\_d, q \-\> (q\_d, dq\_d, kp, kd, tau\_ff) | **400 Hz** | 2.5 ms | Arm-L & Arm-R ESP32 |
| **7** | **Deterministic Transport** | Binary framing (0xAA 0x55 \+ CRC-16) over USB \-\> 1 Mbps CAN MIT frames | Struct \-\> Wire frames \-\> Motors | 200 Hz USB / 400 Hz CAN | \~2-3 ms | PC \<-\> ESP32 \<-\> CAN |
| **8** | **Drive Servo** | Internal MIT impedance \+ FOC current loop | MIT frame \-\> Motor current \-\> Joint torque | \~20 kHz | \< 0.1 ms | DaMiao QDD Drives |
| **9** | **Feedback Loop** | Read motor encoders, estimated torque, gripper load, arm IMU | Sensors \-\> q, dq, tau\_est, IMU | 400 Hz CAN / 200 Hz USB / 100 Hz IMU | \~2 ms | Drives \-\> ESP32 \-\> PC |
| **10** | **Supervision** | Soft limits, watchdogs, NaN checks, singularity checks, fault latching | System state \-\> Enable / Hold / Fault | 400 Hz (ESP32) \+ 200 Hz (PC) | \<= 10 ms | ESP32 \+ Torso PC |
| **11** | **Hardware Safety** | Physical NC Emergency Stop cutting motor power rail | Button press \-\> Contactor open | Hardwired | \< 5 ms | Power Hardware |

**Architectural Isolation Rule:** Changes in Intelligence (Stages 0-4) must NEVER be able to bypass or corrupt the Servo Path (Stages 5-7) or the Safety Path (Stages 8-11).

# **3\. Parallel Study Guide: Mapping Your MoveIt 2 Course to the General Pipeline**

As you take the MoveIt 2 course, use the table below to connect every MoveIt concept to the underlying general arm control problem—and immediately spot where MoveIt stops and other layers take over.

| MoveIt Course Topic | General Pipeline Problem | What MoveIt 2 Handles Well | What MoveIt Does NOT Handle (Your System's Gap) |
| :---- | :---- | :---- | :---- |
| **URDF / Xacro / SRDF** | Robot Kinematics & Collision Model (Layer 0/1) | Standard robot description, planning groups (`left_arm`, `right_arm`), Allowed Collision Matrix (ACM) | Does not capture motor armature, friction, or compliant contact physics (add these in MuJoCo / Simscape). |
| **Planning Scene & OctoMap** | World & Obstacle Representation (Stage 1\) | Tracking static/dynamic collision objects and depth-camera obstacles around the arms | Heavy 3D voxel updates at high rates on CPU; keep raw depth processing on Jetson and send clean primitives/poses. |
| **Kinematics Plugins (KDL, IKFast, TRAC-IK)** | Single-Arm Inverse Kinematics (Stage 3\) | Plug-and-play single-chain 6-DoF IK from end-effector pose to joint angles | Native MoveIt IK struggles with tightly coupled dual-arm relative-pose constraints (use Pink / Mink / Pinocchio QP). |
| **Planners (OMPL, Pilz, CHOMP, STOMP)** | Global Collision-Free Path Planning (Stage 3\) | Finding collision-free paths around clutter (OMPL), deterministic industrial PTP/LIN moves (Pilz) | Too slow (0.1-1 s) for 20-100 Hz VLA/teleop streaming; no contact-force awareness; weak coupled bimanual planning. |
| **Time Parameterization (TOTG / Ruckig)** | Velocity/Accel/Jerk Smoothing (Stage 4\) | Converting geometric waypoints into smooth time-stamped `JointTrajectory` messages | Online retargeting from noisy VLA chunks requires running Ruckig directly in your streaming loop or MoveIt Servo smoothing. |
| **MoveIt Servo** | Reactive Velocity/Jog Control & Teleop (Stage 3\) | Real-time Jacobian control with live collision slowdown and singularity protection | Outputs joint positions/velocities only—no torque or impedance output. On Humble, takes `TwistStamped`/`JointJog` (pose tracking requires a PID wrapper). |
| **`ros2_control` Integration (`JointTrajectoryController`)** | Hardware Abstraction & Trajectory Execution (Stage 5/Layer 2\) | Standard ROS 2 controller lifecycle, action interface (`FollowJointTrajectory`), hardware plugin architecture | Built-in Humble controllers do NOT natively command DaMiao MIT tuples `(q_d, dq_d, kp, kd, tau_ff)`. You will build a custom `SystemInterface` \+ MIT controller. |
| **MoveIt Task Constructor (MTC)** | Structured Multi-Step Manipulation (Layer 5\) | Composing pick-and-place stages (approach, grasp, lift, place) cleanly | Classical scripted pipeline; for open-world/dexterous skills, pair or swap with BehaviorTree.CPP \+ VLA policies. |

# **4\. Complete Framework Solutions Matrix (Every Problem in the Pipeline)**

To avoid locking into a single ecosystem, below is every major open-source and engineering framework option for each problem in the arm control pipeline, verified against **Ubuntu 22.04 \+ ROS 2 Humble** and your Torso Mini PC (CPU-only) \+ VLA Laptop (GPU) setup.

## **4.1 Inverse Kinematics (IK) & Differential IK**

| Framework / Library | How It Solves IK | ROS 2 Humble Fit | Dual-Arm / Multi-Goal? | Best Use Case on Your Robot |
| :---- | :---- | :---- | :---- | :---- |
| **Orocos KDL** | Numerical Newton-Raphson pseudo-inverse Jacobian (MoveIt default) | Native binary | Single chain only | Starting point during the MoveIt course; struggles near joint limits/singularities. |
| [**TRAC-IK**](https://github.com/aprotyas/trac_ik) | Runs KDL \+ sequential quadratic programming (NLopt) concurrently | Source build (ROS 2 community port) | Single chain | Much higher success rate and faster convergence than KDL for 6-DoF single-arm MoveIt planning. |
| **IKFast (OpenRAVE)** | Auto-generated closed-form C++ analytical solver | MoveIt plugin (compile once) | Single chain | Microsecond-level deterministic IK for fixed 6-DoF geometry; tricky to generate for some offsets. |
| [**Pinocchio**](https://github.com/stack-of-tasks/pinocchio) **\+ [`kinematics_interface_pinocchio`](https://docs.ros.org/en/humble/p/kinematics_interface_pinocchio/)** | Fast C++/Python rigid-body kinematics, Jacobians, and analytical derivatives | Official Humble apt binaries (`ros-humble-pinocchio`, `ros-humble-kinematics-interface-pinocchio`) | Full tree (both arms \+ torso) | Core math engine for custom 200 Hz controllers, dynamics, and bimanual QPs. |
| **Pink** (Pinocchio-based) & [**Mink**](https://github.com/kevinzakka/mink) (MuJoCo-based) | Real-time QP differential IK with weighted tasks (`FrameTask`, `RelativeFrameTask`, `PostureTask`) and inequality limits | Standalone Python/C++ (easy ROS 2 Humble node wrapper) | **Yes — native dual-arm & relative frame tasks** | **Top pick** for real-time bimanual IK, VR teleop retargeting, and VLA pose-to-joint tracking. |
| [**BioIK**](https://github.com/TAMS-Group/bio_ik) **/ [`pick_ik`](https://index.ros.org/p/pick_ik/)** | Memetic evolutionary \+ gradient-descent multi-goal IK | **Caution:** Original `bio_ik` is ROS 1 (`catkin`); PickNik officially **deprecated `pick_ik`** | Multi-goal | Good to know conceptually, but avoid basing a new 2026 ROS 2 Humble production stack on deprecated `pick_ik`. Prefer TRAC-IK \+ Pink/Mink. |

## **4.2 Motion Planning & Trajectory Optimization**

| Framework | Approach | Compute Required | ROS 2 Humble Fit | Bimanual Support | Verdict for Your System |
| :---- | :---- | :---- | :---- | :---- | :---- |
| [**MoveIt 2**](https://moveit.picknik.ai/humble/) **(OMPL / Pilz / CHOMP / STOMP)** | Sampling-based (RRT-Connect, PRM), deterministic industrial (Pilz), gradient opt | CPU (Torso PC) | Native Humble LTS | Two separate planning groups (uncoupled); 12-DoF combined group is slow | **Primary planner** for obstacle-heavy free-space moves and MoveIt course alignment. |
| [**Tesseract**](https://github.com/tesseract-robotics/tesseract) | Optimization-centric (TrajOpt \+ OMPL \+ Descartes) with unified scene graph | CPU (Torso PC) | ROS 2 compatible (build from source) | **Strong** — true multi-manipulator planning in one scene graph | Best CPU-only upgrade if you need complex collision-free coupled bimanual trajectories. |
| [**Drake**](https://github.com/robotlocomotion/drake) | Optimization-based: Graphs of Convex Sets (GCS), constrained trajectory optimization, exact relative-pose constraints | CPU | Separate stack (`drake_ros` targets newer ROS 2 distros) | **Best-in-class** formal bimanual formulation (ICRA 2024 constrained bimanual planning) | Use **offline** for formal trajectory verification, ground-truth benchmarking, and thesis validation. |
| [**cuRobo / cuRoboV2**](https://github.com/nvlabs/curobo) | CUDA/Warp GPU-parallel batched IK, collision checking, B-spline trajectory optimization, RNEA torque limits | **NVIDIA GPU required** | Python / ROS 2 bridge | **Native multi-arm & full humanoid (up to 48 DoF)** | Cannot run on Torso PC (no GPU), but **can run on VLA Laptop (192.168.50.13)** over 2.5GbE LAN if ultra-fast GPU planning is needed later. |
| **MoveIt Pro (PickNik)** | Commercial MoveIt 2 \+ Behavior Trees \+ UI \+ multi-arm tooling | CPU | ROS 2 native | Supported | Commercial license; stick to open-source MoveIt 2 \+ BehaviorTree.CPP for a graduation project. |

## **4.3 Online Trajectory Smoothing & Time Parameterization**

| Framework | Function | Where It Fits | Notes |
| :---- | :---- | :---- | :---- |
| [**Ruckig**](https://github.com/pantor/ruckig) | Time-optimal, jerk-limited online trajectory generation from arbitrary current `(q, dq, ddq)` to moving target | MoveIt 2 smoothing plugin \+ standalone 200 Hz C++/Python filter between VLA/teleop and `ros2_control` | Community edition is free and open-source; ideal for turning jerky 10-30 Hz VLA/teleop updates into smooth 200 Hz references. |
| **TOTG (Time-Optimal Trajectory Generation)** | Offline path-to-trajectory parameterization with velocity/acceleration bounds | Default inside MoveIt 2 planning pipeline | Great for planned static paths; does not limit jerk or re-plan online from moving states. |
| **Butterworth / Low-Pass Signal Smoothing** | Lightweight joint command filtering | Built into MoveIt Servo (`ButterworthFilterPlugin`) | Never overshoots in joint space, very low CPU cost; does not enforce strict jerk limits. |

## **4.4 Hardware Abstraction & Low-Level Control (`ros2_control`)**

| Component | What It Does | Verified ROS 2 Humble Status & Notes |
| :---- | :---- | :---- |
| [**`ros2_control`**](https://control.ros.org/humble/doc/ros2_control/doc/index.html) (`SystemInterface`)** | Standardized real-time loop (`read()` \-\> controller `update()` \-\> `write()`) decoupling planners/controllers from custom hardware | **Mandatory Layer 2 backbone.** Wrap your tested `arm_usb_protocol` (200 Hz binary USB frames to Arm-L & Arm-R ESP32s) as a C++ `SystemInterface` plugin. *Humble Note:* Per-component `rw_rate` in URDF was introduced in Jazzy, NOT Humble—set `controller_manager` to 200 Hz and decimate 50 Hz gripper reads/writes inside your plugin. |
| [**`ros2_controllers`**](https://control.ros.org/humble/doc/ros2_controllers/doc/controllers_index.html) (Built-in Humble)** | Ready-made controllers: `joint_trajectory_controller`, `effort_controllers/JointGroupEffortController`, `admittance_controller`, `position_controllers`, `velocity_controllers`, `pid_controller`, `gripper_controllers` | **Verified Correction:** Humble `ros2_controllers` does **NOT** include a `joint_group_impedance_controller`. Use `joint_trajectory_controller` for pure position tests, or write a \~200-line custom MIT Impedance Controller exporting custom interfaces (`position`, `velocity`, `effort`, `kp`, `kd`). |
| **ESP32 Firmware (`arm_esp32_firmware`)** | 400 Hz CAN inner loop, command interpolation/ramping, local gravity compensation, Feetech gripper UART2, MPU-6050 IMU, fault latching | Already built and host-tested. Keeps hard timing and safety reflexes off the non-RT Linux PC. |

## **4.5 Impedance, Admittance & Whole-Body Torque Control**

Understanding the causal difference is essential:

* **Impedance Control (Motion \-\> Force/Torque):** Measures joint/EEF motion error `(q_d - q)` and outputs motor torque `tau`. Ideal for **backdrivable QDD motors (your DaMiao arms)** without wrist F/T sensors.  
* **Admittance Control (Force \-\> Motion):** Measures external contact wrench `f_ext` with a 6-axis F/T sensor and computes a compliant position/velocity offset `delta_x`. Ideal for stiff, non-backdrivable industrial arms (like UR/ABB) with F/T sensors.

| Framework / Approach | Control Type | Runs At | Fits Your Hardware? | Trade-offs |
| :---- | :---- | :---- | :---- | :---- |
| **Drive-Level Joint Impedance (DaMiao MIT Mode) \+ ESP32 Gravity Comp** | Joint-space impedance \+ feedforward gravity | 20 kHz drive / 400 Hz ESP32 / 200 Hz PC targets | **Best Primary Fit** | Stiffness stability is immune to Linux/USB jitter; safe human interaction; requires zero extra sensors. |
| **Custom Task-Space (Cartesian) Impedance via Pinocchio** | `tau = J^T * (K_x * e_x + D_x * de_x) + tau_g` | 200 Hz on Torso PC \-\> torque/MIT frames | Moderate (experimental) | Better directional compliance (e.g., stiff in X/Y, soft in Z), but 200 Hz PC/USB jitter directly affects perceived stiffness. Keep Cartesian gains conservative. |
| [**FZI `cartesian_controllers`**](https://github.com/fzi-forschungszentrum-informatik/cartesian_controllers) (FDCC)** | Forward Dynamics Motion / Force / Compliance Controller | `ros2_control` plugin (Humble compatible) | Good (if F/T sensor added, or motion-only mode) | Singularity-robust virtual forward dynamics; avoids `J^-1` blowup. Force/compliance modes require wrist F/T feedback. |
| **Official `ros2_controllers` `admittance_controller`** | Standard chained Cartesian admittance | `ros2_control` Humble | Only if wrist F/T sensors are added | Industry standard for F/T-equipped position arms, but requires a wrist wrench sensor you currently do not have. |
| [**TSID**](https://github.com/stack-of-tasks/tsid) (Pinocchio-based) | Task-Space Inverse Dynamics QP (whole-body accelerations \+ torques) | 200 Hz-1 kHz C++/Python | Advanced upgrade | True whole-body torque control with task priorities; steeper math/tuning curve, useful if torso/base coupling is added later. |
| [**`mc_rtc`](https://jrl-umi3218.github.io/mc_rtc/)** | Full humanoid whole-body QP control framework (FSM, GUI, ROS 2 interface) | 200 Hz-1 kHz C++ | Heavyweight | Proven on HRP-4/HRP-5P humanoids, but large build footprint; overkill for a fixed-torso dual-arm grad project unless moving to full humanoid WBC. |
| **OCS2 / [Crocoddyl](https://github.com/loco-3d/crocoddyl)** | Nonlinear MPC / Differential Dynamic Programming (DDP) for contact-rich loco-manipulation | MPC (50-100 Hz) \+ WBC | Research-grade | Built for dynamic legged loco-manipulation; unnecessary complexity for a wheeled base \+ 2 arms unless doing coupled whole-body mobile manipulation. |

## **4.6 Bimanual Coordination Frameworks**

Bimanual tasks fall into three distinct tiers—pick the simplest tier that solves your actual task:

* **Tier 1 — Independent Dual Arms:** Left and right arms execute separate goals while avoiding self-collision (covers 80%+ of service/VLA tasks).  
* **Tier 2 — Synchronized Dual-Arm Pose Tracking:** Both hands move together to coordinated targets (e.g., handover, opening a jar, dual-arm VLA policies).  
* **Tier 3 — Tightly Coupled Closed-Chain Manipulation:** Both hands rigidly hold one object (e.g., carrying a tray/box) requiring a strict relative-pose constraint and internal squeeze-force regulation.

| Framework | Bimanual Tier | Runtime vs Offline | Humble \+ CPU Fit | Summary |
| :---- | :---- | :---- | :---- | :---- |
| **MoveIt 2 (Dual Planning Groups)** | Tier 1 | Offline/Slow (0.1-1 s) | Native | Easiest baseline; route `left_arm` and `right_arm` to synchronized `ros2_control` controllers. Zero active relative coupling. |
| **Pink (Pinocchio) / Mink (MuJoCo) QP** | Tier 1, 2, 3 (kinematic) | **Runtime (100-200 Hz)** | Excellent (CPU) | Solves all 12 arm joints simultaneously with `FrameTask` (L & R), `RelativeFrameTask` (fixed hand-to-hand transform), joint limits, and self-collision bounds. |
| **Custom Pinocchio \+ OSQP / qpmad Controller** | Tier 1, 2, 3 | **Runtime (200 Hz)** inside `ros2_control` | Excellent (`ros-humble-pinocchio`) | \~200-300 lines C++; zero Python overhead; tightest integration with your 200 Hz MIT controller. |
| **Tesseract (TrajOpt)** | Tier 2, 3 (global path) | Offline / Slow (0.1-0.5 s) | Good (CPU) | Plans collision-free coupled trajectories for both arms simultaneously through clutter. |
| **Drake (GCS \+ RelativePoseConstraint)** | Tier 2, 3 (formal verification) | Offline | Offline reference | Gold standard for proving feasible coupled trajectories and benchmarking your runtime QP. |
| **cuRobo** | Tier 1, 2, 3 | Fast (\~10-50 ms) | VLA Laptop GPU only | Batched GPU multi-arm motion generation if you ever offload planning to `.13`. |

## **4.7 Teleoperation Frameworks (Local LAN & Remote 4G)**

Teleoperation serves two critical purposes: (1) operating the robot safely from another home or room, and (2) **collecting clean human demonstrations to train your future VLA policies**.

| Teleop Modality | Frameworks & Tools | How It Connects to Your Arm Stack | Pros & Cons |
| :---- | :---- | :---- | :---- |
| **Gamepad / SpaceMouse / Keyboard** | `joy` \+ [**MoveIt Servo**](https://moveit.picknik.ai/humble/doc/examples/realtime_servo/realtime_servo_tutorial.html) | Publishes `TwistStamped` or `JointJog` \-\> MoveIt Servo (collision & singularity checked) \-\> joint targets \-\> 200 Hz MIT controller | Free/cheap, great for testing single-arm jogging and MoveIt coursework; slow and awkward for bimanual manipulation or VLA data collection. |
| **VR / XR Hand & Controller Teleop** | Meta Quest 2/3 or Vision Pro \+ ZeroMQ / ROS 2 bridge (e.g., `Open-TeleVision`, `Bunny-VisionPro`, or `BeaVR-AP` / `iCub-LeRobot` pattern) | Headset streams 6-DoF left & right hand poses at 30-90 Hz \-\> **Pink / Mink / Pinocchio QP** retargets to 12 arm joints \-\> Ruckig smoothing \-\> 200 Hz MIT controller; Jetson sends 1-2 Mbps video back to headset | Most natural bimanual teleop without building duplicate hardware; works over LAN cleanly; requires smooth retargeting \+ workspace clutching. |
| **Leader-Follower Puppeteer (Kinematic Twin)** | **GELLO** (low-cost 3D-printed servo leader arms), **ALOHA**, **LeRobot SO-101** style | Miniature kinematically identical leader arms read joint angles directly \-\> map 1:1 to follower arm joint targets `q_d` | **Zero IK singularities**, intuitive bimanual dexterity, and the highest-quality data for imitation learning / VLA. Requires building/buying cheap leader arms. |
| **Remote 4G WAN Teleop** | WireGuard VPN \+ ACKed goal UI or \>= 16.7 Hz heartbeat teleop | High-level goal poses \-\> Torso PC MoveIt 2; OR low-speed Cartesian velocity commands gated by a **300 ms arm dead-man watchdog** | Safe over 65 ms / 1% loss 4G link. Always enforce velocity caps and a dedicated arm heartbeat timeout (just like your Base PC watchdog). |

## **4.8 Vision-Language-Action (VLA) & Learning Frameworks (Future Layer 5\)**

Your Rev 5 network already solved the hardest systems challenge for VLA: keeping raw RGB-D on the Jetson (`.10`), streaming compressed frames over wired LAN to the **VLA Laptop GPU (`.13`)**, and sending action goals to the **Torso Mini PC (`.11`)** in \< 1 ms.

**How VLA Plugs Into Your Control Stack:**  
`Jetson D435i (compressed RGB) + Torso PC (joint states q)` \-\> `VLA Laptop .13 (Policy Server, 5-30 Hz action chunks)` \-\> `Torso PC .11 (Action Chunk Buffer + Temporal Ensembling + Ruckig Smoothing)` \-\> `200 Hz ros2_control MIT Controller` \-\> `400 Hz ESP32 Gravity Comp + DaMiao Impedance`.

| VLA / Policy Framework | Strengths | Action Space & Rate | Best Fit for Your Robot |
| :---- | :---- | :---- | :---- |
| [**HuggingFace LeRobot**](https://github.com/huggingface/lerobot) | Standard ecosystem for teleop data recording (Parquet), training, and deploying **ACT**, **Diffusion Policy**, **SmolVLA**, and **pi0** | Joint position chunks or EEF deltas (typically 20-50 Hz execution from chunking) | **Best starting platform.** Record bimanual demos via VR or GELLO into LeRobot format, start with ACT/Diffusion Policy on 1-2 tasks, then scale to VLAs. |
| [**RDT-1B**](https://rdt-robotics.github.io/rdt-robotics/) **(Robotics Diffusion Transformer)** | Foundation model explicitly pre-trained for **bimanual manipulation** across diverse dual-arm embodiments | Denoised bimanual action chunks (\~6 chunks/sec, fine-tunable with few demonstrations) | **Top bimanual VLA candidate** once you have a small bimanual teleop dataset on your robot. |
| **Physical Intelligence `openpi` (pi0 / pi0.5)** | Strong generalist flow-matching VLA with clean client-server architecture over LAN | Continuous action chunks (0.5-1 s per chunk over network, smoothed locally) | Fits your VLA Laptop `.13` \-\> Torso PC `.11` client-server architecture naturally. |
| [**NVIDIA Isaac GR00T N1**](https://arxiv.org/html/2503.14734v1) | Dual-system humanoid VLA (VLM reasoning \+ Diffusion Transformer 16-step action chunks, \~64 ms on high-end GPU) | Bimanual humanoid joint/EEF action chunks | Strong option if targeting humanoid pre-training and high-VRAM GPU inference. |
| **OpenVLA / OpenVLA-OFT** | Open-source 7B VLM-based VLA; OFT variant adds parallel decoding & action chunking for smooth high-rate execution | EEF delta or joint chunks | Well-documented research baseline; heavier VRAM than SmolVLA/ACT. |
| **BehaviorTree.CPP / PlanSys2** | Deterministic task-level orchestration & recovery | High-level skill switching | Use as the supervisor that switches cleanly between MoveIt 2 navigation/repositioning, teleop, and VLA skill execution. |

## **4.9 Simulation, Modeling & Control Design Tools (Layer 0\)**

**The Core Rule:** *MATLAB is a control-engineering tool that can simulate; MuJoCo is a fast contact physics engine that does not design controllers; Gazebo is the native ROS 2 / MoveIt 2 integration sandbox.*

| Tool | Primary Strength | What It Cannot Do | Exact Role in Your Project |
| :---- | :---- | :---- | :---- |
| **MATLAB R2026a \+ Simscape Multibody \+ Robotics / Control / MPC / Embedded Coder** | Exact analytical linearization, `lqr`/`pidtune`/`mpc`, system ID (`nlgreyest`), and **Embedded C code generation** | Slow/stiff for contact-rich grasping; no GPU-parallel RL; not native MJCF | **Design & Firmware Codegen:** Build Simscape arm model \-\> sweep joint space \-\> fit & **`codegen` `arm_gravity.c` directly for the ESP32**; tune initial `kp`/`kd` gains; generate thesis plots. |
| [**MuJoCo**](https://github.com/google-deepmind/mujoco) **\+ [`mujoco_ros2_control`](https://docs.ros.org/en/humble/p/mujoco_ros2_control/)** | Fast, stable soft-constraint contact/grasping physics; MIT-like actuator models (`kp`, damping, torque limits); Python ML/RL/Mink ecosystem | No built-in control synthesis (Bode/LQR), no MCU C codegen, no hard real-time HIL | **Contact & Impedance Digital Twin:** Test impedance contact, grasping, bimanual QP (Mink), and VLA sim-to-real validation via `mujoco_ros2_control` (available for Humble). |
| **Gazebo (Fortress) \+ `gz_ros2_control`** | Native ROS 2 Humble URDF/Xacro, `ros2_control`, MoveIt 2, and camera/LiDAR plugins | Slower and less accurate than MuJoCo for fine contact/grasping | **MoveIt Course & Integration Sandbox:** Use during the MoveIt 2 course to verify URDF, SRDF, `ros2_control`, and MoveIt 2 launch pipelines end-to-end. |
| **NVIDIA Isaac Sim / Isaac Lab** | Photorealistic RGB-D rendering \+ thousands of parallel GPU RL environments | Requires discrete NVIDIA GPU (VLA Laptop only), heavy setup | Optional later stage on the VLA Laptop GPU for synthetic vision datasets or large-scale RL. |

# **5\. Deep Dive: Control Laws, Safety Architecture & Engineering Gotchas**

## **5.1 Core Control Laws (Plain Math for Your 6+6 DoF DaMiao Arms)**

**1\. Drive-Level MIT Impedance Law (\~20 kHz on DaMiao Drive):**  
`tau = kp * (q_d - q) + kd * (dq_d - dq) + tau_ff`  
*Rule of Thumb for Damping:* `kd = 2 * zeta * sqrt(kp * M_j)` with damping ratio `zeta = 0.7 to 1.0`, where `M_j` is the effective link inertia seen at joint j.  
Safety Guideline (ISO/TS 15066 collaborative operation): Keep shoulder stiffness modest (`kp < 150-200 Nm/rad`) when operating near humans, and use named stiffness profiles (`FREE_SPACE`, `CONTACT`, `CARRY`, `GRAVITY_COMP_ONLY`) stored or bounded on the ESP32 rather than allowing arbitrary unbounded stiffness spikes from the PC.

| Joint Group | Est. Inertia M\_j (kg\*m^2) | Starting kp (Nm/rad) | Starting kd (Nms/rad) | Character |
| :---- | :---- | :---- | :---- | :---- |
| Shoulder Pitch / Roll | 1.2 \- 1.8 | 100 \- 150 | 15 \- 22 | Compliant, human-safe |
| Shoulder Yaw | 0.8 \- 1.2 | 80 \- 120 | 12 \- 18 | Moderate |
| Elbow Pitch | 0.3 \- 0.5 | 50 \- 80 | 8 \- 12 | Responsive, compliant |
| Wrist Pitch / Roll | 0.03 \- 0.08 | 15 \- 25 | 1.5 \- 3.0 | Soft wrist for safe contact |

*(Always re-verify and tune empirically on hardware after mounting the gripper and payload.)*

**2\. Gravity Compensation on the ESP32 (400 Hz):**  
`tau_g(q)` computed locally from the 6 joint angles `q_1..q_6` via Recursive Newton-Euler (with `dq = ddq = 0`) or a MATLAB-generated sinusoidal/polynomial C function (arm\_gravity.c), executing in under 100 microseconds on the ESP32.  
*Why NOT on the Torso PC:* If the PC stalls or jitters, holding a stale tau\_g from the PC becomes an active torque error the moment the arm drifts or is pushed. Keeping tau\_g(q) on the ESP32 keeps the robot passively balanced even during a PC hiccup. Target residual: **\< 0.3 Nm**.

**3\. Do NOT Cascade Two PD Loops:**  
Because the DaMiao drive already closes a high-rate PD impedance loop (`kp`, `kd`), the Torso PC at 200 Hz must act as a **reference shaper** (`q_d`, `dq_d`, mode, and optional dynamic feedforward), NOT a second high-gain joint PD loop on top of the drive.

4\. Non-Redundant 6-DoF Singularity Handling:  
With 6 DoF per arm, the nullspace projector `N = I - J^+ * J` is essentially zero except at singularities (where it causes instability, not useful redundancy). Always use **Damped Least Squares (DLS)**: `dq = J^T * (J * J^T + lambda^2 * I)^(-1) * v_x` near singularities, and select preferred elbow posture via IK seeding and posture regularization.

**5\. Bimanual Task-Space Velocity QP (200 Hz on Torso PC):**  
Solve for the 12-element joint velocity vector `dq = [dq_L; dq_R]` minimizing:  
`||J_L * dq - v_L||^2_(W_L) + ||J_R * dq - v_R||^2_(W_R) + ||J_rel * dq - v_rel||^2_(W_rel) + ||dq - dq_post||^2_(W_p)`  
subject to: joint velocity bounds `dq_min <= dq <= dq_max`, joint position barrier limits, and linearized self-collision half-space inequalities. (12 variables solves in microseconds with OSQP / DAQP / qpmad on CPU; drop the J\_rel term when arms operate independently.)

## **5.2 Four-Tier Safety Architecture & Failure Modes**

| Tier | Where | Monitors | Reaction | Latency |
| :---- | :---- | :---- | :---- | :---- |
| **T0** | DaMiao Drives | Over-current, over-temp, over-speed, encoder fault, MIT CAN timeout | Disable motor stage | 10-100 ms |
| **T1** | Arm-L & Arm-R ESP32 (400 Hz) | USB frame timeout, soft joint/vel/torque limits, CAN reply watchdog (3 missed replies), IMU tilt, gripper stall, NaN/CRC errors | Disable all 6 arm motors; **keep gripper torque ON** so payload is not dropped; latch fault | \<= 10 ms (already built) |
| **T2** | Torso PC Supervisor (200 Hz) | Trajectory deviation, workspace bounds, manipulability/singularity proximity, NaN check, bimanual QP dropout, 4G teleop heartbeat | Transition cleanly: SERVO/TRAJ \-\> HOLD \-\> GRAVITY\_COMP \-\> DISABLE | 5-50 ms |
| **T3** | Hardwired Safety | Physical NC E-Stop button & power contactor | Physically cuts motor power rail (independent of USB/PC/software) | \< 5 ms |

**Critical Bimanual & Remote Safety Rules:**

* **Bimanual QP Stall Behavior:** Decide explicitly before deploying Tier 3 bimanual tasks what the ESP32s do if the PC QP stalls while carrying a shared object (e.g., smoothly freeze both arms at current `q` with compliant `kp/kd` and hold gripper torque rather than dropping or tearing the object).  
* **Dedicated Arm 4G Watchdog:** Your Base Mini PC has a 300 ms WAN watchdog; implement the same \>= 16.7 Hz heartbeat dead-man check for remote arm teleop.  
* **Explicit Fault Recovery:** Faults must latch. Recovery always requires explicit operator acknowledgement: `FAULT_LATCHED -> DISABLED -> ENABLED_HOLD -> GRAVITY_COMP -> RAMP_TO_TARGET`.

## **5.3 Verified Corrections & Critical Engineering Gotchas**

During verification against official ROS 2 Humble documentation and Linux kernel behavior, the following important corrections and hardware gotchas were identified from earlier notes:

* **No `joint_group_impedance_controller` in ROS 2 Humble:** Official Humble `ros2_controllers` only provides `joint_trajectory_controller`, `effort_controllers`, `admittance_controller`, `position_controllers`, `velocity_controllers`, `pid_controller`, `forward_command_controller`, and `gripper_controllers`. Plan to write a small custom `ros2_control` MIT controller (\~200 lines of C++) that writes `(q_d, dq_d, kp, kd, tau_ff)` to your `ArmUsbHardwareInterface`.  
* **No Per-Component `rw_rate` in ROS 2 Humble:** The URDF `rw_rate` attribute in `ros2_control` was added in ROS 2 Jazzy. On Humble, run `controller_manager` at 200 Hz and handle 50 Hz Feetech grippers by decimating (every 4th tick) inside your hardware interface.  
* **`bio_ik` is ROS 1 & `pick_ik` is Deprecated:** Do not rely on `bio_ik` or `pick_ik` for a long-term Humble dual-arm stack. Use **TRAC-IK** (or KDL) inside MoveIt 2 for single-arm planning, and **Pink / Mink / custom Pinocchio+OSQP** for real-time bimanual IK.  
* **MoveIt Servo Input Types on Humble:** MoveIt Servo on Humble natively accepts `TwistStamped` and `JointJog` messages and outputs joint positions/velocities (not torques). To track VLA/VR poses with MoveIt Servo on Humble, add a pose-to-twist PID layer (or bypass MoveIt Servo and use Pink/Mink QP \+ Ruckig directly into your 200 Hz MIT controller).  
* **USB-Serial Timing on CP2102 (Correction on `latency_timer`):** The `/sys/bus/usb-serial/devices/ttyUSB*/latency_timer` sysfs attribute belongs to the **FTDI (`ftdi_sio`)** Linux driver, NOT `cp210x`. However, CP2102 USB-UART bridges can still suffer buffering and hub-sharing jitter at 200 Hz\! Plug Arm-L and Arm-R ESP32s into **separate rear root USB ports** on the HP ProDesk (avoiding shared front hubs), pin the 200 Hz `ros2_control` thread to an isolated CPU core (`isolcpus`/`taskset` \+ `SCHED_FIFO` \+ `mlockall`), and measure real p99 round-trip USB jitter (\< 1 ms target) with timestamped test frames.  
* **Documentation Sync (`PROJECT_CONTEXT.md` vs Rev 5 Diagram):** Your Rev 5 diagram (`Networking Architecture-5.pdf`) correctly removes MoveIt 2 from the Jetson Orin Nano and puts MoveIt 2 exclusively on the Torso Mini PC (`192.168.50.11`). Update line 29 of `PROJECT_CONTEXT.md` so the text matches the Rev 5 diagram.

# **6\. Recommended Production Stack & Phased Development Roadmap**

## **6.1 Best-Fit Stack for Your Semi-Humanoid (Ubuntu 22.04 \+ ROS 2 Humble)**

* **Layer 0 (Design & Twin):** MATLAB R2026a / Simscape Multibody (modeling, gain tuning, `arm_gravity.c` ESP32 codegen) \+ MuJoCo (`mujoco_ros2_control` for contact/impedance testing) \+ Gazebo Fortress (during MoveIt course).  
* **Layer 1 & 2 (Actuation & Bridge):** DaMiao MIT Mode (\~20 kHz) \<-\> Arm-L/R ESP32 (400 Hz CAN \+ local gravity comp \+ safety reflex) \<-\> 200 Hz USB (`arm_usb_protocol`) \<-\> Custom C++ `ros2_control` `SystemInterface`.  
* **Layer 3 (Compliant & Bimanual Control):** Custom `ros2_control` MIT Impedance Controller \+ **Pinocchio \+ OSQP (or Pink)** 200 Hz bimanual task-space QP with self-collision avoidance.  
* **Layer 4 (Planning, Teleop & Smoothing):** **MoveIt 2** (OMPL/Pilz \+ TRAC-IK, 2 planning groups) for obstacle-heavy moves \+ **MoveIt Servo** (gamepad/SpaceMouse) or **VR/GELLO \-\> Pink QP** for bimanual teleop \+ **Ruckig** for jerk-limited online smoothing.  
* **Layer 5 (Autonomy & Future VLA):** **BehaviorTree.CPP** for mode/skill switching \+ **HuggingFace LeRobot** (recording \+ ACT/Diffusion Policy) scaling to **RDT-1B** or **`openpi` (pi0)** running on the **VLA Laptop GPU (192.168.50.13)**.

## **6.2 End-to-End Build, Study & Commissioning Plan (P0 to P8)**

Do not skip phases—catching a sign convention or torque-constant error in P1 saves weeks in P6.

| Phase | Milestone & Deliverables | Quantitative Exit Criterion |
| :---- | :---- | :---- |
| **P0 — Foundations & Sim** | Complete MoveIt 2 course alongside URDF/SRDF creation, TF tree, Gazebo \+ MuJoCo twins, and MATLAB Simscape model | Sim gravity-hold torques match analytical hand calculations within 5%; MoveIt 2 demo plans cleanly in sim |
| **P1 — Single-Joint Bench** | 1 DaMiao motor on CAN via ESP32: verify zero offset, sign conventions, MIT packing, torque constant, and friction ID | Commanded vs. measured torque within 10%; zero missed CAN frames at 400 Hz |
| **P2 — Single-Arm Static** | Flash MATLAB-generated `arm_gravity.c` to ESP32; verify gravity-hold pose and gentle hand-push backdrivability | Static gravity residual \< 0.3 Nm across 10 poses; zero drift over 10 minutes |
| **P3 — Single-Arm Impedance** | Sweep `kp`/`kd` profiles (`FREE_SPACE`, `CONTACT`, `CARRY`); test controlled contact against foam/scale | Zero oscillation across 0.5-150 Nm/rad; contact force regulation within \+/- 2 N |
| **P4 — Single-Arm Trajectory & MoveIt 2** | Deploy `ros2_control` `ArmUsbHardwareInterface` \+ custom MIT controller \+ Ruckig \+ MoveIt 2 | Free-space 0.5 Hz sinusoid tracking RMSE \< 0.01 rad; 0.1 rad step overshoot \< 5%, settle \< 200 ms; Cartesian accuracy \< 5 mm / 2 deg |
| **P5 — Dual-Arm Independent** | Bring up both Arm-L & Arm-R ESP32s simultaneously at 200 Hz on separate ProDesk USB root ports with CPU core pinning | Measured 200 Hz USB loop p99 jitter \< 1 ms; fault reaction \< 10 ms (T1 ESP32) and \< 100 ms (T2 PC) |
| **P6 — Bimanual QP & Local Teleop** | Add 200 Hz Pinocchio+OSQP (or Pink) bimanual layer \+ MoveIt Servo / VR / GELLO teleoperation | Two-hand relative-pose error \< 5 mm / 2 deg; smooth self-collision stop; verified QP-stall fallback |
| **P7 — Vision & VLA Integration** | Hand-eye calibration (Jetson D435i \-\> torso/wrist); record LeRobot teleop dataset; deploy ACT / RDT-1B / `openpi` on VLA Laptop `.13` | \< 1 ms LAN transport; smooth Ruckig-filtered chunk execution; measured pick/place success rate over 20 trials |
| **P8 — Remote 4G Teleop & Endurance** | WireGuard VPN remote goals \+ \>= 16.7 Hz heartbeat teleop with dedicated arm dead-man watchdog | Zero unsafe states over 1-hour continuous stress test with injected packet loss/disconnects |

## **6.3 Top Seven Mistakes to Avoid**

1. Running gravity compensation on the Torso PC instead of the ESP32 (Linux scheduling jitter turns into physical arm tremor).  
2. Confusing planning rate (1 Hz) or VLA rate (5-10 Hz) with control loop rate (200-400 Hz).  
3. Relying on a USB "disable" command instead of a physical NC hardware E-Stop contactor.  
4. Tuning `kp`/`kd` on an unloaded arm and forgetting to re-tune after mounting the gripper and payload.  
5. Designing controllers that assume nullspace redundancy on a 6-DoF non-redundant arm.  
6. Neglecting to benchmark real USB-serial round-trip jitter and CPU contention across all 4 ESP32 links on the HP ProDesk.  
7. Expecting a 2-10 Hz VLA model to close a high-bandwidth contact force loop instead of letting the DaMiao impedance layer handle compliance.

