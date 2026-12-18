# **Semi-Humanoid Dual-Arm Control: Master Architecture, Pipeline & Study Guide**

**Target Platform:** Dual-Arm Semi-Humanoid Robot \| **OS & Middleware:** Ubuntu 22.04 LTS \+ ROS 2 Humble (EOL May 2027\) \| **Network Baseline:** Verified Re

| v 5 Architecture |
| :---- |

# **1\. Executive Summary & System Hardware Snapshot**

This document consolidates the arm control strategy, framework-agnostic manipulation pipeline, MoveIt 2 course mapping, verified ROS 2 Humble package audit, impedance control design, bimanual coordination strategy, teleoperation architecture, future VLA integration plan, and hardware commissioning roadmap.

Core Design Philosophy:  
Do not treat MoveIt 2 as your entire arm control system. MoveIt 2 is strictly a motion-generation layer. By organizing your work around a framework-agnostic, layered control pipeline, every module you learn in your MoveIt 2 course maps cleanly to a fundamental robotics concept—allowing you to swap planners, add drive-level impedance control, introduce a bimanual Quadratic Program (QP), run local/remote teleoperation, and later drop in Vision-Language-Action (VLA) policies without rebuilding the lower stack.

## **1.1 Verified Hardware & Compute Topology (Rev 5 Architecture)**

| Subsystem / Node | Hardware & IP | Link & Rate | Primary Role in Arm Control |
| :---- | :---- | :---- | :---- |
| **Network Core** | ASUS RT-BE58U Router (Wi-Fi 7, 192.168.50.1) \+ USB 3.2 4G WAN \+ Built-in WireGuard VPN | 1× 2.5GbE \+ 4× 1GbE LAN; \~65 ms RTT / 1% loss over 4G WAN | Wired Gigabit star backbone (\< 1 ms LAN RTT); encrypted remote teleop & 1-time ACKed tasks |
| **Torso Mini PC (Arm Host)** | HP ProDesk 600 G4 (i5-8500T, Intel UHD 630, **no NVIDIA GPU**), 192.168.50.11 | 1GbE LAN; 4× USB links to ESP32s (Arm-L/R/PDB @ 921,600 bps, Head S3 @ USB-CDC 1 MB/s) | Owns **ROS 2 Humble, ros2\_control (200 Hz), MoveIt 2, MoveIt Servo, Pinocchio/OSQP Bimanual QP, and Mode FSM** |
| **Left & Right Arm MCUs** | 2× ESP32 DevKitC 38-pin (ESP32-WROOM-32, CP2102/CH340) | 200 Hz USB-Serial ↔ 400 Hz single TWAI CAN (1 Mbps, GPIO25/26 \+ SN65HVD230) | **400 Hz inner loop, on-MCU gravity compensation, MIT frame relay, local safety reflex & fault latching** |
| **Arm Actuators (×2 Arms)** | 6× DaMiao QDD Motors per arm (Shoulder Pitch/Roll/Yaw, Elbow Pitch, Wrist Pitch/Roll; IDs 0x01–0x06, MST\_ID 0x11–0x16) | 1 Mbps CAN per arm; 12 frames/cycle \= 1.74 ms (**69.6% bus load @ 400 Hz**) | **Drive-level MIT impedance loop (\~20 kHz internal)**; backdrivable, low gear ratio |
| **Grippers & Arm IMUs** | 2× Feetech STS Servos per arm (UART2 GPIO16/17 @ 1 Mbaud, 50 Hz SYNC WRITE, 25 Hz readback); MPU-6050 (I2C GPIO21/22, 100 Hz) | Local to each Arm ESP32 | Gripper open/close \+ load feedback (torque holds on arm fault so object is not dropped); tilt monitoring (yaw drifts—do not put in arm control loop) |
| **Vision Node** | Jetson Orin Nano 8 GB, 192.168.50.10 \+ Intel RealSense D435i (USB 3.0 direct) | 1GbE LAN (Edge Isolation Rule: raw RGB-D stays local; only goal poses \+ 1–2 Mbps compressed video leave) | 3D perception, object poses, teleop video preview, and compressed RGB feed to VLA Laptop |
| **VLA Compute Node** | GPU Laptop on Robot LAN, 192.168.50.13 | Wired 2.5GbE port (\< 1 ms LAN RTT; VLA traffic never crosses 4G) | Future VLA / imitation-learning inference (compressed RGB \+ joint states in → action chunks / goal poses out) |
| **Base Node** | Base Mini PC (HP ProDesk 600 G4, 192.168.50.12) \+ Base ESP32 (100 Hz PID) \+ RPLiDAR A1M8 | 1GbE LAN; 300 ms WAN dead-man watchdog | SLAM & Nav2 locomotion; separate compute domain from arm control |

## **1.2 Critical Hardware & Kinematic Realities That Shape Your Design**

* **Non-Redundant 6-DoF Arm with 2-DoF Wrist:** Shoulder (Pitch/Roll/Yaw) \+ Elbow (Pitch) \+ Wrist (Pitch/Roll) \= 6 DoF. Because the arm has 6 DoF (not 7), there is **no runtime nullspace** for arbitrary elbow posture optimization. Elbow configuration must be selected at IK seeding / planning time. Additionally, a 2-DoF wrist (no wrist yaw) creates orientation singularities when Wrist Pitch aligns with Shoulder Yaw—always use Damped Least Squares (DLS) near singularities.  
* **No NVIDIA GPU on Torso Mini PC:** GPU-dependent planners like NVIDIA cuRobo, Isaac Sim, and MuJoCo MJX cannot run locally on the Torso PC. Everything on the Torso PC must be CPU-friendly (MoveIt 2, Pinocchio, OSQP, Tesseract).  
* **No Wrist F/T Sensor or Joint Torque Sensors:** Torque feedback comes from DaMiao motor current estimation, which has friction/gearbox error (\~10–20%). Out-of-the-box F/T-based admittance controllers cannot be used unless you add a wrist F/T sensor or implement a software momentum-based external-torque observer.  
* **Documentation Fix Required Immediately:** Your existing PROJECT\_CONTEXT.md lists MoveIt 2 on both the Jetson Orin Nano (line 29\) and the Torso Mini PC (line 37). **Remove MoveIt 2 from the Jetson.** MoveIt 2 belongs strictly on the Torso Mini PC (where the arm USB links and 200 Hz control loop live); keep the Jetson's 8 GB RAM dedicated to RealSense D435i perception and video compression.

# **2\. The Framework-Agnostic Arm Control Pipeline**

Before tying concepts to MoveIt 2 or ROS 2, master the universal architecture of any modern manipulator. Every robotic arm—whether industrial, humanoid, classical, or VLA-driven—decomposes into **6 architectural layers** and **11 runtime stages**.

## **2.1 The 6 Universal Layers**

* **Layer 5 — Task / Skill / Policy:** Decides *what* to do (Human UI, Teleop, Behavior Trees, VLA / ACT policies).  
* **Layer 4 — Motion Generation:** Turns goals into collision-free paths or reactive velocities (MoveIt 2, MoveIt Servo, Tesseract, Drake, or bypassed by joint-space VLA chunks).  
* **Layer 3 — Whole-Body / Arm Task Control:** Resolves dual-arm coupling, task-space impedance, external-torque observation, and safety bounds (Pinocchio \+ OSQP QP, custom controllers). *MoveIt does NOT do this.*  
* **Layer 2 — Real-Time Hardware Abstraction & Streaming:** Deterministic joint reference streaming and state reading (ros2\_control at 200 Hz).  
* **Layer 1 — Embedded Reflex & Drive Servo:** Local gravity compensation, interpolation, safety watchdogs, and high-rate motor impedance/current control (Arm ESP32 at 400 Hz \+ DaMiao drive at \~20 kHz).  
* **Layer 0 — Offline Modeling, Control Design & Simulation:** Dynamics identification, gain tuning, gravity model codegen, and contact stress-testing (MATLAB/Simscape \+ MuJoCo).

## **2.2 The 11-Stage End-to-End Runtime Pipeline**

| Stage | Name | Generic Robotics Function | Input → Output | Rate | Latency Budget | Owner on Your Robot |
| :---- | :---- | :---- | :---- | :---- | :---- | :---- |
| **0** | **Intent / Skill** | User, teleop operator, script, or VLA picks task goal | Command / Prompt → Goal Spec | 0.2–2 Hz (VLA/Task) or 50–100 Hz (Local Teleop) | 10–500 ms | VLA Laptop (.13) / Remote PC / Local Operator |
| **1** | **Perception & State** | Estimate object poses, TF tree, and joint states | RGB-D, Encoders → SE(3) targets, q, q̇ | 30–60 Hz (Vision) / 200 Hz (Joints) | 30 ms | Jetson (.10) \+ Torso PC (.11) |
| **2** | **Goal Formation & Mode Arbiter** | Validate active mode, target poses, grasp state, and stiffness profile | Goal → Active Task Set \+ Stiffness Mode | 2–50 Hz | 20–50 ms | Torso PC (.11) — Custom Mode FSM |
| **3** | **Motion Generation** | Inverse Kinematics (IK), collision-free planning, or reactive servoing | SE(3) Task → Joint Path or Velocity | 1–2 Hz (Plan) / 50–100 Hz (Servo/QP) | 10–100 ms | Torso PC: MoveIt 2 / MoveIt Servo / Pinocchio QP |
| **4** | **Time Parameterization** | Enforce velocity, acceleration, and jerk limits; sync trajectories | Geometric Path → Timed Trajectory | 1–100 Hz | 10 ms | Torso PC: TOTG / Ruckig |
| **5** | **Reference Streaming** | Sample trajectory at fixed rate, blend mode transitions | Trajectory / Chunk → q\_d, q̇\_d | **200 Hz** | **5 ms** | Torso PC: ros2\_control (JTC / Position Controller) |
| **6** | **Impedance & Gravity Law** | Compute gravity feedforward τ\_g(q) and pack MIT command (q\_d, q̇\_d, kp, kd, τ\_ff) | q\_d, q → MIT Command | **400 Hz** | **2.5 ms** | Arm ESP32 (gravity \+ ramp) \+ DaMiao Drive |
| **7** | **Transport Bus** | Binary framing (0xAA 0x55 \+ CRC-16) over USB-Serial; 8-byte CAN frames | PC Frame ↔ ESP32 ↔ CAN Bus | 200 Hz USB / 400 Hz CAN | 1–3 ms | PC ↔ CP2102 USB ↔ ESP32 TWAI CAN |
| **8** | **Drive Servo Loop** | Execute MIT impedance law \+ FOC motor current control | MIT Frame → Phase Current → Torque | **\~20 kHz** | \< 0.1 ms | DaMiao QDD Motor Drives |
| **9** | **Feedback Path** | Read motor encoders, estimated torque, gripper load, arm IMU | Physical State → q, q̇, τ\_est, Status | 400 Hz CAN / 200 Hz USB / 100 Hz IMU | 2 ms | DaMiao → ESP32 → Torso PC (/joint\_states) |
| **10** | **Software Supervision** | Monitor watchdogs, soft limits, singularity, NaN, CAN/USB loss | Telemetry → Hold / Fade / Disable | 400 Hz (ESP32) \+ 200 Hz (PC) | ≤ 10 ms | Arm ESP32 (T1) \+ Torso PC Supervisor (T2) |
| **11** | **Hardware Safety** | Physical NC Emergency Stop contactor cutting motor power | E-Stop Press → Motor Power Cut | Hardwired | \< 5 ms | Physical Wiring / PDB Contactor |

## **2.3 The Bandwidth Separation Law (Most Important Control Rule)**

In any cascaded robot controller, **each outer layer must run at least 5×–10× slower than the closed-loop bandwidth of the layer beneath it** to prevent limit cycles and fighting controllers:

* **Drive Torque / FOC Loop (\~20 kHz):** Usable bandwidth \~1 kHz  
* **Drive MIT Impedance Updated at 400 Hz:** Usable mechanical stiffness bandwidth \~20–50 Hz  
* **Torso PC Reference Streaming (200 Hz):** Usable position-tracking bandwidth \~5–10 Hz  
* **MoveIt Servo / Bimanual QP (50–100 Hz):** Reactive tracking bandwidth \~2–5 Hz  
* **Motion Planner (0.5–2 Hz) & VLA Policy (2–50 Hz chunked):** High-level goal/waypoint generation

**Key Takeaway:** Because your Arm ESP32 owns the 400 Hz loop and the DaMiao drives own the \~20 kHz impedance loop, the Torso PC being a non-hard-real-time Linux box at 200 Hz is safe and viable. Conversely, a VLA or 4G teleop link can never close a tight contact-force loop—they issue setpoints, and the drive-level impedance absorbs physical contact uncertainty.

# **3\. MoveIt 2 Course Mapping: Bridging Course Topics to General Theory & Your Robot**

Take your MoveIt 2 course while keeping this map beside you so you learn *why* each component exists rather than memorizing MoveIt boilerplate.

| MoveIt 2 Course Module | General Robotics Concept (Framework-Agnostic) | Direct Mapping to Your Semi-Humanoid | What MoveIt Does NOT Teach (Study in Parallel) |
| :---- | :---- | :---- | :---- |
| **URDF & Xacro** | Rigid-body kinematic tree, DH/frame transforms, inertia tensors, joint limits | Define torso \+ Left Arm (6 DoF) \+ Right Arm (6 DoF) \+ 2× grippers in one URDF; include accurate link masses/COMs & rotor armature | Exact CAD-to-dynamics validation (verify link COMs/inertias in MATLAB Simscape & MuJoCo) |
| **SRDF & Setup Assistant** | Semantic grouping, Allowed Collision Matrix (ACM), named postures | Create groups: `left_arm`, `right_arm`, `left_gripper`, `right_gripper`, and optional `both_arms` subgroup; set safe Home/Ready states | True bimanual relative-pose constraints (hand-to-hand rigid transform) |
| **TF2 & RobotState** | Forward Kinematics (FK), SE(3) homogeneous transforms, scene graph | Published at 200 Hz from `joint_state_broadcaster` fed by your Arm ESP32 feedback | Hand-eye calibration (RealSense D435i on head → Torso → Arm tool frames) |
| **Kinematics / IK Plugins** | Analytical vs. numerical Inverse Kinematics, Jacobians, singularities | Single-arm: KDL baseline, `pick_ik` (maintenance-only), or generated IKFast. Dual-arm: **Pinocchio \+ DLS/QP** | Singularities of a 2-DoF wrist; simultaneous 12-DoF dual-arm IK |
| **Planning Scene & Perception** | Configuration-space collision checking (FCL), occupancy grids (OctoMap) | Self-collision capsules between Left Arm, Right Arm, and Torso; Jetson provides scene obstacles/poses (keep raw point clouds off Torso PC if CPU spikes) | Fast contact physics & grasping mechanics (test in MuJoCo, not MoveIt) |
| **Motion Planners (OMPL, Pilz, CHOMP)** | Sampling-based planning (RRTConnect/PRM), deterministic PTP/LIN/CIRC, trajectory optimization | CPU-only OMPL/Pilz on HP ProDesk 600 G4 for obstacle-rich moves and ACKed remote goals | GPU motion generation (cuRobo unavailable without NVIDIA GPU); coupled bimanual planning (Tesseract/Drake offline) |
| **Trajectory Processing** | Time-optimal velocity/acceleration/jerk-limited time parameterization | Use **TOTG** or **Ruckig** (`ruckig_traj_smoothing.h` verified in Humble) to eliminate torque spikes on DaMiao QDD motors | Dynamic torque feasibility checks against motor torque-speed curves |
| **Controllers & ros2\_control** | Real-time hardware abstraction, trajectory interpolation, action servers | Custom **C++ Humble `hardware_interface`** wrapping your validated `arm_usb_protocol` (200 Hz) \+ `joint_trajectory_controller` \+ `position_controllers` | **Impedance control, gravity compensation, external-torque observers** (handled by ESP32 \+ DaMiao MIT \+ Pinocchio) |
| **MoveIt Servo** | Differential IK (`q̇ = J⁺ · v_ee`) with online singularity & collision scaling | Reactive tracking for local teleop (`TwistStamped` / `JointJog`) and live pose targets (2 namespaced instances for 2 arms) | Coordinated bimanual Jacobian QP & VLA action-chunk streaming |
| **MoveGroupInterface & MTC** | High-level task orchestration, sequential pick-and-place state machines | C++/Python API for autonomous scripted sequences; **MoveIt Task Constructor (MTC)** for structured multi-stage manipulation | Custom Mode Arbiter FSM switching cleanly between MoveIt, Teleop, QP, and VLA |

## **3.1 Parallel Study Roadmap (While Taking the MoveIt Course)**

* **Weeks 1–2 (Kinematics & Description):** While learning URDF/SRDF/TF in the course, build your actual dual-arm URDF with real DaMiao link dimensions/masses and verify forward kinematics and gravity torques in MATLAB Simscape and Pinocchio.  
* **Weeks 3–4 (Planning & ros2\_control):** While learning OMPL \+ `ros2_control` in the course, study the **ROS 2 Humble `hardware_interface` C++ lifecycle** (strictly Humble docs\!) and connect `joint_trajectory_controller` to your existing `phase2_e2e_mock_sim.py` / `socat` virtual serial simulator.  
* **Weeks 5–6 (Differential IK & Servo):** While learning MoveIt Servo, derive Jacobian Damped Least Squares (`Jᵀ(J · Jᵀ + λ²I)⁻¹`) and build a minimal Pinocchio \+ OSQP script in Python/C++ for dual-arm tracking.  
* **Weeks 7–8 (Impedance & Dynamics):** In parallel, implement the MATLAB-generated gravity compensation model on the Arm ESP32 and test MIT impedance gains on a single-joint DaMiao bench rig.

# **4\. Verified Software Stack & Critical Audit Corrections (ROS 2 Humble)**

Every software and hardware claim from prior discussions was audited against live ROS 2 Humble documentation, GitHub `humble` branches, `rosdistro`, DaMiao CAN protocol specifications, and Linux USB-serial driver behavior.

## **4.1 Five Critical Corrections to Keep Out of Your Code & Thesis**

1. **DaMiao MIT Mode `kd` Ceiling (`0–5` Nms/rad) — Hardware Protocol Limit:**  
   Per the [DaMiao Motor Communication Protocol](https://damiao-motor.jia-xie.com/concept/communication-protocol/), the 8-byte standard CAN MIT frame packs stiffness (`kp`) over **0–500** (12-bit) and damping (`kd`) over **0–5** (12-bit). Generic textbook damping estimates of `10–22 Nms/rad` **exceed the DaMiao protocol maximum and will clip or overflow**. All drive-level `kd` gains must stay strictly within `[0.0, 5.0]` (typically `0.5–4.5` depending on joint). Additionally, configure DaMiao **Register 9 (`TIMEOUT`)** (in 50 µs units) so each drive enforces hardware-level `LOST_COMM (0xD)` disable automatically if CAN stops.  
2. **No `joint_group_impedance_controller` in `ros2_controllers` (Humble or Master):**  
   Auditing `ros-controls/ros2_controllers` (`humble` and `master`) confirms no `joint_group_impedance_controller` exists. Humble ships: `joint_trajectory_controller`, `position_controllers` (`JointGroupPositionController`), `forward_command_controller`, `effort_controllers`, `gripper_controllers`, `admittance_controller`, `pid_controller`, `joint_state_broadcaster`, and `imu_sensor_broadcaster`. (`cartesian_trajectory_controller` exists only on `master`/Rolling, not Humble.) Furthermore, Humble's `admittance_controller` requires a **TCP Force/Torque sensor** plus an external `kinematics_interface` plugin, making it unusable without an F/T sensor.  
3. **IK Solver Availability on ROS 2 Humble:**  
   * `bio_ik` (ROS 2 branch) explicitly targets **ROS 2 Rolling or newer**, not Humble.  
   * `trac_ik` is **not released** in official `humble/distribution.yaml` apt binaries (source build required if desired).  
   * `pick_ik` works on MoveIt 2 Humble (supports custom cost functions), but PickNik officially marked it **deprecated / maintenance-only**.  
   * **Verified Reliable Choices:** `KDL` (built-in) or `IKFast` for single-arm MoveIt 2, and **`ros-humble-pinocchio` (v4.1.0-1 verified in Humble rosdistro)** \+ `OSQP` for dual-arm IK/QP.  
4. **ROS 2 Humble `hardware_interface` API Version Trap:**  
   Most 2025–2026 tutorials target Jazzy/Rolling (`on_init(const HardwareComponentInterfaceParams&)` \+ `set_state()` / `get_command()`). **That API will not compile on Humble.** On Humble, you must implement `on_init(const hardware_interface::HardwareInfo&)`, `export_state_interfaces()`, and `export_command_interfaces()` backed by member vectors. Pin all documentation strictly to [control.ros.org/humble](https://control.ros.org/humble/index.html) and [moveit.picknik.ai/humble](https://moveit.picknik.ai/humble/index.html).  
5. **CP2102 (`cp210x`) vs. FTDI (`ftdi_sio`) Linux `latency_timer`:**  
   The Linux sysfs `latency_timer` parameter belongs to the **`ftdi_sio` driver (FTDI chips)**, not `cp210x` (Silicon Labs CP2102 on ESP32 DevKitC) or `ch341`. For CP2102 on your Torso PC:  
   * Write persistent **udev rules** (`/dev/arm_left`, `/dev/arm_right`, `/dev/pdb`, `/dev/head`) matched by USB port path or chip serial so device names never swap across reboots.  
   * Plug Arm-L and Arm-R ESP32s into **separate rear root USB ports** on the HP ProDesk 600 G4 (front ports often share an internal hub).  
   * Use non-blocking C++ `termios` raw I/O in a dedicated reader thread (never block inside `ros2_control::read()`) and pin the 200 Hz control loop to an isolated CPU core with `SCHED_FIFO` \+ `mlockall`.  
   * Measure actual round-trip p99 jitter directly with timestamped frames.

## **4.2 Verified ROS 2 Humble Software Stack**

| Layer | Verified Humble Package / Tool | Why It Fits Your Hardware |
| :---- | :---- | :---- |
| **Drive Servo (\~20 kHz)** | DaMiao MIT Mode (`kp ∈ [0, 500]`, `kd ∈ [0, 5]`, `Register 9` timeout) | Already validated in `damiao_can_sim.py` (69.6% load @ 400 Hz) |
| **Embedded Firmware (400 Hz)** | Your `arm_esp32_firmware` \+ `arm_gravity.c` (MATLAB codegen) | Keeps gravity comp & safety reflexes below USB/Linux jitter |
| **PC Hardware Interface (200 Hz)** | Custom **C++ `ros2_control` `SystemInterface`** (Humble API) implementing your `arm_usb_protocol` | Byte-exact match to your C++/Python protocol; deterministic 5 ms cycle |
| **Joint Controllers (200 Hz)** | `joint_trajectory_controller` (planned moves) \+ `position_controllers/JointGroupPositionController` (Servo/QP/VLA/Teleop) \+ `gripper_controllers` (or custom action for load readback) | Verified in `ros2_controllers@humble`; add a \~200-line custom controller in Phase 2 if dynamic `kp`/`kd` streaming is needed |
| **Reactive Servoing (50–100 Hz)** | `moveit_servo` (`moveit_ros@humble`, `command_out_type: trajectory_msgs/JointTrajectory` or `Float64MultiArray`) | Remember: call `/servo_node/start_servo` to activate; supports collision & singularity scaling |
| **Motion Planning & Smoothing** | `moveit2@humble` (OMPL \+ Pilz) \+ `TOTG` / `ruckig_traj_smoothing.h` | CPU-only; fits HP ProDesk 600 G4 i5-8500T cleanly |
| **Dual-Arm IK & Bimanual QP** | `ros-humble-pinocchio` (v4.1.0-1) \+ `OSQP` / `qpmad` | Verified binary on Humble; microsecond 12-variable solves |
| **Offline Verification & Design** | MATLAB R2026a (Simscape Multibody, Control, MPC, Embedded Coder) \+ MuJoCo \+ optional Tesseract/Drake offline | Best-of-both-worlds design \+ contact physics validation |

# **5\. Impedance Control Architecture**

## **5.1 Why Joint-Space MIT Impedance Inside the Drive Is the Right Choice**

Each DaMiao QDD motor executes the implicit joint-space impedance law internally at \~20 kHz:

**τ \= kp · (q\_d − q) \+ kd · (q̇\_d − q̇) \+ τ\_ff**

* **Why NOT pure PC-side Cartesian torque control at 200 Hz?** Computing `τ = Jᵀ(K_x · e_x + D_x · ė_x)` on a non-RT PC over a 200 Hz USB link introduces 5–10 ms transport/scheduling lag into the stiffness loop, causing chatter or instability on stiff contacts. Keeping `kp` and `kd` inside the DaMiao drive preserves passivity and smooth compliance even if the PC hiccups.  
* **Never Cascade Two PD Loops:** Do not run a 200 Hz software PD loop on the Torso PC on top of the drive's MIT PD loop. The Torso PC's job is **smooth reference generation** (`q_d`, `q̇_d`, stiffness mode, and optional high-speed dynamic feedforward), not joint stabilization.

## **5.2 DaMiao-Safe Starting Gains (Verify on Single-Joint Bench First\!)**

Respecting DaMiao's hardware limits (`kp ∈ [0, 500]`, `kd ∈ [0, 5]`) and collaborative human-safety guidelines (ISO/TS 15066 — keep shoulder stiffness modest in shared spaces):

| Joint Group | Starting kp (Nm/rad) | Starting kd (Nms/rad) — Max 5.0 | Behavioral Role |
| :---- | :---- | :---- | :---- |
| **Shoulder Pitch / Roll** | 60–150 (test low first: 20–40) | 2.0–4.5 | Supports full arm inertia; keep compliant for human safety |
| **Shoulder Yaw** | 40–100 | 1.5–3.5 | Lower effective inertia than shoulder pitch |
| **Elbow Pitch** | 30–80 | 1.0–3.0 | Mid-chain compliance |
| **Wrist Pitch / Roll** | 10–30 | 0.4–1.5 | Light distal inertia; prevents high-frequency wrist buzz |

*Important Tuning Note:* Because DaMiao caps `kd ≤ 5.0`, heavy shoulder loads with high `kp` can become underdamped if you push `kp` too high. Tune `kp` and `kd` **with the actual gripper and representative payload mounted**—never finalize gains on a bare arm.

## **5.3 On-MCU Gravity Compensation (400 Hz on Arm ESP32)**

If gravity torque `τ_g(q)` is streamed from the Torso PC at 200 Hz and the PC stalls, the ESP32 holds a stale torque vector that becomes actively wrong the instant the arm moves.

**Recommended Architecture (MATLAB's Highest-Value Contribution):**

1. Model the 6-DoF arm (including gripper mass/COM) in **MATLAB Simscape Multibody** from CAD.  
2. Compute static gravity torque `τ_g(q)` via Recursive Newton–Euler (`q̇ = q̈ = 0`) across the joint workspace, or derive closed-form analytical gravity equations symbolically.  
3. Generate lightweight C code (`matlabFunction` \+ `codegen` → `arm_gravity.c`) and compile it directly into `arm_esp32_firmware`. Six joints take well under 100 µs on an ESP32-WROOM-32.  
4. At 400 Hz, the Arm ESP32 computes `τ_ff = τ_g(q) + τ_pc_corr` locally. Target residual: **\< 0.3 Nm** across 10 static poses.

## **5.4 Stiffness Profiles & Handling the Missing F/T Sensor**

* **MVP Stiffness Switching (Zero Custom Controller Needed):** Store named gain profiles in ESP32 firmware (`GRAVITY_COMP`: kp=0, kd=0.5; `SOFT_CONTACT`; `FREE_SPACE`; `CARRY_PAYLOAD`) and smoothly ramp `kp`/`kd` over 100–200 ms when the Torso PC selects a profile ID. The PC streams `q_d` via standard `position_controllers` or `joint_trajectory_controller`.  
* **Phase 2 Custom `ros2_control` Impedance Controller:** If VLA or task skills require continuous variable stiffness per joint, write a \~200-line C++ `ControllerInterface` plugin exposing custom URDF command interfaces (`kp`, `kd`, `tau_ff`) alongside `position` and `velocity`.  
* **Adding Contact Awareness Without an F/T Sensor:** Technically, joint-space MIT without force sensing is *stiffness control \+ gravity compensation*. To achieve genuine contact detection, collision reaction, or compliant guarding without buying a wrist F/T sensor, implement a **De Luca Generalized Momentum External-Torque Observer** at 200 Hz on the Torso PC using Pinocchio (`M(q)`, `C(q, q̇)`, `g(q)`) and DaMiao current-derived torque feedback. If you later mount a wrist F/T sensor, community packages like [FZI cartesian\_controllers](https://github.com/fzi-forschungszentrum-informatik/cartesian_controllers) (ROS 2 Humble compatible) provide `cartesian_compliance_controller` and `cartesian_force_controller` out of the box.

# **6\. Bimanual Control & MoveIt 2 Dual-Arm Capabilities**

## **6.1 Direct Answer: Does MoveIt 2 Support Dual-Arm Control?**

**Partially—yes for modeling, collision checking, and independent/joint-synced moves; NO for true coupled bimanual manipulation.**

| Capability | Supported in MoveIt 2 Humble? | Details & Practical Workaround |
| :---- | :---- | :---- |
| Two arms in one URDF/SRDF | **Yes** | Define `left_arm`, `right_arm`, grippers, and an optional combined `both_arms` subgroup |
| Cross-arm & torso self-collision checking | **Yes** | Single `PlanningScene` checks collisions between left arm, right arm, torso, and world |
| Independent arm planning & execution | **Yes** | Separate `MoveGroupInterface` calls routed to `left_arm_controller` & `right_arm_controller` |
| Synchronized joint-space moves (`both_arms` group) | **Yes (limited)** | Plans in 12-DoF joint space, but OMPL is slower and cannot enforce rigid hand-to-hand pose constraints |
| Multi-stage sequential bimanual tasks | **Yes (via MTC)** | Use **MoveIt Task Constructor** (`moveit_task_constructor`) for structured handoffs & pick-place sequences |
| Official MoveIt 2 Humble dual-arm tutorial | **No** | That tutorial was MoveIt 1 (ROS 1); Humble has no dedicated multi-arm tutorial |
| Single-call dual-arm IK | **No** | MoveIt's `KinematicsBase` solves one kinematic chain/group at a time |
| Rigid relative-pose constraint (e.g., carrying a tray/box) | **No** | Neither OMPL nor MoveIt Servo natively maintains a hard SE(3) relative transform between two end-effectors |

## **6.2 The Two-Regime Bimanual Strategy for Your Robot**

**1\. Runtime Bimanual Layer (100–200 Hz on Torso PC) — Pinocchio \+ OSQP Task-Space QP:**  
For reactive dual-arm tracking (VLA emitting two end-effector poses, bimanual teleop, or carrying an object with both hands), formulate a 12-variable Quadratic Program solved in microseconds by OSQP/qpmad:

* **Minimize:** `w_L · ‖J_L · q̇ − v_L‖² + w_R · ‖J_R · q̇ − v_R‖² + w_rel · ‖J_rel · q̇ − v_rel‖² + w_reg · ‖q̇‖²`  
* **Subject to:** Joint velocity limits (`q̇_min ≤ q̇ ≤ q̇_max`), joint position limit barriers, and linearized self-collision half-space constraints between left/right forearm capsules and torso.  
* When arms operate independently, set `w_rel = 0`. When carrying a rigid object with both hands, activate the 6-row `J_rel` relative-pose task (`v_rel = 0` or desired relative twist) and soften joint stiffness slightly so minor kinematic calibration errors don't build huge internal squeeze forces\!

**2\. Offline / Cluttered Coupled Trajectory Planning (Optional):**

* **Tesseract (ROS-Industrial, TrajOpt \+ OMPL):** Runs on CPU, ROS 2 compatible, supports true multi-manipulator planning in one scene graph.  
* **Drake (MIT/TRI):** Best-in-class mathematical formulation (`RelativePoseConstraint`, Graphs of Convex Sets) for offline verification and thesis ground truth—keep offline since `drake_ros` targets Jazzy, not Humble.  
* **Exclude cuRobo:** Requires NVIDIA CUDA GPU; cannot run on Torso Mini PC.

**Critical Bimanual Safety Rule:** Because bimanual coupling lives on the Torso PC at 200 Hz, a PC hang or USB dropout on one arm would break the coupled constraint while the other arm keeps moving. Before deploying coupled carrying, implement a cross-arm fault rule: if either Arm ESP32 faults or the QP misses N cycles, both arms immediately transition to a coordinated safe hold / low-stiffness fade.

# **7\. Teleoperation & Future VLA Integration Architecture**

A major advantage of building a clean layered pipeline now is that MoveIt 2, Teleoperation, and VLA Policies all plug into the exact same 200 Hz ros2\_control \+ ESP32 impedance backend through a **Mode & Command Arbiter** node.

## **7.1 Unified Command Flow (One Backend, Four Command Sources)**

```
[1. MoveIt 2 Planner]  [2. Local Teleop]  [3. Remote 4G Teleop]  [4. VLA Laptop (.13)]
         │                     │                     │                     │
         └─────────────────────┴──────────┬──────────┴─────────────────────┘
                                          ▼
                   [ Torso PC Mode & Command Arbiter (FSM) ]
                   (Only ONE active source; enforces limits,
                    dead-man watchdogs & smooth mode blends)
                                          │
              ┌───────────────────────────┴───────────────────────────┐
              ▼                                                       ▼
   Planned Moves (JTC)                                  Streaming / Reactive (200 Hz)
 (FollowJointTrajectory)                      (Position Controller / Pinocchio Dual-Arm QP)
              └───────────────────────────┬───────────────────────────┘
                                          ▼
                   [ ros2_control C++ Hardware Interface (200 Hz) ]
                                          ▼
              [ Arm-L & Arm-R ESP32s (400 Hz CAN + Gravity + Reflexes) ]
                                          ▼
                 [ 12× DaMiao QDD Drives (~20 kHz MIT Impedance) ]
```

## **7.2 Teleoperation Architecture (Two Distinct Regimes)**

| Aspect | Local LAN Teleoperation (\< 1 ms RTT) | Remote Home Teleoperation over 4G WireGuard VPN (\~65 ms RTT, 1% loss) |
| :---- | :---- | :---- |
| **Best Use Cases** | Dextrous bimanual manipulation, **collecting VLA / ACT training demonstrations**, live lab debugging | Supervised remote operation from another home |
| **Input Devices** | Dual VR controllers (Meta Quest / WebXR), SpaceMouse, gamepad, or low-cost kinematic leader arms (ALOHA / SO-100 style) | Remote PC / App sending 1-Time ACKed Goals OR Heartbeat Velocity/Pose Teleop |
| **Control Path** | Leader joint targets → direct 200 Hz `position_controllers` (with velocity/accel clamp); OR VR 6-DoF EE delta poses → Pinocchio Dual-Arm QP / `moveit_servo` (50–100 Hz) | **Mode A (Safest):** 1-time ACKed high-level target pose → MoveIt 2 plans locally on Torso PC. **Mode B (Continuous):** Heartbeat commands at **≥ 16.7 Hz** (60 ms period) → rate-limited `moveit_servo` |
| **Essential Ergonomics & Safety** | Physical/button **clutch** (motion only while held), motion scaling (0.25×–1.0×), workspace bounding box, smooth gripper trigger mapping | **Mandatory Arm WAN Dead-Man Watchdog** (mirroring your Base PC's 300 ms watchdog; halt/hold arm smoothly on 4G dropout; never stream raw torque over 4G) |

## **7.3 Future VLA & Imitation Learning Integration (VLA Laptop `.13` on 2.5GbE LAN)**

Your Rev 5 networking architecture is already well-suited for modern bimanual policies (e.g., **ACT / Diffusion Policy via HuggingFace LeRobot**, **OpenVLA**, **Octo**, or π0):

* **Respect the Edge Isolation Rule:** Jetson Orin Nano (`.10`) sends compressed RGB streams (1–2 Mbps) over the 1GbE/2.5GbE LAN to the VLA Laptop (`.13`); Torso PC (`.11`) publishes `/joint_states` \+ gripper states at 50–200 Hz. Raw RGB-D never leaves the Jetson, and VLA traffic never crosses 4G.  
* **Action Chunking \+ Temporal Ensembling (Bypassing MoveIt's Planner):** Modern manipulation policies run inference at 5–30 Hz and predict an **Action Chunk** (e.g., next 16–50 future joint targets or EE deltas at 20–50 Hz). Applying **Temporal Ensembling** (exponentially weighted averaging of overlapping chunks) removes policy jitter. Stream the resulting joint targets directly to `ros2_control` (`joint_trajectory_controller` or `position_controllers` at 200 Hz via interpolation) rather than invoking MoveIt's slow RRT planner—while keeping workspace bounds, self-collision guards, and drive-level MIT impedance active so minor policy errors result in gentle compliant contact instead of crashes\!  
* **Teleop-to-VLA Data Pipeline (Build Once, Reuse Twice):** When implementing Local LAN Teleop, add a synchronized logger recording **50 Hz `/joint_states` (12 arm joints \+ 2 grippers), commanded actions, and timestamped compressed RGB frames** (ROS 2 bag → LeRobot/HDF5 dataset format). Collecting \~50 clean, consistent bimanual demonstrations per task immediately unlocks ACT imitation learning on your VLA Laptop GPU.

# **8\. Simulation & Engineering Tooling Split (MATLAB vs. MuJoCo vs. ROS 2\)**

**One-Line Rule:** MATLAB is a control-engineering tool that happens to simulate; MuJoCo is a fast contact-physics simulator that does not design controllers; ROS 2 is your runtime integration bus.

| Capability | MATLAB R2026a (Full Suite) | MuJoCo (Python / C) | ROS 2 Humble (Torso PC) |
| :---- | :---- | :---- | :---- |
| **Best Role in This Project** | Modeling, system ID, gain synthesis, **C codegen (`arm_gravity.c`)**, thesis plots | **Fast contact-rich grasping, compliance stress tests**, RL / VLA policy sim | Live hardware runtime, planning, teleop, system integration |
| **Kinematics & Dynamics** | `rigidBodyTree`, `importrobot`, Simscape Multibody from CAD | MJCF XML, `mj_kinematics`, `mj_jac`, `mujoco_menagerie`, `mink` | URDF/SRDF, MoveIt 2, Pinocchio (v4.1.0) |
| **Contact & Friction Physics** | Slow, stiff, solver-fragile in Simscape Multibody | **Best-in-class** soft convex contact solver (\~10⁵ steps/s) | N/A (real world or Gazebo/MuJoCo bridge) |
| **Control Design & Analysis** | **Full suite:** `lqr`, `pidtune`, `systune`, `mpc`, `nlgreyest`, linearization | **None** — must hand-code math in Python | Executes tuned controllers |
| **Embedded Code Generation** | **Yes** — Embedded Coder / `codegen` → C for Arm ESP32 | **No** | N/A |
| **Hard Limitations** | Poor for large-scale contact manipulation & modern Python ML/RL | No control synthesis, no motor electrical model, no embedded deployment | Non-RT Ubuntu kernel by default (safe because ESP32 holds 400 Hz loop) |

**Recommended Hybrid Workflow:** Use **MATLAB/Simscape** to derive and generate `arm_gravity.c` plus starting impedance/observer parameters → validate contact & bimanual compliance in **MuJoCo** (co-simulated with Python/Pinocchio) → deploy to **ROS 2 Humble \+ your existing `phase2_e2e_mock_sim.py` / host firmware test suite** before powering real motors.

# **9\. Safety Architecture, Failure Modes & Commissioning Roadmap**

## **9.1 4-Tier Safety Architecture**

| Tier | Location | What It Monitors | Reaction | Latency |
| :---- | :---- | :---- | :---- | :---- |
| **T0 — Drive** | DaMiao QDD | Over-current, over-temp, over-speed, encoder fault, **CAN Register 9 `TIMEOUT` (`LOST_COMM 0xD`)** | Disable motor immediately | 10–100 ms |
| **T1 — MCU** | Arm-L / Arm-R ESP32 (400 Hz) | USB frame timeout, joint soft limits, velocity/torque limits, 3-miss CAN reply watchdog, IMU tilt, gripper stall | Disable all 6 arm motors, **keep gripper torque enabled** (prevents dropping objects), latch fault | ≤ 10 ms |
| **T2 — PC Supervisor** | Torso Mini PC (200 Hz) | Trajectory deviation, workspace bounds, singularity proximity, NaN/Inf check, USB health, **Arm 4G WAN Dead-Man Watchdog**, bimanual fault sync | Transition FSM: Active → `HOLD` → `GRAVITY_COMP` → `DISABLED` | 5–50 ms |
| **T3 — Hardware** | Physical Wiring / PDB | Physical Normally-Closed (NC) E-Stop mushroom button | **Hard-cuts motor power contactor** (never rely on USB disable as an E-Stop\!) | \< 5 ms |

**Mandatory Mode State Machine (Synchronized Between Torso PC & ESP32):**  
`DISABLED` → `ENABLED_HOLD` → `GRAVITY_COMP` → `JOINT_IMPEDANCE` → (`TRAJECTORY` \| `SERVO` \| `BIMANUAL_QP` \| `TELEOP` \| `VLA`) → `FAULT_LATCHED` → `EXPLICIT_RECOVER` (faults never auto-clear; require operator acknowledge \+ smooth ramp).

## **9.2 Key Failure Modes & Mitigations**

| Failure Mode | System Impact | Detection | Mitigation |
| :---- | :---- | :---- | :---- |
| **USB unplug / PC crash** | Stale targets from PC | ESP32 USB frame timeout | Disable all 6 motors (already tested in firmware); hold gripper |
| **Single CAN cable cut** | 1 motor stops replying | 3-miss CAN reply watchdog | Disable all 6 motors immediately (already tested) |
| **Controller outputs NaN / Inf** | Violent motor jump | Finite-number guard on **both** PC and ESP32 | Reject frame, hold last safe state, latch fault |
| **2-DoF Wrist Singularity** | Joint velocity spikes (`J⁻¹` blows up) | Manipulability index threshold | Damped Least Squares (DLS) \+ velocity clamp \+ warning |
| **Cross-Arm / Torso Self-Collision** | Arms collide with each other or chassis | MoveIt PlanningScene \+ QP capsule half-spaces | Abort trajectory / zero inward normal velocity |
| **4G Dropout During Remote Teleop** | Frozen or runaway arm motion | Missing heartbeat (\> 300 ms) | Dedicated Arm WAN Dead-Man Watchdog → smooth decelerate to `HOLD` |
| **Power Sag / Brownout** | ESP32 or DaMiao unexpected reset | PDB ESP32 ADC voltage telemetry (50 Hz) | Pre-warning to Torso PC; graceful park \+ disable before brownout threshold |
| **One Arm Faults During Bimanual Carry** | Unbalanced drop or internal wrench spike | Torso PC cross-arm status monitor | Simultaneously transition both arms to safe `HOLD` / controlled compliant fade |

## **9.3 Phased Commissioning Roadmap (Build & Test Order)**

Do not skip Phase 1—catching a motor sign error or wrong torque constant on a single bench motor takes 10 minutes; catching it during dual-arm testing costs weeks.

| Phase | Milestone | Concrete Verification / Exit Criterion |
| :---- | :---- | :---- |
| **P0 — Digital Twin & Docs** | Unified dual-arm URDF/SRDF (fix MoveIt-on-Jetson doc bug), Simscape & MuJoCo twins | Simulated gravity torques match analytical hand calculation within **\< 5%** |
| **P1 — Single-Joint Bench** | 1 DaMiao motor on CAN \+ ESP32: verify zero offset, sign, `kp`/`kd ∈ [0, 5]`, torque constant, Register 9 timeout | Commanded vs. reported torque within **10%**; clean step response & fault latch |
| **P2 — Single-Arm Gravity Comp** | Flash MATLAB-generated `arm_gravity.c` to Arm ESP32; static hand-push test across workspace | Static torque residual **\< 0.3 Nm** across 10 poses; zero drift over 10 min |
| **P3 — Single-Arm Impedance** | Tune `GRAVITY_COMP`, `SOFT_CONTACT`, `FREE_SPACE` profiles with gripper \+ payload mounted; foam contact test | Zero oscillation; repeatable contact force regulation **±2 N** |
| **P4 — ROS 2 Humble & MoveIt 2** | C++ Humble `hardware_interface` (200 Hz, udev rules, isolated core) \+ JTC \+ Ruckig \+ MoveIt 2 planning | Joint tracking RMSE **\< 0.01 rad** (0.5 Hz sine); Cartesian repeatability **\< 5 mm / 2°** |
| **P5 — Dual-Arm 200 Hz Stress Test** | Both Arm-L and Arm-R running simultaneously on separate rear USB root ports | 200 Hz loop jitter **p99 \< 1 ms**; zero dropped CRC frames over 30 min |
| **P6 — Bimanual QP & Observer** | Pinocchio \+ OSQP 12-DoF dual-arm controller (relative-pose task \+ self-collision) \+ De Luca momentum observer | Bimanual relative-pose error **\< 5 mm / 2°**; reliable contact collision detection |
| **P7 — Local Teleop & VLA Readiness** | Local VR/leader-arm teleop via Servo/QP \+ 50 Hz synchronized dataset recorder → first ACT policy test on VLA Laptop (.13) | Smooth zero-jerk teleop; first end-to-end learned pick/place trial with impedance absorbing contact |
| **P8 — Remote 4G Teleop** | WireGuard VPN ACKed goals \+ ≥16.7 Hz heartbeat teleop with Arm WAN Dead-Man Watchdog | Zero unsafe states over 1 hour of simulated/real 4G packet loss & dropouts |

## **9.4 Eight Common Pitfalls to Avoid**

1. **Exceeding DaMiao's `kd ≤ 5.0` MIT limit** by blindly copying textbook impedance gains into CAN packing code.  
2. **Running gravity compensation on the Torso PC instead of the Arm ESP32**, turning Linux scheduling jitter into arm tremor.  
3. **Copying Jazzy/Rolling `ros2_control` tutorials onto ROS 2 Humble** (`set_state()` / `HardwareComponentInterfaceParams` will not compile).  
4. **Assuming MoveIt 2 handles torque, impedance, or rigid bimanual coupling**—use MoveIt for planning/collision, Pinocchio+OSQP for bimanual control, and DaMiao+ESP32 for impedance.  
5. **Treating a 6-DoF arm (with 2-DoF wrist) as redundant**—there is no runtime nullspace; handle singularities with DLS.  
6. **Tuning `kp`/`kd` on a bare arm** before mounting the gripper and realistic payload.  
7. **Skipping a hardwired NC E-Stop contactor** and relying on USB software disable frames.  
8. **Letting a VLA or 4G teleop link try to close a fast contact-force loop** instead of issuing setpoints into your drive-level impedance layer.

