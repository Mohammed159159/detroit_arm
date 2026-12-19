# detroit_arm_description

ROS 2 Humble description package for the **detroit** dual-arm semi-humanoid robot
(2 × 6-DoF DaMiao/ROBSTRIDE arms + 2 × DM-J6216P-driven grippers).

- **Target platform:** Ubuntu 22.04 LTS, ROS 2 Humble, MoveIt 2, Gazebo Fortress (`ign gazebo`), CycloneDDS.
- **Zero pose (`q = 0`):** straight arm + open gripper (see [`CALIBRATION_AND_LIMITS.md`](docs/CALIBRATION_AND_LIMITS.md#straight-zero-reference-q--0-open-gripper)).
- **Assemblies:** single-arm (`detroit_arm_assembly.urdf.xacro`) and dual-arm (`detroit_dual_arm.urdf.xacro`, left arm uses `flip_shoulder="true"` on the same STLs).

---

## Documentation

| Document | Contents |
| :-- | :-- |
| [`docs/KINEMATICS_AND_FRAMES.md`](docs/KINEMATICS_AND_FRAMES.md) | Kinematic tree, link frames, REP-199 split, REP-103 base frame, joint table, RPY naming, `arm_mount_link` mounting, SolidWorks renames |
| [`docs/CALIBRATION_AND_LIMITS.md`](docs/CALIBRATION_AND_LIMITS.md) | Joint position/effort/velocity limits, CAD contact sweep, motor ratings, straight-zero rebase, mimic finger, collision meshes |
| [`docs/URDF_WORKFLOW.md`](docs/URDF_WORKFLOW.md) | Step-by-step URDF rebuild & verification workflow and troubleshooting |
| [`docs/Dual-Arm Semi-Humanoid Control Architecture & Framework Master Guide.md`](../../docs/Dual-Arm%20Semi-Humanoid%20Control%20Architecture%20%26%20Framework%20Master%20Guide.md) | Full control architecture reference |
| [`docs/Semi-Humanoid Dual-Arm Control_ Master Architecture, Pipeline & Study Guide.md`](../../docs/Semi-Humanoid%20Dual-Arm%20Control_%20Master%20Architecture%2C%20Pipeline%20%26%20Study%20Guide.md) | Control pipeline & study guide |

---

## Package layout

```text
detroit_arm_description/
├── CMakeLists.txt
├── package.xml
├── README.md
├── docs/
│   └── URDF_WORKFLOW.md                # step-by-step rebuild / verification workflow
├── scripts/
│   ├── urdf_common.py                  # shared URDF/xacro/Pinocchio/STL helpers
│   ├── verify_description.py           # REP-199, straight-zero, mimic & collision checks
│   ├── derive_joint_limits.py          # CAD self-contact sweep for position limits
│   ├── solve_straight_zero.py          # solve + print zero-rebase offsets
│   └── generate_collision_meshes.py    # VTK decimation of visual STLs
├── config/
│   ├── display_arm.rviz                # RViz2 config (single arm) used by display.launch.py
│   ├── display_dual_arm.rviz           # RViz2 config (dual arm) used by display.launch.py
│   └── joint_names_detroit_arm.yaml    # joint names in chain order
├── launch/
│   ├── display.launch.py               # robot_state_publisher + joint_state_publisher[_gui] + RViz2
│   └── gazebo.launch.py                # Gazebo Fortress (ign gazebo) + spawn + /clock bridge
├── meshes/
│   ├── *.STL                           # detailed visual STLs (9 files)
│   └── collision/*_collision.STL       # low-poly collision STLs (9 files)
└── urdf/
    ├── detroit_arm.urdf.xacro          # 6-DoF arm macro + flange/tool0
    ├── detroit_gripper.urdf.xacro      # swappable two-finger gripper macro
    ├── detroit_arm_assembly.urdf.xacro # single-arm assembly
    └── detroit_dual_arm.urdf.xacro     # dual-arm assembly (torso_base + left_ + right_)
```

---

## Dependencies

Install ROS 2 / Python dependencies on Ubuntu 22.04 + Humble:

```bash
# from the workspace root: arm/
bash scripts/install_dependencies.sh --check   # show what is missing
bash scripts/install_dependencies.sh           # apt install + CycloneDDS env
```

Recommended RMW (use the same RMW in every terminal/launch):

```bash
sudo apt install ros-humble-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

If `ign gazebo` is missing:

```bash
sudo apt install ignition-fortress
```

---

## Build

```bash
source /opt/ros/humble/setup.bash
cd /home/mohany/Projects/gp/arm
colcon build --packages-select detroit_arm_description --symlink-install
source install/setup.bash
```

---

## Run

```bash
# RViz2 + joint sliders (single arm)
ros2 launch detroit_arm_description display.launch.py

# RViz2 + joint sliders (dual arm)
ros2 launch detroit_arm_description display.launch.py urdf:=detroit_dual_arm

# Headless URDF check (robot_state_publisher only)
ros2 launch detroit_arm_description display.launch.py gui:=false rviz:=false

# Gazebo Fortress (single arm, anchored at z:=1.0 by default)
ros2 launch detroit_arm_description gazebo.launch.py

# Gazebo Fortress (dual arm)
ros2 launch detroit_arm_description gazebo.launch.py urdf:=detroit_dual_arm

# Gazebo Fortress (headless server)
ros2 launch detroit_arm_description gazebo.launch.py gz_args:='-r -s -v 4 empty.sdf'
```

`gazebo.launch.py` exposes `urdf_file`, `gz_args`, `entity_name`, `fix_to_world`
(default `true`), and `x`/`y`/`z` (default `z:=1.0`). When `fix_to_world:=true`,
it injects a Gazebo-only `world` → root-link `fixed` joint into a temporary URDF
so DART does not stall on ground-plane triangle-mesh collisions while leaving your
canonical URDF and `/robot_description` untouched. See
[`docs/URDF_WORKFLOW.md`](docs/URDF_WORKFLOW.md) for verification commands and
troubleshooting.

---

## Verification

```bash
# from the workspace root: arm/
source /opt/ros/humble/setup.bash
python3 src/detroit_arm_description/scripts/verify_description.py --samples 1500
python3 src/detroit_arm_description/scripts/derive_joint_limits.py
```

---

## Pending / next steps

* **MoveIt 2 & `ros2_control`:** add SRDF (with allowed-collision matrix for adjacent links and a bent ready pose, not singular `q = 0`), planner/kinematics configs, `<ros2_control>` block, and `controllers.yaml`.
* **Hardware calibration:** measure true mechanical stops, harness twist limits for the ±90° soft-range joints, torso clearance, encoder zero offsets/signs (`q_new = q_raw - theta_i`), `tool0`/`gripper_tcp` grasp offsets, and finger linkage travel/sign.
* **Safety:** keep commanded motion ≤ **1.0 rad/s** during bring-up and enforce a gripper grasp current/torque cap (the URDF `10 N·m` / `20.9 rad/s` values are bare motor ratings).
* **Torso / head:** replace the placeholder `torso_link` link in `detroit_dual_arm.urdf.xacro` once the torso CAD is finalized.
