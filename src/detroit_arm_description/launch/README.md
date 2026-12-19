# detroit_arm_description Launch Files

This directory contains the launch files for visualising and simulating the
`detroit_arm_description` package in ROS 2 Humble.

---

## Files in this folder

| File | Description |
| :-- | :-- |
| `display.launch.py` | RViz2 visualisation with robot_state_publisher + joint_state_publisher[_gui] + RViz2 |
| `gazebo.launch.py` | Gazebo Fortress (ign gazebo) + spawn + /clock bridge |
| `__pycache__/` | Ignore (Python bytecode cache) |

---

## Documentation

- [`../README.md`](../README.md) — Package-level README with installation, build,
  run commands and verification steps.
- [`docs/URDF_WORKFLOW.md`](../docs/URDF_WORKFLOW.md) — Step-by-step URDF rebuild
  & verification workflow and troubleshooting.
- [`docs/KINEMATICS_AND_FRAMES.md`](../docs/KINEMATICS_AND_FRAMES.md) — Kinematic
  tree, link frames, REP-199 split, REP-103 base frame, joint table.
- [`docs/CALIBRATION_AND_LIMITS.md`](../docs/CALIBRATION_AND_LIMITS.md) — Joint
  position/effort/velocity limits, CAD contact sweep, straight-zero reference.

---

## Helper scripts (scripts/ folder)

| Script | Purpose |
| :-- | :-- |
| `verify_description.py` | Full URDF verification (6 check categories, random collision sampling) |
| `derive_joint_limits.py` | Single-joint CAD self-contact sweep for position limits |
| `solve_straight_zero.py` | Solves the straight pose and prints `origin rpy` offsets to bake |
| `generate_collision_meshes.py` | Regenerates decimated low-poly collision STLs via VTK |
| `urdf_common.py` | Shared URDF/xacro parsing, Pinocchio, and STL utilities |

See [`../scripts/README.md`](../scripts/README.md) for detailed script usage.

---

## `display.launch.py`

Visualises the robot in RViz2. It expands the xacro URDF, publishes it on
`/robot_description`, and optionally drives the joints with the joint_state_publisher
GUI (sliders) or with the plain joint_state_publisher (zero configuration).

### Launch arguments

| Argument | Default | Description |
| :-- | :-- | :-- |
| `urdf` | `detroit_arm_assembly` | Xacro filename without extension (e.g. `detroit_arm_assembly` or `detroit_dual_arm`). The launch appends `.urdf.xacro` automatically. |
| `gui` | `true` | Use `joint_state_publisher_gui` (sliders) instead of `joint_state_publisher` (zeros only). If the package is not installed, a warning is logged and the URDF is still published. |
| `rviz` | `true` | Start RViz2 with the appropriate config (`display_arm.rviz` for single arm, `display_dual_arm.rviz` for dual arm). |

### Common usage

```bash
# RViz2 + joint sliders (single arm)
ros2 launch detroit_arm_description display.launch.py

# RViz2 + joint sliders (dual arm)
ros2 launch detroit_arm_description display.launch.py urdf:=detroit_dual_arm

# Headless URDF check (robot_state_publisher only)
ros2 launch detroit_arm_description display.launch.py gui:=false rviz:=false
```

---

## `gazebo.launch.py`

Spawns the robot model in Gazebo Fortress using `ros_gz_sim`. It expands the
xacro URDF, publishes `/robot_description` with `use_sim_time: True`, and
bridges the `/clock` topic from Gazebo to ROS 2.

### Key feature: `fix_to_world`

By default (`fix_to_world:=true`), the launch injects a Gazebo-only
`world` → root-link `fixed` joint into a temporary URDF. This anchors the arm
to the Gazebo world so the arm does not fall into the ground plane (unfixed
triangle-mesh collisions at `z=0` can stall DART contact resolution). Your
canonical URDF and `/robot_description` are **not** modified.

### Launch arguments

| Argument | Default | Description |
| :-- | :-- | :-- |
| `urdf` | `detroit_arm_assembly` | Xacro filename without extension (appends `.urdf.xacro` automatically). |
| `gz_args` | `-r -v 4 empty.sdf` | Argument string handed to `gz sim` (use a full path to load your own world file). |
| `entity_name` | `detroit_arm` | Name of the spawned model in Gazebo. |
| `fix_to_world` | `true` | Anchor the root link to Gazebo `world` via a fixed joint so the arm does not fall into the ground plane. |
| `x` | `0.0` | Spawn X position (m). |
| `y` | `0.0` | Spawn Y position (m). |
| `z` | `1.0` | Spawn Z position (m). When `fix_to_world` is `true`, this sets the height of the arm above the ground plane. |

### Common usage

```bash
# Gazebo Fortress (single arm, anchored at z:=1.0 by default)
ros2 launch detroit_arm_description gazebo.launch.py

# Gazebo Fortress (dual arm)
ros2 launch detroit_arm_description gazebo.launch.py urdf:=detroit_dual_arm

# Gazebo Fortress (headless server)
ros2 launch detroit_arm_description gazebo.launch.py gz_args:='-r -s -v 4 empty.sdf'
```

---

## Package-level README.md

The package-level [`README.md`](../README.md) contains:

- Installation and dependency instructions (`scripts/install_dependencies.sh`)
- Build commands (`colcon build --packages-select detroit_arm_description`)
- Run examples for both `display.launch.py` and `gazebo.launch.py`
- Verification steps (`verify_description.py`, `derive_joint_limits.py`)
- Current verified state and remaining hardware work
- Troubleshooting table

**How to use it:** Read the top-level README for full context, or use the
short command summaries below (extracted from it):

```bash
# Build
colcon build --packages-select detroit_arm_description --symlink-install
source install/setup.bash

# RViz2 + joint sliders (single arm)
ros2 launch detroit_arm_description display.launch.py

# Gazebo Fortress (single arm, anchored at z=1.0)
ros2 launch detroit_arm_description gazebo.launch.py
```