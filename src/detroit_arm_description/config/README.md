# Detroit Arm Description — Config Reference

**Package:** `detroit_arm_description`  
**Path:** `src/detroit_arm_description/config/`

This README lists and describes all files in the config folder, and references relevant documentation, scripts, and launch files from the broader package.

---

## Files in this folder

| File | Description |
| :-- | :-- |
| `joint_names_detroit_arm.yaml` | Lists the joint names in chain order for the Detroit arm. This is used by URDF/xacro processing, verification scripts, and MoveIt configuration to ensure joint names are consistent across the description. |
| `display_arm.rviz` | RViz2 configuration for visualizing a **single arm**. Loads the robot model, sets the fixed frame to `arm_base_link`, and arranges the view for the arm + gripper. |
| `display_dual_arm.rviz` | RViz2 configuration for visualizing a **dual (two-arm) setup**. Loads the dual-arm URDF, sets up both left and right arm views in a split or tiled layout, and coordinates the fixed frames for both arms under a shared torso. |

---

## Documentation

| Document | Path | Description |
| :-- | :-- | :-- |
| **URDF Workflow** | [`docs/URDF_WORKFLOW.md`](../docs/URDF_WORKFLOW.md) | Step-by-step guide for rebuilding and verifying the URDF. Covers CAD import, joint naming conventions, root link repair, mimic finger repair, straight-zero rebasing, collision mesh regeneration, joint limit derivation, and verification. |
| **Kinematics & Frames** | [`docs/KINEMATICS_AND_FRAMES.md`](../docs/KINEMATICS_AND_FRAMES.md) | Detailed kinematic tree, link frame definitions, REP-199 arm/gripper split, global REP-103 frame, joint naming convention (Roll/Pitch/Yaw), and joint tables for both single and dual-arm configurations. |

*Quick links:*  
- URDF workflow: `docs/URDF_WORKFLOW.md`  
- Kinematics & frames: `docs/KINEMATICS_AND_FRAMES.md`

---

## Scripts (for URDF maintenance and verification)

| Script | Path | Purpose |
| :-- | :-- | :-- |
| `verify_description.py` | [`scripts/verify_description.py`](../scripts/verify_description.py) | Runs a suite of checks on the expanded URDF: parses structure and limits, verifies REP-199 interface frames (`flange`, `tool0`, `gripper_base`, fingers, `gripper_tcp`), checks straight-zero collinearity (`u`, `f`, `g` axes), validates mimic finger geometry, checks collisions at `q = 0`, and random sampling inside limits. |
| `derive_joint_limits.py` | [`scripts/derive_joint_limits.py`](../scripts/derive_joint_limits.py) | Sweeps each non-mimic joint against collision meshes to find first CAD self-contact boundaries. Reports geometric position limits (not mechanical hard stops) for all joints, useful when setting `<limit>` values in the URDF. |
| `solve_straight_zero.py` | [`scripts/solve_straight_zero.py`](../scripts/solve_straight_zero.py) | Solves the straight-arm reference pose by holding an eyeballed pose and optimizing selected arm joints (`elbow_pitch_joint`, `wrist_pitch_joint`) so that the upper-arm axis `u`, forearm axis `f`, and gripper approach axis `g` are collinear. Prints the rotation offsets (`theta_i`) and new origin `rpy` values to bake into the URDF joint origins. |
| `generate_collision_meshes.py` | [`scripts/generate_collision_meshes.py`](../scripts/generate_collision_meshes.py) | Reads detailed visual STL meshes and generates low-poly collision STL meshes (`meshes/collision/*.STL`) using VTK quadric decimation with volume preservation. Visual meshes remain untouched; only `<collision>` blocks in the xacro point at these generated meshes. |

*Quick usage (from workspace root, ROS 2 sourced):*
```bash
python3 src/detroit_arm_description/scripts/verify_description.py
python3 src/detroit_arm_description/scripts/derive_joint_limits.py
python3 src/detroit_arm_description/scripts/solve_straight_zero.py
python3 src/detroit_arm_description/scripts/generate_collision_meshes.py
```

---

## Launch files

| Launch file | Path | Description |
| :-- | :-- | :-- |
| `display.launch.py` | [`launch/display.launch.py`](../launch/display.launch.py) | Launches RViz2 to visualize the arm. Automatically selects `config/display_arm.rviz` for the single‑arm URDF (`detroit_arm_assembly`) or `config/display_dual_arm.rviz` for the dual‑arm URDF (`detroit_dual_arm`). Also optionally starts `joint_state_publisher_gui` (sliders) or `joint_state_publisher` (zeros only).<br>Usage:<br>`ros2 launch detroit_arm_description display.launch.py`<br>`ros2 launch detroit_arm_description display.launch.py urdf:=detroit_dual_arm` |
| `gazebo.launch.py` | [`launch/gazebo.launch.py`](../launch/gazebo.launch.py) | Spawns the arm model in Gazebo Sim using `ros_gz_sim`. Supports both single‑arm and dual‑arm URDFs. By default anchors the model to the Gazebo `world` frame via a fixed joint (`fix_to_world:=true`) at height `z=1.0` so the arm hangs above the ground plane. Also publishes `/clock` via `ros_gz_bridge`.<br>Usage:<br>`ros2 launch detroit_arm_description gazebo.launch.py`<br>`ros2 launch detroit_arm_description gazebo.launch.py urdf:=detroit_dual_arm` |

*Example launch commands (from workspace root):*
```bash
ros2 launch detroit_arm_description display.launch.py
ros2 launch detroit_arm_description gazebo.launch.py gz_args:='-r -s -v 4 empty.sdf'
```

---

## RViz configurations

| Config file | Purpose |
| :-- | :-- |
| `display_arm.rviz` | RViz2 config for **single arm** visualization. Sets the Fixed Frame to `arm_base_link`, loads the robot model from `/robot_description`, and positions the view for optimal arm + gripper inspection. Used by `display.launch.py` when the `detroit_arm_assembly` URDF is loaded. |
| `display_dual_arm.rviz` | RViz2 config for **dual arm** visualization. Sets up two panes (left and right) or a tiled layout showing both arms under the shared `torso_base` frame. The Fixed Frame is typically `torso_base` or `arm_base_link` depending on the configuration. Used by `display.launch.py` when the `detroit_dual_arm` URDF is loaded (detected automatically via the `urdf` launch argument containing `dual_arm`). |

*Both configs are selected automatically by `_get_rviz_config_path()` in `display.launch.py` — no manual config selection is needed when launching.*

---

## Usage notes

- The config folder is installed alongside `urdf/`, `launch/`, `meshes/`, `scripts/`, and `docs/` into the ROS 2 package share directory.
- When adding new joints, links, or mesh files, update `joint_names_detroit_arm.yaml` and ensure consistency with `URDF_WORKFLOW.md` and `KINEMATICS_AND_FRAMES.md`.
- After modifying the URDF or collision meshes, run the verification/derivation scripts to validate the changes.
- The launch files auto-detect single vs. dual arm based on the `urdf` argument; the RViz config adjusts accordingly.