# detroit_dual_arm_moveit_config

Unified MoveIt 2 configuration package for the **dual-arm** `detroit_dual_arm` robot (`left_` + `right_` 6-DoF arms and mimic grippers mounted on `torso_link`) on ROS 2 Humble.

- Description package: [`../detroit_arm_description/README.md`](../detroit_arm_description/README.md)
- Single-arm MoveIt config: [`../detroit_arm_moveit_config/README.md`](../detroit_arm_moveit_config/README.md)
- Kinematics & frames: [`../detroit_arm_description/docs/KINEMATICS_AND_FRAMES.md`](../detroit_arm_description/docs/KINEMATICS_AND_FRAMES.md)
- Limits & calibration: [`../detroit_arm_description/docs/CALIBRATION_AND_LIMITS.md`](../detroit_arm_description/docs/CALIBRATION_AND_LIMITS.md)

---

## Configuration overview

| File | Purpose |
| :-- | :-- |
| `config/detroit_dual_arm.urdf.xacro` | Wraps `detroit_arm_description/urdf/detroit_dual_arm.urdf.xacro` (root link `torso_link`; `left_` arm uses `flip_shoulder="true"`). Accepts `use_sim` (default `false`), `effort_mode` (default `false`), and `initial_positions_file`. When `use_sim:=true`, anchors `torso_link` to `world` at `z = 1.0 m`. |
| `config/detroit_dual_arm.ros2_control.xacro` | Declares all 14 actuated joints (all 3 command interfaces for `mock_components/GenericSystem`; `position`-only or `effort`-only for `ign_ros2_control/IgnitionSystem` depending on `effort_mode`) plus mimic entries for `left_right_finger_joint` and `right_right_finger_joint` (`multiplier="1"`). |
| `config/detroit_dual_arm.srdf` | Planning groups, end effectors, non-singular `ready` poses, gripper `open`/`closed` states, virtual joint (`world` → `torso_link`), and adjacent-only ACM. |
| `config/kinematics.yaml` | `kdl_kinematics_plugin/KDLKinematicsPlugin` configured for both `left_arm` and `right_arm`. |
| `config/joint_limits.yaml` | All 16 joints aligned to the conservative TOTG/Pilz limits from `detroit_arm_moveit_config` (`1.5–2.5 rad/s`, `1.0–2.0 rad/s²`, default scaling `0.3`). |
| `config/pilz_cartesian_limits.yaml` | Cartesian limits for Pilz (`max_trans_vel: 1.0`, `max_trans_acc: 2.25`, `max_trans_dec: -5.0`, `max_rot_vel: 1.57`). |
| `config/ros2_controllers.yaml` | `joint_state_broadcaster`, `left_arm_controller`, `right_arm_controller`, `left_gripper_controller` (`left_left_finger_joint` only), and `right_gripper_controller` (`right_left_finger_joint` only), with aligned velocity/acceleration constraints. |
| `config/ros2_controllers_effort.yaml` | Effort-interface `JointTrajectoryController` config (`update_rate: 1000 Hz`, matching Gazebo's 1 ms step) with the same inertia-scaled PID gains as `detroit_arm_moveit_config` for both arms and grippers. |
| `config/moveit_controllers.yaml` | Matches the 4 `FollowJointTrajectory` controllers (commanding only non-mimic finger joints). |
| `config/moveit.rviz` | RViz2 MoveIt configuration with Fixed Frame set to `torso_link`. |

### Planning groups & SRDF

| Group | Definition | Notes |
| :-- | :-- | :-- |
| `left_arm` | chain `torso_link` → `left_tool0` | `left_shoulder_yaw_joint` range `[-0.4, 2.618]` |
| `right_arm` | chain `torso_link` → `right_tool0` | `right_shoulder_yaw_joint` range `[-2.618, 0.4]` |
| `both_arms` | subgroups `left_arm` + `right_arm` | coordinated bimanual planning |
| `left_gripper` | `left_left_finger_joint`, `left_right_finger_joint` | end effector `left_gripper_ee` on `left_tool0` |
| `right_gripper` | `right_left_finger_joint`, `right_right_finger_joint` | end effector `right_gripper_ee` on `right_tool0` |

- **Ready pose (non-singular):** `shoulder_pitch=0.5`, `shoulder_yaw=±0.3`, `shoulder_roll=0.0`, `elbow_pitch=-1.2`, `wrist_roll=0.0`, `wrist_pitch=0.7`.
- **Allowed Collision Matrix (ACM):** disables only 17 adjacent pairs (8 per arm + `left_arm_base_link` ↔ `right_arm_base_link`). **Inter-arm collision checking between moving arm and gripper links stays enabled** so MoveIt avoids left↔right collisions.

---

## Build

```bash
source /opt/ros/humble/setup.bash
cd ~/Projects/gp/arm
colcon build --packages-select detroit_dual_arm_moveit_config --symlink-install
source install/setup.bash
```

---

## Launch

```bash
# Dual-arm MoveIt 2 mock demo (FakeSystem / RViz2)
ros2 launch detroit_dual_arm_moveit_config demo.launch.py

# Dual-arm Gazebo Fortress + ign_ros2_control + MoveIt 2 (position mode)
ros2 launch detroit_dual_arm_moveit_config gazebo_moveit.launch.py

# Dual-arm Gazebo Fortress + ign_ros2_control + MoveIt 2 (effort prototyping mode)
ros2 launch detroit_dual_arm_moveit_config gazebo_moveit.launch.py effort_mode:=true

# Headless dual-arm Gazebo server (no GUI / no RViz)
ros2 launch detroit_dual_arm_moveit_config gazebo_moveit.launch.py headless:=true rviz:=false
```

Included launch files: `demo.launch.py`, `gazebo_moveit.launch.py`, `rsp.launch.py`, `move_group.launch.py`, `moveit_rviz.launch.py`, `spawn_controllers.launch.py`, and `static_virtual_joint_tfs.launch.py`.

`launch/gazebo_moveit.launch.py` accepts `headless` (`false`), `effort_mode` (`false`), `rviz` (`true`), and `world` (`empty.sdf`). It chains controller spawning via `OnProcessExit` (`joint_state_broadcaster` → `left_arm_controller`, `right_arm_controller`, `left_gripper_controller`, `right_gripper_controller`) and bridges `/clock` for `use_sim_time: true`.

---

## Verified status

- `colcon build --packages-select detroit_dual_arm_moveit_config --symlink-install`: **passed**.
- `xacro` + `check_urdf` (`use_sim:=false` and `use_sim:=true`): **passed** (`torso_link` / `world` → `torso_link`).
- `ign sdf -p` (`use_sim:=true`): **passed** (0 errors, `ign_ros2_control` plugin present).
- SRDF/YAML cross-check and `MoveItConfigsBuilder`: **passed** (5 groups, 17 ACM pairs, 14 actuated joints, 16 joint limits, 4 controllers).
- **Gazebo Fortress (`gazebo_moveit.launch.py headless:=true rviz:=false`):** all 5 controllers (`joint_state_broadcaster`, `left_arm_controller`, `right_arm_controller`, `left_gripper_controller`, `right_gripper_controller`) active; both arms reach `ready` pose (`shoulder_pitch: +0.500000`, `elbow_pitch: -1.200000`) and both mimic fingers track identically (`*_left_finger_joint: -0.500000`, `*_right_finger_joint_mimic: -0.500000`).
- **Effort mode (`gazebo_moveit.launch.py headless:=true rviz:=false effort_mode:=true`, `1000 Hz`):** all 5 controllers active; both arms reach `ready` smoothly with symmetric gravity torques (`left`/`right` `shoulder_pitch: -3.08 / -3.09 N·m`, `elbow_pitch: -0.86 / -0.87 N·m`, `wrist_pitch: -0.10 / -0.10 N·m`, `vel < 0.009 rad/s`).
- Runtime FCL self-collision check in `move_group` is the next step.
