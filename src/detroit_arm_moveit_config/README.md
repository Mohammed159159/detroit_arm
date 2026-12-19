# detroit_arm_moveit_config

MoveIt 2 configuration package for the **single-arm** `detroit_arm` (6-DoF arm + swappable 2-finger mimic gripper) on ROS 2 Humble, supporting both RViz-only mock execution (`FakeSystem`) and Gazebo Fortress (`ign_ros2_control/IgnitionSystem`) in position or effort mode.

- Description package: [`../detroit_arm_description/README.md`](../detroit_arm_description/README.md)
- Dual-arm MoveIt config: [`../detroit_dual_arm_moveit_config/README.md`](../detroit_dual_arm_moveit_config/README.md)
- Kinematics & frames: [`../detroit_arm_description/docs/KINEMATICS_AND_FRAMES.md`](../detroit_arm_description/docs/KINEMATICS_AND_FRAMES.md)
- Limits & calibration: [`../detroit_arm_description/docs/CALIBRATION_AND_LIMITS.md`](../detroit_arm_description/docs/CALIBRATION_AND_LIMITS.md)

---

## Configuration overview

| File | Purpose |
| :-- | :-- |
| `config/detroit_arm.urdf.xacro` | Wraps `detroit_arm_assembly.urdf.xacro`; accepts `use_sim` (default `false`), `effort_mode` (default `false`), and `initial_positions_file`. When `use_sim:=true`, anchors `arm_mount_link` to `world` at `z = 1.0 m` so DART does not stall on ground-plane mesh collisions. |
| `config/detroit_arm.ros2_control.xacro` | Swaps `mock_components/GenericSystem` (`use_sim:=false`) for `ign_ros2_control/IgnitionSystem` (`use_sim:=true`) with the `ign_ros2_control-system` Gazebo plugin. In sim, switches actuated joints between `position` and `effort` command interfaces and declares `right_finger_joint` as a mimic of `left_finger_joint` (`multiplier="1"`). |
| `config/detroit_arm.srdf` | Planning groups `arm` (`arm_mount_link` → `tool0`) and `gripper`; end effector `gripper_ee`; `home`, non-singular bent `ready` (`shoulder_pitch=0.4`, `elbow_pitch=-0.8`, `wrist_pitch=-0.4`), `open`, and `closed` states; adjacent-link ACM. |
| `config/joint_limits.yaml` | Conservative TOTG/Pilz planning limits (`shoulder_pitch/yaw: 1.5 rad/s, 1.0 rad/s²`; `shoulder_roll/elbow_pitch: 2.0 rad/s, 1.5 rad/s²`; `wrist_roll/pitch: 2.5 rad/s, 2.0 rad/s²`; `fingers: 2.0 rad/s, 2.0 rad/s²`) with default scaling `0.3`. |
| `config/pilz_cartesian_limits.yaml` | Cartesian velocity/acceleration limits for Pilz (`max_trans_vel: 1.0`, `max_trans_acc: 2.25`, `max_trans_dec: -5.0`, `max_rot_vel: 1.57`). |
| `config/ros2_controllers.yaml` | Standard `position`-interface `JointTrajectoryController` config (`update_rate: 100 Hz`) for `arm_controller` and `gripper_controller` (commanding `left_finger_joint` only), plus `joint_state_broadcaster`. |
| `config/ros2_controllers_effort.yaml` | Effort-interface `JointTrajectoryController` config (`update_rate: 1000 Hz`, matching Gazebo's 1 ms physics step) with inertia-scaled PID gains for gravity/payload prototyping. |
| `config/moveit_controllers.yaml` | Maps `arm_controller` and `gripper_controller` (`left_finger_joint` only) to `FollowJointTrajectory` actions. |

### Effort-mode PID baseline (`config/ros2_controllers_effort.yaml`)

| Joint | `p` | `i` | `d` | `i_clamp` | Notes |
| :-- | --: | --: | --: | --: | :-- |
| `shoulder_pitch_joint` | `60.0` | `15.0` | `4.0` | `8.0` | ~3.4–3.8 N·m gravity hold |
| `shoulder_yaw_joint` | `40.0` | `5.0` | `2.5` | `5.0` | |
| `shoulder_roll_joint` | `8.0` | `1.0` | `0.5` | `2.0` | |
| `elbow_pitch_joint` | `20.0` | `5.0` | `1.2` | `4.0` | ~1.0–1.1 N·m gravity hold |
| `wrist_roll_joint` | `1.5` | `0.2` | `0.08` | `0.5` | lightweight distal link |
| `wrist_pitch_joint` | `2.5` | `0.5` | `0.15` | `1.0` | ~0.07–0.10 N·m gravity hold |
| `left_finger_joint` | `0.15` | `0.02` | `0.005` | `0.2` | 15 g finger ($I \approx 2\times 10^{-6}\text{ kg}\cdot\text{m}^2$) |

---

## Dependencies & build

```bash
sudo apt install -y ros-humble-ign-ros2-control
source /opt/ros/humble/setup.bash
cd ~/Projects/gp/arm
colcon build --packages-select detroit_arm_moveit_config --symlink-install
source install/setup.bash
```

---

## Launch

> Stop any other running `demo.launch.py` / `gazebo_moveit.launch.py` first so `/controller_manager` does not collide (or isolate with `ROS_DOMAIN_ID` and `GZ_PARTITION`).

```bash
# RViz-only mock demo (FakeSystem / mock_components/GenericSystem)
ros2 launch detroit_arm_moveit_config demo.launch.py

# Gazebo Fortress + ign_ros2_control + MoveIt 2 (position mode)
ros2 launch detroit_arm_moveit_config gazebo_moveit.launch.py

# Gazebo Fortress + ign_ros2_control + MoveIt 2 (effort prototyping mode)
ros2 launch detroit_arm_moveit_config gazebo_moveit.launch.py effort_mode:=true

# Headless Gazebo server (no GUI / no RViz)
ros2 launch detroit_arm_moveit_config gazebo_moveit.launch.py headless:=true rviz:=false

# Log /joint_states (position, velocity, effort) in PlotJuggler
ros2 run plotjuggler plotjuggler
```

`launch/gazebo_moveit.launch.py` accepts `headless` (`false`), `effort_mode` (`false`), `rviz` (`true`), and `world` (`empty.sdf`). It chains controller spawning via `OnProcessExit` (`joint_state_broadcaster` → `arm_controller` & `gripper_controller`) and bridges `/clock` for `use_sim_time: true`.

---

## Verified status

- **Static checks:** `xacro` (`use_sim:=false`, `use_sim:=true`, `effort_mode:=true`), `check_urdf`, `ign sdf -p`, and `colcon build` pass.
- **Position mode (Gazebo Fortress):** all 3 controllers activate; holds pose against gravity (`< 0.0001 rad` error); arm goal `[0.4, 0, 0, -0.8, 0, -0.4]` succeeds; gripper goal `-0.5` succeeds with exact mimic tracking (`left_finger_joint: -0.5000`, `right_finger_joint_mimic: -0.5000`).
- **Effort mode (Gazebo Fortress, `1000 Hz`):** settles smoothly without oscillations or torque saturation (`shoulder_pitch: -3.43 N·m`, `elbow_pitch: -1.02 N·m`, `wrist_pitch: -0.07 N·m`, `vel < 0.008 rad/s`).
