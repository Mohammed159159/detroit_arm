# meshes Folder

This folder contains STL files (Triangle Mesh Format) used for the visual and collision geometry of the Detroit arm robot.

## Visual STLs

| File | Description |
|---|---|
| `base_link.STL` | Main arm body mesh (REP-103 `arm_base_link` frame) |
| `gripper_base.STL` | Gripper base mesh |
| `left_finger.STL` | Left finger mesh |
| `right_finger.STL` | Right finger mesh |
| `roll_part.STL` | Shoulder roll link part |
| `shoulder_roll_motor.STL` | Shoulder roll motor mesh |
| `shoulder_yaw_motor.STL` | Shoulder yaw motor mesh |
| `wrist_pitch_motor.STL` | Wrist pitch motor mesh |
| `wrist_roll_motor.STL` | Wrist roll motor mesh |

## Collision STLs (low-poly)

| File | Description |
|---|---|
| `base_link_collision.STL` | Low-poly collision version of `base_link.STL` |
| `gripper_base_collision.STL` | Low-poly collision version of `gripper_base.STL` |
| `left_finger_collision.STL` | Low-poly collision version of `left_finger.STL` |
| `right_finger_collision.STL` | Low-poly collision version of `right_finger.STL` |
| `roll_part_collision.STL` | Low-poly collision version of `roll_part.STL` |
| `shoulder_roll_motor_collision.STL` | Low-poly collision version of `shoulder_roll_motor.STL` |
| `shoulder_yaw_motor_collision.STL` | Low-poly collision version of `shoulder_yaw_motor.STL` |
| `wrist_pitch_motor_collision.STL` | Low-poly collision version of `wrist_pitch_motor.STL` |
| `wrist_roll_motor_collision.STL` | Low-poly collision version of `wrist_roll_motor.STL` |

**Subfolder**: `collision/` — contains all low-poly collision meshes.

## Links & References

- **Documentation**: [`docs/CALIBRATION_AND_LIMITS.md`](docs/CALIBRATION_AND_LIMITS.md) — joint position/effort/velocity limits, CAD contact sweep, motor ratings
- **Scripts**: [`scripts/derive_joint_limits.py`](scripts/derive_joint_limits.py) — CAD self-contact sweep for position limits
- **Scripts**: [`scripts/solve_straight_zero.py`](scripts/solve_straight_zero.py) — solve + print zero-rebase offsets
- **Scripts**: [`scripts/generate_collision_meshes.py`](scripts/generate_collision_meshes.py) — VTK decimation of visual STLs (generates low-poly collision versions)
- **Package README**: [`README.md`](../../README.md) — overall package description
- **URDF**: [`urdf/`](../urdf/) — .xacro files that reference these STL meshes
- **Launch**: [`launch/`](../launch/) — launch files that spawn the robot with these meshes