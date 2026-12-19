# URDF Xacro Files — `detroit_arm_description`

This directory contains the Xacro macros that build the URDF description for the Detroit arm.
The authoritative runtime description is generated from these macros at the package level
(`urdf/detroit_arm_assembly.urdf.xacro`), which includes the arm and gripper macros and
assembles them according to REP-199.

---

## .xacro Files in this folder

| File | Purpose |
| :-- | :-- |
| `detroit_arm.urdf.xacro` | 6-DoF arm macro. Expands to links `arm_mount_link` → `arm_base_link` → `shoulder_pitch_link` → `shoulder_yaw_link` → `shoulder_roll_link` → `elbow_pitch_link` → `wrist_roll_link` → `flange` + fixed massless `tool0`. Accepts `prefix` and `flip_shoulder` arguments. No gripper links. |
| `detroit_gripper.urdf.xacro` | Swappable two-finger gripper macro. Accepts `prefix`, `parent`, and `*origin` arguments. Expands to `gripper_base` (with mesh, inertia, collision), `left_finger`/`right_finger` with mimic joint, and massless `gripper_tcp`. The gripper mounts flush on a `flange` at identity via `gripper_mount_joint`. |
| `detroit_arm_assembly.urdf.xacro` | Single-arm assembly. Includes `detroit_arm` then attaches `detroit_gripper` to `parent="flange"` at identity. This is the top-level URDF/xacro file for a single arm with gripper. |
| `detroit_dual_arm.urdf.xacro` | Dual-arm assembly. Mounts `left_` (`flip_shoulder="true"`) and `right_` arms symmetrically on a shared massless `torso_base` root. Each arm includes its own gripper. The `left_` arm uses `flip_shoulder="true"` to mirror the shoulder joints inward toward the torso. |

---

## REP-199 Arm / Gripper Split

The package follows **REP-199** (`ros2/geometry2`) convention: the 6-DoF arm and the swappable
two-finger gripper live in separate Xacro files and join at the permanent `flange` frame.

- **Arm** (`detroit_arm.urdf.xacro`): produces links from `arm_mount_link` up to and including
  `flange` and the permanent null-tool frame `tool0`. No gripper links are produced.
- **Gripper** (`detroit_gripper.urdf.xacro`): produces the swappable gripper subtree
  (`gripper_base`, `left_finger`, `right_finger`, `gripper_tcp`) that mounts flush on `flange`
  via a fixed `gripper_mount_joint`.
- **Assembly** (`detroit_arm_assembly.urdf.xacro`): includes both macros and connects them:
  ```xml
  <xacro:detroit_arm prefix="" />
  <xacro:detroit_gripper prefix="parent="flange">
    <origin xyz="0 0 0" rpy="0 0 0" />
  </xacro:detroit_gripper>
  ```
  The arm macro and its `flange`/`tool0` frames do **not** change when the gripper is swapped.
- **Dual-arm** (`detroit_dual_arm.urdf.xacro`): instantiates two prefixed copies under a shared
  `torso_base` root, using the `left_` and `right_` prefixes with `flip_shoulder="true"` on the
  left arm.

Keeping the split means the arm model and the gripper model can evolve independently; any gripper
that accepts the same `prefix`/`parent`/`*origin` interface can be substituted without touching the
arm macro.

---

## File Descriptions

### `detroit_arm.urdf.xacro` — 6-DoF arm macro

- Expands to the full arm chain: `arm_mount_link` → `arm_base_link` → `shoulder_pitch` →
  `shoulder_yaw` → `shoulder_roll` → `elbow_pitch` → `wrist_roll` → `flange` → `tool0`.
- `flange` is a **massless, geometry-free** REP-199 interface frame at the wrist pitch joint output.
- `tool0` is a **permanent massless** null-tool frame attached at the same origin as `flange`;
  its child link has `rpy="0 1.570796326795 0"` so that `+Z` points out along `flange` `+X`.
- Accepts `prefix` (for naming) and `flip_shoulder` (when `true`, pre-multiplies
  `arm_base_link`, `shoulder_pitch_joint`, and `shoulder_yaw_joint` by `Rz(π)` so both
  motor faces inward toward the torso).
- Contains **RPY corrections** baked into joint origins (see Calibration Notes below).

### `detroit_gripper.urdf.xacro` — swappable two-finger gripper macro

- Accepts three parameters: `prefix`, `parent`, and `*origin` (a Xacro `origin` block).
- Expands to: `gripper_base` (mesh + inertia + collision) → finger joints → `left_finger` /
  `right_finger` (mimic) → massless `gripper_tcp`.
- The `*origin` block is applied to the `gripper_mount_joint` so the gripper can be offset
  from `flange` if needed; the default mount is at identity (`xyz="0 0 0"`, `rpy="0 0 0"`).
- `gripper_tcp` is a massless link at `xyz="0.170403643780 0.005353623580 -0.001177224526"`
  in `gripper_base` frames, `rpy="0 1.570796326795 0"` (`+Z` out), representing the closed-finger tip.
- The `prefix` is prepended to all generated joint/link names (e.g. `prefix + "left_finger_joint"`).

### `detroit_arm_assembly.urdf.xacro` — single-arm assembly

- Top-level assembly for a single arm with gripper.
- Includes `detroit_arm` then attaches `detroit_gripper` to `parent="flange"` at identity.
- Produces the complete URDF tree rooted at the massless `arm_mount_link`.
- This is the file typically passed to `robot_state_publisher` or `xacro` + `check_urdf`.

### `detroit_dual_arm.urdf.xacro` — dual-arm assembly

- Top-level assembly for dual arms.
- Mounts `left_` (`flip_shoulder="true"`) and `right_` arms symmetrically on a shared
  massless `torso_base` root link.
- `left_` arm is positioned at `(shoulder_x, +shoulder_half_width, 0.0)` and `right_` at
  `(shoulder_x, -shoulder_half_width, 0.0)` relative to `torso_base`.
- Each arm includes its own gripper via `detroit_gripper`.
- The `shoulder_z` joint (present in the single-arm assembly) is removed; dual-arm uses
  only the 6-DoF arm chain.

---

## RPY Calibration Notes

RPY values baked into joint origins ensure the straight-zero pose aligns with the physical
arm geometry:

- **shoulder_roll**: `+0.1333 rad` (~7.64°) — applied to the shoulder_roll_joint origin.
- **wrist_roll**: `-0.0057 rad` (~−0.33°) — applied to the wrist_roll_joint origin.

These corrections compensate for motor mounting offsets and ensure that at `q = 0` the
upper-arm axis `u`, forearm axis `f`, and gripper approach axis `g` are collinear
(straight arm, open gripper).

---

## Zero-Pose Calibration

- `q = 0` represents the **straight-zero reference**: arm fully extended, gripper open.
- This is a **URDF convention** — physical encoder zero/homing is still a hardware-calibration task.
- At `q = 0`, the axes `u` (upper-arm), `f` (forearm), and `g` (gripper approach) are collinear
  within `0.01 deg` (verified by `scripts/verify_description.py`).
- The straight pose is **singular** (J3 and J5 are coaxial with the arm line). Use it as a
  homing/zero reference, **not** as an IK, MoveIt Servo, or Cartesian control seed.
- Command motion from a slightly bent ready pose instead.

---

## Scripts and Verification

| Script | Purpose |
| :-- | :-- |
| `scripts/verify_description.py` | Runs **ALL CHECKS PASSED** with 1500 samples. Checks: URDF structure/limits,
  REP-199 interface frames, straight-zero collinearity, mimic finger geometry, collision at q=0,
  and random sampling inside limits (minimum non-adjacent clearance 4.30 mm with `--samples 1500 --seed 1`). |
| `scripts/derive_joint_limits.py` | CAD self-contact sweep to derive position limits for each joint. |
| `scripts/solve_straight_zero.py` | Solves the straight pose and prints zero-rebase offsets and new joint-origin RPY values. |
| `scripts/urdf_common.py` | Shared URDF/xacro/Pinocchio/STL helpers used by the above scripts. |
| `scripts/generate_collision_meshes.py` | Rebuilds `meshes/collision/*.STL` from visual STLs with VTK decimation. |

Run the full verification suite from the workspace root:

```bash
source /opt/ros/humble/setup.bash
cd /home/mohany/Projects/gp/arm
python3 src/detroit_arm_description/scripts/verify_description.py --samples 1500
```

Result: **ALL CHECKS PASSED** (1500 random configurations, seed=1, 0 collisions).

---

## Documentation

| Document | Contents |
| :-- | :-- |
| `docs/KINEMATICS_AND_FRAMES.md` | Kinematic tree, link frames, REP-199 split, REP-103 base frame, joint table, RPY naming, `arm_mount_link` mounting, SolidWorks renames. |
| `docs/URDF_WORKFLOW.md` | Step-by-step URDF rebuild & verification workflow and troubleshooting. |
| `docs/CALIBRATION_AND_LIMITS.md` | Joint limits, straight-zero offsets, mimic finger details, collision meshes, motor ratings. |
| `../README.md` | Package-level overview, build/run instructions, launch files, pending steps. |

---

## Launch Files (`launch/` folder)

| File | Purpose |
| :-- | :-- |
| `display.launch.py` | Launches `robot_state_publisher` + `joint_state_publisher[_gui]` + `RViz2`. \
  Use `urdf:=detroit_arm_assembly` (single arm) or `urdf:=detroit_dual_arm` (dual arm). |
| `gazebo.launch.py` | Spawns the model in Gazebo Fortress (`ign gazebo`). Exposes `urdf_file`, `gz_args`,
  `entity_name`, `fix_to_world` (default `true`), and `x`/`y`/`z` (default `z:=1.0`). Works for
  both single-arm and dual-arm assemblies. |

---

## Quick Summary

- **4 Xacro files**: arm, gripper, single-arm assembly, dual-arm assembly
- **REP-199 split**: arm ends at `flange`/`tool0`; gripper mounts flush on `flange`
- **RPY corrections**: shoulder_roll `+0.1333 rad`, wrist_roll `-0.0057 rad`
- **Zero pose**: `q = 0` = straight arm + open gripper (singular but verified)
- **Verification**: `scripts/verify_description.py --samples 1500` → **ALL CHECKS PASSED**
- **Launch**: `ros2 launch detroit_arm_description display.launch.py` (single) or
  `urdf:=detroit_dual_arm` (dual)