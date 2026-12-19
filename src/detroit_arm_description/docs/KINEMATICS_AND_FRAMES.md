# Kinematics, Frames, and Naming — `detroit_arm_description`

Reference documentation for the **detroit** dual-arm semi-humanoid description package.

- Package overview & quickstart: [`../README.md`](../README.md)
- Joint limits, straight-zero offsets, mimic finger & collision meshes: [`CALIBRATION_AND_LIMITS.md`](CALIBRATION_AND_LIMITS.md)
- Step-by-step URDF rebuild workflow: [`URDF_WORKFLOW.md`](URDF_WORKFLOW.md)

---

## Kinematic tree

Single-arm assembly (`urdf/detroit_arm_assembly.urdf.xacro`):

```text
arm_mount_link                         <- massless root link (no inertia)
└─[torso_base_joint, fixed, identity]─> arm_base_link
   └─[shoulder_pitch_joint]─> shoulder_pitch_link
      └─[shoulder_yaw_joint]─> shoulder_yaw_link
         └─[shoulder_roll_joint]─> shoulder_roll_link
            └─[elbow_pitch_joint]─> elbow_pitch_link
               └─[wrist_roll_joint]─> wrist_roll_link
                  └─[wrist_pitch_joint]─> flange                <- arm macro ends here (REP-199)
                     ├─[tool0_joint, fixed]─> tool0             <- permanent null-tool frame (+Z out)
                     └─[gripper_mount_joint, fixed]─> gripper_base  <- swappable gripper macro
                        ├─[left_finger_joint]─────────────> left_finger
                        ├─[right_finger_joint, mimic ×1]──> right_finger
                        └─[gripper_tcp_joint, fixed]──────> gripper_tcp  <- closed-finger tip (+Z out)
```

Dual-arm assembly (`urdf/detroit_dual_arm.urdf.xacro`) instantiates two prefixed copies under a shared massless `torso_base` root link:
- `left_` (`flip_shoulder="true"`) mounted at `(shoulder_x, +shoulder_half_width, 0.0)`
- `right_` mounted at `(shoulder_x, -shoulder_half_width, 0.0)`

Both reuse the same STL files without mirroring.

---

## Link frames

Arm link names follow their incoming joint (with the massless `flange`/`tool0` REP-199 interface frames as explicit exceptions), while the STL filenames stay unchanged. The gripper links use the REP-199 names `gripper_base`, `left_finger`, `right_finger`, and `gripper_tcp`.

| Current link name | Incoming joint | Mesh file (unchanged) | Frame sits on |
| :-- | :-- | :-- | :-- |
| `arm_mount_link` | (root) | - | massless global root |
| `arm_base_link` | `torso_base_joint` (fixed) | `base_link.STL` | shoulder plate / pitch-axis intersection |
| `shoulder_pitch_link` | `shoulder_pitch_joint` | `shoulder_roll_motor.STL` | shoulder pitch motor axis |
| `shoulder_yaw_link` | `shoulder_yaw_joint` | `roll_part.STL` | shoulder yaw motor axis |
| `shoulder_roll_link` | `shoulder_roll_joint` | `shoulder_yaw_motor.STL` | shoulder roll (upper-arm) motor axis |
| `elbow_pitch_link` | `elbow_pitch_joint` | `wrist_roll_motor.STL` | elbow pitch motor axis |
| `wrist_roll_link` | `wrist_roll_joint` | `wrist_pitch_motor.STL` | wrist roll (forearm) motor axis |
| `flange` | `wrist_pitch_joint` | - (massless, 1 g sim-only inertia) | wrist output mounting face, REP-103 `+X` out |
| `tool0` | `tool0_joint` (fixed) | - (massless) | same point as `flange`, `+Z` out |
| `gripper_base` | `gripper_mount_joint` (fixed) | `gripper_base.STL` | flush on `flange` (identity mount) |
| `left_finger` | `left_finger_joint` | `left_finger.STL` | left finger hinge axis |
| `right_finger` | `right_finger_joint` (mimic) | `right_finger.STL` | right finger hinge axis |
| `gripper_tcp` | `gripper_tcp_joint` (fixed) | - (massless) | closed-finger working tip, `+Z` out |

---

## REP-199 arm / gripper split and interface frames

Following REP-199, the arm and the swappable gripper live in separate Xacro files and join at the permanent `flange` frame:

| File | Contents / role |
| :-- | :-- |
| `urdf/detroit_arm.urdf.xacro` | Macro `detroit_arm` (`prefix`, `flip_shoulder:=false`): `arm_mount_link` through `wrist_pitch_joint`, ending with `flange` and fixed massless `tool0`. No gripper links. |
| `urdf/detroit_gripper.urdf.xacro` | Macro `detroit_gripper` (`prefix`, `parent`, `*origin`): fixed mount joint, `gripper_base` (mesh + inertia + collision), `left_finger`, `right_finger`, mimic joint, and massless `gripper_tcp`. |
| `urdf/detroit_arm_assembly.urdf.xacro` | Top-level single-arm assembly: includes both files, expands `detroit_arm`, then attaches `detroit_gripper` to `parent="flange"` at identity. |
| `urdf/detroit_dual_arm.urdf.xacro` | Top-level dual-arm assembly: mounts `left_` (`flip_shoulder="true"`) and `right_` arms + grippers symmetrically on a shared `torso_base`. |

```xml
<xacro:detroit_arm prefix="" />
<xacro:detroit_gripper prefix="" parent="flange">
  <origin xyz="0 0 0" rpy="0 0 0" />
</xacro:detroit_gripper>
```

To swap the end effector, write another gripper macro that accepts the same `prefix parent *origin` arguments and attach it to `flange` in the assembly xacro; the arm macro and its `flange`/`tool0` frames do not change.

| Frame | Belongs to | Position/orientation | Geometry/mass | Purpose |
| :-- | :-- | :-- | :-- | :-- |
| `flange` | Arm (permanent) | `wrist_pitch_joint` output; REP-103 `+X` out along the wrist mounting face normal | geometry-free (1 g sim-only inertia) | Mechanical/electrical mounting face for any swappable end effector. |
| `tool0` | Arm (permanent) | Same origin as `flange` (`xyz="0 0 0"`), child with `rpy="0 1.570796326795 0"` so `+Z` points out along `flange` `+X` | massless, geometry-free | Arm controller's null-tool frame (zero tool offset); stays even when a gripper is attached. |
| `gripper_base` | Gripper macro | Mounted flush on `flange` at identity (`gripper_mount_joint`, `xyz="0 0 0" rpy="0 0 0"`); mesh visual/collision re-expressed by `rpy="0 0 0.712866866794"` | real link (STL mesh, mass, inertia, collision) | Physical root of the gripper subtree; swapped as a unit with the gripper. |
| `left_finger`, `right_finger` | Gripper macro | Hinge origins re-expressed in the new `gripper_base` frame | real finger links | Finger bodies; `right_finger_joint` mimics the left. |
| `gripper_tcp` | Gripper macro | Fixed at `xyz="0.170403643780 0.005353623580 -0.001177224526"` in `gripper_base`, `rpy="0 1.570796326795 0"` (`+Z` out) | massless, geometry-free | Functional tool-center point at the midpoint of the closest points of the two closed finger collision meshes (`q = -0.8 rad`), used as the MoveIt/IK grasp target. |

How the split keeps the physical model identical:

* `wrist_pitch_joint` ends at `flange` at the old wrist output origin, with orientation right-multiplied by `[g_local, y, z]`, making `flange` `+X` equal the gripper approach direction at `q = 0` (`[0.99984222, -0.01776310, 0]`). Its origin is `xyz="-0.0025589 -0.0015659 0.184"`, `rpy="-3.141592581435 -1.570792653590 0.549196254640"`.
* The gripper geometry was re-expressed in `gripper_base`: mesh origin `rpy="0 0 0.712866866794"`, inertial COM `xyz="0.0619679826357896 0.00510837140685052 0.00144450786961475"`, inertia tensor rotated by the same rigid transform; finger joint origins rotated by the inverse transform. Inertia eigenvalues and total mass are unchanged.
* Pinocchio comparison of pre-split URDF vs split assembly at `q = 0` and random joint angles: max link translation diff `4.8e-13 m`, rotation diff `4.5e-13 rad`, world COM diff `5.7e-15 m`, collision geometry placements `4.8e-13`.
* Automated checks live in `scripts/verify_description.py`.

---

## Global frame (REP-103) and shoulder mounting face

`arm_base_link` is oriented per **REP-103** (`+X` forward, `+Y` left, `+Z` up) and its origin sits directly on the shoulder mounting face:

* **Origin** — centre of the flat outer shoulder mounting face of the `arm_base_link` motor disc (where the shoulder pitch axis intersects the face plane; old CAD point `(0.237749854779, -0.017545374880, 0.044749796184) m`).
* **+X (forward)** — normalized projection of the straight-zero arm line onto the mounting-face plane. After projection it lies at `[0.99984222, -0.01776310, 0]` (`1.018 deg` toward `-Y`).
* **+Y (left)** — outward normal of the mounting face, exactly `+shoulder pitch axis` (from the arm motor toward the torso side).
* **+Z (up)** — `X × Y`.

In `arm_base_link` coordinates the mounting face is the plane `y = 0`. The base motor disc occupies `y = -0.0566 … 0` and reaches radius ≈`0.050 m` in X/Z (flat planar mounting face radius ≈`0.0385 m`, area ≈`46.5 cm²`). `shoulder_pitch_joint` lies on the pitch axis at `(0, -0.034351314016, 0)` m with local axis `0 0 1`, which maps to `+Y` in `arm_base_link`.

Original CAD/mesh frame expressed in `arm_base_link`:

```text
xyz = 0.129216716881 -0.190611 -0.076196224599
rpy = 0.321548804295 -0.168220298069 2.300642906559
```

REP-103 axes expressed in old CAD coordinates (columns `X, Y, Z`):

```text
X = [-0.657343584545, -0.671798841056,  0.341446524383]   # forward
Y = [ 0.734756602536, -0.672017229660,  0.092334056939]   # left / pitch axis
Z = [ 0.167428034951,  0.311575288167,  0.935354848662]   # up
```

The `arm_base_link` visual, collision, and inertial blocks and the `shoulder_pitch_joint` origin were re-expressed with the same rigid transform; physical poses of all downstream links are unchanged (max diff `3.8e-13 m` / `0 rad`).

---

## Joint table

Values below are for the canonical single-arm assembly (`flip_shoulder="false"`), after baking the straight-zero offsets ([`CALIBRATION_AND_LIMITS.md`](CALIBRATION_AND_LIMITS.md#straight-zero-reference-q--0-open-gripper)), the REP-103 base re-expression, and the REP-199 split (printed to 12 decimal places).

| Joint | Type | Axis (local) | Parent -> Child | Origin xyz (m) | Origin rpy (rad) | Notes |
| :-- | :-- | :-- | :-- | :-- | :-- | :-- |
| `arm_mount_joint` | fixed | - | `arm_mount_link` -> `arm_base_link` | `0 0 0` | `0 0 0` | identity now; edit to mount on a torso |
| `shoulder_pitch_joint` | revolute | `0 0 1` | `arm_base_link` -> `shoulder_pitch_link` | `0 -0.034351314016 0` | `1.570796326795 0.316705328104 3.141592653590` | J1; Pitch; axis maps to `+Y` |
| `shoulder_yaw_joint` | revolute | `0 0 -1` | `shoulder_pitch_link` -> `shoulder_yaw_link` | `7.7851e-05 -0.00023757 -0.08225` | `-1.570728904790 -1.570796326795 -2.824956392686` | J2; Yaw (`+q` CCW `+Z` up) |
| `shoulder_roll_joint` | revolute | `0 0 -1` | `shoulder_yaw_link` -> `shoulder_roll_link` | `-0.00010241 0.13145 0.00025` | `1.990453775377 1.570792315679 0.420453391764` | J3; Roll (`+q` distal `+X`) |
| `elbow_pitch_joint` | revolute | `0 0 -1` | `shoulder_roll_link` -> `elbow_pitch_link` | `0 0.0036988 -0.15465` | `3.141592502205 1.570796037083 1.570792513645` | J4; Pitch (`+q` down `+Y`) |
| `wrist_roll_joint` | revolute | `0 0 1` | `elbow_pitch_link` -> `wrist_roll_link` | `0.061 0 0.0037019` | `1.570803363561 -1.021599999989 1.570790324825` | J5; Roll (`+q` distal `+X`) |
| `wrist_pitch_joint` | revolute | `0 0 -1` | `wrist_roll_link` -> `flange` | `-0.0025589 -0.0015659 0.184` | `-3.141592581435 -1.570792653590 0.549196254640` | J6; Pitch (`+q` down `+Y`) |
| `tool0_joint` | fixed | - | `flange` -> `tool0` | `0 0 0` | `0 1.570796326795 0` | null-tool frame, `+Z` out |
| `gripper_mount_joint` | fixed | - | `flange` -> `gripper_base` | `0 0 0` | `0 0 0` | swappable gripper mount |
| `left_finger_joint` | revolute | `0 0 1` | `gripper_base` -> `left_finger` | `0.098436334958 -1.637868715e-07 -0.026274` | `1.570801296013 -0.752519330054 3.141564048860` | `q = 0` open; negative closes |
| `right_finger_joint` | revolute | `0 0 -1` | `gripper_base` -> `right_finger` | `0.098539159530 1.637868715e-07 0.024209` | `1.570801177238 0.720849330054 3.141570604921` | mimic of `left_finger_joint` (`×1`) |
| `gripper_tcp_joint` | fixed | - | `gripper_base` -> `gripper_tcp` | `0.170403643780 0.005353623580 -0.001177224526` | `0 1.570796326795 0` | closed-finger TCP, `+Z` out |

> Note: When `flip_shoulder="true"` (used on `left_` in `detroit_dual_arm.urdf.xacro`), `arm_base_link`, `shoulder_pitch_joint`, and `shoulder_yaw_joint` are pre-multiplied by `Rz(π)` so both motors face inward toward the torso and both arms extend forward (`+X`).

---

## Joint naming convention (Roll / Pitch / Yaw)

* **Roll** = rotation about the tool/approach axis (`f3`/`m3`, tool z).
* **Pitch** = rotation about the transverse axis (`f2`/`m2`, tool y).
* **Yaw** = rotation about the remaining lateral axis (`f1`/`m1`, tool x).

| Joint | Zero-pose axis in `arm_base_link` (REP-103) | Geometry / frame role | Motion |
| :-- | :-- | :-- | :-- |
| `shoulder_pitch_joint` (J1) | `(0.000, 1.000, 0.000)` | base shoulder pitch axis = mounting-face outward normal | Pitch |
| `shoulder_yaw_joint` (J2) | `(0.000, 0.000, -1.000)` | `f1`, perpendicular to J1 and to the arm line | Yaw |
| `shoulder_roll_joint` (J3) | `(-0.999842, 0.017763, 0.000000)` | `f3`, anti-parallel to upper-arm axis `u` | Roll |
| `elbow_pitch_joint` (J4) | `(-0.017605, -0.990974, 0.132894)` | perpendicular to the straight arm line | Pitch |
| `wrist_roll_joint` (J5) | `(-0.999842, 0.017759, 0.000001)` | anti-parallel to forearm axis `f`; coaxial with J3 at straight zero | Roll |
| `wrist_pitch_joint` (J6) | `(-0.017618, -0.991715, 0.127241)` | perpendicular to the straight arm line | Pitch |

Link names follow the incoming joint (`<segment>_<axis>_link`); mesh filenames keep their original SolidWorks CAD names.

---

## `arm_mount_link`, `arm_base_link`, and changing the shoulder mount

`robot_state_publisher` / KDL (and MoveIt's default KDL IK plugin) cannot handle a root link with inertia:

```text
[kdl_parser]: The root link base_link has an inertia specified in the URDF, but KDL does not support
a root link with an inertia. As a workaround, you can add an extra dummy link to your URDF.
```

Fix: `arm_mount_link` is a **massless root link** (no `<inertial>`, no geometry) and `arm_base_link` hangs off it via a fixed joint (`arm_mount_joint`).

| Feature | Position in `arm_mount_link` / `arm_base_link` (m) |
| :-- | :-- |
| `arm_base_link` motor-disc mesh extent | x `-0.0499 .. 0.0499`, y `-0.0566 .. 0.0000`, z `-0.0499 .. 0.0499` |
| Mounting face plane | `y = 0`, centred on pitch axis (flat radius ≈`0.0385`, area ≈`46.5 cm²`) |
| Shoulder pitch axis | line `x = 0, z = 0` along `+Y`; `shoulder_pitch_joint` origin `(0, -0.034351314016, 0)` |
| Old CAD/mesh frame origin in `arm_base_link` | `xyz="0.129216716881 -0.190611 -0.076196224599"`, `rpy="0.321548804295 -0.168220298069 2.300642906559"` |

### Mounting the arm on a torso

Leave `arm_base_link` geometry/inertia and all downstream joints untouched. Edit the parent fixed joint (`left_torso_mount_joint` / `right_torso_mount_joint` in `detroit_dual_arm.urdf.xacro`, or `arm_mount_joint` for a single arm) to set the shoulder pose in the torso REP-103 frame: `T_torso_arm_base_link = T_torso * T_joint_origin`.

Keep the torso root link massless for KDL; put torso mass on a child link.

### Redefining the `arm_base_link` local frame itself

Use only if the physical mounting face changes. Apply the same rigid transform `T_new_old` to:
1. `arm_base_link` `<visual>` and `<collision>` origins.
2. `arm_base_link` `<inertial>`: COM `c_new = R c_old + t`, tensor `I_new = R I_old R^T` (keep `rpy="0 0 0"`).
3. `shoulder_pitch_joint` origin (local `<axis>` and all downstream joints stay unchanged).
4. Re-run `scripts/verify_description.py` and `scripts/derive_joint_limits.py`.

---

## Link-frame orientation fix: `shoulder_yaw_link`

The CAD export left `shoulder_yaw_link` rotated 180° about its local Y-axis from the physical part. The fix rotates its geometry by `Ry(π)` **without touching any joint**:

* `<visual>` and `<collision>` origins: `xyz="0 0 0"`, `rpy="0 3.14159265359 0"`.
* `<inertial>`: COM `(x, y, z) -> (-x, y, -z)`, tensor `I' = Ry(π) I Ry(π)^T` (flips only `ixy` and `iyz`), keeping `rpy="0 0 0"`.
* All downstream link frames and straight-zero metrics are unchanged.

---

## Renamed from the SolidWorks export

| Old name | New name | Kind | Reason |
| :-- | :-- | :-- | :-- |
| `shoulder_pich_joint` | `shoulder_pitch_joint` | joint | `pich` typo |
| `shoulder_roll_joint` (J2) | `shoulder_yaw_joint` | joint | axis is `f1` (x) -> **yaw** |
| `shoulder_yaw_joint` (J3) | `shoulder_roll_joint` | joint | axis is `f3` (z) -> **roll** |
| `elpow_joint` | `elbow_pitch_joint` | joint | `elpow` typo |
| `wrest_yaw_joint` | `wrist_roll_joint` | joint | `wrest` typo and rotates about forearm long axis -> **roll** |
| `wrest_pich_joint` | `wrist_pitch_joint` | joint | `wrest` / `pich` typos |
| `wrest_yaw_motor` (`wrist_roll_motor.STL`) | `elbow_pitch_link` | link | `wrest` typo; renamed to incoming joint |
| `wrest_pich_motor` (`wrist_pitch_motor.STL`) | `wrist_roll_link` | link | `wrest` / `pich` typos; renamed to incoming joint |
| `gripepr_base` (`gripper_base.STL`) | `gripper_base` | link | `gripepr` typo; REP-199 gripper base |
| `right_finger_mimk` (`right_finger.STL`) | `right_finger` | link | `mimk` typo; REP-199 finger link |
