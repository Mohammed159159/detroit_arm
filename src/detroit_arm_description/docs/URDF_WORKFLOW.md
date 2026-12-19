# URDF maintenance workflow — `detroit_arm_description`

This document records how the current single-arm description was produced and
verified, so the same process can be repeated after a CAD, mesh or URDF change.
The authoritative runtime description is
`urdf/detroit_arm_assembly.urdf.xacro`, which includes
`urdf/detroit_arm.urdf.xacro` (6-DoF arm ending at the REP-199 `flange`/`tool0`)
and `urdf/detroit_gripper.urdf.xacro` (swappable gripper macro ending at
`gripper_tcp`). `urdf/detroit_arm.csv` is SolidWorks export metadata and is
**not** loaded at runtime.

For package setup and quickstart, see [`../README.md`](../README.md). Detailed
kinematics, frames, and naming live in
[`KINEMATICS_AND_FRAMES.md`](KINEMATICS_AND_FRAMES.md);
joint limits, straight-zero offsets, mimic finger details, and collision meshes
live in [`CALIBRATION_AND_LIMITS.md`](CALIBRATION_AND_LIMITS.md).
This file is the repeatable procedure and the script reference.

---

## 1. Scope and conventions

* One 6-DoF arm plus a two-finger gripper, rooted at a massless `arm_mount_link`,
  split into swappable Xacro macros at the REP-199 permanent `flange`/`tool0`
  arm interface.
* The global frame is REP-103 (`X` forward, `Y` left, `Z` up) and `arm_base_link`
  sits on the shoulder mounting face (origin at face centre, `+Y` = outward
  mounting-face normal / shoulder pitch axis, `+X` = horizontal forward
  projection of the straight-arm line, `+Z = X × Y`). See Step 2.
* All eight movable joints are `type="revolute"` with explicit
  `<limit lower upper effort velocity>`.
* `q = 0` means **straight arm + open gripper**. This is a URDF convention;
  physical encoder zero/homing is still a hardware-calibration task.
* Joint names follow the Roll / Pitch / Yaw convention (tool-axis based); link
  frames follow REP-199 / incoming-joint names (`flange`, `tool0`, `gripper_base`,
  `left_finger`, `right_finger`, `gripper_tcp` for the interfaces), while mesh
  filenames retain the CAD names. See the README section
  *“Joint naming convention (Roll / Pitch / Yaw)”* and
  *“REP-199 arm / gripper split and interface frames”*.
* Position limits combine **CAD self-contact geometry** with chosen working
  ranges. They are **not** measured mechanical hard stops. The three ±90°
  ranges and the finger bounds are deliberately marked as soft/provisional
  until checked on hardware.

Before changing the description, keep a copy of the current Xacro sources and
README so you can compare forward kinematics and collision behaviour:

```bash
cp -r src/detroit_arm_description/urdf /tmp/detroit_arm_urdf_before
cp src/detroit_arm_description/README.md /tmp/detroit_arm_README_before.md
```

---

## 2. Environment

Target: **Ubuntu 22.04 LTS + ROS 2 Humble**.

```bash
source /opt/ros/humble/setup.bash
cd /home/mohany/Projects/gp/arm      # workspace root (contains src/)
```

Install dependencies with the workspace script:

```bash
bash scripts/install_dependencies.sh --check
bash scripts/install_dependencies.sh
```

The verification scripts need `numpy` and `pinocchio`; the collision-mesh
generator needs `vtk` (`python3-vtk9`). `check_urdf` comes from
`ros-humble-urdf`. The scripts resolve the package directory from their own
location, so they can be run from the workspace root or the package directory.

Pinocchio does not resolve `package://detroit_arm_description/...` URIs. The
shared helper rewrites them to an absolute `file://` URI in a temporary copy of
the URDF before loading the model; no source file is modified.

---

## 3. Scripts in this package

| Script | Purpose | Main requirements |
| :-- | :-- | :-- |
| `scripts/urdf_common.py` | Shared Xacro-expanding URDF parser, Pinocchio model/geometry context, straight-axis metrics, finger geometry, collision helpers. | `numpy`, `pinocchio`, `xacro` |
| `scripts/verify_description.py` | `check_urdf` on the expanded URDF, root/limit checks, REP-199 frame checks, straight-zero, mimic finger, collision at zero, random sampling inside limits. | `numpy`, `pinocchio`, `xacro` |
| `scripts/derive_joint_limits.py` | Sweeps every non-mimic joint against the collision meshes and reports first CAD contact in each direction. | `numpy`, `pinocchio` |
| `scripts/solve_straight_zero.py` | Solves the straight pose and prints the `theta_i` offsets and new joint-origin `rpy` values for a zero rebase. | `numpy`, `pinocchio` |
| `scripts/generate_collision_meshes.py` | Rebuilds `meshes/collision/*.STL` from the visual STLs with VTK quadric decimation. | `vtk` (`python3-vtk9`) |
| `scripts/install_dependencies.sh` (workspace root) | Installs ROS 2 Humble / Python dependencies and optionally configures CycloneDDS. | apt / sudo |

---

## 4. Repeatable workflow

### Step 1 — Import and clean the CAD export

1. Export the arm and gripper from SolidWorks with the URDF exporter. Keep the
   detailed visual STLs under `meshes/` and the exporter CSV under `urdf/`.
2. Keep the **single-arm** scope until the arm is confirmed in RViz/MoveIt.
3. Fix exporter naming errors consistently in the URDF, the CSV and
   `config/joint_names_detroit_arm.yaml`. The important semantic fixes are:
   * `shoulder_pich_joint` → `shoulder_pitch_joint`
   * J2 `shoulder_roll_joint` → `shoulder_yaw_joint` (it rotates about the tool
     `f1`/x axis)
   * J3 `shoulder_yaw_joint` → `shoulder_roll_joint` (it rotates about the
     upper-arm `f3`/z axis)
   * `elpow_joint` → `elbow_pitch_joint`
   * `wrest_yaw_joint` → `wrist_roll_joint` (the axis is anti-parallel to the
     forearm long axis; it is a roll)
   * `wrest_pich_joint` → `wrist_pitch_joint`
   * `wrest_yaw_motor` → `elbow_pitch_link` (mesh still `wrist_roll_motor.STL`)
   * `wrest_pich_motor` → `wrist_roll_link` (mesh still `wrist_pitch_motor.STL`)
   * `gripepr_base` → `gripper_base` (mesh still `gripper_base.STL`)
   * `right_finger_mimk` → `right_finger` (mesh still `right_finger.STL`)

   Joints follow the Roll/Pitch/Yaw naming convention; meshes keep the CAD part
   filenames.
4. Rename each link frame after its incoming/driving joint while keeping the
   STL filenames unchanged. Update the `<link name>` and all `<parent link>` /
   `<child link>` references together:

   | Current link name | Incoming joint | Unchanged mesh file |
   | :-- | :-- | :-- |
   | `arm_mount_link` | (root) | - |
   | `arm_base_link` | `torso_base_joint` (fixed) | `base_link.STL` |
   | `shoulder_pitch_link` | `shoulder_pitch_joint` | `shoulder_roll_motor.STL` |
   | `shoulder_yaw_link` | `shoulder_yaw_joint` | `roll_part.STL` |
   | `shoulder_roll_link` | `shoulder_roll_joint` | `shoulder_yaw_motor.STL` |
   | `elbow_pitch_link` | `elbow_pitch_joint` | `wrist_roll_motor.STL` |
   | `wrist_roll_link` | `wrist_roll_joint` | `wrist_pitch_motor.STL` |
   | `flange` | `wrist_pitch_joint` | - (REP-199 massless arm interface) |
   | `tool0` | `tool0_joint` (fixed) | - (REP-199 massless arm null-tool frame) |
   | `gripper_base` | `gripper_mount_joint` (fixed) | `gripper_base.STL` |
   | `left_finger` | `left_finger_joint` | `left_finger.STL` |
   | `right_finger` | `right_finger_joint` (mimic) | `right_finger.STL` |
   | `gripper_tcp` | `gripper_tcp_joint` (fixed) | - (REP-199 massless TCP) |

   Update any frame lookups in helper scripts (`urdf_common.py`,
   `verify_description.py`) and the RViz fixed frame when these change; the
   collision-mesh generator keys remain mesh stems. The arm macro ends at
   `flange`/`tool0`; `detroit_gripper` mounts `gripper_base` flush on `flange`
   with the macro `origin` block and contains the fingers and `gripper_tcp`.
   Verify the expanded tree with `check_urdf` (`xacro` the top-level
   `detroit_arm_assembly.urdf.xacro` first; the verification script does this
   automatically).
5. Fix CAD link-frame orientation errors **without changing joint frames**.
   The current case is `shoulder_yaw_link`, which is rotated `Ry(π)` (180° about the
   link-frame Y-axis) so its lower mounting tab sits on the `+Z` spoked rotor
   face rather than the `-Z` stator face:
   * apply the same rotation to the `<visual>` and `<collision>` origins
     (`xyz="0 0 0"`, `rpy="0 3.14159265359 0"`); both meshes must keep the
     same transform so they stay mutually aligned;
   * rotate `<inertial><origin>` by the same matrix (`Ry(π)` maps
     `(x, y, z) → (-x, y, -z)`) and transform the tensor as `I' = R I R^T`
     (`Ry(π) = diag(-1, 1, -1)` flips only `ixy` and `iyz`); keep the
     inertial `rpy="0 0 0"` to avoid parser edge cases;
   * do **not** edit `<joint>` origins, axes or limits — verify with a
     Pinocchio comparison that all link-frame placements are unchanged;
   * because the collision mesh moves in the link frame, re-run
     `derive_joint_limits.py` and `verify_description.py` afterwards (after
     the `shoulder_yaw_link` fix the elbow contacts are `-2.817 / +2.829 rad`; all
     other boundaries and the 4.30 mm random-sample clearance are unchanged).

### Step 2 — Repair the root link, align the global frame with REP-103, and put `arm_base_link` on the shoulder mounting face

KDL (MoveIt's default IK plugin) rejects a root link with inertia. The current
tree uses a **massless `arm_mount_link` root** and a fixed `torso_base_joint` to
`arm_base_link`:

```xml
<link name="arm_mount_link" />
<joint name="torso_base_joint" type="fixed">
  <origin xyz="0 0 0" rpy="0 0 0" />
  <parent link="arm_mount_link" />
  <child link="arm_base_link" />
</joint>
```

**Current global frame / mount placement.**  `arm_mount_link` is the global
**REP-103** frame (`X` forward, `Y` left, `Z` up). `torso_base_joint` is
identity, so `arm_base_link` sits directly on the shoulder mounting face and shares
that frame. The `arm_base_link` local frame is defined as:

* **Origin** — intersection of the shoulder pitch axis with the flat outer
  shoulder mounting face (CAD axis coordinate `+0.190611 m`; old CAD point
  `(0.237749854779, -0.017545374880, 0.044749796184) m`). In `arm_base_link` the
  face is the plane `y = 0`, centred on the pitch axis; the motor disc lies in
  `y = -0.0566 … 0`.
* **+Y (left)** — outward normal of the mounting face, exactly the positive
  shoulder pitch axis.
* **+X (forward)** — straight-zero arm direction projected onto the plane
  perpendicular to `+Y` and normalized. Because the mounting-face normal is
  held exact, the straight arm at `q = 0` is
  `u = [0.99984222, -0.01776310, 0]`, horizontal and `1.018 deg` toward `-Y`.
* **+Z (up)** — `X × Y`.

The old CAD/mesh frame expressed in `arm_base_link` is the visual/collision origin
`xyz="0.129216716881 -0.190611 -0.076196224599"`,
`rpy="0.321548804295 -0.168220298069 2.300642906559"` (its rotation columns are
the new `X, Y, Z` axes in old CAD coordinates). The base-frame change was
applied as one rigid transform `T_new_old`:

1. `arm_base_link` visual and collision origins: `T_new_old` (same for both so the
   meshes stay aligned).
2. `arm_base_link` inertial: COM `c_new = R_new_old c_old + t_new_old`; tensor
   `I_new = R_new_old I_old R_new_old^T`; inertial `rpy` stays `0 0 0`.
3. `shoulder_pitch_joint` origin: `T_origin_new = T_new_old T_origin_old`
   (giving `xyz="0 -0.034351314016 0"`,
   `rpy="1.570796326795 0.316705328104 3.141592653590"`, local axis `0 0 1` →
   base `+Y`). Downstream joints, axes, limits and link geometry do not change.
4. Verify with Pinocchio: after applying the same rigid transform, all
   downstream link placements match the pre-change URDF to `3.8e-13 m` / `0`
   rotation at `q = 0` and at random `q`; inertia eigenvalues are invariant.
   Re-run `verify_description.py` and `derive_joint_limits.py`; all metrics
   (straight residual/angles, finger separation/mimic, collision clearance) are
   unchanged. The straight-arm vectors simply rotate with the frame.

**Changing the mount later.**  For a future torso, edit only
`torso_base_joint`; its `<origin>` is the pose of the `arm_base_link` mount frame in
`arm_mount_link` (`T_torso_arm_base_link = T_arm_mount_link * T_joint_origin`). Keep
`arm_base_link` and all child joint origins unchanged. If the torso mount axes
match REP-103, only `xyz` is needed; otherwise supply the torso-to-mount
rotation as fixed-axis RPY (`R = Rz(yaw) Ry(pitch) Rx(roll)`). Example:

```xml
<!-- example only: torso CAD supplies the real right-shoulder mount pose -->
<origin xyz="0.00 -0.20 1.35" rpy="0 0 0" />
```

For a left-side/mirrored arm, put the corresponding mount pose and mirroring
transform on `torso_base_joint` (or an outer xacro macro), not inside `arm_base_link`.
When a torso model is added, keep a massless root link for KDL, put torso
inertia on a child link, and attach `arm_base_link` with this fixed joint. If the
`arm_base_link` local frame itself must be redesigned (new mounting face or
convention), repeat the rigid-transform recipe above on `arm_base_link`
visual/collision/inertial and `shoulder_pitch_joint` only, and update the
README tables/comments. Do not move downstream geometry relative to its links.

### Step 3 — Repair the mimic finger

The SolidWorks export chained the right finger under `left_finger`. That is
wrong for a mimic: the right finger would orbit the left pivot and receive the
parent rotation as well as its own mimic rotation.

1. Re-parent `right_finger_joint` to **`gripper_base`**.
2. Keep the joint origin that reproduces the same zero-pose geometry.
3. Add the mimic relation:
   ```xml
   <mimic joint="left_finger_joint" multiplier="1" offset="0"/>
   ```
   The two finger axes are anti-parallel in `gripper_base`, so multiplier `1`
   gives symmetric motion. Multiplier `-1` is asymmetric (the verification
   script reports ~56.7 mm mirror error over the current range versus ~0.6 mm
   for `+1`).
4. `q = 0` is the open pose. Negative `q` closes; positive `q` opens further
   until the CAD finger–finger contact at about `+0.50 rad`.

Only the non-mimic joint should be commanded later (or both with the mimic
handled explicitly in the hardware interface).

### Step 4 — Rebase the URDF to the straight-zero pose

The straight reference requires the upper-arm axis `u`, forearm axis `f` and
gripper approach axis `g` to be collinear:

```text
u(q) = -R_shoulder_yaw_motor(q) · [0, 0, 1]   # upper-arm outward axis
f(q) =  R_wrist_pitch_motor(q)   · [0, 0, 1]   # forearm outward axis
g(q) =  R_gripper_base(q)        · g_local      # gripper approach direction

g_local = normalize(project_z0(midpoint(left/right finger pivot origins))) = [1, 0, 0]
```

`g_local` is the midpoint of the two finger joint origins expressed in the
REP-199 `gripper_base` frame (where `+X` is the approach direction matching
`flange`/`tool0`), projected onto the gripper opening plane (`z = 0`). The helper
reads it from the loaded URDF, so it follows a changed finger layout. (Before
the REP-199 split, the same physical direction in `gripper_base_link` was
`normalize([0.074505, -0.0644115, 0])`.) The functional closed-finger TCP is
the massless `gripper_tcp` link; the straight-solve axis remains the
finger-pivot midpoint.

The documented solve held the eyeballed `q1, q2, q3, q5` fixed and solved
`q4, q6` by least squares on the residual `[u - f; g - f]` (6 residuals,
2 unknowns). Reproduce it on the **pre-rebase** URDF:

```bash
python3 src/detroit_arm_description/scripts/solve_straight_zero.py \
  --urdf /tmp/detroit_arm_cad.urdf \
  --seed=-1.137884859130223,0.01696460032938507,0.5943893300591889,-0.11875220230569417,-2.598097124518759,-0.7979645340118076 \
  --finger-open 0.5943893300591889
```

The seed order is:
`shoulder_pitch, shoulder_yaw, shoulder_roll, elbow_pitch, wrist_roll, wrist_pitch`.
The expected solve is:

```text
elbow_pitch_joint   -0.078996326794 rad  (-4.5262 deg)
wrist_pitch_joint   -0.857929460001 rad  (-49.1557 deg)
residual             5.403e-06
```

Bake each solved angle `theta_i` into the corresponding joint origin:

```text
q_old,i = q_new,i + theta_i

R_origin_new = R_origin_old · Rot(axis_i, theta_i)
rpy_new      = R_to_rpy(R_origin_new)

xyz_new  = xyz_old
axis_new = axis_old
```

`Rot(axis_i, theta_i)` is right-multiplied in the joint-local frame. Visual,
collision and inertial origins inside each link do **not** change, because the
child link frame at the new zero is the old child frame at the target pose.
For the fingers, apply the open-pose angle to both finger origins, each about
its own axis (the right axis is `0 0 -1`), and keep the mimic relation.

Useful checks after editing:

* Old URDF at `q_old*` vs new URDF at `q = 0`: link translations/rotations
  should match to the rounding of the stored `rpy` values. The documented
  comparison was `5.4e-11 m` and `~2.2e-10 rad`.
* Straightness at the new zero: `u-f`, `f-g` and `u-g` are below
  `0.001 deg` in the current model.
* Note: the `theta_i`/origin table here is the state immediately after the
  straight-zero bake (before Step 2's REP-103 base-frame re-expression). The
  later base-frame change updates only `shoulder_pitch_joint` origin `xyz/rpy`
  in the URDF; the baked rotations of every other joint remain as listed.
* The straight pose is singular (J3 and J5 are coaxial with the arm line). Use
  it as a homing/zero reference, **not** as an IK, MoveIt Servo or Cartesian
  control seed. Command motion from a slightly bent ready pose.

If the URDF is already rebased, running the solver with the all-zero seed
should return ~0 offsets. Do not bake the documented old offsets a second
time.

### Step 5 — Regenerate collision meshes

The visual STLs stay detailed; every `<collision>` block points at a decimated
mesh in `meshes/collision/`.

```bash
python3 src/detroit_arm_description/scripts/generate_collision_meshes.py
```

The per-link triangle budgets are in `TARGET_TRIANGLES` in that script. It
prints visual triangles, collision triangles, maximum/95th-percentile/mean
surface deviation and file size. The current result is ~370,490 visual
triangles → 14,896 collision triangles (4.0%), 17.7 MB → 728 KB.

Notes:

* Re-run this after changing any visual STL.
* The decimated meshes are approximations, not convex decompositions. The
  current maximum deviation is a few millimetres; for contact-critical
  planning use at least 5 mm of collision padding or raise the budgets.
* Some source CAD meshes are open/non-manifold or have disjoint components.
  The decimation preserves the overall shape, but stricter FCL checks may need
  primitive or convex-decomposition replacements using the same filenames.
* The verification scripts use the collision meshes, not the visual meshes.

### Step 6 — Set joint types and limits

1. Convert every movable joint from `continuous` to `revolute` (or keep
   `prismatic` where appropriate) and add all four limit fields:
   ```xml
   <limit lower="..." upper="..." effort="..." velocity="..." />
   ```
2. Derive **position** boundaries from the collision meshes:
   ```bash
   python3 src/detroit_arm_description/scripts/derive_joint_limits.py
   ```
   The script sweeps each non-mimic joint with all other joints at `q = 0`,
   applies the finger mimic, excludes parent/child pairs and pairs already
   touching at zero, and bisects the first contact. Current boundaries:
   * `shoulder_yaw`: `-0.502 rad` (contact with `arm_base_link`); no positive
     contact up to +π.
   * `elbow_pitch`: `-2.817 / +2.829 rad` (`shoulder_yaw_link`/`shoulder_roll_link`
     against `wrist_roll_link`); `wrist_pitch`: `-2.98 / +2.98 rad`.
   * fingers (mimic): `-0.83 rad` closing and `+0.50 rad` opening; the next
     finger-to-`wrist_roll_link` contact is ≈`+2.32 rad`, after the fingers
     separate again.
   * `shoulder_pitch`, `shoulder_roll`, `wrist_roll`: no CAD self-contact in
     ±π.
3. Combine those boundaries with the chosen working poses and margins:
   * The RViz poses used `elbow_pitch` `-0.221 … +2.156` and `wrist_pitch`
     `-2.428 … +2.156`.
   * `shoulder_yaw` was pulled back from the `-0.459 rad` screenshot pose
     (3.3 mm clearance) to `-0.400 rad` (≈7.9 mm clearance). `+2.618 rad`
     (+150°) is a soft stop because the torso is not in this package.
   * `shoulder_pitch`, `shoulder_roll`, `wrist_roll` use soft symmetric ±90°
     ranges. These are **not** measured stops; harness twist and torso
     clearance must be checked on hardware.
   * Fingers use `-0.800 … +0.050 rad`, leaving ≈4.3 mm / ≈10.2 mm to the CAD
     contacts.
4. Set `effort` to the rated motor torque and `velocity` to the rated motor
   speed converted to rad/s. These are capability ceilings, not safe command
   speeds. Until the arm is calibrated, cap commanded motion at **≤1.0 rad/s**
   and use zero endpoint velocity. The finger effort is the bare motor rating;
   enforce a grasp current/torque cap in firmware or `ros2_control`.
5. If the zero is rebased again, re-express all position limits in the new
   frame. The old interval shifts by the same `theta_i`; do not reuse the
   current numbers blindly.

### Step 7 — Verify the edited description

```bash
source /opt/ros/humble/setup.bash
cd /home/mohany/Projects/gp/arm

xacro src/detroit_arm_description/urdf/detroit_arm_assembly.urdf.xacro \
  > /tmp/detroit_arm_expanded.urdf
check_urdf /tmp/detroit_arm_expanded.urdf
python3 src/detroit_arm_description/scripts/verify_description.py --samples 1500
python3 src/detroit_arm_description/scripts/derive_joint_limits.py
```

`verify_description.py` expands the Xacro itself and checks:

1. `check_urdf` parses the expanded URDF; exactly one root link; the root is
   massless; all eight movable joints are revolute with valid limits; `q = 0`
   lies inside every limit interval.
2. REP-199 arm/gripper interface: `flange`, `tool0`, `gripper_base`,
   `left_finger`, `right_finger`, `gripper_tcp` links and their joints exist;
   the three reference frames are massless/geometry-free; `gripper_base` mounts
   on `flange` at identity; `tool0` and `gripper_tcp` have `+Z` aligned with the
   approach axis and `gripper_tcp` sits at the documented closed-finger tip.
3. Straight-zero: `u`, `f`, `g` collinear within `0.01 deg`; reports the arm
   Jacobian condition number and warns that the straight pose is singular.
4. Mimic finger: axes anti-parallel; centroid separation at zero (~100.45 mm,
   open); multiplier `+1` is symmetric; fingers do not interpenetrate at the
   lower limit.
5. Collision at `q = 0`: no non-adjacent collision; adjacent CAD overlaps are
   listed and excluded.
6. Random configurations inside the URDF limits (mimic applied): no
   non-adjacent collisions. With `--samples 1500 --seed 1` the current minimum
   clearance is 4.30 mm.

`derive_joint_limits.py` is the independent CAD sweep. The default
`--samples 121` takes roughly 40 s; use `--joint <name>` for a quick check.
The boundaries are geometric, not hardware measurements.

### Step 8 — Build and compare the installed copy

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select detroit_arm_description
source install/setup.bash
```

The package installs `config/`, `launch/`, `meshes/`, `urdf/`, `docs/`,
`scripts/` and `README.md` into
`install/detroit_arm_description/share/detroit_arm_description/`. Confirm the
runtime Xacro sources match the installed copies:

```bash
diff -rq \
  src/detroit_arm_description/urdf/detroit_arm_assembly.urdf.xacro \
  install/detroit_arm_description/share/detroit_arm_description/urdf/detroit_arm_assembly.urdf.xacro
diff -rq \
  src/detroit_arm_description/urdf/detroit_arm.urdf.xacro \
  install/detroit_arm_description/share/detroit_arm_description/urdf/detroit_arm.urdf.xacro
diff -rq \
  src/detroit_arm_description/urdf/detroit_gripper.urdf.xacro \
  install/detroit_arm_description/share/detroit_arm_description/urdf/detroit_gripper.urdf.xacro

diff -rq \
  src/detroit_arm_description/meshes \
  install/detroit_arm_description/share/detroit_arm_description/meshes
```

Then launch RViz (and optionally Gazebo):

```bash
ros2 launch detroit_arm_description display.launch.py
ros2 launch detroit_arm_description gazebo.launch.py gz_args:='-r -s -v 4 empty.sdf'
```

There is no SRDF, `<ros2_control>` block or Gazebo plugin set yet; the
current package is the verified description stage.

---

## 5. Current verified state and remaining hardware work

Current state (single arm):

* `q = 0` is straight and the gripper is open.
* Global frame is REP-103; `arm_mount_link` is massless, `torso_base_joint` is
  identity, and `arm_base_link` origin is the shoulder mounting face centre with
  `+Y` = pitch axis / face normal, straight arm along
  `[0.99984222, -0.01776310, 0]` (`1.018 deg` right of `+X`).
* Link frames follow REP-199 and incoming-joint names:
  `shoulder_pitch_link`, `shoulder_yaw_link`, `shoulder_roll_link`,
  `elbow_pitch_link`, `wrist_roll_link`, then the massless arm interface
  `flange`/`tool0`, the swappable gripper `gripper_base`, `left_finger`,
  `right_finger`, and massless `gripper_tcp`; STL filenames are unchanged.
* The arm/gripper Xacro split is in place:
  `detroit_arm.urdf.xacro` (arm macro `detroit_arm`), `detroit_gripper.urdf.xacro`
  (swappable `detroit_gripper` macro with `prefix`, `parent`, `*origin`), and
  `detroit_arm_assembly.urdf.xacro` (includes both and mounts the gripper on
  `flange`).
* Straight residual `5.403e-06`; axis angles `0.000227 / 0.000210 /
  0.000016 deg` (`u-f / f-g / u-g`).
* Arm Jacobian condition number at the straight pose `≈6.7e8` (expected
  singularity).
* Finger axes anti-parallel; mimic `+1` mirror error `≈0.60 mm` over the
  current range; open centroid separation `≈100.45 mm`.
* 1,500 random configurations inside the limits: 0 collisions, minimum
  non-adjacent clearance `4.30 mm` (finger–finger).
* `shoulder_yaw_link` visual/collision/inertial are rotated `Ry(π)` in the link
  frame (joint frames unchanged); elbow CAD contacts are `-2.817 / +2.829 rad`.
* `check_urdf` succeeds on the expanded assembly and the installed Xacro
  sources match the source.
* `gazebo.launch.py` anchors the spawned model to `world` at `(x, y, z)`
  (`fix_to_world:=true`, default `z:=1.0`) via a Gazebo-only temporary URDF,
  sets `use_sim_time: True` on `robot_state_publisher`, passes
  `on_exit_shutdown: 'true'` to `gz_sim.launch.py`, and works for both
  `detroit_arm_assembly.urdf.xacro` and `detroit_dual_arm.urdf.xacro`
  (`shoulder_z` removed; `left_` arm uses `flip_shoulder="true"`).
  `package.xml` declares `<exec_depend>ros_gz_bridge</exec_depend>`.

Still requires hardware verification:

* true mechanical stops and encoder directions/offsets for all joints;
* harness twist limits for the three ±90° soft-range joints;
* torso clearance (especially the `shoulder_yaw` positive range);
* gripper linkage travel, finger opening/closing sign, and grasp force/current
  limits;
* calibrate the CAD-derived `tool0`/`gripper_tcp` offsets and real grasp point
  on hardware;
* SRDF allowed-collision matrix, `ros2_control`, and MoveIt/Gazebo integration.

---

## 6. Troubleshooting

| Symptom | Cause / action |
| :-- | :-- |
| `xacro: command not found` | `source /opt/ros/humble/setup.bash`; install `ros-humble-xacro`. |
| `check_urdf: command not found` | `source /opt/ros/humble/setup.bash`; install `ros-humble-urdf`. |
| `check_urdf` rejects `.xacro` input | Expand it first (`xacro ... > /tmp/model.urdf`); `check_urdf` only reads plain URDF. |
| Pinocchio cannot find `package://...` meshes | The helpers rewrite URIs to `file://`; use the scripts rather than calling `pin.buildModelFromUrdf` directly on the source Xacro/URDF. |
| `vtk Python module not found` | `sudo apt install python3-vtk9`. |
| KDL complains about root-link inertia | Keep `arm_mount_link` massless and put inertia on `arm_base_link` or below. |
| Need to mount the arm on a torso | Edit only `torso_base_joint` (`xyz/rpy` = pose of `arm_base_link` mount frame in `arm_mount_link`); keep `arm_base_link` geometry and downstream joints unchanged. |
| Straight pose is singular / IK fails | Expected; do not seed IK/Servo at `q = 0`. Use a bent ready pose. |
| Finger sign looks wrong | Use `verify_description.py`; correct mimic gives ~0.6 mm mirror error, `-1` gives ~56.7 mm. |
| Limits no longer match after a rebase | Re-run `derive_joint_limits.py` and shift/re-derive the intervals; do not reuse old numbers. |
| Collision check fails after mesh replacement | Re-run `generate_collision_meshes.py`, inspect the deviation table, and increase padding/budgets if needed. |
| Gazebo freezes at ~100% CPU on spawn / `ign model --list` hangs | Unfixed triangle-mesh collisions touching `ground_plane` at `z=0` stall DART. Launch with the default `fix_to_world:=true z:=1.0` in `gazebo.launch.py`. |
