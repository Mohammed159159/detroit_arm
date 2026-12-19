# detroit_arm_description

ROS 2 Humble description package for the **detroit** dual-arm semi-humanoid robot
(2 x 6-DoF DaMiao QDD arms + 2 x DM-J6216P-driven grippers).

> **Scope right now:** one 6-DoF arm + gripper (`arm_mount_link` -> ... -> fingers).
> The arm will be mirrored into `left_arm` / `right_arm` once the single arm is
> confirmed in RViz / MoveIt 2. It is the first building block for the MoveIt 2
> stage of the control stack. The all-zero joint state (`q = 0`) is the
> straight-arm / open-gripper reference defined under
> [Straight zero reference](#straight-zero-reference-q--0-open-gripper).

Target platform: Ubuntu 22.04 LTS + ROS 2 Humble Hawksbill, MoveIt 2, Gazebo
Fortress (`ign gazebo`), CycloneDDS RMW.

---

## Package layout

The Xacro sources are expanded automatically by `display.launch.py` /
`gazebo.launch.py` and by the verification scripts. The arm-and-gripper split
follows REP-199 so the gripper can be swapped without touching the arm macro
(see [REP-199 arm / gripper split and interface frames](#rep-199-arm--gripper-split-and-interface-frames)).

```
detroit_arm_description/
├── CMakeLists.txt                    # ament_cmake, installs everything to share/
├── package.xml                       # format 3 (ROS 2)
├── README.md
├── docs/
│   └── URDF_WORKFLOW.md              # step-by-step maintenance / rebuild methodology
├── scripts/
│   ├── urdf_common.py                # shared URDF/xacro/Pinocchio/STL helpers
│   ├── verify_description.py         # REP-199 frames, straight-zero, mimic, collision checks
│   ├── derive_joint_limits.py        # CAD self-contact sweep for position limits
│   ├── solve_straight_zero.py        # solve + print URDF zero-rebase offsets
│   ├── generate_collision_meshes.py  # VTK decimation of the visual STLs
├── config/
│   ├── display.rviz                  # RViz2 config used by display.launch.py
│   └── joint_names_detroit_arm.yaml  # joint names in chain order (ros2_control / MoveIt later)
├── launch/
│   ├── display.launch.py             # robot_state_publisher + joint_state_publisher[_gui] + RViz2
│   └── gazebo.launch.py              # Gazebo Fortress (ign gazebo) + spawn from /robot_description
├── meshes/
│   ├── *.STL                         # detailed visual STLs (9 files)
│   └── collision/*_collision.STL     # low-poly collision STLs (9 files)
└── urdf/
    ├── detroit_arm.urdf.xacro        # 6-DoF arm + REP-199 flange/tool0 (no gripper)
    ├── detroit_gripper.urdf.xacro    # swappable two-finger gripper macro (gripper_base/fingers/tcp)
    ├── detroit_arm_assembly.urdf.xacro  # top-level assembly: arm + gripper on flange
    └── detroit_arm.csv               # SolidWorks-to-URDF export metadata (not loaded at runtime)
```

The `install_dependencies.sh` script lives in the **workspace root** (`scripts/install_dependencies.sh`).
Package-internal scripts under `scripts/`: `generate_collision_meshes.py`
(regenerate `meshes/collision/`), `verify_description.py`, `derive_joint_limits.py`,
`solve_straight_zero.py`, `urdf_common.py`. The complete methodology is in
[`docs/URDF_WORKFLOW.md`](docs/URDF_WORKFLOW.md).

### Maintenance / reproducing the description

Use the workflow document when the CAD, meshes or URDF change. The reusable
entry points are:

| Script | What it does |
| :-- | :-- |
| `scripts/verify_description.py` | Runs `check_urdf`, REP-199 frame, straight-zero, mimic-finger, collision and random-limit checks. |
| `scripts/derive_joint_limits.py` | Sweeps each joint against the collision meshes and reports first-contact boundaries. |
| `scripts/solve_straight_zero.py` | Solves the straight pose and prints the `origin rpy` values to bake for a new zero. |
| `scripts/generate_collision_meshes.py` | Rebuilds the low-poly collision STLs with VTK. |
| `install_dependencies.sh` (workspace root) | Installs the ROS 2 / Python dependencies. |

```bash
# from the workspace root: arm/
source /opt/ros/humble/setup.bash
python3 src/detroit_arm_description/scripts/verify_description.py --samples 1500
python3 src/detroit_arm_description/scripts/derive_joint_limits.py
```

---

## Kinematic tree

```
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

### Link frames

Arm link names follow their incoming joint (with the massless `flange`/`tool0`
REP-199 interface frames as explicit exceptions), while the STL filenames stay
unchanged. The gripper links use the REP-199 names `gripper_base`,
`left_finger`, `right_finger` and `gripper_tcp`.

| Current link name | Incoming joint | Mesh file (unchanged) | Frame sits on |
| :-- | :-- | :-- | :-- |
| `arm_mount_link` | (root) | - | massless global root |
| `arm_base_link` | `torso_base_joint` (fixed) | `base_link.STL` | shoulder plate / pitch-axis intersection |
| `shoulder_pitch_link` | `shoulder_pitch_joint` | `shoulder_roll_motor.STL` | shoulder pitch motor axis |
| `shoulder_yaw_link` | `shoulder_yaw_joint` | `roll_part.STL` | shoulder yaw motor axis |
| `shoulder_roll_link` | `shoulder_roll_joint` | `shoulder_yaw_motor.STL` | shoulder roll (upper-arm) motor axis |
| `elbow_pitch_link` | `elbow_pitch_joint` | `wrist_roll_motor.STL` | elbow pitch motor axis |
| `wrist_roll_link` | `wrist_roll_joint` | `wrist_pitch_motor.STL` | wrist roll (forearm) motor axis |
| `flange` | `wrist_pitch_joint` | - (massless) | wrist output mounting face, REP-103 `+X` out |
| `tool0` | `tool0_joint` (fixed) | - (massless) | same point as `flange`, `+Z` out |
| `gripper_base` | `gripper_mount_joint` (fixed) | `gripper_base.STL` | flush on `flange` (identity mount) |
| `left_finger` | `left_finger_joint` | `left_finger.STL` | left finger hinge axis |
| `right_finger` | `right_finger_joint` (mimic) | `right_finger.STL` | right finger hinge axis |
| `gripper_tcp` | `gripper_tcp_joint` (fixed) | - (massless) | closed-finger working tip, `+Z` out |

### REP-199 arm / gripper split and interface frames

Following REP-199, the arm and the swappable gripper live in separate Xacro
files and join at the permanent `flange` frame:

| File | Contents / role |
| :-- | :-- |
| `urdf/detroit_arm.urdf.xacro` | Macro `detroit_arm` (`prefix`): `arm_mount_link` through `wrist_pitch_joint`, ending with massless `flange` and fixed massless `tool0`. No gripper links. |
| `urdf/detroit_gripper.urdf.xacro` | Macro `detroit_gripper` (`prefix`, `parent`, `*origin`): fixed mount joint, `gripper_base` (mesh + inertia + collision), `left_finger`, `right_finger`, mimic joint, and massless `gripper_tcp`. |
| `urdf/detroit_arm_assembly.urdf.xacro` | Top-level assembly: includes both files, expands `detroit_arm`, then attaches `detroit_gripper` to `parent="flange"` with `<origin xyz="0 0 0" rpy="0 0 0" />`. |

```xml
<xacro:detroit_arm prefix="" />
<xacro:detroit_gripper prefix="" parent="flange">
  <origin xyz="0 0 0" rpy="0 0 0" />
</xacro:detroit_gripper>
```

To swap the end effector, write another gripper macro (for example a suction
cup or three-finger hand) that accepts the same `prefix parent *origin` arguments
and attach it to `flange` in `detroit_arm_assembly.urdf.xacro`; the arm macro and
its `flange`/`tool0` frames do not change. For a mirrored second arm, pass a
distinct prefix (for example `prefix="left_"` to both macros and
`parent="left_flange"` to the gripper).

The REP-199 frames do different jobs:

| Frame | Belongs to | Position/orientation | Geometry/mass | Purpose |
| :-- | :-- | :-- | :-- | :-- |
| `flange` | Arm (permanent) | `wrist_pitch_joint` output; REP-103 `+X` out along the wrist mounting face normal | massless, geometry-free | Mechanical/electrical mounting face for any swappable end effector. |
| `tool0` | Arm (permanent) | Same origin as `flange` (`xyz="0 0 0"`), child with `rpy="0 1.570796326795 0"` so `+Z` points out along `flange` `+X` | massless, geometry-free | Arm controller's null-tool frame (zero tool offset); stays even when a gripper is attached. |
| `gripper_base` | Gripper macro | Mounted flush on `flange` at identity (`gripper_mount_joint`, `xyz="0 0 0" rpy="0 0 0"`); mesh visual/collision re-expressed by `rpy="0 0 0.712866866794"` | real link (STL mesh, mass, inertia, collision) | Physical root of the gripper subtree; swapped as a unit with the gripper. |
| `left_finger`, `right_finger` | Gripper macro | Hinge origins re-expressed in the new `gripper_base` frame | real finger links | Finger bodies; `right_finger_joint` mimics the left. |
| `gripper_tcp` | Gripper macro | Fixed at `xyz="0.170403643780 0.005353623580 -0.001177224526"` in `gripper_base`, `rpy="0 1.570796326795 0"` (`+Z` out) | massless, geometry-free | Functional tool-center point at the midpoint of the closest points of the two closed finger collision meshes (`q = -0.8 rad`), used as the MoveIt/IK grasp target. |

How the split keeps the physical model identical:

* `wrist_pitch_joint` now ends at massless `flange` at the old wrist output
  origin. Its origin orientation was right-multiplied by the rotation whose
  columns are `[g_local, y, z]` (with `g_local` the finger-pivot midpoint
  projected onto the gripper opening plane), making `flange` `+X` equal the
  gripper approach direction at `q = 0` (`[0.99984222, -0.01776310, 0]`). Its
  current origin is `xyz="-0.0025589 -0.0015659 0.184"`,
  `rpy="-3.141592581435 -1.570792653590 0.549196254640"`.
* The gripper geometry was re-expressed in the new `gripper_base` frame: its
  mesh origin `rpy="0 0 0.712866866794"`, inertial COM
  `xyz="0.0619679826357896 0.00510837140685052 0.00144450786961475"` and
  inertia tensor rotated by the same rigid transform; finger joint origins were
  rotated by the inverse transform. Inertia eigenvalues and total mass are
  unchanged.
* Pinocchio comparison of the pre-split URDF vs the split assembly at `q = 0`
  and random joint angles: max link translation difference `4.8e-13 m`, max
  rotation difference `4.5e-13 rad`, world COM difference `5.7e-15 m`,
  collision geometry placements `4.8e-13`; the straight-zero metrics, mimic
  finger mirror error and collision clearances are unchanged.
* `verify_description.py` checks the split structure, massless interface
  frames, identity flange ↔ gripper_base mount, `tool0`/`gripper_tcp` `+Z`
  alignment with the approach axis, and TCP coordinates.

### Global frame (REP-103) and shoulder mounting face

`arm_base_link` is oriented per **REP-103** (`+X` forward, `+Y` left, `+Z` up) and
its origin sits directly on the shoulder mounting face:

* **Origin** — centre of the flat outer shoulder mounting face of the
  `arm_base_link` motor disc: the point where the shoulder pitch axis intersects
  the face plane (old CAD axis coordinate `+0.190611 m`, i.e. old CAD point
  `(0.237749854779, -0.017545374880, 0.044749796184) m`).
* **+X (forward)** — normalized projection of the straight-zero arm line onto
  the mounting-face plane (perpendicular to the shoulder pitch axis). Because
  the exact mounting-face normal is fixed as `+Y`, the straight-arm line at
  `q = 0` is not exactly perpendicular to it; after projection it lies at
  `[0.99984222, -0.01776310, 0]`, i.e. horizontal and `1.018 deg` toward `-Y`.
* **+Y (left)** — outward normal of the mounting face, exactly
  `+shoulder pitch axis`; it points from the arm motor toward the torso side.
* **+Z (up)** — `X × Y`.

In `arm_base_link` coordinates the mounting face is therefore the plane
`y = 0`, centred on the pitch axis. The base motor disc occupies `y = -0.0566 …
0` and reaches radius ≈`0.050 m` in X/Z (the flat planar mounting face itself
has radius ≈`0.0385 m`, area ≈`46.5 cm²`). `shoulder_pitch_joint` lies on the
pitch axis at `(0, -0.034351314016, 0)` m with local axis `0 0 1`, which maps
to `+Y` in `arm_base_link`.

The original CAD/mesh frame expressed in `arm_base_link` is the visual/collision
origin:

```text
xyz = 0.129216716881 -0.190611 -0.076196224599
rpy = 0.321548804295 -0.168220298069 2.300642906559
```

Equivalently, the new REP-103 axes expressed in old CAD coordinates (columns
`X, Y, Z`) are:

```text
X = [-0.657343584545, -0.671798841056,  0.341446524383]   # forward
Y = [ 0.734756602536, -0.672017229660,  0.092334056939]   # left / pitch axis
Z = [ 0.167428034951,  0.311575288167,  0.935354848662]   # up
```

The `arm_base_link` visual, collision and inertial blocks and the
`shoulder_pitch_joint` origin were re-expressed with the same rigid transform;
the physical pose of every downstream link is unchanged (max difference
`3.8e-13 m` / `0 rad` at `q = 0`, and the same under random joint angles).
`inertia` eigenvalues and the physical COM are unchanged to numerical
precision. The verification scripts still pass with the same straight-zero
residual, finger geometry and collision clearances.

### Joint table

Joint `<axis>` components are the original local CAD axes. Joint `origin rpy`
values are the **final** orientations after baking the straight-zero offsets
(see [Straight zero reference](#straight-zero-reference-q--0-open-gripper)) and,
for `arm_base_link`, after the REP-103 re-expression above; `shoulder_pitch_joint`
is the only arm joint whose `origin xyz` changed in that re-expression
(re-expressed in the new `arm_base_link`). The REP-199 split adds the massless
`flange`/`tool0`/`gripper_tcp` frames and re-expresses `wrist_pitch_joint` and
the gripper link frames (see [REP-199 arm / gripper split](#rep-199-arm--gripper-split-and-interface-frames)); values are printed to 12 decimal places so re-parsing the
URDF preserves the zero pose.

| Joint | Type | Axis (local) | Parent -> Child | Origin xyz (m) | Origin rpy (rad) | Notes |
| :-- | :-- | :-- | :-- | :-- | :-- | :-- |
| `torso_base_joint` | fixed | - | `arm_mount_link` -> `arm_base_link` | `0 0 0` | `0 0 0` | identity now: `arm_mount_link` shares the `arm_base_link` mount frame; edit this joint to mount on a torso later, see below |
| `shoulder_pitch_joint` | revolute | `0 0 1` | `arm_base_link` -> `shoulder_pitch_link` | `0 -0.034351314016 0` | `1.570796326795 0.316705328104 3.141592653590` | J1; Pitch; axis maps to `arm_base_link` `+Y` (mounting-face normal) |
| `shoulder_yaw_joint` | revolute | `0 0 1` | `shoulder_pitch_link` -> `shoulder_yaw_link` | `7.7851e-05 -0.00023757 -0.08225` | `-1.570728904790 -1.553828235901 -2.824956392686` | J2; axis is the `f1` (x) axis -> Yaw |
| `shoulder_roll_joint` | revolute | `0 0 1` | `shoulder_yaw_link` -> `shoulder_roll_link` | `-0.00010241 0.13145 0.00025` | `1.990453775377 1.570792315679 0.420453391764` | J3; axis is the upper-arm / `f3` (z) axis -> Roll (zero-pose calibration) |
| `elbow_pitch_joint` | revolute | `0 0 1` | `shoulder_roll_link` -> `elbow_pitch_link` | `0 0.0036988 -0.15465` | `3.141592502205 1.570796037083 1.570792513645` | J4; Pitch |
| `wrist_roll_joint` | revolute | `0 0 -1` | `elbow_pitch_link` -> `wrist_roll_link` | `0.061 0 0.0037019` | `1.570803363561 -1.021599999989 1.570790324825` | J5; rotates about the forearm long axis -> Roll (zero-pose calibration) |
| `wrist_pitch_joint` | revolute | `0 0 1` | `wrist_roll_link` -> `flange` | `-0.0025589 -0.0015659 0.184` | `-3.141592581435 -1.570792653590 0.549196254640` | J6; Pitch; ends at massless REP-199 `flange` (`+X` out) |
| `tool0_joint` | fixed | - | `flange` -> `tool0` | `0 0 0` | `0 1.570796326795 0` | permanent controller null-tool frame; `+Z` out along `flange` `+X`, massless |
| `gripper_mount_joint` | fixed | - | `flange` -> `gripper_base` | `0 0 0` | `0 0 0` | swappable gripper macro mount flush on `flange` |
| `left_finger_joint` | revolute | `0 0 1` | `gripper_base` -> `left_finger` | `0.098436334958 -1.637868715e-07 -0.026274` | `1.570801296013 -0.752519330054 3.141564048860` | `q = 0` is open; negative `q` closes (provisional limit, see [Joint limits](#joint-limits)) |
| `right_finger_joint` | revolute | `0 0 -1` | `gripper_base` -> `right_finger` | `0.098539159530 1.637868715e-07 0.024209` | `1.570801177238 0.720849330054 3.141570604921` | `<mimic joint="left_finger_joint" multiplier="1" offset="0"/>`; same limits as left finger |
| `gripper_tcp_joint` | fixed | - | `gripper_base` -> `gripper_tcp` | `0.170403643780 0.005353623580 -0.001177224526` | `0 1.570796326795 0` | massless functional TCP at closed-finger tip; `+Z` out along approach |

### Joint limits

All eight movable joints are `type="revolute"` with explicit
`<limit lower upper effort velocity>`. Angles are in **radians** in the URDF
frame, i.e. relative to the straight-arm / open-gripper zero (negative finger
`q` closes; see [Straight zero reference](#straight-zero-reference-q--0-open-gripper)).

| Joint | lower (rad) | upper (rad) | effort (N·m) | velocity (rad/s) | Basis for position range |
| :-- | --: | --: | --: | --: | :-- |
| `shoulder_pitch_joint` | -1.571 | 1.571 | 20.0 | 18.8 | soft ±90°; no CAD self-contact in ±π (torso not modelled) |
| `shoulder_yaw_joint` | -0.400 | 2.618 | 20.0 | 18.8 | CAD contact with `arm_base_link` at -0.502 rad; -0.400 leaves ~7.9 mm. +150° soft stop (no CAD contact to +π) |
| `shoulder_roll_joint` | -1.571 | 1.571 | 10.0 | 20.9 | soft ±90°; no CAD self-contact in ±π |
| `elbow_pitch_joint` | -0.221 | 2.156 | 10.0 | 20.9 | RViz limit poses; CAD contact only at -2.82 / +2.83 rad |
| `wrist_roll_joint` | -1.571 | 1.571 | 1.8 | 10.6 | soft ±90°; no CAD self-contact in ±π |
| `wrist_pitch_joint` | -2.428 | 2.156 | 5.0 | 27.2 | RViz limit poses; CAD contact only at -2.98 / +2.98 rad |
| `left_finger_joint` | -0.800 | 0.050 | 10.0 | 20.9 | CAD finger–finger contact at ≈ -0.83 rad (closing) and ≈ +0.50 rad (opening), mimic active; bounds leave ~4.3 mm / ~10.2 mm |
| `right_finger_joint` | -0.800 | 0.050 | 10.0 | 20.9 | mimic of `left_finger_joint` (`multiplier="1"`, `offset="0"`) |

#### Position limits: CAD self-contact sweep

Single-joint sweeps (`[-π, π]`, all other joints at `q = 0`) of the decimated
collision meshes in Pinocchio, ignoring pairs that already touch at `q = 0` and
parent/child pairs, give these **geometric contact boundaries**. The sweep is
automated by `scripts/derive_joint_limits.py` (see
[`docs/URDF_WORKFLOW.md`](docs/URDF_WORKFLOW.md)):

| Joint | first contact, negative | first contact, positive | contact pair |
| :-- | :-- | :-- | :-- |
| `shoulder_pitch_joint` | none in ±π | none in ±π | - |
| `shoulder_yaw_joint` | -0.502 rad (-28.8°) | none in ±π | `arm_base_link` – `shoulder_roll_link` |
| `shoulder_roll_joint` | none in ±π | none in ±π | - |
| `elbow_pitch_joint` | -2.82 rad (-161°) | +2.83 rad (+162°) | `shoulder_yaw_link` – `wrist_roll_link` (neg); `shoulder_roll_link` – `wrist_roll_link` (pos) |
| `wrist_roll_joint` | none in ±π | none in ±π | - |
| `wrist_pitch_joint` | -2.98 rad (-171°) | +2.98 rad (+171°) | `wrist_roll_link` – finger |
| fingers (mimic) | ≈ -0.83 rad (-48°) | ≈ +0.50 rad (+29°) | finger – finger in both directions; the next `wrist_roll_link` contact is ≈ +2.32 rad, only after the fingers separate again |

How the URDF values were chosen from that:

* **RViz limit poses (user-provided):** screenshot 1 (`elbow +2.156`,
  `wrist_pitch +2.156`) and screenshot 2 (`elbow -0.221`, `wrist_pitch -2.428`)
  are the chosen working ranges for the elbow and wrist-pitch. Both are inside
  the CAD contact boundaries, so no self-collision limits them at those angles.
* **`shoulder_yaw`:** screenshot 3 had `yaw = -0.459 rad`, which is only 3.3 mm
  from `arm_base_link` contact at -0.502 rad. The URDF lower bound is pulled back to
  **-0.400 rad** (~7.9 mm clearance). The upper bound **+2.618 rad (+150°)** is a
  soft stop because the CAD never contacts up to +π, but the torso (not in this
  package) will.
* **`shoulder_pitch`, `shoulder_roll`, `wrist_roll`:** no CAD self-contact in
  ±π. These are given a **soft symmetric ±90°** working range. They are *not*
  measured mechanical stops; the real range is set by harness/cable twist and
  torso clearance and must be verified on hardware.
* **Fingers:** `q = 0` is the chosen open pose, so the upper bound allows
  only a small margin (`+0.05`). Negative `q` closes; `-0.800` stops just short
  of the CAD finger–finger contact (≈ -0.83 rad, ~4.3 mm gap) so the jaws do not
  interpenetrate in the model.

#### Effort and velocity: motor ratings

`effort` is the **rated (continuous) torque** and `velocity` is the **rated
motor speed** converted to rad/s — motor capability ceilings, not safe motion
speeds.

| Joint | Motor | Rated torque (N·m) | Peak torque (N·m) | Rated speed |
| :-- | :-- | --: | --: | --: |
| `shoulder_pitch_joint` | ROBSTRIDE 03 | 20 | n/a | 180 rpm = 18.8 rad/s |
| `shoulder_yaw_joint` | ROBSTRIDE 03 | 20 | n/a | 180 rpm = 18.8 rad/s |
| `shoulder_roll_joint` | DM-J6216P-2EC | 10 | 45 | 200 rpm = 20.9 rad/s |
| `elbow_pitch_joint` | DM-J6216P-2EC | 10 | 45 | 200 rpm = 20.9 rad/s |
| `wrist_roll_joint` | EduLite 05 | 1.8 | 6 | not published; 19 W / 1.8 N·m ≈ 10.6 rad/s |
| `wrist_pitch_joint` | ROBSTRIDE 00 | 5 | n/a | 260 rpm = 27.2 rad/s |
| `left_finger_joint` | DM-J6216P-2EC | 10 | 45 | 200 rpm = 20.9 rad/s |
| `right_finger_joint` | (mimic) | 10 | 45 | 20.9 rad/s |

> **Safety / bring-up caveats**
> * The URDF `velocity` values are motor-capability ceilings. They must not be
>   executed directly: MoveIt velocity scaling, the trajectory controller and
>   the 400 Hz/200 Hz supervisor must cap actual joint speed. Until the arm is
>   calibrated on hardware, keep commanded motion ≤ **1.0 rad/s** and ramp
>   trajectories with zero endpoint velocity.
> * The finger `effort = 10 N·m` is the bare motor rating, not a sane pinch
>   force. The gripper linkage/travel is unverified; enforce a grasp current /
>   torque cap in firmware or `ros2_control`.
> * All values assume the straight-zero convention. If the URDF is reverted to
>   CAD zero, `shoulder_yaw_joint` bounds shift by the 0.972° zero offset and
>   the finger bounds shift by +0.594389 rad (34.056°).
> * Still to measure on hardware: true mechanical stops, harness twist limits
>   for the three ±90° soft-range joints, torso clearance, and gripper linkage
>   travel.

### Joint naming convention (Roll / Pitch / Yaw)

Joint names follow the tool-frame convention in the reference diagram:

* **Roll** = rotation about the tool/approach axis, `f3`/`m3` (tool z, third axis of the tool frame).
* **Pitch** = rotation about the transverse axis, `f2`/`m2` (tool y).
* **Yaw** = rotation about the remaining lateral axis, `f1`/`m1` (tool x).

Where there is no tool frame attached (shoulder, elbow), the same axes are
taken from the arm geometry. Because joint origins carry rotations, the axis
checked is the **world direction at the straight-zero pose** (`q = 0`) computed
by multiplying through the joint-origin `rpy`:

| Joint | Zero-pose axis in `arm_base_link` (REP-103) | Geometry / frame role | Motion |
| :-- | :-- | :-- | :-- |
| `shoulder_pitch_joint` (J1) | `(0.000, 1.000, 0.000)` | base shoulder pitch axis = mounting-face outward normal | Pitch |
| `shoulder_yaw_joint` (J2) | `(0.000, 0.000, -1.000)` | `f1`, perpendicular to J1 and to the arm line | Yaw |
| `shoulder_roll_joint` (J3) | `(-0.999842, 0.017763, 0.000000)` | `f3`, anti-parallel to upper-arm axis `u` (`dot = -1`) | Roll |
| `elbow_pitch_joint` (J4) | `(-0.017605, -0.990974, 0.132894)` | perpendicular to the straight arm line | Pitch |
| `wrist_roll_joint` (J5) | `(-0.999842, 0.017759, 0.000001)` | anti-parallel to forearm axis `f` (`dot = -1`); coaxial with J3 at straight zero | Roll |
| `wrist_pitch_joint` (J6) | `(-0.017618, -0.991715, 0.127241)` | perpendicular to the straight arm line | Pitch |

At the original CAD zero, the shoulder relation `axis(J1) x axis(J2) =
axis(J3)` held (to CAD rounding), i.e. with `f3 = axis(J3)`, `f2 = axis(J1)`
and `f1 = axis(J2)`. That identity is **not exact in the rebased straight
zero**, because the zero now includes the J2 offset (`0.972 deg`): J3 is
rotated about 1.02 deg away from `J1 x J2`, while J2 stays perpendicular to
both J1 and J3. The joint names still follow the CAD roll/pitch/yaw
assignment above.

This naming follows the physical axes; before this fix, J2 was named
`shoulder_roll_joint` (but rotates about `f1` = Yaw) and J3 was named
`shoulder_yaw_joint` (but rotates about `f3` = Roll); the names were swapped in
the URDF, CSV, and `config/joint_names_detroit_arm.yaml`.

`elbow_pitch_joint` and the two wrist joints were already consistent with the
convention and keep their names. The wrist stays 2-DoF (roll + pitch, no yaw),
matching the control guides.

**Link names follow the incoming joint** (`<segment>_<axis>_link`):
`shoulder_pitch_link` is the link between `shoulder_pitch_joint` and
`shoulder_yaw_joint`, and `shoulder_roll_link` is the link between
`shoulder_roll_joint` and `elbow_pitch_joint` (see [Link frames](#link-frames)).
Mesh filenames keep their CAD part names so they stay recognisable in the
SolidWorks export and existing `package://...meshes/*.STL` paths stay valid.

### Straight zero reference (q = 0, open gripper)

The URDF joint origins are rebased so that **all joints at `q = 0`** put the arm
in the straight reference pose and leave the gripper open. This is a URDF
kinematic convention; physical encoder zero/homing still has to be calibrated
on the real arm.

#### Geometric definition of "straight"

Straight means the upper-arm axis, forearm axis and gripper approach axis are
collinear at the same time:

```text
u(q) = -R_shoulder_yaw_motor(q) * [0, 0, 1]   # upper-arm outward axis (-z)
f(q) =  R_wrist_pitch_motor(q)    * [0, 0, 1]   # forearm outward axis (+z)
g(q) =  R_gripper_base(q)         * g_local      # gripper approach direction

g_local = normalize([0.098487747244, 0, 0]) = [1, 0, 0]   # in gripper_base
```

`g_local` is the midpoint between the two finger pivot origins in the REP-199
`gripper_base` frame (`left_finger_joint` x = `0.098436334958`, right =
`0.098539159530`), projected onto the gripper opening plane (`z = 0`). In the
new frame this is exactly `+X`, which is also the `flange`/`gripper_tcp` `+Z`
outward axis; the helper reads it from the loaded URDF, so it follows a changed
finger layout. The functional closed-finger TCP is exposed separately as the
massless `gripper_tcp` link (see
[REP-199 arm / gripper split and interface frames](#rep-199-arm--gripper-split-and-interface-frames)).
In the pre-split `gripper_base_link` frame the same physical direction was
`normalize([0.074505, -0.0644115, 0])`.

`u = f = g` fixes two degrees of freedom but not the roll around the straight
line, so the method was: hold the eyeballed `q1, q2, q3, q5` fixed (preserving
the chosen arm direction and gripper roll), and solve `q4, q6` by nonlinear
least squares on the residual

```text
r(q) = [ u(q) - f(q) ; g(q) - f(q) ]        # 6 residuals, 2 unknowns
```

using the URDF forward kinematics with the origin `rpy` values as parsed. The
eyeballed values below were read from the live `/joint_states` for the RViz
screenshot (sliders show only 3 decimals; full-precision values are used here).

| Joint | Eyeballed `q_old` (rad) | Eyeballed (deg) |
| :-- | --: | --: |
| `shoulder_pitch_joint` | `-1.137884859130223` | `-65.196` |
| `shoulder_yaw_joint` | `0.01696460032938507` | `0.972` |
| `shoulder_roll_joint` | `0.5943893300591889` | `34.056` |
| `elbow_pitch_joint` | `-0.11875220230569417` | `-6.804` |
| `wrist_roll_joint` | `-2.598097124518759` | `-148.860` |
| `wrist_pitch_joint` | `-0.7979645340118076` | `-45.720` |

Only the elbow and wrist pitch changed in the solve:

| Joint | Exact straight `q_old*` (rad) | Exact straight (deg) | Correction `q_old* - q_eyeballed` (deg) |
| :-- | --: | --: | --: |
| `shoulder_pitch_joint` | `-1.137884859130223` | `-65.196000` | `0.000000` |
| `shoulder_yaw_joint` | `0.01696460032938507` | `0.972000` | `0.000000` |
| `shoulder_roll_joint` | `0.5943893300591889` | `34.056000` | `0.000000` |
| `elbow_pitch_joint` | `-0.078996326794322` | `-4.526156` | `+2.277844` |
| `wrist_roll_joint` | `-2.598097124518759` | `-148.860000` | `0.000000` |
| `wrist_pitch_joint` | `-0.857929460000790` | `-49.155737` | `-3.435737` |

Result at that pose:

```text
u = f = g = [0.99984222, -0.01776310, 0.00000000]
angle(u, f) = 0.000227 deg
angle(f, g) = 0.000210 deg
angle(u, g) = 0.000017 deg
residual norm = 5.40e-6
```

The straight line is horizontal and almost exactly `arm_base_link` `+X`; it is
`1.018 deg` toward `-Y` because the global frame keeps `+Y` exactly on the
shoulder pitch axis / mounting-face normal, while `+X` is the horizontal
projection of the straight-arm line. The tiny residual is the unavoidable
result of the small lateral CAD offsets between the joint origins and of the
`g_local` approximation, not an unconverged solve.

**Singularity warning:** at this straight pose J3 and J5 are coaxial with the
arm line, so the 6x6 end-effector Jacobian is effectively singular (singular
values `[1.792, 1.414, 1.132, 0.363, 1.19e-3, ~3e-9]`, condition number
~`6.7e8`). Use the straight pose as the zero/calibration reference, not as the
starting seed for IK, MoveIt Servo or other Cartesian control; command motion
from a slightly bent ready pose.

#### How the offsets were baked into the URDF

With `theta_i = q_old*[i]` for each joint, the new variable is
`q_new = q_old - theta_i`, and the joint origin is changed only in orientation:

```text
q_old,i = q_new,i + theta_i

R_origin_new = R_origin_old * Rot(axis_i, theta_i)
rpy_new      = R_to_rpy(R_origin_new)     # URDF: R = Rz(yaw) Ry(pitch) Rx(roll)

xyz_new = xyz_old          (unchanged)
axis_new = axis_old        (unchanged)
```

`Rot(axis_i, theta_i)` is right-multiplied in the joint-local frame. This gives

```text
T_child_new(q_new)
  = T_parent * T_origin_old * Rot(axis_i, theta_i) * Rot(axis_i, q_new)
  = T_child_old(q_new + theta_i)
```

so `q_new = 0` produces exactly the old pose at `q_old = theta_i`. Because the
child link frame at the new zero is the old child frame at the target pose,
visual, collision and inertial origins inside each link need no changes; the
joint axis is also unchanged because rotating about `axis_i` leaves `axis_i`
invariant. For an axis of `0 0 -1` (J5 and right finger), the rotation is
`Rz(-theta_i)`. Values are stored to 12 decimal places.

Final offsets and new origin orientations:

| Joint | `theta_i` (rad) | `theta_i` (deg) | New origin `rpy` (rad) |
| :-- | --: | --: | :-- |
| `shoulder_pitch_joint` | `-1.137884859130223` | `-65.196` | `1.453340259912 0.663362547103 0.757433808164` |
| `shoulder_yaw_joint` | `0.01696460032938507` | `0.972` | `-1.570728904790 -1.553828235901 -2.824956392686` |
| `shoulder_roll_joint` | `0.5943893300591889` | `34.056` | `1.570808624285 1.437503323518 0.000808131592` |
| `elbow_pitch_joint` | `-0.078996326794322` | `-4.526156` | `3.141592502205 1.570796037083 1.570792513645` |
| `wrist_roll_joint` | `-2.598097124518759` | `-148.860` | `1.570803429841 -1.027300797713 1.570790247253` |
| `wrist_pitch_joint` | `-0.857929460000790` | `-49.155737` | `-1.570801943272 -0.857929459993 -1.021595751191` |
| `left_finger_joint` | `0.5943893300591889` | `34.056` | `1.570801296013 -0.752519330054 2.428697182066` |
| `right_finger_joint` | `0.5943893300591889` | `34.056` | `1.570801177238 0.720849330054 2.428703738127` |

These are the values after the straight-zero bake, before the later REP-103
`arm_base_link` re-expression and REP-199 split. The base-frame change further
updates only the `shoulder_pitch_joint` origin (`xyz` and `rpy`); the REP-199
split then updates only the `wrist_pitch_joint` origin `rpy` (child `flange`)
and re-expresses the gripper base/finger frames, without changing the physical
pose of any link. Current values are in the [joint table](#joint-table).

#### Open gripper

The open-gripper pose from the screenshot had
`left_finger_joint = 0.5943893300591889 rad` (`34.056 deg`). That value was
baked into **both** finger origins (`theta_f` on the left axis `0 0 1` and
`-theta_f` about local z on the right axis `0 0 -1`), while the right finger
keeps `<mimic joint="left_finger_joint" multiplier="1" offset="0"/>`. The mimic
relation stays `q_right = q_left`, and at `q = 0` the gripper is open:

* finger collision-mesh centroids at new `q = 0`: **~100.45 mm apart**
  (the old CAD zero was ~57.8 mm; old `q = -0.221` was ~40.4 mm),
* negative new `q` closes the fingers, positive new `q` opens them further in
  CAD until the finger–finger contact at ≈ +0.50 rad; the old CAD zero is new
  `q = -0.594389 rad`,
* the URDF finger range is provisionally `[-0.800, 0.050]` rad (CAD
  finger–finger contact is at ≈ -0.83 rad when closing and ≈ +0.50 rad when
  opening, so ~4.3 mm / ~10.2 mm gaps remain at the bounds); the real hard
  stops/travel must still be measured on hardware.

#### Verification

* `check_urdf` parses the edited URDF successfully.
* Pinocchio comparison of **old URDF at `q_old*`** vs **new URDF at `q = 0`**:
  max link translation difference `5.4e-11 m`, max rotation error
  `~2.2e-10 rad` (12-decimal rounding).
* Straightness at new `q = 0` is unchanged: `u-f = 0.000227 deg`,
  `f-g = 0.000210 deg`, `u-g = 0.000016 deg`.
* Collision check at new `q = 0` using the decimated collision STLs: no
  non-adjacent link collisions; only the expected adjacent-link CAD overlaps
  (five coincident pairs plus small 0.46 mm / 1.3 mm / 2.6 mm gaps), and the
  two fingers do not collide.
* `urdf/detroit_arm.csv` remains the original CAD-export metadata and does not
  contain the baked offsets or the REP-199 split; the authoritative runtime
  description is `urdf/detroit_arm_assembly.urdf.xacro` (expanded by `xacro` into
  `detroit_arm.urdf.xacro` + `detroit_gripper.urdf.xacro`).

These invariants are automated by
`src/detroit_arm_description/scripts/verify_description.py`; the full command
sequence is in [`docs/URDF_WORKFLOW.md`](docs/URDF_WORKFLOW.md).

For the real arm, the same offsets must become the homing/encoder convention
(`q_new = q_raw - theta_i`) in firmware and/or the `ros2_control` hardware
interface. URDF `<calibration>` tags are not applied by
`robot_state_publisher`, MoveIt or the standard `ros2_control` path, so they
are not used here.

### `arm_mount_link`, `arm_base_link` and changing the shoulder mount

`robot_state_publisher` / KDL (and therefore MoveIt's default KDL IK plugin)
cannot handle a **root link that carries inertia**:

```
[kdl_parser]: The root link base_link has an inertia specified in the URDF, but KDL does not support
a root link with an inertia. As a workaround, you can add an extra dummy link to your URDF.
```

Fix applied: `arm_mount_link` is a **massless root link** (no `<inertial>`, no
geometry) and `arm_base_link` hangs off it with a fixed joint. `torso_base_joint`
is currently identity, so `arm_mount_link` is the global REP-103 frame and
coincides with `arm_base_link` on the shoulder mounting face (see
[Global frame (REP-103) and shoulder mounting face](#global-frame-rep-103-and-shoulder-mounting-face)).

| Feature | Position in `arm_mount_link` / `arm_base_link` (m) |
| :-- | :-- |
| `arm_base_link` motor-disc mesh extent | x `-0.0499 .. 0.0499`, y `-0.0566 .. 0.0000`, z `-0.0499 .. 0.0499` |
| Mounting face plane | `y = 0`, centred on the pitch axis (planar face radius ≈`0.0385`, area ≈`46.5 cm²`) |
| Shoulder pitch axis | line `x = 0, z = 0` along `+Y`; `shoulder_pitch_joint` origin `(0, -0.034351314016, 0)` |
| Old CAD/mesh frame origin in `arm_base_link` | `xyz="0.129216716881 -0.190611 -0.076196224599"`, `rpy="0.321548804295 -0.168220298069 2.300642906559"` |

#### How to mount the arm on a torso later (recommended)

`arm_base_link` is now a mount-local frame: its origin is the mounting-face centre
and its axes are REP-103. To attach the existing arm to a torso, **edit only
`torso_base_joint`**; leave `arm_base_link` geometry/inertia and every downstream
joint origin untouched. In URDF, `torso_base_joint`'s `<origin>` is the pose of
the `arm_base_link` mount frame expressed in `arm_mount_link` (which can be the torso
REP-103 frame): `T_torso_arm_base_link = T_arm_mount_link * T_joint_origin`.

```xml
<!-- Example only: numbers come from the torso CAD. -->
<joint name="torso_base_joint" type="fixed">
  <!-- right-shoulder mount position in torso REP-103 (X fwd, Y left, Z up) -->
  <origin xyz="0.00 -0.20 1.35" rpy="0 0 0" />
  <parent link="arm_mount_link" />
  <child link="arm_base_link" />
</joint>
```

* If the torso's shoulder mount has the same orientation as `arm_base_link`
  (`+X` forward, `+Y` left/outward normal, `+Z` up), use `rpy="0 0 0"` and put
  the mount position in `xyz` as above.
* If the shoulder is rotated/tilted relative to the torso frame, compute
  `R_arm_mount_link` (base axes expressed in torso coordinates) and convert it to
  URDF fixed-axis RPY with `R = Rz(yaw) Ry(pitch) Rx(roll)`.
* For a left-side or mirrored arm, put that mount pose (and mirroring
  orientation if the geometry is mirrored) on `torso_base_joint` or in an
  outer xacro macro; do not re-edit the single-arm `arm_base_link` frame.
* If you add a torso model, keep a massless root link for KDL (for example
  keep `arm_mount_link` as the massless global frame), put torso mass on a child
  link, and attach `arm_base_link` with this fixed mount joint.

#### How to redefine the `arm_base_link` local frame itself

Use this only if the physical mounting face changes (new part, different
shoulder) or you want a different local-frame convention. Keep `arm_base_link` as
the mounting-frame link and re-express everything owned by it with the same
rigid transform `T_new_old` (`p_new = R_new_old · p_old + t_new_old`):

1. Choose the new origin (for a new mount face: intersection of the shoulder
   pitch axis with that face plane) and axes (for REP-103: `+X` forward, `+Y`
   left, `+Z = X × Y`).
2. Transform `arm_base_link` `<visual>` and `<collision>` origins:
   `T_visual_new = T_new_old · T_visual_old` (convert the rotation to RPY).
   For the current re-expression, `T_new_old` from the old CAD frame to the
   current `arm_base_link` is exactly the visual origin above.
3. Transform `arm_base_link` inertia: COM `c_new = R_new_old c_old + t_new_old`
   and tensor `I_new = R_new_old I_old R_new_old^T`, keeping inertial
   `rpy="0 0 0"`.
4. Transform the child joint `shoulder_pitch_joint` origin:
   `T_origin_new = T_new_old · T_origin_old`. Its local `<axis>` and all
   downstream joint origins, limits and link geometry stay unchanged.
5. Keep `arm_mount_link` massless and leave `torso_base_joint` as the place where
   the torso mount pose is applied. Verify with Pinocchio that every link pose
   in the new model equals `T_new_old` times the old pose (at `q = 0` and
   random `q`), then re-run `verify_description.py` and
   `derive_joint_limits.py`.

The current REP-103 re-expression can be reproduced with
`T_new_old = xyz (0.129216716881, -0.190611, -0.076196224599)`,
`rpy (0.321548804295, -0.168220298069, 2.300642906559)`; the corresponding
old→new rotation columns are listed in
[Global frame (REP-103) and shoulder mounting face](#global-frame-rep-103-and-shoulder-mounting-face).

---

## Renamed from the SolidWorks export (typo + semantics fixes)

Link names in the historical notes below use their current names; the export
originally called them `shoulder_roll_motor`, `roll_part`, `shoulder_yaw_motor`,
`wrist_roll_motor`, `wrist_pitch_motor`, `gripper_base`, `left_finger` and
`right_finger` (mesh filenames remain unchanged).

| Old name | New name | Kind | Reason |
| :-- | :-- | :-- | :-- |
| `shoulder_pich_joint` | `shoulder_pitch_joint` | joint | `pich` typo |
| `shoulder_roll_joint` (J2) | `shoulder_yaw_joint` | joint | axis is the tool `f1` (x) axis, so the motion is **yaw** under the Roll/Pitch/Yaw convention (see above) |
| `shoulder_yaw_joint` (J3) | `shoulder_roll_joint` | joint | axis is the upper-arm / tool `f3` (z) axis, so the motion is **roll** (see above) |
| `elpow_joint` | `elbow_pitch_joint` | joint | `elpow` typo, matches `<segment>_<axis>_joint` convention |
| `wrest_yaw_joint` | `wrist_roll_joint` | joint | `wrest` typo **and `yaw` is wrong** - the axis is anti-parallel to the 18.5 cm forearm link's long axis (dot = -0.999), so this joint rotates about the forearm: it is a **roll** (consistent with the control guide's "Wrist ... Roll", 2-DoF wrist without wrist yaw) |
| `wrest_pich_joint` | `wrist_pitch_joint` | joint | `wrest` / `pich` typos |
| `wrest_yaw_motor` (mesh `wrist_roll_motor.STL`) | `elbow_pitch_link` | link | `wrest` typo; renamed to incoming `elbow_pitch_joint` |
| `wrest_pich_motor` (mesh `wrist_pitch_motor.STL`) | `wrist_roll_link` | link | `wrest` / `pich` typos; renamed to incoming `wrist_roll_joint` |
| `gripepr_base` (mesh `gripper_base.STL`) | `gripper_base` | link | `gripepr` typo; now the REP-199 gripper-base link |
| `right_finger_mimk` (mesh `right_finger.STL`) | `right_finger` | link | `mimk` typo; now the REP-199 finger link |

`urdf/detroit_arm.csv` (the SolidWorks exporter metadata) was updated with the
same joint names and mesh filenames, and its right-finger row was updated to
the re-parented origin below.

### Mimic joint

The SolidWorks exporter chained the right finger **as a child of `left_finger`**
(`parent=left_finger`, origin `0.0078475 0.049869 0`). That is wrong for a
mimic: the right finger would orbit the left finger's pivot and rotate twice
(parent rotation + mimic rotation).

Applied:

* `right_finger_joint` re-parented to **`gripper_base`**.
* At the original CAD zero, the re-parented joint origin was
  `xyz="0.074544 -0.064445 0.024209"`, `rpy="1.5708 0.12646 2.428701"`
  (identical zero-pose geometry; pivots 5.05 cm apart along `gripper_base` z).
  The straight-zero rebase below shifts this joint's `rpy` again, and the
  REP-199 split re-expresses it in the new `gripper_base` frame; the current
  value is in the joint table above.
* Added `<mimic joint="left_finger_joint" multiplier="1" offset="0"/>`.
  The two finger axes are anti-parallel (`(0.654, 0.756, 0)` vs
  `(-0.654, -0.756, 0)` in `gripper_base`), so **multiplier `1`** produces a
  symmetric mirror motion; `multiplier="-1"` was tested and is asymmetric
  (15.5 mm mirror error vs 0.4 mm).
* With the straight-zero offsets, `q = 0` is the **open** position (see
  [Straight zero reference](#straight-zero-reference-q--0-open-gripper)).
  Negative `q` closes the gripper and positive `q` opens it further in the CAD
  geometry until the finger–finger contact at ≈ +0.50 rad. This corrects the
  earlier pre-rebase note that said positive `q` closes; the sign was measured
  again directly on the finger meshes.

`right_finger_joint` is `type="revolute"` with axis `0 0 -1` and the same
`<limit>` as the left finger; its value is driven by `left_finger_joint`. In
`ros2_control` later only the non-mimic joint should be commanded (or both with
the mimic handled in the hardware interface).

> Note: the helper scripts live in this package under `scripts/` and resolve
> package paths themselves; run them from the workspace root or the package
> directory (see [URDF maintenance workflow](docs/URDF_WORKFLOW.md)).

### Link-frame orientation fix: `shoulder_yaw_link`

The CAD export left the `shoulder_yaw_link` link frame 180° about its local Y-axis
from the physical part: the lower mounting tab sat on the `-Z` stator face
instead of the `+Z` spoked rotor face. The fix rotates the link's geometry by
`Ry(π)` **without touching any joint**:

* `<visual>` and `<collision>` origins: `xyz="0 0 0"`,
  `rpy="0 3.14159265359 0"` (both meshes use the same transform, so they stay
  mutually aligned).
* `<inertial>`: centre of mass rotated by `Ry(π)` — `(x, y, z)` becomes
  `(-x, y, -z)` — and the tensor transformed as `I' = Ry(π) I Ry(π)^T`, which
  flips only `ixy` and `iyz` (`ixz`, `ixx`, `iyy`, `izz` unchanged).
  `<inertial><origin>` stays at `rpy="0 0 0"` to avoid non-zero inertial-RPY
  quirks in Gazebo/KDL/MuJoCo converters.
* Because no `<joint>` origin, axis or limit changed, all downstream link
  frames are identical (Pinocchio link placements match the pre-fix URDF
  exactly) and the straight-zero metrics are unchanged.
* The `shoulder_yaw_link` collision mesh moves in the link frame, so the CAD
  self-contact sweep was re-run. Only the elbow-pitch boundaries moved:
  `-2.817 rad` (`shoulder_yaw_link` – `wrist_roll_link`) and `+2.829 rad`
  (`shoulder_roll_link` – `wrist_roll_link`). The `shoulder_yaw` sweep
  (`-0.502 rad` against `arm_base_link`, no positive contact), all other joint
  boundaries, and the `verify_description.py --samples 1500` result
  (0 collisions, 4.30 mm min clearance) are unchanged.
* `shoulder_yaw_joint` sweeps `-0.4 … 2.618 rad` with ≥ 7.85 mm clearance;
  positive joint values still move the arm the same way.

Visual check in RViz2: enable both **Visual Enabled** and **Collision Enabled**
in the `RobotModel` display; `shoulder_yaw_link` should sit flush on the spoked rotor
face with its upper collar concentric with `shoulder_roll_link`.

### Collision meshes

`<visual>` still uses the detailed CAD STLs in `meshes/`. Every `<collision>`
block instead points at a decimated low-poly mesh in
`meshes/collision/<link>_collision.STL` so MoveIt 2/FCL, Gazebo and MuJoCo do
not have to load and collide ~370k triangles (17.7 MB, dominated by the 13 MB
`shoulder_yaw_motor.STL`).

| Link | Visual tris | Collision tris | Max surface dev. | 95th pct | Collision file |
| :-- | --: | --: | --: | --: | --: |
| `arm_base_link` | 14,322 | 1,499 | 2.33 mm | 1.20 mm | 73 KB |
| `shoulder_pitch_link` | 17,334 | 1,800 | 2.49 mm | 1.23 mm | 88 KB |
| `shoulder_yaw_link` | 4,520 | 800 | 1.46 mm | 0.49 mm | 39 KB |
| `shoulder_roll_link` | 252,372 | 4,000 | 5.63 mm | 2.02 mm | 195 KB |
| `elbow_pitch_link` | 11,370 | 1,199 | 1.84 mm | 0.92 mm | 59 KB |
| `wrist_roll_link` | 16,842 | 2,000 | 4.55 mm | 0.92 mm | 98 KB |
| `gripper_base` | 41,526 | 2,399 | 1.93 mm | 1.30 mm | 117 KB |
| `left_finger` | 6,386 | 599 | 1.09 mm | 0.57 mm | 29 KB |
| `right_finger` | 5,818 | 600 | 1.01 mm | 0.35 mm | 29 KB |
| **Total** | **370,490** | **14,896 (4.0%)** | - | - | **728 KB** |

Generated with VTK quadric decimation (volume preservation on, duplicate STL
vertices merged):

```bash
# from the workspace root (arm/)
python3 src/detroit_arm_description/scripts/generate_collision_meshes.py   # needs python3-vtk9
```

`src/detroit_arm_description/scripts/generate_collision_meshes.py` holds the
per-link triangle budgets.
The deviation is the maximum point-to-surface distance from the original
visual mesh to the decimated collision mesh (not collision-padding safe to
ignore): for contact-critical planning use a collision padding / safety
margin of at least 5 mm, or raise the budgets. Some source CAD STLs are
already open/non-manifold (`arm_base_link`, `shoulder_pitch_link` have open
boundary edges; several links have multiple disjoint components); the
decimated meshes preserve the same overall shape/component layout but are
still triangle-mesh approximations, not convex decompositions. If FCL
self-collision or contact checks need to be stricter later, replace individual
links with primitive/convex-decomposition meshes using the same filenames.

---

## Dependencies

Everything is installable from apt on Ubuntu 22.04 + ROS 2 Humble. The
packages are listed in **`install_dependencies.sh`** (workspace root):

| Group | Packages | Why |
| :-- | :-- | :-- |
| URDF / mesh tooling | `ros-humble-urdf`, `ros-humble-xacro`, `python3-vtk9` | `check_urdf`, xacro expansion, collision-mesh decimation |
| Visualisation | `ros-humble-robot-state-publisher`, `ros-humble-joint-state-publisher`, `ros-humble-joint-state-publisher-gui`, `ros-humble-rviz2` | `display.launch.py` |
| Simulation | `ros-humble-ros-gz`, `ros-humble-ros-gz-sim`, `ros-humble-ros-gz-bridge`, `ros-humble-ros-gz-interfaces` | Gazebo Fortress bridge; Gazebo itself is `ign gazebo` (6.18 installed) |
| MoveIt 2 | `ros-humble-moveit`, `ros-humble-moveit-setup-assistant`, `ros-humble-moveit-configs-utils` | planning, Servo, Setup Assistant, config package generation |
| Middleware | `ros-humble-rmw-cyclonedds-cpp` | CycloneDDS RMW (see below) |
| Later (bimanual QP) | `ros-humble-pinocchio` | dual-arm IK / QP layer (Phase P6) |

### Install

```bash
# from the workspace root: arm/
bash install_dependencies.sh --check   # show what is missing (no sudo needed)
bash install_dependencies.sh           # apt-get update + install + ~/.bashrc RMW line
```

If Gazebo itself is missing (`ign gazebo` not found):

```bash
sudo apt install ignition-fortress
```

### Middleware — CycloneDDS RMW (recommended)

> We recommend CycloneDDS as a middleware. **Note:** this makes all nodes started
> using this RMW incompatible with any other nodes not using CycloneDDS.

```bash
sudo apt install ros-humble-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

Add `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` to `~/.bashrc` to source it
automatically (the install script does this idempotently, guarded against
duplicates). **All** terminals, launch files and services that must see each
other (MoveIt 2, Gazebo bridge, robot_state_publisher, ros2_control) have to use
the same RMW; a node started without it will not be discovered by CycloneDDS
nodes.

---

## Build

```bash
source /opt/ros/humble/setup.bash
cd /home/mohany/Projects/gp/arm          # workspace root (contains src/)
colcon build --packages-select detroit_arm_description
source install/setup.bash
```

## Run

```bash
# RViz2 + joint sliders (needs joint_state_publisher_gui)
ros2 launch detroit_arm_description display.launch.py

# headless URDF check (robot_state_publisher only)
ros2 launch detroit_arm_description display.launch.py gui:=false rviz:=false

# Gazebo Fortress + spawn (single arm, anchored at z:=1.0 by default)
ros2 launch detroit_arm_description gazebo.launch.py

# Gazebo Fortress + spawn (server-only for headless)
ros2 launch detroit_arm_description gazebo.launch.py gz_args:='-r -s -v 4 empty.sdf'

# Gazebo Fortress + dual-arm visual test
ros2 launch detroit_arm_description gazebo.launch.py urdf_file:=detroit_dual_arm_test.urdf.xacro

# Dual-arm visual test in RViz2 (left arm uses flip_shoulder:=true, same STLs)
ros2 launch detroit_arm_description display.launch.py urdf_file:=detroit_dual_arm_test.urdf.xacro
```

`display.launch.py` degrades gracefully if `joint_state_publisher[_gui]` is not
installed (it logs a hint and still starts `robot_state_publisher`).

`gazebo.launch.py` exposes `urdf_file`, `gz_args`, `entity_name`, `fix_to_world`
(default `true`), and `x`/`y`/`z` (default `z:=1.0`). When `fix_to_world:=true`,
it injects a Gazebo-only `world` → root-link `fixed` joint at `(x, y, z)` into a
temporary URDF passed to `ros_gz_sim create -file` so the arm hangs cleanly above
the ground plane without touching your canonical URDF or `/robot_description`
(unfixed triangle-mesh collisions at `z=0` stall DART contact resolution). It
also sets `use_sim_time: True` on `robot_state_publisher`, passes
`on_exit_shutdown: 'true'` to `gz_sim.launch.py`, and declares the
`ros_gz_bridge` runtime dependency in `package.xml`. Pass `fix_to_world:=false`
only if you want the model to fall freely under gravity.

The dual-arm test (`detroit_dual_arm_test.urdf.xacro`) instantiates a left arm
(`left_`, `flip_shoulder="true"`) at `+shoulder_half_width` and a right arm
(`right_`) at `-shoulder_half_width` relative to `torso_base` (with `z=0.0`;
spawn height is controlled by `gazebo.launch.py`'s `z` argument), using the
**same STL files without mirroring**. Each arm's massless root link is
`${prefix}arm_mount_link`.

---

## Pending / known gaps (next steps)

* **Joint limits are set, but the position ranges are not yet measured on
  hardware.** All 8 joints are `type="revolute"` with
  `<limit lower upper effort velocity>` (see [Joint limits](#joint-limits)).
  `effort`/`velocity` come from the DaMiao/ROBSTRIDE motor ratings;
  `lower`/`upper` combine the CAD self-contact sweep with the RViz limit poses.
  The three ±90° ranges (`shoulder_pitch`, `shoulder_roll`, `wrist_roll`) are
  soft working ranges, not hard stops, and the finger bounds are provisional
  until the gripper linkage/travel is measured. Before running on hardware,
  verify true mechanical stops, harness twist limits and torso clearance, and
  keep the runtime speed cap ≤ 1.0 rad/s during bring-up.
* Xacro split is in place for this single arm + `detroit_gripper`; still missing
  additional end-effector macros beyond `detroit_gripper`.
* Single arm only; still missing: mirrored second arm, torso/head links.
* No SRDF, no `<ros2_control>` block, no Gazebo `<gazebo>` plugins yet.
  The straight-zero collision check still has the expected adjacent-link CAD
  overlaps, so the SRDF will need an allowed-collision matrix for adjacent
  links.
* **Physical zero offsets are not calibrated yet.** The URDF defines `q = 0` as
  straight arm + open gripper, but encoder offsets/signs on the real DaMiao and
  ROBSTRIDE joints (including the finger joint) must be measured with a
  bench/jig reference and written into firmware/`ros2_control` homing
  (`q_new = q_raw - theta_i`).
* `tool0` and `gripper_tcp` are geometric reference frames only: their offsets
  come from CAD/kinematics (identity +Z-out for `tool0`; closed-finger collision
  midpoint for `gripper_tcp`). Verify and calibrate the real grasp/tool offset on
  hardware before using them for motion.
* `right_finger_joint` mimic: confirm on hardware the finger opening/closing
  sign and travel. CAD geometry says `q = 0` is open, negative `q` closes and
  positive `q` opens further until the CAD contact at ≈ +0.50 rad; hard stops
  are not verified.
