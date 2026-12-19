# Calibration, Joint Limits, and Collision Meshes — `detroit_arm_description`

Reference documentation for joint limits, the straight-zero (`q = 0`) rebase, the mimic gripper, and decimated collision meshes.

- Package overview & quickstart: [`../README.md`](../README.md)
- Kinematic tree, frames & naming: [`KINEMATICS_AND_FRAMES.md`](KINEMATICS_AND_FRAMES.md)
- Step-by-step URDF rebuild workflow: [`URDF_WORKFLOW.md`](URDF_WORKFLOW.md)

---

## Joint limits

All eight movable joints are `type="revolute"` with explicit `<limit lower upper effort velocity>`. Angles are in **radians** in the URDF frame relative to the straight-arm / open-gripper zero (negative finger `q` closes).

| Joint | lower (rad) | upper (rad) | effort (N·m) | velocity (rad/s) | Basis for position range |
| :-- | --: | --: | --: | --: | :-- |
| `shoulder_pitch_joint` | -1.571 | 1.571 | 20.0 | 18.8 | soft ±90°; no CAD self-contact in ±π (torso not modelled) |
| `shoulder_yaw_joint` | -0.400 / -2.618* | 2.618 / 0.400* | 20.0 | 18.8 | CAD contact with `arm_base_link` at -0.502 rad; leaves ~7.9 mm. ±150° soft stop (*mirrored for `flip_shoulder=true`) |
| `shoulder_roll_joint` | -1.571 | 1.571 | 10.0 | 20.9 | soft ±90°; no CAD self-contact in ±π |
| `elbow_pitch_joint` | -2.156 | 0.221 | 10.0 | 20.9 | RViz limit poses; CAD contact only at -2.82 / +2.83 rad |
| `wrist_roll_joint` | -1.571 | 1.571 | 1.8 | 10.6 | soft ±90°; no CAD self-contact in ±π |
| `wrist_pitch_joint` | -2.156 | 2.428 | 5.0 | 27.2 | RViz limit poses; CAD contact only at -2.98 / +2.98 rad |
| `left_finger_joint` | -0.800 | 0.050 | 10.0 | 20.9 | CAD finger–finger contact at ≈ -0.83 rad (closing) and ≈ +0.50 rad (opening); leaves ~4.3 mm / ~10.2 mm |
| `right_finger_joint` | -0.800 | 0.050 | 10.0 | 20.9 | mimic of `left_finger_joint` (`multiplier="1"`, `offset="0"`) |

### Position limits: CAD self-contact sweep

Single-joint sweeps (`[-π, π]`, all other joints at `q = 0`) of the decimated collision meshes in Pinocchio (automated by `scripts/derive_joint_limits.py`):

| Joint | first contact, negative | first contact, positive | contact pair |
| :-- | :-- | :-- | :-- |
| `shoulder_pitch_joint` | none in ±π | none in ±π | - |
| `shoulder_yaw_joint` | -0.502 rad (-28.8°) | none in ±π | `arm_base_link` – `shoulder_roll_link` |
| `shoulder_roll_joint` | none in ±π | none in ±π | - |
| `elbow_pitch_joint` | -2.817 rad (-161°) | +2.829 rad (+162°) | `shoulder_yaw_link` – `wrist_roll_link` (neg); `shoulder_roll_link` – `wrist_roll_link` (pos) |
| `wrist_roll_joint` | none in ±π | none in ±π | - |
| `wrist_pitch_joint` | -2.98 rad (-171°) | +2.98 rad (+171°) | `wrist_roll_link` – finger |
| fingers (mimic) | ≈ -0.83 rad (-48°) | ≈ +0.50 rad (+29°) | finger – finger in both directions |

### Effort and velocity: motor ratings

`effort` is rated (continuous) torque; `velocity` is rated motor speed converted to rad/s — motor capability ceilings, not safe motion speeds.

| Joint | Motor | Rated torque (N·m) | Peak torque (N·m) | Rated speed |
| :-- | :-- | --: | --: | --: |
| `shoulder_pitch_joint` | ROBSTRIDE 03 | 20 | n/a | 180 rpm = 18.8 rad/s |
| `shoulder_yaw_joint` | ROBSTRIDE 03 | 20 | n/a | 180 rpm = 18.8 rad/s |
| `shoulder_roll_joint` | DM-J6216P-2EC | 10 | 45 | 200 rpm = 20.9 rad/s |
| `elbow_pitch_joint` | DM-J6216P-2EC | 10 | 45 | 200 rpm = 20.9 rad/s |
| `wrist_roll_joint` | EduLite 05 | 1.8 | 6 | ~10.6 rad/s (19 W / 1.8 N·m) |
| `wrist_pitch_joint` | ROBSTRIDE 00 | 5 | n/a | 260 rpm = 27.2 rad/s |
| `left_finger_joint` | DM-J6216P-2EC | 10 | 45 | 200 rpm = 20.9 rad/s |
| `right_finger_joint` | (mimic) | 10 | 45 | 20.9 rad/s |

> **Safety / bring-up caveats**
> * URDF `velocity` values are motor-capability ceilings. Cap actual speed via MoveIt velocity scaling, trajectory controller, and supervisor (keep ≤ **1.0 rad/s** during initial hardware bring-up).
> * Finger `effort = 10 N·m` is the bare motor rating — enforce a grasp current / torque cap in firmware or `ros2_control`.
> * True mechanical stops, harness twist limits for the ±90° soft-range joints, torso clearance, and gripper linkage travel must still be measured on hardware.

---

## Straight zero reference (`q = 0`, open gripper)

The URDF joint origins are rebased so that **all joints at `q = 0`** put the arm in the straight reference pose and leave the gripper open.

### Geometric definition

Straight means upper-arm (`u`), forearm (`f`), and gripper approach (`g`) axes are collinear:

```text
u(q) = -R_shoulder_yaw_motor(q) * [0, 0, 1]
f(q) =  R_wrist_pitch_motor(q)    * [0, 0, 1]
g(q) =  R_gripper_base(q)         * [1, 0, 0]
```

Holding `q1, q2, q3, q5` fixed and solving `q4, q6` by nonlinear least squares on `r(q) = [u(q) - f(q); g(q) - f(q)]`:

| Joint | Exact straight `q_old*` (rad) | Exact straight (deg) | Correction vs eyeballed (deg) |
| :-- | --: | --: | --: |
| `shoulder_pitch_joint` | `-1.137884859130223` | `-65.196000` | `0.000000` |
| `shoulder_yaw_joint` | `0.01696460032938507` | `0.972000` | `0.000000` |
| `shoulder_roll_joint` | `0.5943893300591889` | `34.056000` | `0.000000` |
| `elbow_pitch_joint` | `-0.078996326794322` | `-4.526156` | `+2.277844` |
| `wrist_roll_joint` | `-2.598097124518759` | `-148.860000` | `0.000000` |
| `wrist_pitch_joint` | `-0.857929460000790` | `-49.155737` | `-3.435737` |

Result at `q = 0`:
- `u = f = g = [0.99984222, -0.01776310, 0.00000000]`
- `angle(u, f) = 0.000227 deg`, `angle(f, g) = 0.000210 deg`, `angle(u, g) = 0.000017 deg`
- residual norm `5.40e-6`

> **Singularity warning:** At `q = 0`, J3 and J5 are coaxial with the arm line (6×6 Jacobian condition number ≈ `2.1e8`–`6.7e8`). Use `q = 0` only as the zero/homing reference, **not** as an IK, MoveIt, or Servo seed — start planning from a slightly bent ready pose.

### Baking the offsets

For each joint with `theta_i = q_old*[i]`:

```text
q_old,i      = q_new,i + theta_i
R_origin_new = R_origin_old * Rot(axis_i, theta_i)
rpy_new      = R_to_rpy(R_origin_new)
```

For real hardware, apply the same offsets in firmware / `ros2_control` homing (`q_new = q_raw - theta_i`). URDF `<calibration>` tags are not used.

Current joint origin values are in [`KINEMATICS_AND_FRAMES.md`](KINEMATICS_AND_FRAMES.md#joint-table).

---

## Mimic joint

The SolidWorks export originally chained `right_finger` as a child of `left_finger`, which causes the right finger to orbit the left pivot and rotate twice.

Fixes applied:
* Re-parented `right_finger_joint` to **`gripper_base`**.
* Added `<mimic joint="left_finger_joint" multiplier="1" offset="0"/>`.
* Finger axes are anti-parallel (`dot = -1.0`), so `multiplier="1"` produces symmetric mirror motion (max mirror error `0.60 mm` vs `56.72 mm` for `-1`).
* `q = 0` is open (~`100.45 mm` centroid separation); negative `q` closes (min finger–finger gap `4.29 mm` at `-0.800 rad`).

In `ros2_control`, command only `left_finger_joint` (or handle the mimic in the hardware interface).

---

## Collision meshes

`<visual>` uses the detailed CAD STLs in `meshes/`. `<collision>` uses decimated low-poly meshes in `meshes/collision/<link>_collision.STL`:

| Link | Visual tris | Collision tris | Max surface dev. | 95th pct | Collision file |
| :-- | --: | --: | --: | --: | :-- |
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

Regenerate with:

```bash
# from the workspace root: arm/
python3 src/detroit_arm_description/scripts/generate_collision_meshes.py   # needs python3-vtk9
```

For contact-critical planning, use at least **5 mm** collision padding (or raise per-link budgets in `generate_collision_meshes.py`). Note that these are triangle-mesh approximations, not convex decompositions.
