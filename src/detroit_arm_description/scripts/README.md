# `detroit_arm_description` Scripts

Helper Python scripts for building, calibrating, and verifying the `detroit_arm_description` URDF.

- Package overview & quickstart: [`../README.md`](../README.md)
- Step-by-step workflow: [`../docs/URDF_WORKFLOW.md`](../docs/URDF_WORKFLOW.md)

## Scripts

| Script | Purpose |
| :-- | :-- |
| `verify_description.py` | Full URDF verification (6 check categories, random collision sampling) |
| `urdf_common.py` | Shared URDF/xacro parsing, Pinocchio, and STL utilities |
| `derive_joint_limits.py` | Single-joint CAD self-contact sweep for position limits |
| `solve_straight_zero.py` | Solves the straight pose and prints `origin rpy` offsets to bake |
| `generate_collision_meshes.py` | Regenerates decimated low-poly collision STLs via VTK |

## Usage

Run from the workspace root (`arm/`):

```bash
source /opt/ros/humble/setup.bash
python3 src/detroit_arm_description/scripts/verify_description.py --samples 1500
```

`verify_description.py` validates:
1. URDF parses with valid structure and limits.
2. REP-199 arm/gripper interface frames (`flange`, `tool0`, `gripper_base`, `gripper_tcp`) are present and aligned.
3. Straight-zero reference at `q = 0` (`u`, `f`, `g` axes collinear).
4. Mimic finger geometry (anti-parallel axes, symmetric motion).
5. No non-adjacent collisions at `q = 0`.
6. No collisions across the random sampled configurations within joint limits.
