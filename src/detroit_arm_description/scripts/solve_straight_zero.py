#!/usr/bin/env python3
# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Solve the straight-arm reference and print URDF zero-rebase values.

The straight reference requires the upper-arm axis ``u``, forearm axis ``f``
and gripper approach axis ``g`` to be collinear (``u = f = g``).  Starting
from an eyeballed pose (typically read from the RViz joint sliders), this
script holds the chosen pose while solving selected arm joints - by default
``elbow_pitch_joint`` and ``wrist_pitch_joint`` - by nonlinear least squares
on the residual ``[u - f; g - f]``.

It then prints, for every arm joint, the rotation offset ``theta_i`` to bake
into the joint-origin orientation and the resulting new origin ``rpy`` values
(``R_new = R_old * Rot(axis_i, theta_i)``).  Optionally pass ``--finger-open``
to print the same rebase for both finger joints.  The URDF is never modified;
copy the values into the URDF (or compare them with the current file) and
re-run ``verify_description.py``.

Usage (from the workspace root, ROS 2 sourced):
    # Check the current already-rebased URDF at q = 0:
    python3 src/detroit_arm_description/scripts/solve_straight_zero.py

    # Reproduce the documented rebase from a pre-rebase/CAD-zero URDF:
    python3 src/detroit_arm_description/scripts/solve_straight_zero.py \
        --urdf /tmp/detroit_arm_cad.urdf \
        --seed=-1.137884859130223,0.01696460032938507,0.5943893300591889,-0.11875220230569417,-2.598097124518759,-0.7979645340118076 \
        --finger-open 0.5943893300591889
"""

from __future__ import annotations

import argparse
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import urdf_common as uc  # noqa: E402


def rpy_to_matrix(rpy) -> np.ndarray:
    """URDF rpy -> rotation matrix: R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    roll, pitch, yaw = (float(v) for v in rpy)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def matrix_to_rpy(rot: np.ndarray) -> np.ndarray:
    """Rotation matrix -> URDF rpy (R = Rz(yaw) * Ry(pitch) * Rx(roll))."""
    sin_pitch = float(np.clip(-rot[2, 0], -1.0, 1.0))
    pitch = math.asin(sin_pitch)
    if abs(math.cos(pitch)) > 1e-12:
        roll = math.atan2(rot[2, 1], rot[2, 2])
        yaw = math.atan2(rot[1, 0], rot[0, 0])
    else:
        # Gimbal lock: only yaw +/- roll is observable; choose roll = 0.
        roll = 0.0
        yaw = math.atan2(-rot[0, 1], rot[1, 1])
    return np.array([roll, pitch, yaw])


def axis_angle_matrix(axis, angle: float) -> np.ndarray:
    """Rodrigues rotation about a URDF joint axis."""
    axis = np.asarray(axis, dtype=float)
    norm = float(np.linalg.norm(axis))
    if norm == 0.0:
        raise ValueError("zero joint axis")
    x, y, z = axis / norm
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def damped_least_squares(
    fun,
    x0: np.ndarray,
    max_iterations: int = 100,
    step_tol: float = 1e-12,
    gradient_tol: float = 1e-12,
) -> dict:
    """Small Levenberg-Marquardt solver (Numerical Jacobian, NumPy only)."""
    x = np.asarray(x0, dtype=float).copy()
    r = np.asarray(fun(x), dtype=float)
    cost = 0.5 * float(r @ r)
    lam = 1e-3
    iterations = 0
    for iterations in range(1, max_iterations + 1):
        jac = np.zeros((r.size, x.size), dtype=float)
        for col in range(x.size):
            h = 1e-7 * max(1.0, abs(float(x[col])))
            x_plus = x.copy()
            x_plus[col] += h
            x_minus = x.copy()
            x_minus[col] -= h
            jac[:, col] = (fun(x_plus) - fun(x_minus)) / (2.0 * h)

        gradient = jac.T @ r
        if float(np.linalg.norm(gradient, ord=np.inf)) <= gradient_tol:
            return {
                "x": x,
                "converged": True,
                "iterations": iterations,
                "cost": cost,
            }
        system = jac.T @ jac + lam * np.eye(x.size)
        try:
            delta = -np.linalg.solve(system, gradient)
        except np.linalg.LinAlgError:
            delta = -np.linalg.lstsq(system, gradient, rcond=None)[0]
        x_new = x + delta
        r_new = np.asarray(fun(x_new), dtype=float)
        cost_new = 0.5 * float(r_new @ r_new)
        if cost_new < cost:
            x, r, cost = x_new, r_new, cost_new
            lam = max(lam / 3.0, 1e-12)
            if float(np.linalg.norm(delta)) <= step_tol:
                return {
                    "x": x,
                    "converged": True,
                    "iterations": iterations,
                    "cost": cost,
                }
        else:
            lam = min(lam * 10.0, 1e12)
            if lam >= 1e12:
                break
    return {
        "x": x,
        "converged": False,
        "iterations": iterations,
        "cost": cost,
    }


def residual_vector(model, data, angles: dict[str, float]) -> np.ndarray:
    q = uc.build_q(model, angles)
    metrics = uc.straight_metrics(model, data, q)
    return np.concatenate([metrics["u"] - metrics["f"], metrics["g"] - metrics["f"]])


def fmt_rpy(rpy) -> str:
    return " ".join(f"{float(v):.12f}" for v in rpy)


def parse_seed(text: str) -> dict[str, float]:
    values = [float(v) for v in text.replace(" ", "").split(",") if v != ""]
    if len(values) != len(uc.ARM_JOINTS):
        raise ValueError(
            f"--seed needs {len(uc.ARM_JOINTS)} comma-separated angles in order "
            f"{', '.join(uc.ARM_JOINTS)}"
        )
    return dict(zip(uc.ARM_JOINTS, values))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--urdf",
        default=str(uc.DEFAULT_URDF),
        help="URDF/xacro to analyse (default: package urdf/detroit_arm_assembly.urdf.xacro)",
    )
    parser.add_argument(
        "--seed",
        default="0,0,0,0,0,0",
        help=(
            "eyeballed 6 arm joint angles (rad) in order "
            + ",".join(uc.ARM_JOINTS)
            + " (default: all zeros)"
        ),
    )
    parser.add_argument(
        "--solve-joints",
        default="elbow_pitch_joint,wrist_pitch_joint",
        help=(
            "comma-separated arm joints to solve; others stay at seed values "
            "(default: elbow_pitch_joint,wrist_pitch_joint)"
        ),
    )
    parser.add_argument(
        "--finger-open",
        type=float,
        default=None,
        help="optional old-URDF finger angle (rad) to bake as the open gripper pose",
    )
    args = parser.parse_args()

    try:
        seed = parse_seed(args.seed)
    except ValueError as exc:
        uc.die(str(exc))
    solve_joints = [s.strip() for s in args.solve_joints.split(",") if s.strip()]
    for name in solve_joints:
        if name not in uc.ARM_JOINTS:
            uc.die(f"--solve-joints: unknown arm joint {name!r}")

    urdf_path = pathlib.Path(args.urdf).resolve()
    parsed = uc.parse_urdf(urdf_path)
    joint_by_name = parsed["joint_by_name"]
    for name in list(uc.ARM_JOINTS) + uc.FINGER_JOINTS:
        if name not in joint_by_name:
            uc.die(f"required joint {name!r} not found in {urdf_path}")

    with uc.pinocchio_context(urdf_path, with_collision=False) as ctx:
        model, data = ctx.model, ctx.data

        def angles_from_x(x) -> dict[str, float]:
            angles = dict(seed)
            for name, value in zip(solve_joints, x):
                angles[name] = float(value)
            return angles

        def residual_of(x: np.ndarray) -> np.ndarray:
            return residual_vector(model, data, angles_from_x(x))

        x0 = np.array([seed[name] for name in solve_joints], dtype=float)
        solution = damped_least_squares(residual_of, x0)
        final_angles = angles_from_x(solution["x"])
        q_final = uc.build_q(model, final_angles)
        metrics = uc.straight_metrics(model, data, q_final)
        jac = uc.arm_jacobian_metrics(model, data, q_final)

    print("== detroit_arm straight-zero solve ==")
    print(f"URDF: {urdf_path}")
    print(f"solved joints: {', '.join(solve_joints)}")
    print(
        f"solver: converged={solution['converged']}, "
        f"iterations={solution['iterations']}, cost={solution['cost']:.3e}"
    )
    print("\n-- solved arm angles (old URDF frame) --")
    for name in uc.ARM_JOINTS:
        seed_value = seed[name]
        value = final_angles[name]
        solved_mark = "*" if name in solve_joints else " "
        print(
            f" {solved_mark} {name:24s} {value:+.12f} rad "
            f"({math.degrees(value):+10.4f} deg)  delta={value - seed_value:+.3e}"
        )
    print(
        f"\nstraightness: angle(u,f)={metrics['angle_uf_deg']:.6f} deg, "
        f"angle(f,g)={metrics['angle_fg_deg']:.6f} deg, "
        f"angle(u,g)={metrics['angle_ug_deg']:.6f} deg, "
        f"residual={metrics['residual_norm']:.3e}"
    )
    print(
        "arm Jacobian condition number at this pose: "
        f"{jac['condition_number']:.3e}"
    )
    if jac["condition_number"] > 1e6:
        print(
            "NOTE: the straight pose is singular (expected); use it as the "
            "zero reference, not as an IK/Servo seed."
        )

    print("\n-- offsets to bake into <joint><origin rpy=...> (xyz/axis unchanged) --")
    for name in uc.ARM_JOINTS:
        joint = joint_by_name[name]
        old_rpy = joint["origin_rpy"]
        theta = final_angles[name]
        rot_new = rpy_to_matrix(old_rpy) @ axis_angle_matrix(
            joint["axis"], theta
        )
        rpy_new = matrix_to_rpy(rot_new)
        print(f" {name:24s} theta={theta:+.12f} rad ({math.degrees(theta):+10.4f} deg)")
        print(f"   old rpy: {fmt_rpy(old_rpy)}")
        print(f"   new rpy: {fmt_rpy(rpy_new)}")

    if args.finger_open is not None:
        theta_f = float(args.finger_open)
        print(
            "\n-- finger open-pose offset (same theta on both fingers, each about its own axis) --"
        )
        for name in uc.FINGER_JOINTS:
            joint = joint_by_name[name]
            old_rpy = joint["origin_rpy"]
            rot_new = rpy_to_matrix(old_rpy) @ axis_angle_matrix(
                joint["axis"], theta_f
            )
            rpy_new = matrix_to_rpy(rot_new)
            print(
                f" {name:24s} theta={theta_f:+.12f} rad "
                f"({math.degrees(theta_f):+10.4f} deg)"
            )
            print(f"   old rpy: {fmt_rpy(old_rpy)}")
            print(f"   new rpy: {fmt_rpy(rpy_new)}")
    else:
        print(
            "\n(no --finger-open given: finger origin rpy values not calculated)"
        )

    if max(abs(v) for v in final_angles.values()) < 1e-4:
        print(
            "\nNOTE: the solved angles are already ~0 rad, so this URDF is "
            "already at the straight zero pose."
        )
    else:
        print(
            "\nNext: copy the new rpy values into the URDF, keep xyz/axis "
            "unchanged, re-express joint limits in the new q=0 frame, then "
            "run verify_description.py."
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
