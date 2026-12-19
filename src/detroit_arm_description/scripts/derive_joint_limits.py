#!/usr/bin/env python3
# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Sweep each joint to find CAD self-contact boundaries.

With every other joint at ``q = 0`` (and any mimic joint following its
master), each non-mimic movable joint is swept from 0 to +/- the sweep range
(default +/-180 deg).  Non-adjacent collision pairs that do not already touch
at ``q = 0`` are checked; the first boundary where the minimum distance drops
to zero is refined by bisection.  Mimic joints are driven by their master and
are not swept separately.

These are *geometric* CAD contact boundaries from the decimated collision
meshes, not measured mechanical hard stops.  Use them together with the RViz
working poses, clearance margins and (eventually) hardware measurements when
setting or reviewing ``<limit>`` values.

Usage (from the workspace root, ROS 2 sourced):
    python3 src/detroit_arm_description/scripts/derive_joint_limits.py
    python3 src/detroit_arm_description/scripts/derive_joint_limits.py --joint left_finger_joint
    python3 src/detroit_arm_description/scripts/derive_joint_limits.py --samples 241 --urdf /tmp/candidate.urdf
"""

from __future__ import annotations

import argparse
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import urdf_common as uc  # noqa: E402


def _angles_for(parsed: dict, sweep_joint: str, value: float) -> dict[str, float]:
    angles = {sweep_joint: float(value)}
    for mj in parsed["mimic_joints"]:
        if mj["mimic"]["joint"] == sweep_joint:
            angles[mj["name"]] = (
                mj["mimic"]["multiplier"] * value + mj["mimic"]["offset"]
            )
    return angles


def _sample(ctx, parsed: dict, active: list[dict], joint: str, value: float):
    q = uc.build_q(ctx.model, _angles_for(parsed, joint, value))
    return uc.active_clearance(ctx, active, q)


def _first_contact(
    ctx,
    parsed: dict,
    active: list[dict],
    joint: str,
    direction: float,
    sweep_range: float,
    samples: int,
    contact_threshold: float,
):
    """Return (angle_rad, pair_dict, clearance_m) at first contact, or None."""
    values = np.linspace(0.0, direction * sweep_range, samples + 1)[1:]
    prev_value = 0.0
    prev_clearance, prev_pair, _ = _sample(ctx, parsed, active, joint, 0.0)
    if prev_clearance <= contact_threshold:
        return 0.0, prev_pair, prev_clearance

    for value in values:
        clearance, pair, _ = _sample(ctx, parsed, active, joint, float(value))
        if clearance <= contact_threshold:
            safe, unsafe = prev_value, float(value)
            # Bisection keeps the safe side at `safe` and the contact side at
            # `unsafe`; 24 iterations gives sub-microradian angle resolution on
            # a typical 0.05 rad grid step.
            for _ in range(24):
                mid = 0.5 * (safe + unsafe)
                mid_clearance, mid_pair, _ = _sample(
                    ctx, parsed, active, joint, mid
                )
                if mid_clearance <= contact_threshold:
                    unsafe = mid
                    clearance = mid_clearance
                    pair = mid_pair
                else:
                    safe = mid
            return unsafe, pair, clearance
        prev_value = float(value)
        prev_clearance = clearance
        prev_pair = pair

    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--urdf",
        default=str(uc.DEFAULT_URDF),
        help="URDF/xacro to sweep (default: package urdf/detroit_arm_assembly.urdf.xacro)",
    )
    parser.add_argument(
        "--joint",
        action="append",
        default=[],
        help="joint name to sweep (repeatable; default: all non-mimic movable joints)",
    )
    parser.add_argument(
        "--samples",
        type=int,
        default=121,
        help="samples per half-sweep before bisection (default 121)",
    )
    parser.add_argument(
        "--range-deg",
        type=float,
        default=180.0,
        help="half-sweep range in degrees (default 180)",
    )
    parser.add_argument(
        "--threshold-mm",
        type=float,
        default=0.0,
        help="report the boundary when min distance reaches this value (default 0)",
    )
    parser.add_argument(
        "--no-limits",
        action="store_true",
        help="skip printing clearances at the URDF limits",
    )
    args = parser.parse_args()

    if args.samples < 2:
        parser.error("--samples must be >= 2")
    if args.range_deg <= 0.0:
        parser.error("--range-deg must be positive")

    urdf_path = pathlib.Path(args.urdf).resolve()
    parsed = uc.parse_urdf(urdf_path)
    movable_by_name = {j["name"]: j for j in parsed["movable_joints"]}
    mimic_by_name = {j["name"]: j for j in parsed["mimic_joints"]}

    if args.joint:
        requested = []
        for name in args.joint:
            if name not in movable_by_name:
                uc.die(f"unknown movable joint {name!r}")
            if name in mimic_by_name:
                master = mimic_by_name[name]["mimic"]["joint"]
                uc.die(f"{name!r} is a mimic joint; sweep its master {master!r}")
            if name not in requested:
                requested.append(name)
    else:
        requested = [j["name"] for j in parsed["non_mimic_joints"]]

    sweep_range = math.radians(args.range_deg)
    threshold_m = args.threshold_mm / 1000.0
    mimic_driven = {
        mj["mimic"]["joint"]: [] for mj in parsed["mimic_joints"]
    }
    for mj in parsed["mimic_joints"]:
        mimic_driven.setdefault(mj["mimic"]["joint"], []).append(mj["name"])

    print("== detroit_arm CAD self-contact sweep ==")
    print(f"URDF: {urdf_path}")
    print(
        f"range: +/-{args.range_deg:g} deg, grid: {args.samples} samples/half, "
        f"contact threshold: {args.threshold_mm:g} mm"
    )

    with uc.pinocchio_context(urdf_path) as ctx:
        q0 = uc.build_q(ctx.model, {})
        pairs = uc.geometry_pairs(ctx.model, ctx.geom)
        distances0 = uc.all_pair_distances(ctx, q0)
        active, ignored_adjacent, ignored_touching = uc.filter_active_pairs(
            pairs, parsed["adjacent_pairs"], distances0
        )
        print(
            f"active non-adjacent pairs: {len(active)} / {len(pairs)} "
            f"(excluded {len(ignored_adjacent)} adjacent, "
            f"{len(ignored_touching)} already touching at q=0)"
        )
        for p in ignored_touching:
            print(
                f"  ignored touching at q=0: {p['link_a']} <-> {p['link_b']} "
                f"({distances0[p['index']] * 1000:.2f} mm)"
            )

        print("\n-- first CAD contact (all other joints at q = 0) --")
        results = {}
        for joint in requested:
            neg = _first_contact(
                ctx,
                parsed,
                active,
                joint,
                -1.0,
                sweep_range,
                args.samples,
                threshold_m,
            )
            pos = _first_contact(
                ctx,
                parsed,
                active,
                joint,
                +1.0,
                sweep_range,
                args.samples,
                threshold_m,
            )
            results[joint] = (neg, pos)

            def describe(contact):
                if contact is None:
                    return f"none in +/-{args.range_deg:g} deg"
                angle, pair, _ = contact
                pair_str = (
                    f"{pair['link_a']} <-> {pair['link_b']}"
                    if pair is not None
                    else "?"
                )
                return (
                    f"{angle:+.4f} rad ({math.degrees(angle):+7.2f} deg)  "
                    f"{pair_str}"
                )

            mimic_note = ""
            if mimic_driven.get(joint):
                mimic_note = (
                    "  [mimic: " + ", ".join(mimic_driven[joint]) + "]"
                )
            print(f"{joint}{mimic_note}")
            print(f"  negative: {describe(neg)}")
            print(f"  positive: {describe(pos)}")

        if args.no_limits:
            return 0

        print("\n-- clearance at current URDF limits (mimic applied) --")
        print(
            f"{'joint':24s} {'lower':>9s} {'clr mm':>9s}   "
            f"{'upper':>9s} {'clr mm':>9s}   {'closest pair at lower / upper'}"
        )
        print("-" * 104)
        for joint in requested:
            lim = movable_by_name[joint]["limit"]
            if lim is None:
                print(f"{joint:24s} (no <limit> block)")
                continue
            d_lo, pair_lo, _ = _sample(ctx, parsed, active, joint, lim["lower"])
            d_hi, pair_hi, _ = _sample(ctx, parsed, active, joint, lim["upper"])

            def pair_name(pair):
                return f"{pair['link_a']} <-> {pair['link_b']}" if pair else "-"

            print(
                f"{joint:24s} {lim['lower']:+9.3f} {d_lo * 1000:9.2f}   "
                f"{lim['upper']:+9.3f} {d_hi * 1000:9.2f}   "
                f"{pair_name(pair_lo)} / {pair_name(pair_hi)}"
            )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
