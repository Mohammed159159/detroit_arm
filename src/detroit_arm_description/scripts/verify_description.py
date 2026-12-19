#!/usr/bin/env python3
# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Verify the detroit_arm URDF against the recorded invariants.

Checks performed
----------------
1. URDF parses (check_urdf if available), single massless root link, all
   movable joints have complete limits and q = 0 lies inside them.
2. Straight-zero reference at q = 0: u (upper-arm), f (forearm) and g (gripper
   approach) axes are collinear; reports the 6x6 arm Jacobian singularity.
3. Mimic finger: axes anti-parallel, mimic multiplier gives symmetric motion,
   centroid separation at q = 0, finger-finger gap at the lower limit.
4. Collision at q = 0: expected adjacent-link CAD overlaps are listed; no
   non-adjacent collision is allowed.
5. Random configurations inside the joint limits (mimic applied) are collision
   free on the non-adjacent collision pairs.

Usage (from the workspace root, with ROS 2 sourced):
    python3 src/detroit_arm_description/scripts/verify_description.py
    python3 src/detroit_arm_description/scripts/verify_description.py --samples 500
"""

from __future__ import annotations

import argparse
import pathlib
import shutil
import subprocess
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import urdf_common as uc  # noqa: E402


class Report:
    def __init__(self):
        self.failures = 0
        self.warnings = 0

    def ok(self, message: str) -> None:
        print(f"  [PASS] {message}")

    def fail(self, message: str) -> None:
        self.failures += 1
        print(f"  [FAIL] {message}")

    def warn(self, message: str) -> None:
        self.warnings += 1
        print(f"  [WARN] {message}")

    def info(self, message: str) -> None:
        print(f"         {message}")


def check_xml_and_limits(parsed: dict, urdf_path: pathlib.Path, rep: Report) -> None:
    print("\n[1] URDF / structure / limits")
    check_urdf = shutil.which("check_urdf")
    if check_urdf:
        proc = subprocess.run(
            [check_urdf, str(urdf_path)], capture_output=True, text=True
        )
        if proc.returncode == 0 and "Successfully Parsed XML" in proc.stdout:
            rep.ok("check_urdf parses the URDF")
        else:
            rep.fail(f"check_urdf failed: {(proc.stdout + proc.stderr).strip()}")
    else:
        rep.warn("check_urdf not on PATH (source /opt/ros/humble/setup.bash)")

    roots = parsed["roots"]
    if len(roots) == 1:
        root_link = parsed["link_by_name"][roots[0]]
        if root_link["has_inertial"] and root_link["mass"] > 0:
            rep.fail(f"root link {roots[0]} carries inertia (KDL rejects this)")
        else:
            rep.ok(f"single massless root link ({roots[0]})")
    else:
        rep.fail(f"expected 1 root link, found {roots}")

    movable = parsed["movable_joints"]
    non_revolute = [j["name"] for j in movable if j["type"] != "revolute"]
    if non_revolute:
        rep.fail(f"non-revolute movable joints: {non_revolute}")
    else:
        rep.ok(f"all {len(movable)} movable joints are revolute")

    bad_limits = []
    outside_zero = []
    for j in movable:
        lim = j["limit"]
        if lim is None:
            bad_limits.append(j["name"])
            continue
        if not (lim["lower"] < lim["upper"]):
            bad_limits.append(j["name"])
        if lim["effort"] <= 0 or lim["velocity"] <= 0:
            bad_limits.append(j["name"])
        if not (lim["lower"] <= 0.0 <= lim["upper"]):
            outside_zero.append(j["name"])
    if bad_limits:
        rep.fail(f"missing/invalid limits: {sorted(set(bad_limits))}")
    else:
        rep.ok("all movable joints have lower < upper and positive effort/velocity")
    if outside_zero:
        rep.fail(f"q = 0 outside limit interval: {outside_zero}")
    else:
        rep.ok("q = 0 is inside every joint limit interval")

    for j in movable:
        lim = j["limit"]
        line = (
            f"{j['name']:22s} type={j['type']:10s} "
            f"lower={lim['lower']:+.3f} upper={lim['upper']:+.3f} "
            f"effort={lim['effort']:5.2f} velocity={lim['velocity']:5.1f}"
        )
        if j["mimic"] is not None:
            line += f"  mimic({j['mimic']['joint']}, x{j['mimic']['multiplier']:g}, off={j['mimic']['offset']:g})"
        rep.info(line)


def check_straight_zero(ctx, rep: Report, tol_deg: float = 0.01) -> None:
    print("\n[2] Straight-zero reference at q = 0")
    q0 = uc.build_q(ctx.model, {})
    m = uc.straight_metrics(ctx.model, ctx.data, q0)
    rep.info("u (upper arm) = [% .8f, % .8f, % .8f]" % tuple(m["u"]))
    rep.info("f (forearm)   = [% .8f, % .8f, % .8f]" % tuple(m["f"]))
    rep.info("g (gripper)   = [% .8f, % .8f, % .8f]" % tuple(m["g"]))
    rep.info(
        "angle(u,f)=%.6f deg  angle(f,g)=%.6f deg  angle(u,g)=%.6f deg  residual=%.3e"
        % (
            m["angle_uf_deg"],
            m["angle_fg_deg"],
            m["angle_ug_deg"],
            m["residual_norm"],
        )
    )
    worst = max(m["angle_uf_deg"], m["angle_fg_deg"], m["angle_ug_deg"])
    if worst <= tol_deg:
        rep.ok(f"u, f, g collinear within {tol_deg} deg")
    else:
        rep.fail(f"not straight at q = 0 (worst angle {worst:.4f} deg)")

    jm = uc.arm_jacobian_metrics(ctx.model, ctx.data, q0)
    rep.info(
        "arm Jacobian singular values: "
        + ", ".join(f"{v:.3e}" for v in jm["singular_values"])
    )
    rep.info(f"condition number: {jm['condition_number']:.3e}")
    if jm["condition_number"] > 1e6:
        rep.warn(
            "straight pose is singular (expected): use it as the zero/homing "
            "reference, not as an IK/Servo seed"
        )
    else:
        rep.warn("straight pose is no longer singular - geometry changed?")


def check_mimic_fingers(ctx, parsed: dict, rep: Report) -> None:
    print("\n[3] Mimic finger and gripper geometry")
    mimic = parsed["mimic_joints"]
    if len(mimic) != 1:
        rep.fail(f"expected exactly 1 mimic joint, found {[j['name'] for j in mimic]}")
        return
    mj = mimic[0]
    master = parsed["joint_by_name"].get(mj["mimic"]["joint"])
    if master is None:
        rep.fail(f"mimic master {mj['mimic']['joint']} not found")
        return
    rep.info(
        f"{mj['name']} mimics {master['name']} "
        f"(multiplier={mj['mimic']['multiplier']:g}, offset={mj['mimic']['offset']:g})"
    )

    dot_axes = float(np.dot(master["axis"], mj["axis"]))
    rep.info(
        f"axis dot product = {dot_axes:+.6f} "
        f"(left={master['axis'].tolist()}, right={mj['axis'].tolist()})"
    )
    if abs(dot_axes + 1.0) < 1e-6:
        rep.ok("finger axes are anti-parallel")
    else:
        rep.fail("finger axes are not anti-parallel (expected dot = -1)")

    fg = uc.FingerGeometry()
    opening = fg.opening_mm(ctx.model, ctx.data, 0.0, 0.0)
    rep.info(f"centroid separation at q = 0: {opening:.2f} mm")
    if opening > 90.0:
        rep.ok("q = 0 is the open-gripper pose")
    else:
        rep.fail(f"q = 0 is not open (~100 mm expected, got {opening:.1f} mm)")

    lim = master["limit"]
    lo, hi = (lim["lower"], lim["upper"]) if lim else (-0.8, 0.05)
    q_values = np.linspace(lo, hi, 41)
    mult = mj["mimic"]["multiplier"]
    offset = mj["mimic"]["offset"]
    err_cur = fg.mirror_errors_mm(ctx.model, ctx.data, q_values, mult, offset)
    err_alt = fg.mirror_errors_mm(ctx.model, ctx.data, q_values, -mult, offset)
    rep.info(
        f"max centroid mirror error over q in [{lo:+.2f}, {hi:+.2f}]: "
        f"multiplier {mult:+g} = {err_cur.max():.2f} mm, "
        f"opposite sign = {err_alt.max():.2f} mm"
    )
    if err_cur.max() < 2.0 and err_alt.max() > 5.0 * max(err_cur.max(), 1e-6):
        rep.ok("mimic multiplier produces symmetric finger motion")
    else:
        rep.fail("mimic multiplier does not produce symmetric finger motion")

    # Finger-finger gap at the closed (lower) limit, with mimic applied.
    q = uc.build_q(
        ctx.model, {master["name"]: lo, mj["name"]: mult * lo + offset}
    )
    distances = uc.all_pair_distances(ctx, q)
    gap = None
    for p in uc.geometry_pairs(ctx.model, ctx.geom):
        if {p["link_a"], p["link_b"]} == {"left_finger_link", "right_finger_link"}:
            gap = distances[p["index"]]
    if gap is not None:
        rep.info(f"finger-finger min gap at lower limit ({lo:+.3f} rad): {gap * 1000:.2f} mm")
        if gap >= 0.0:
            rep.ok("fingers do not interpenetrate at the lower limit")
        else:
            rep.fail("fingers interpenetrate at the lower limit")


def check_collision_at_zero(ctx, parsed: dict, rep: Report) -> tuple:
    print("\n[4] Collision at q = 0")
    q0 = uc.build_q(ctx.model, {})
    pairs = uc.geometry_pairs(ctx.model, ctx.geom)
    distances0 = uc.all_pair_distances(ctx, q0)

    non_adjacent = []
    adjacent_touch = []
    for p in pairs:
        d = distances0[p["index"]]
        pair_links = frozenset((p["link_a"], p["link_b"]))
        is_adj = p["link_a"] == p["link_b"] or pair_links in parsed["adjacent_pairs"]
        if is_adj:
            if d <= 0.003:
                adjacent_touch.append((d, p))
        else:
            non_adjacent.append((d, p))

    print("  adjacent-link CAD overlaps at q = 0 (expected, excluded):")
    for d, p in sorted(adjacent_touch, key=lambda x: x[0]):
        print(f"         {d * 1000:7.2f} mm  {p['geom_a']} <-> {p['geom_b']}")

    collisions = [(d, p) for d, p in non_adjacent if d <= 0.0]
    near = [(d, p) for d, p in non_adjacent if 0.0 < d < 0.002]
    worst = min(non_adjacent, key=lambda x: x[0])
    rep.info(
        f"min non-adjacent distance at q = 0: {worst[0] * 1000:.2f} mm "
        f"({worst[1]['geom_a']} <-> {worst[1]['geom_b']})"
    )
    if collisions:
        rep.fail(f"non-adjacent collisions at q = 0: {len(collisions)}")
        for d, p in collisions:
            rep.info(f"collision {d * 1000:.2f} mm {p['geom_a']} <-> {p['geom_b']}")
    else:
        rep.ok("no non-adjacent collisions at q = 0")
    if near:
        rep.warn(f"{len(near)} non-adjacent pair(s) closer than 2 mm at q = 0")
    return pairs, distances0


def check_limits_sampling(
    ctx, parsed: dict, pairs: list, distances0: dict, samples: int, seed: int, rep: Report
) -> None:
    print(f"\n[5] Random sampling inside joint limits ({samples} configs, seed={seed})")
    active, _, ignored_touch = uc.filter_active_pairs(
        pairs, parsed["adjacent_pairs"], distances0
    )
    if ignored_touch:
        rep.info(
            "ignored non-adjacent pairs already touching at q=0: "
            + ", ".join(f"{p['geom_a']}-{p['geom_b']}" for p in ignored_touch)
        )

    non_mimic = parsed["non_mimic_joints"]
    mimic_map = {}
    for mj in parsed["mimic_joints"]:
        master = parsed["joint_by_name"].get(mj["mimic"]["joint"])
        if master is not None:
            mimic_map[mj["name"]] = (
                master["name"],
                mj["mimic"]["multiplier"],
                mj["mimic"]["offset"],
            )

    rng = np.random.default_rng(seed)
    min_clearance = float("inf")
    worst_pair = None
    worst_q = None
    collisions = 0
    for _ in range(samples):
        angles = {}
        for j in non_mimic:
            lim = j["limit"]
            angles[j["name"]] = float(rng.uniform(lim["lower"], lim["upper"]))
        for name, (master_name, mult, offset) in mimic_map.items():
            angles[name] = mult * angles[master_name] + offset
        q = uc.build_q(ctx.model, angles)
        clearance, pair, _ = uc.active_clearance(ctx, active, q)
        if clearance <= 0.0:
            collisions += 1
        if clearance < min_clearance:
            min_clearance = clearance
            worst_pair = pair
            worst_q = angles

    rep.info(
        f"min non-adjacent clearance: {min_clearance * 1000:.2f} mm "
        f"({worst_pair['geom_a']} <-> {worst_pair['geom_b']})"
    )
    if collisions == 0:
        rep.ok(f"0 collisions in {samples} sampled configurations")
    else:
        rep.fail(f"{collisions}/{samples} sampled configurations collide")
        if worst_q:
            bad = ", ".join(f"{k}={v:+.3f}" for k, v in worst_q.items())
            rep.info(f"worst config: {bad}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--urdf",
        default=str(uc.DEFAULT_URDF),
        help="URDF to verify (default: package urdf/detroit_arm.urdf)",
    )
    parser.add_argument(
        "--samples", type=int, default=1500, help="random limit samples (default 1500)"
    )
    parser.add_argument("--seed", type=int, default=1, help="RNG seed (default 1)")
    args = parser.parse_args()

    urdf_path = pathlib.Path(args.urdf).resolve()
    parsed = uc.parse_urdf(urdf_path)
    print("== detroit_arm_description verification ==")
    print(f"URDF: {urdf_path}")

    rep = Report()
    with uc.pinocchio_context(urdf_path) as ctx:
        check_xml_and_limits(parsed, urdf_path, rep)
        check_straight_zero(ctx, rep)
        check_mimic_fingers(ctx, parsed, rep)
        pairs, distances0 = check_collision_at_zero(ctx, parsed, rep)
        check_limits_sampling(ctx, parsed, pairs, distances0, args.samples, args.seed, rep)

    print("\n== Summary ==")
    if rep.failures == 0:
        print(f"ALL CHECKS PASSED ({rep.warnings} warning(s))")
        return 0
    print(f"FAILED: {rep.failures} failure(s), {rep.warnings} warning(s)")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
