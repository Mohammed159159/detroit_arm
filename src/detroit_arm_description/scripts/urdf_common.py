#!/usr/bin/env python3
# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Shared helpers for the detroit_arm_description URDF maintenance scripts.

The scripts in this directory document and re-run the checks used when the arm
URDF is edited (zero rebasing, mimic finger repair, collision meshes, joint
limits).  See ``../docs/URDF_WORKFLOW.md`` for the full methodology.

Notes
-----
* The source description is the Xacro assembly
  ``urdf/detroit_arm_assembly.urdf.xacro`` (arm + swappable gripper).  Helpers
  accept either a ``.xacro`` file (expanded with the ``xacro`` CLI) or a plain
  ``.urdf`` file.
* Pinocchio does not resolve ``package://`` URIs by itself, so each script
  rewrites ``package://detroit_arm_description`` to a local ``file://`` URI in
  a temporary copy of the expanded URDF before calling ``pin.buildModelFromUrdf``.
* URDF joints may be ``revolute``/``prismatic`` (Pinocchio nq = 1) or
  ``continuous`` (nq = 2, cos/sin pair).  All helpers here accept angles in
  radians and encode them according to the model's joint type, so the scripts
  work before and after the ``continuous`` -> ``revolute`` conversion.
"""

from __future__ import annotations

import contextlib
import math
import os
import pathlib
import shutil
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import numpy as np

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
PACKAGE_DIR = SCRIPT_DIR.parent
DEFAULT_URDF = PACKAGE_DIR / "urdf" / "detroit_arm_assembly.urdf.xacro"
DEFAULT_COLLISION_MESH_DIR = PACKAGE_DIR / "meshes" / "collision"

# Joints that make up the 6-DoF arm chain (fingers excluded), in chain order.
ARM_JOINTS = [
    "shoulder_pitch_joint",
    "shoulder_yaw_joint",
    "shoulder_roll_joint",
    "elbow_pitch_joint",
    "wrist_roll_joint",
    "wrist_pitch_joint",
]
FINGER_JOINTS = ["left_finger_joint", "right_finger_joint"]


def die(message: str) -> None:
    """Print an error and exit non-zero."""
    raise SystemExit(f"ERROR: {message}")


def import_pinocchio():
    try:
        import pinocchio as pin
    except ImportError as exc:  # pragma: no cover - environment dependent
        die(
            "pinocchio Python module not found. Install it with:\n"
            "  sudo apt install ros-humble-pinocchio\n"
            "and source /opt/ros/humble/setup.bash"
        )
    return pin


# ---------------------------------------------------------------------------
# URDF parsing
# ---------------------------------------------------------------------------


def _vec(text: str, n: int = 3) -> np.ndarray:
    values = [float(v) for v in text.split()]
    if len(values) != n:
        raise ValueError(f"expected {n} numbers, got {text!r}")
    return np.array(values, dtype=float)


def materialize_urdf_text(urdf_path: str | pathlib.Path = DEFAULT_URDF) -> str:
    """Return URDF XML text, expanding ``.xacro`` with the ``xacro`` CLI."""
    path = pathlib.Path(urdf_path)
    if path.suffix.lower() != ".xacro":
        return path.read_text(encoding="utf-8")
    xacro_exe = shutil.which("xacro")
    if xacro_exe is None:
        die(
            "xacro command not found while expanding "
            f"{path}. Install it with:\n"
            "  sudo apt install ros-humble-xacro\n"
            "and source /opt/ros/humble/setup.bash"
        )
    proc = subprocess.run(
        [xacro_exe, str(path)],
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout).strip()
        die(f"xacro failed for {path}:\n{detail}")
    return proc.stdout


@contextlib.contextmanager
def materialized_urdf_file(urdf_path: str | pathlib.Path = DEFAULT_URDF):
    """Yield a plain-URDF path for tools such as ``check_urdf``.

    Non-xacro files are yielded unchanged.  xacro files are expanded to a
    temporary ``.urdf`` deleted on exit.
    """
    path = pathlib.Path(urdf_path)
    if path.suffix.lower() != ".xacro":
        yield path
        return
    text = materialize_urdf_text(path)
    fd, tmp = tempfile.mkstemp(prefix="detroit_arm_", suffix=".urdf")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(text)
        yield pathlib.Path(tmp)
    finally:
        try:
            os.unlink(tmp)
        except OSError:
            pass


def parse_urdf(urdf_path: str | pathlib.Path = DEFAULT_URDF) -> dict:
    """Parse the expanded URDF XML into a dict (links, joints, tree helpers)."""
    path = pathlib.Path(urdf_path)
    root = ET.fromstring(materialize_urdf_text(path))

    links = []
    for link in root.findall("link"):
        inertial = link.find("inertial")
        mass = 0.0
        if inertial is not None:
            mass_el = inertial.find("mass")
            if mass_el is not None:
                mass = float(mass_el.get("value", "0"))
        links.append(
            {
                "name": link.get("name"),
                "has_inertial": inertial is not None,
                "has_visual": link.find("visual") is not None,
                "has_collision": link.find("collision") is not None,
                "mass": mass,
            }
        )

    joints = []
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        axis = joint.find("axis")
        limit = joint.find("limit")
        mimic = joint.find("mimic")
        joints.append(
            {
                "name": joint.get("name"),
                "type": joint.get("type"),
                "parent": joint.find("parent").get("link"),
                "child": joint.find("child").get("link"),
                "origin_xyz": _vec(origin.get("xyz", "0 0 0"))
                if origin is not None
                else np.zeros(3),
                "origin_rpy": _vec(origin.get("rpy", "0 0 0"))
                if origin is not None
                else np.zeros(3),
                "axis": _vec(axis.get("xyz", "0 0 1"))
                if axis is not None
                else np.array([0.0, 0.0, 1.0]),
                "limit": None
                if limit is None
                else {
                    "lower": float(limit.get("lower")),
                    "upper": float(limit.get("upper")),
                    "effort": float(limit.get("effort")),
                    "velocity": float(limit.get("velocity")),
                },
                "mimic": None
                if mimic is None
                else {
                    "joint": mimic.get("joint"),
                    "multiplier": float(mimic.get("multiplier", "1")),
                    "offset": float(mimic.get("offset", "0")),
                },
            }
        )

    joint_by_name = {j["name"]: j for j in joints}
    children_by_parent: dict[str, list[str]] = {}
    for j in joints:
        children_by_parent.setdefault(j["parent"], []).append(j["child"])
    link_names = {l["name"] for l in links}
    child_links = {j["child"] for j in joints}
    roots = sorted(link_names - child_links)
    movable = [j for j in joints if j["type"] in ("revolute", "continuous", "prismatic")]
    mimic = [j for j in movable if j["mimic"] is not None]
    non_mimic = [j for j in movable if j["mimic"] is None]

    # Collision adjacency: collapse fixed-joint chains into rigid groups and
    # treat links in the same group or separated by one movable joint as
    # adjacent.  This keeps wrist_roll_link <-> gripper_base adjacent after the
    # massless REP-199 flange was inserted between them.
    group_of = {name: name for name in link_names}

    def find(name: str) -> str:
        while group_of[name] != name:
            group_of[name] = group_of[group_of[name]]
            name = group_of[name]
        return name

    def union(a: str, b: str) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            group_of[rb] = ra

    for j in joints:
        if j["type"] == "fixed":
            union(j["parent"], j["child"])

    groups: dict[str, list[str]] = {}
    for name in sorted(link_names):
        groups.setdefault(find(name), []).append(name)
    adjacent_pairs: set[frozenset[str]] = set()
    for members in groups.values():
        for i, a in enumerate(members):
            for b in members[i + 1 :]:
                adjacent_pairs.add(frozenset((a, b)))
    for j in joints:
        if j["type"] == "fixed":
            continue
        for a in groups[find(j["parent"])]:
            for b in groups[find(j["child"])]:
                if a != b:
                    adjacent_pairs.add(frozenset((a, b)))

    return {
        "path": path,
        "robot_name": root.get("name"),
        "links": links,
        "link_by_name": {l["name"]: l for l in links},
        "joints": joints,
        "joint_by_name": joint_by_name,
        "movable_joints": movable,
        "mimic_joints": mimic,
        "non_mimic_joints": non_mimic,
        "children_by_parent": children_by_parent,
        "roots": roots,
        "adjacent_pairs": adjacent_pairs,
    }


# ---------------------------------------------------------------------------
# Pinocchio model / geometry
# ---------------------------------------------------------------------------


def _resolved_urdf_text(
    urdf_path: str | pathlib.Path = DEFAULT_URDF,
    package_dir: str | pathlib.Path | None = None,
) -> str:
    package_dir = pathlib.Path(package_dir or PACKAGE_DIR).resolve()
    text = materialize_urdf_text(urdf_path)
    return text.replace(
        "package://detroit_arm_description", "file://" + str(package_dir)
    )


@contextlib.contextmanager
def pinocchio_context(
    urdf_path: str | pathlib.Path = DEFAULT_URDF,
    package_dir: str | pathlib.Path | None = None,
    with_collision: bool = True,
):
    """Yield (model, data, geom, gdata, tmp_path) for a URDF.

    The temporary URDF has ``package://`` rewritten to an absolute ``file://``
    so Pinocchio can load meshes; it is deleted when the context exits.
    """
    pin = import_pinocchio()
    text = _resolved_urdf_text(urdf_path, package_dir)
    fd, tmp = tempfile.mkstemp(prefix="detroit_arm_", suffix=".urdf")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(text)
        model = pin.buildModelFromUrdf(tmp)
        data = model.createData()
        geom = gdata = None
        if with_collision:
            geom = pin.buildGeomFromUrdf(model, tmp, pin.GeometryType.COLLISION)
            geom.addAllCollisionPairs()
            gdata = geom.createData()
        yield SimpleNamespace(
            pin=pin,
            model=model,
            data=data,
            geom=geom,
            gdata=gdata,
            tmp_path=tmp,
            urdf_path=pathlib.Path(urdf_path),
        )
    finally:
        try:
            os.unlink(tmp)
        except OSError:
            pass


def build_q(model, angles: dict[str, float] | None = None) -> np.ndarray:
    """Build a Pinocchio configuration from {joint_name: angle_rad}.

    Joints not listed in ``angles`` are placed at 0 rad.
    """
    pin = import_pinocchio()
    angles = angles or {}
    q = pin.neutral(model).copy()
    for name in model.names:
        if name == "universe":
            continue
        jid = model.getJointId(name)
        j = model.joints[jid]
        if j.nv != 1:
            continue
        value = float(angles.get(name, 0.0))
        iq, nq = j.idx_q, j.nq
        if nq == 1:
            q[iq] = value
        elif nq == 2:
            q[iq] = math.cos(value)
            q[iq + 1] = math.sin(value)
        else:
            raise ValueError(f"unsupported nq={nq} for joint {name}")
    return q


def joint_angle_from_model(model, jid: int, q: np.ndarray) -> float:
    """Return the joint angle in radians from a Pinocchio configuration."""
    j = model.joints[jid]
    iq, nq = j.idx_q, j.nq
    if nq == 1:
        return float(q[iq])
    if nq == 2:
        return math.atan2(q[iq + 1], q[iq])
    raise ValueError(f"unsupported nq={nq}")


def forward_kinematics(model, data, q: np.ndarray) -> None:
    pin = import_pinocchio()
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)


# ---------------------------------------------------------------------------
# Geometry checks: straight zero, fingers, mimic
# ---------------------------------------------------------------------------


def straight_vectors(model, data, q: np.ndarray):
    """Return the upper-arm (u), forearm (f) and gripper (g) outward axes."""
    forward_kinematics(model, data, q)
    T_gb = data.oMf[model.getFrameId("gripper_base")]
    R_upper = data.oMf[model.getFrameId("shoulder_roll_link")].rotation
    R_forearm = data.oMf[model.getFrameId("wrist_roll_link")].rotation
    R_gb = T_gb.rotation
    z = np.array([0.0, 0.0, 1.0])
    u = -(R_upper @ z)
    f = R_forearm @ z

    # Gripper approach axis: midpoint of the two finger pivot origins in
    # gripper_base, projected onto the opening plane (z = 0).  In the REP-199
    # gripper_base frame +X is already the finger approach direction, so this
    # evaluates to ~[1, 0, 0]; reading the joint origins keeps it correct if
    # the CAD finger geometry is modified.
    p_left = np.asarray(
        T_gb.actInv(data.oMi[model.getJointId("left_finger_joint")]).translation
    )
    p_right = np.asarray(
        T_gb.actInv(data.oMi[model.getJointId("right_finger_joint")]).translation
    )
    g_local = 0.5 * (p_left + p_right)
    g_local[2] = 0.0
    norm = float(np.linalg.norm(g_local))
    if norm == 0.0:
        raise ValueError("finger pivot midpoint projects to zero in gripper_base")
    g = R_gb @ (g_local / norm)
    return u, f, g


def straight_metrics(model, data, q: np.ndarray) -> dict:
    u, f, g = straight_vectors(model, data, q)

    def angle_deg(a, b):
        return math.degrees(math.acos(float(np.clip(np.dot(a, b), -1.0, 1.0))))

    residual = np.concatenate([u - f, g - f])
    return {
        "u": u,
        "f": f,
        "g": g,
        "angle_uf_deg": angle_deg(u, f),
        "angle_fg_deg": angle_deg(f, g),
        "angle_ug_deg": angle_deg(u, g),
        "residual_norm": float(np.linalg.norm(residual)),
    }


def arm_jacobian_metrics(model, data, q: np.ndarray) -> dict:
    """6x6 arm Jacobian at the wrist_pitch_joint (= wrist_roll_link) frame."""
    pin = import_pinocchio()
    forward_kinematics(model, data, q)
    jid = model.getJointId("wrist_pitch_joint")
    J = pin.computeJointJacobian(model, data, q, jid)
    arm_jids = [model.getJointId(n) for n in ARM_JOINTS]
    cols = []
    for j in arm_jids:
        jm = model.joints[j]
        cols.extend(range(jm.idx_v, jm.idx_v + jm.nv))
    J6 = J[:6, cols]
    sv = np.linalg.svd(J6, compute_uv=False)
    cond = float(sv[0] / sv[-1]) if sv[-1] > 0 else float("inf")
    return {"singular_values": sv, "condition_number": cond}


def load_stl_vertices(path: str | pathlib.Path) -> np.ndarray:
    """Load STL vertices (binary or ASCII) as an (N, 3) float array."""
    raw = pathlib.Path(path).read_bytes()
    if raw[:5] == b"solid" and b"facet" in raw[:400]:
        tokens = raw.decode("ascii", errors="ignore").split()
        verts = []
        i = 0
        while i < len(tokens):
            if tokens[i] == "vertex":
                verts.append([float(tokens[i + 1]), float(tokens[i + 2]), float(tokens[i + 3])])
                i += 4
            else:
                i += 1
        return np.asarray(verts, dtype=float)
    count = struct.unpack("<I", raw[80:84])[0]
    records = np.frombuffer(raw[84 : 84 + count * 50], dtype=np.uint8).reshape(count, 50)
    tri = np.frombuffer(records[:, 12:48].tobytes(), dtype="<f4").reshape(-1, 3)
    return tri.astype(float)


class FingerGeometry:
    """Finger collision-mesh centroids expressed in the gripper_base frame."""

    def __init__(self, mesh_dir: str | pathlib.Path = DEFAULT_COLLISION_MESH_DIR):
        mesh_dir = pathlib.Path(mesh_dir)
        left = np.unique(
            load_stl_vertices(mesh_dir / "left_finger_collision.STL"), axis=0
        )
        right = np.unique(
            load_stl_vertices(mesh_dir / "right_finger_collision.STL"), axis=0
        )
        self.left_centroid_local = left.mean(axis=0)
        self.right_centroid_local = right.mean(axis=0)

    def centroids(self, model, data, q_left: float, q_right: float, base_angles=None):
        angles = dict(base_angles or {})
        angles["left_finger_joint"] = float(q_left)
        angles["right_finger_joint"] = float(q_right)
        q = build_q(model, angles)
        forward_kinematics(model, data, q)
        T_gb = data.oMf[model.getFrameId("gripper_base")].copy()
        T_l = data.oMf[model.getFrameId("left_finger")].copy()
        T_r = data.oMf[model.getFrameId("right_finger")].copy()
        p_left = np.asarray(T_gb.actInv(T_l.act(self.left_centroid_local)))
        p_right = np.asarray(T_gb.actInv(T_r.act(self.right_centroid_local)))
        return p_left, p_right

    def opening_mm(self, model, data, q_left: float, q_right: float) -> float:
        p_left, p_right = self.centroids(model, data, q_left, q_right)
        return float(np.linalg.norm(p_right - p_left) * 1000.0)

    def mirror_errors_mm(
        self, model, data, q_values, multiplier: float, offset: float = 0.0
    ) -> np.ndarray:
        """Max centroid mirror error over q_values for a mimic relation.

        Mirror plane: through the midpoint of the q=0 finger centroids,
        perpendicular to the line joining them.
        """
        p_l0, p_r0 = self.centroids(model, data, 0.0, 0.0)
        normal = p_r0 - p_l0
        normal = normal / np.linalg.norm(normal)
        midpoint = 0.5 * (p_l0 + p_r0)
        errors = []
        for q in q_values:
            p_left, p_right = self.centroids(
                model, data, q, multiplier * q + offset
            )
            reflected = p_left - 2.0 * np.dot(p_left - midpoint, normal) * normal
            errors.append(float(np.linalg.norm(reflected - p_right) * 1000.0))
        return np.asarray(errors)


# ---------------------------------------------------------------------------
# Collision geometry helpers
# ---------------------------------------------------------------------------


def geometry_pairs(model, geom) -> list[dict]:
    """Describe each collision pair: indices, geometry names, link names."""
    pairs = []
    for k, cp in enumerate(geom.collisionPairs):
        ga = geom.geometryObjects[cp.first]
        gb = geom.geometryObjects[cp.second]
        link_a = model.frames[ga.parentFrame].name
        link_b = model.frames[gb.parentFrame].name
        pairs.append(
            {
                "index": k,
                "geom_a": ga.name,
                "geom_b": gb.name,
                "link_a": link_a,
                "link_b": link_b,
            }
        )
    return pairs


def filter_active_pairs(pairs, adjacent_pairs, q0_distances, contact_eps=0.002):
    """Keep pairs that are non-adjacent and not already touching at q=0."""
    active, ignored_adjacent, ignored_touching = [], [], []
    for p in pairs:
        pair_links = frozenset((p["link_a"], p["link_b"]))
        if p["link_a"] == p["link_b"] or pair_links in adjacent_pairs:
            ignored_adjacent.append(p)
        elif q0_distances[p["index"]] <= contact_eps:
            ignored_touching.append(p)
        else:
            active.append(p)
    return active, ignored_adjacent, ignored_touching


def all_pair_distances(ctx, q: np.ndarray) -> dict[int, float]:
    """Compute min distance (m) for every collision pair at configuration q."""
    pin = ctx.pin
    pin.updateGeometryPlacements(ctx.model, ctx.data, ctx.geom, ctx.gdata, q)
    pin.computeDistances(ctx.geom, ctx.gdata)
    return {
        p_idx: float(result.min_distance)
        for p_idx, result in enumerate(ctx.gdata.distanceResults)
    }


def active_clearance(ctx, active_pairs, q: np.ndarray):
    """Return (min_distance_m, pair_dict_or_None, distances_by_pair)."""
    distances = all_pair_distances(ctx, q)
    best = (float("inf"), None)
    active_d = {}
    for p in active_pairs:
        d = distances[p["index"]]
        active_d[p["index"]] = d
        if d < best[0]:
            best = (d, p)
    return best[0], best[1], active_d
