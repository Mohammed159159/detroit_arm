#!/usr/bin/env python3
# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Generate low-poly collision STL meshes for detroit_arm_description.

Reads the detailed visual meshes in ``detroit_arm_description/meshes`` and
writes simplified collision meshes to ``meshes/collision/<link>_collision.STL``
using VTK's quadric decimation with volume preservation.

The visual meshes stay untouched (used by RViz2/Gazebo visual geometry); only
``<collision>`` blocks in ``urdf/detroit_arm.urdf`` point at the generated
meshes.

Requires the ``vtk`` Python module (e.g. ``python3-vtk9`` on Ubuntu 22.04).

Usage (from anywhere):
    python3 src/detroit_arm_description/scripts/generate_collision_meshes.py
"""

from __future__ import annotations

import os
import sys

try:
    import vtk
except ImportError:  # pragma: no cover - helpful error for optional tooling
    sys.exit(
        "vtk Python module not found. Install it with:\n"
        "  sudo apt install python3-vtk9\n"
        "and re-run this script."
    )


# Target triangle budgets keyed by mesh stem. Mesh/STL filenames stay unchanged
# even when link frame names change.
# Chosen to keep surface error around a few
# millimetres while cutting the total collision triangle count by ~97%.
TARGET_TRIANGLES = {
    "base_link": 1500,
    "shoulder_roll_motor": 1800,
    "roll_part": 800,
    "shoulder_yaw_motor": 4000,
    "wrist_roll_motor": 1200,
    "wrist_pitch_motor": 2000,
    "gripper_base": 2400,
    "left_finger": 600,
    "right_finger": 600,
}

# Links whose original CAD STL is already open/non-manifold in places; they are
# still decimated the same way, we just report the deviation for all links.
HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE_DIR = os.path.dirname(HERE)
MESH_DIR = os.path.join(PACKAGE_DIR, "meshes")
COLLISION_DIR = os.path.join(MESH_DIR, "collision")


def clean_polydata(polydata, tolerance: float = 1e-7):
    """Merge duplicate STL vertices and ensure a pure triangle mesh."""
    clean = vtk.vtkCleanPolyData()
    clean.SetInputData(polydata)
    clean.SetTolerance(tolerance)
    clean.Update()

    triangles = vtk.vtkTriangleFilter()
    triangles.SetInputConnection(clean.GetOutputPort())
    triangles.Update()
    return triangles.GetOutput()


def surface_distance_stats(source, target):
    """Return (max, p95, mean) unsigned point-to-surface distance in metres."""
    dist = vtk.vtkDistancePolyDataFilter()
    dist.SetInputData(0, source)
    dist.SetInputData(1, target)
    dist.SignedDistanceOff()
    dist.SetComputeSecondDistance(True)  # populates the reverse-distance output
    dist.Update()

    def stats(polydata):
        arr = polydata.GetPointData().GetArray("Distance")
        values = [arr.GetValue(i) for i in range(arr.GetNumberOfTuples())]
        values.sort()
        n = len(values)
        return values[-1], values[int(0.95 * (n - 1))], sum(values) / n

    forward = stats(dist.GetOutput())
    reverse_out = dist.GetSecondDistanceOutput()
    reverse = stats(reverse_out)
    return forward, reverse


def generate():
    os.makedirs(COLLISION_DIR, exist_ok=True)
    total_visual = 0
    total_collision = 0
    total_visual_bytes = 0
    total_collision_bytes = 0

    print(
        f"{'link':20s} {'visual':>7s} {'collision':>9s} "
        f"{'max dev':>8s} {'p95':>6s} {'mean':>6s} {'file':>7s}"
    )
    print("-" * 76)

    for link, target in TARGET_TRIANGLES.items():
        src_path = os.path.join(MESH_DIR, f"{link}.STL")
        dst_path = os.path.join(COLLISION_DIR, f"{link}_collision.STL")
        if not os.path.isfile(src_path):
            raise FileNotFoundError(src_path)

        reader = vtk.vtkSTLReader()
        reader.SetFileName(src_path)
        reader.Update()
        original = clean_polydata(reader.GetOutput())
        input_tris = original.GetNumberOfCells()

        decimate = vtk.vtkQuadricDecimation()
        decimate.SetInputData(original)
        decimate.SetTargetReduction(max(0.0, 1.0 - target / input_tris))
        decimate.SetVolumePreservation(True)
        decimate.Update()
        simplified = clean_polydata(decimate.GetOutput(), tolerance=1e-8)

        writer = vtk.vtkSTLWriter()
        writer.SetFileName(dst_path)
        writer.SetInputData(simplified)
        writer.SetFileTypeToBinary()
        writer.Write()

        (f_max, f_p95, f_mean), _ = surface_distance_stats(
            original, simplified
        )

        output_tris = simplified.GetNumberOfCells()
        src_size = os.path.getsize(src_path)
        dst_size = os.path.getsize(dst_path)
        total_visual += input_tris
        total_collision += output_tris
        total_visual_bytes += src_size
        total_collision_bytes += dst_size

        print(
            f"{link:20s} {input_tris:7d} {output_tris:9d} "
            f"{f_max * 1000:7.2f}mm {f_p95 * 1000:5.2f}mm "
            f"{f_mean * 1000:5.2f}mm {dst_size / 1024:6.0f}KB"
        )

    print("-" * 76)
    print(
        f"{'TOTAL':20s} {total_visual:7d} {total_collision:9d} "
        f"({100.0 * total_collision / total_visual:.1f}% of visual tris, "
        f"{total_visual_bytes / 1024 / 1024:.1f} MB -> "
        f"{total_collision_bytes / 1024:.0f} KB)"
    )


if __name__ == "__main__":
    generate()
