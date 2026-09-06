#!/usr/bin/env python3
"""Generate the lightweight AYEX tilt-rotor AC3D presentation model."""

from __future__ import annotations

import argparse
import math
from pathlib import Path


MATERIALS = [
    'MATERIAL "AYEX graphite" rgb 0.105 0.145 0.175 amb 0.20 0.23 0.26 emis 0.015 0.018 0.020 spec 0.55 0.58 0.62 shi 72 trans 0',
    'MATERIAL "AYEX cyan" rgb 0.015 0.620 0.720 amb 0.11 0.28 0.32 emis 0.010 0.055 0.065 spec 0.55 0.65 0.70 shi 80 trans 0',
    'MATERIAL "Safety orange" rgb 0.950 0.245 0.035 amb 0.35 0.13 0.05 emis 0.065 0.012 0.002 spec 0.55 0.38 0.25 shi 56 trans 0',
    'MATERIAL "Propeller" rgb 0.025 0.032 0.038 amb 0.09 0.10 0.11 emis 0.006 0.007 0.008 spec 0.45 0.45 0.45 shi 48 trans 0',
    'MATERIAL "Control surface" rgb 0.690 0.755 0.790 amb 0.28 0.30 0.32 emis 0.010 0.012 0.014 spec 0.48 0.50 0.52 shi 56 trans 0',
    'MATERIAL "Canopy" rgb 0.025 0.105 0.155 amb 0.08 0.15 0.20 emis 0.008 0.020 0.028 spec 0.80 0.88 0.92 shi 96 trans 0.08',
]

Mesh = tuple[list[tuple[float, float, float]], list[tuple[int, ...]]]


def poly_object(name: str, mesh: Mesh, material: int, crease: int = 55) -> str:
    vertices, faces = mesh
    lines = ["OBJECT poly", f'name "{name}"', f"crease {crease}", f"numvert {len(vertices)}"]
    # The geometry helpers use aircraft-body coordinates (X aft, Y right,
    # Z up). AC3D/FlightGear models use X right, Y up, Z aft.
    lines.extend(f"{y:.5f} {z:.5f} {x:.5f}" for x, y, z in vertices)
    lines.append(f"numsurf {len(faces)}")
    for face in faces:
        lines.extend(["SURF 0x30", f"mat {material}", f"refs {len(face)}"])
        lines.extend(f"{index} 0 0" for index in face)
    lines.append("kids 0")
    return "\n".join(lines)


def combine(*meshes: Mesh) -> Mesh:
    vertices: list[tuple[float, float, float]] = []
    faces: list[tuple[int, ...]] = []
    for mesh_vertices, mesh_faces in meshes:
        offset = len(vertices)
        vertices.extend(mesh_vertices)
        faces.extend(tuple(offset + index for index in face) for face in mesh_faces)
    return vertices, faces


def box(center: tuple[float, float, float], size: tuple[float, float, float]) -> Mesh:
    cx, cy, cz = center
    sx, sy, sz = (value / 2 for value in size)
    vertices = [
        (cx - sx, cy - sy, cz - sz), (cx + sx, cy - sy, cz - sz),
        (cx + sx, cy + sy, cz - sz), (cx - sx, cy + sy, cz - sz),
        (cx - sx, cy - sy, cz + sz), (cx + sx, cy - sy, cz + sz),
        (cx + sx, cy + sy, cz + sz), (cx - sx, cy + sy, cz + sz),
    ]
    faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return vertices, faces


def prism_xy(points: list[tuple[float, float]], z: float, thickness: float) -> Mesh:
    bottom = [(x, y, z - thickness / 2) for x, y in points]
    top = [(x, y, z + thickness / 2) for x, y in points]
    count = len(points)
    vertices = bottom + top
    faces: list[tuple[int, ...]] = [tuple(reversed(range(count))), tuple(range(count, 2 * count))]
    for index in range(count):
        nxt = (index + 1) % count
        faces.append((index, nxt, count + nxt, count + index))
    return vertices, faces


def prism_xz(points: list[tuple[float, float]], y: float, thickness: float) -> Mesh:
    left = [(x, y - thickness / 2, z) for x, z in points]
    right = [(x, y + thickness / 2, z) for x, z in points]
    count = len(points)
    vertices = left + right
    faces: list[tuple[int, ...]] = [tuple(reversed(range(count))), tuple(range(count, 2 * count))]
    for index in range(count):
        nxt = (index + 1) % count
        faces.append((index, nxt, count + nxt, count + index))
    return vertices, faces


def fuselage() -> Mesh:
    # Aircraft-body authoring coordinates: +X aft, +Y right, +Z up.
    stations = [
        (-0.88, 0.012, 0.012, 0.00), (-0.74, 0.085, 0.075, 0.005),
        (-0.48, 0.145, 0.135, 0.018), (-0.12, 0.165, 0.150, 0.018),
        (0.30, 0.145, 0.130, 0.012), (0.63, 0.090, 0.085, 0.025),
        (0.88, 0.025, 0.035, 0.045),
    ]
    sides = 12
    vertices: list[tuple[float, float, float]] = []
    for x, radius_y, radius_z, z_center in stations:
        for side in range(sides):
            angle = 2 * math.pi * side / sides
            vertices.append((x, radius_y * math.cos(angle), z_center + radius_z * math.sin(angle)))
    faces: list[tuple[int, ...]] = []
    for station in range(len(stations) - 1):
        for side in range(sides):
            nxt = (side + 1) % sides
            a = station * sides + side
            b = station * sides + nxt
            c = (station + 1) * sides + nxt
            d = (station + 1) * sides + side
            faces.append((a, b, c, d))
    faces.append(tuple(reversed(range(sides))))
    start = (len(stations) - 1) * sides
    faces.append(tuple(start + side for side in range(sides)))
    return vertices, faces


def nacelle(y: float) -> Mesh:
    rings = [(-0.02, 0.070), (0.03, 0.098), (0.27, 0.090), (0.34, 0.055)]
    sides = 10
    vertices: list[tuple[float, float, float]] = []
    for z, radius in rings:
        for side in range(sides):
            angle = 2 * math.pi * side / sides
            vertices.append((-0.08 + radius * math.cos(angle), y + radius * math.sin(angle), z))
    faces: list[tuple[int, ...]] = []
    for ring in range(len(rings) - 1):
        for side in range(sides):
            nxt = (side + 1) % sides
            faces.append((ring * sides + side, ring * sides + nxt, (ring + 1) * sides + nxt, (ring + 1) * sides + side))
    faces.extend([tuple(reversed(range(sides))), tuple((len(rings) - 1) * sides + side for side in range(sides))])
    return vertices, faces


def propeller(y: float) -> Mesh:
    return combine(
        box((-0.08, y, 0.365), (0.055, 0.50, 0.018)),
        box((-0.08, y, 0.365), (0.085, 0.085, 0.038)),
    )


def build() -> str:
    wing_left = [(-0.30, -0.12), (0.23, -0.12), (0.34, -0.98), (0.08, -1.02)]
    wing_right = [(-0.30, 0.12), (0.08, 1.02), (0.34, 0.98), (0.23, 0.12)]
    tail_left = [(0.58, -0.04), (0.84, -0.04), (0.91, -0.48), (0.69, -0.49)]
    tail_right = [(0.58, 0.04), (0.69, 0.49), (0.91, 0.48), (0.84, 0.04)]
    objects = [
        poly_object("Fuselage", fuselage(), 0, 65),
        poly_object("Canopy", prism_xy([(-0.68, -0.09), (-0.28, -0.12), (-0.17, 0.0), (-0.28, 0.12), (-0.68, 0.09)], 0.125, 0.035), 5),
        poly_object("WingLeft", prism_xy(wing_left, 0.015, 0.038), 1),
        poly_object("WingRight", prism_xy(wing_right, 0.015, 0.038), 1),
        poly_object("TailplaneLeft", prism_xy(tail_left, 0.075, 0.028), 4),
        poly_object("TailplaneRight", prism_xy(tail_right, 0.075, 0.028), 4),
        poly_object("Fin", prism_xz([(0.57, 0.04), (0.88, 0.07), (0.83, 0.42), (0.68, 0.34)], 0.0, 0.035), 1),
        poly_object("NacelleLeft", nacelle(-0.72), 2, 70),
        poly_object("NacelleRight", nacelle(0.72), 2, 70),
        poly_object("PropLeft", propeller(-0.72), 3),
        poly_object("PropRight", propeller(0.72), 3),
        poly_object("AileronLeft", prism_xy([(0.19, -0.33), (0.29, -0.34), (0.34, -0.91), (0.23, -0.91)], 0.008, 0.024), 2),
        poly_object("AileronRight", prism_xy([(0.19, 0.33), (0.23, 0.91), (0.34, 0.91), (0.29, 0.34)], 0.008, 0.024), 2),
        poly_object("Elevator", prism_xy([(0.77, -0.38), (0.88, -0.37), (0.92, 0.37), (0.77, 0.38)], 0.068, 0.022), 2),
        poly_object("Rudder", prism_xz([(0.76, 0.09), (0.88, 0.08), (0.83, 0.38), (0.76, 0.33)], 0.0, 0.025), 2),
        poly_object("BellyAccent", prism_xy([(-0.45, -0.11), (0.14, -0.12), (0.20, 0.12), (-0.45, 0.11)], -0.125, 0.012), 2),
    ]
    return "\n".join(["AC3Db", *MATERIALS, "OBJECT world", f"kids {len(objects)}", *objects, ""])


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(build(), encoding="utf-8")


if __name__ == "__main__":
    main()
