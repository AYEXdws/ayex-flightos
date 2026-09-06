#!/usr/bin/env python3
"""Generate the lightweight named-object AC3D model used by FlightGear."""

from __future__ import annotations

import argparse
from pathlib import Path


MATERIALS = [
    'MATERIAL "AYEX charcoal" rgb 0.055 0.075 0.090 amb 0.12 0.12 0.12 emis 0 0 0 spec 0.35 0.35 0.35 shi 48 trans 0',
    'MATERIAL "AYEX cyan" rgb 0.020 0.700 0.760 amb 0.08 0.18 0.20 emis 0 0 0 spec 0.45 0.45 0.45 shi 64 trans 0',
    'MATERIAL "Safety orange" rgb 1.000 0.260 0.045 amb 0.22 0.08 0.02 emis 0 0 0 spec 0.35 0.25 0.20 shi 32 trans 0',
    'MATERIAL "Carbon" rgb 0.018 0.022 0.025 amb 0.05 0.05 0.05 emis 0 0 0 spec 0.20 0.20 0.20 shi 24 trans 0',
    'MATERIAL "Control surface" rgb 0.160 0.190 0.210 amb 0.12 0.12 0.12 emis 0 0 0 spec 0.25 0.25 0.25 shi 24 trans 0',
]


def box(name: str, center: tuple[float, float, float], size: tuple[float, float, float], material: int) -> str:
    cx, cy, cz = center
    sx, sy, sz = (value / 2 for value in size)
    vertices = [
        (cx - sx, cy - sy, cz - sz), (cx + sx, cy - sy, cz - sz),
        (cx + sx, cy + sy, cz - sz), (cx - sx, cy + sy, cz - sz),
        (cx - sx, cy - sy, cz + sz), (cx + sx, cy - sy, cz + sz),
        (cx + sx, cy + sy, cz + sz), (cx - sx, cy + sy, cz + sz),
    ]
    faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    lines = ["OBJECT poly", f'name "{name}"', "crease 45", f"numvert {len(vertices)}"]
    lines.extend(f"{x:.5f} {y:.5f} {z:.5f}" for x, y, z in vertices)
    lines.append(f"numsurf {len(faces)}")
    for face in faces:
        lines.extend(["SURF 0x30", f"mat {material}", f"refs {len(face)}"])
        lines.extend(f"{index} 0 0" for index in face)
    lines.append("kids 0")
    return "\n".join(lines)


def wedge(name: str, material: int) -> str:
    vertices = [
        (0.43, -0.10, -0.07), (0.43, 0.10, -0.07), (0.43, -0.10, 0.07), (0.43, 0.10, 0.07),
        (-0.55, -0.075, -0.055), (-0.55, 0.075, -0.055), (-0.55, -0.075, 0.055), (-0.55, 0.075, 0.055),
        (0.72, 0.0, 0.0),
    ]
    faces = [(8, 0, 1), (8, 3, 2), (8, 2, 0), (8, 1, 3), (0, 2, 6, 4), (1, 5, 7, 3), (4, 6, 7, 5), (2, 3, 7, 6), (0, 4, 5, 1)]
    lines = ["OBJECT poly", f'name "{name}"', "crease 40", f"numvert {len(vertices)}"]
    lines.extend(f"{x:.5f} {y:.5f} {z:.5f}" for x, y, z in vertices)
    lines.append(f"numsurf {len(faces)}")
    for face in faces:
        lines.extend(["SURF 0x30", f"mat {material}", f"refs {len(face)}"])
        lines.extend(f"{index} 0 0" for index in face)
    lines.append("kids 0")
    return "\n".join(lines)


def build() -> str:
    objects = [
        wedge("Fuselage", 0),
        box("Wing", (0.05, 0.0, 0.0), (0.34, 0.90, 0.035), 1),
        box("Tailplane", (-0.56, 0.0, 0.03), (0.22, 0.40, 0.025), 4),
        box("Fin", (-0.56, 0.0, 0.13), (0.20, 0.025, 0.22), 1),
        box("NacelleLeft", (0.20, -0.38, 0.095), (0.16, 0.105, 0.24), 2),
        box("NacelleRight", (0.20, 0.38, 0.095), (0.16, 0.105, 0.24), 2),
        box("PropLeft", (0.20, -0.38, 0.225), (0.035, 0.42, 0.012), 3),
        box("PropRight", (0.20, 0.38, 0.225), (0.035, 0.42, 0.012), 3),
        box("AileronLeft", (-0.055, -0.345, -0.008), (0.12, 0.19, 0.018), 2),
        box("AileronRight", (-0.055, 0.345, -0.008), (0.12, 0.19, 0.018), 2),
        box("Elevator", (-0.65, 0.0, 0.03), (0.12, 0.32, 0.018), 2),
        box("Rudder", (-0.65, 0.0, 0.15), (0.12, 0.018, 0.15), 2),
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

