#!/usr/bin/env python3
from __future__ import annotations

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
XML_FILES = [
    ROOT / "flightgear/Aircraft/AYEX-Tilt/AYEX-Tilt-set.xml",
    ROOT / "flightgear/Aircraft/AYEX-Tilt/Models/AYEX-Tilt.xml",
    ROOT / "jsbsim/flightgear_output.xml",
    ROOT / "gazebo/models/ayex_tilt/model.config",
    ROOT / "gazebo/models/ayex_tilt/model.sdf",
    ROOT / "gazebo/worlds/ayex_visual.sdf",
]
REQUIRED_OBJECTS = {
    "Fuselage", "WingLeft", "WingRight", "NacelleLeft", "NacelleRight", "PropLeft", "PropRight",
    "AileronLeft", "AileronRight", "Elevator", "Rudder",
}


def main() -> int:
    for path in XML_FILES:
        ET.parse(path)
    model = (ROOT / "flightgear/Aircraft/AYEX-Tilt/Models/AYEX-Tilt.ac").read_text(encoding="utf-8")
    names = set(re.findall(r'^name "([^"]+)"$', model, flags=re.MULTILINE))
    missing = sorted(REQUIRED_OBJECTS - names)
    if missing:
        raise SystemExit(f"AC3D model is missing named objects: {', '.join(missing)}")
    print(f"Validated {len(XML_FILES)} XML/SDF files and {len(REQUIRED_OBJECTS)} animated AC3D objects.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
