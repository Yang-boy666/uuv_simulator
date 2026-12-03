#!/usr/bin/env python3
"""Generate appearance-only underwater ablations; retain identical collisions."""
import copy
import hashlib
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parents[1] / "src/project3_gazebo/worlds/pipeline_pool.sdf"


def digest_physics(root):
    tags = ("collision", "physics", "gravity", "inertial", "plugin")
    return hashlib.sha256(
        b"".join(ET.tostring(e) for e in root.iter() if e.tag in tags)
    ).hexdigest()


def generate():
    original = ET.parse(SOURCE).getroot()
    destination = ROOT / "worlds"
    destination.mkdir(exist_ok=True)
    manifest = {
        "source": str(SOURCE),
        "source_sha256": hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
        "profiles": {},
    }
    for name, illumination, weak in [
        ("normal", 1.0, False),
        ("low_light", 0.12, False),
        ("weak_texture", 1.0, True),
        ("combined", 0.12, True),
        ("low_light_severe", 0.015, False),
        ("combined_severe", 0.015, True),
    ]:
        root = copy.deepcopy(original)
        removed = 0
        for parent in root.iter():
            for visual in list(parent.findall("visual")):
                label = visual.get("name", "")
                # Remove complete fiducial triplets together, never physical geometry.
                match = re.search(r"vio_tag_(?:bg|dark|bright)_(\d+)", label)
                if weak and match and int(match.group(1)) % 4 != 0:
                    parent.remove(visual)
                    removed += 1
        if weak:
            for visual in root.findall(".//visual"):
                if re.match(
                    r"(?:branch_)?vio_(?:floor|side|ceiling)", visual.get("name", "")
                ):
                    for color in visual.findall("./material/ambient") + visual.findall(
                        "./material/diffuse"
                    ):
                        c = list(map(float, color.text.split()))
                        color.text = " ".join(
                            map(str, [0.35 + 0.12 * (v - 0.35) for v in c[:3]] + c[3:])
                        )
        # Emissive fiducials must also dim, otherwise low-light is not a low-light test.
        colors = (
            root.findall(".//scene/ambient")
            + root.findall(".//light/diffuse")
            + root.findall(".//light/specular")
            + root.findall(".//material/emissive")
        )
        for color in colors:
            c = list(map(float, color.text.split()))
            color.text = " ".join(map(str, [v * illumination for v in c[:3]] + c[3:]))
        assert digest_physics(root) == digest_physics(original)
        path = destination / (name + ".sdf")
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
        manifest["profiles"][name] = {
            "illumination_scale": illumination,
            "fiducial_keep_every": 4 if weak else 1,
            "removed_visuals": removed,
            "physics_sha256": digest_physics(root),
            "world_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        }
    (destination / "manifest.json").write_text(json.dumps(manifest, indent=2))
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    generate()
