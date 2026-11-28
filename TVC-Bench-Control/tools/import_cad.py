"""Export existing CAD geometry for the read-only console view."""
import argparse
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET


def numbers(node, key, default):
    return [float(value) for value in node.get(key, default).split()]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("studio", type=Path, help="Source studio containing the CAD exports")
    source = parser.parse_args().studio
    xml = ET.parse(source / "mjcf" / "tvc_bench.xml")
    meta = json.loads((source / "reports" / "model_metadata.json").read_text(encoding="utf-8"))
    destination = Path(__file__).resolve().parent / "cad"
    destination.mkdir(exist_ok=True)
    bodies = []

    def visit(node, parent=None):
        name = node.attrib["name"]
        joint = node.find("joint")
        bodies.append({
            "name": name, "parent": parent,
            "position": numbers(node, "pos", "0 0 0"),
            "quaternion": numbers(node, "quat", "1 0 0 0"),
            "axis": numbers(joint, "axis", "0 0 1") if joint is not None else None,
        })
        shutil.copyfile(source / "meshes" / f"{name}.stl", destination / f"{name}.stl")
        for child in node.findall("body"):
            visit(child, name)

    visit(xml.find("worldbody/body"))
    reference = xml.find(".//site[@name='body_reference']")
    thrust = xml.find(".//site[@name='thrust_point']")
    payload = {
        "bodies": bodies,
        "bodyReference": numbers(reference, "quat", "1 0 0 0"),
        "thrustPoint": numbers(thrust, "pos", "0 0 0"),
        "thrustDirection": meta["thrust_direction_in_link"],
    }
    (destination / "assembly.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    main()
