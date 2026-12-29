#!/usr/bin/env python3
"""Build one MJCF containing Unitree As2 with an AgileX Piper on its back."""

from __future__ import annotations

import argparse
import copy
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
AS2_SOURCE = ROOT / "models/as2/source.xml"
PIPER_SOURCE = ROOT / "models/piper/source.xml"
OUTPUT = ROOT / "models/as2_piper.xml"

# Attributes whose values refer to named MJCF objects. All Piper names are
# prefixed because both source models contain names such as "base_link".
REFERENCE_ATTRIBUTES = {
    "body1", "body2", "class", "childclass", "joint", "joint1", "joint2",
    "material", "mesh", "objname", "site", "target",
}


def prefix_piper_names(element: ET.Element, prefix: str = "piper_") -> None:
    for node in element.iter():
        if "name" in node.attrib:
            node.set("name", prefix + node.get("name"))
        for attribute in REFERENCE_ATTRIBUTES:
            if attribute in node.attrib:
                node.set(attribute, prefix + node.get(attribute))


def section(root: ET.Element, tag: str) -> ET.Element:
    found = root.find(tag)
    if found is None:
        found = ET.SubElement(root, tag)
    return found


def build(mount_xyz: tuple[float, float, float]) -> ET.ElementTree:
    as2 = ET.parse(AS2_SOURCE).getroot()
    piper = ET.parse(PIPER_SOURCE).getroot()
    # MJCF normally infers an unnamed mesh's name from its filename. Make that
    # implicit name explicit before namespacing so geom references still match.
    for mesh in piper.findall("./asset/mesh"):
        if "name" not in mesh.attrib:
            mesh.set("name", Path(mesh.get("file")).stem)
    prefix_piper_names(piper)

    output = ET.Element("mujoco", {"model": "unitree_as2_with_agilex_piper"})
    ET.SubElement(output, "compiler", {
        "angle": "radian", "autolimits": "true", "balanceinertia": "true",
    })
    ET.SubElement(output, "option", {
        "timestep": "0.002", "integrator": "implicitfast", "cone": "elliptic",
        "impratio": "10",
    })

    defaults = ET.SubElement(output, "default")
    for source in (as2.find("default"), piper.find("default")):
        if source is not None:
            for child in source:
                defaults.append(copy.deepcopy(child))

    assets = ET.SubElement(output, "asset")
    for child in as2.find("asset") or ():
        item = copy.deepcopy(child)
        if item.tag == "mesh" and "file" in item.attrib:
            item.set("file", "as2/meshes/" + item.get("file"))
        assets.append(item)
    for child in piper.find("asset") or ():
        item = copy.deepcopy(child)
        if item.tag == "mesh" and "file" in item.attrib:
            item.set("file", "piper/assets/" + item.get("file"))
        assets.append(item)

    world = ET.SubElement(output, "worldbody")
    ET.SubElement(world, "light", {"pos": "0 0 2", "dir": "0 0 -1", "diffuse": ".8 .8 .8"})
    ET.SubElement(world, "geom", {
        "name": "floor", "type": "plane", "size": "0 0 0.05",
        "material": "floor_material", "condim": "3",
    })
    assets.append(ET.Element("material", {
        "name": "floor_material", "rgba": ".22 .25 .28 1",
        "reflectance": ".15", "roughness": ".8",
    }))

    as2_body = copy.deepcopy(as2.find("worldbody/body"))
    as2_body.set("pos", "0 0 0.48")
    world.append(as2_body)

    mount = ET.SubElement(as2_body, "body", {
        "name": "piper_mount", "pos": " ".join(map(str, mount_xyz)),
    })
    ET.SubElement(mount, "geom", {
        "name": "mount_plate", "type": "cylinder", "size": "0.075 0.012",
        "pos": "0 0 -0.012", "rgba": ".12 .12 .12 1", "mass": "0.35",
    })
    piper_body = copy.deepcopy(piper.find("worldbody/body"))
    piper_body.set("pos", "0 0 0")
    # Menagerie's standalone arm uses per-link gravity compensation. On the
    # mobile manipulator that would cancel the Piper payload seen by As2. Keep
    # the source masses/inertias, but let gravity and the joint actuators act.
    for body in piper_body.iter("body"):
        body.attrib.pop("gravcomp", None)
    mount.append(piper_body)

    # Preserve non-body Piper world objects such as target lights.
    for child in piper.find("worldbody") or ():
        if child.tag != "body":
            world.append(copy.deepcopy(child))

    for tag in ("contact", "equality", "actuator", "sensor"):
        destination = ET.SubElement(output, tag)
        for source_root in (as2, piper):
            source = source_root.find(tag)
            if source is not None:
                for child in source:
                    destination.append(copy.deepcopy(child))
        if len(destination) == 0:
            output.remove(destination)

    keyframe = ET.SubElement(output, "keyframe")
    # qpos order: free base, FL/FR/RL/RR legs, Piper arm and fingers.
    leg_pose = "0 0.85 -1.7 " * 4
    piper_pose = "0 1.57 -1.3485 0 0 0 0 0"
    ET.SubElement(keyframe, "key", {
        "name": "home",
        "qpos": "0 0 0.48 1 0 0 0 " + leg_pose + piper_pose,
        "ctrl": "0 0 0 0 0 0 0 0 0 0 0 0 0 1.57 -1.3485 0 0 0 0",
    })

    ET.indent(output, space="  ")
    return ET.ElementTree(output)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mount-x", type=float, default=0.0)
    parser.add_argument("--mount-y", type=float, default=0.0)
    parser.add_argument("--mount-z", type=float, default=0.105,
                        help="Piper base height relative to the As2 base frame [m]")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    tree = build((args.mount_x, args.mount_y, args.mount_z))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(args.output, encoding="unicode", xml_declaration=True)
    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
