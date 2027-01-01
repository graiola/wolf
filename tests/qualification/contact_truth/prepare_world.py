"""Add read-only physics contact telemetry to the flat Spot qualification world."""

import argparse
from copy import deepcopy
import math
from pathlib import Path
import xml.etree.ElementTree as ET


RECESS_BOUNDS = {
    "lf_foot": (0.41, 0.56, 0.11, 0.39),
    "rh_foot": (-0.20, -0.05, -0.39, -0.11),
}


def contact_test_ground(world, drop, foot, open_recess, removable_stand_support=False):
    """Put a recessed tile below the selected foot path on the flat Spot gait."""
    link = world.find("./model[@name='ground_plane']/link")
    surface = deepcopy(link.find("./collision/surface"))
    for element in list(link):
        if element.tag in {"collision", "visual"}:
            link.remove(element)
    x0, x1, y0, y1 = (0.23, 0.44, 0.17, 0.40) if removable_stand_support else RECESS_BOUNDS[foot]
    extent = 5.0
    tiles = {
        "before": (-extent, x0, -extent, extent, 0.0),
        "after": (x1, extent, -extent, extent, 0.0),
        "inside": (x0, x1, -extent, y0, 0.0),
        "outside": (x0, x1, y1, extent, 0.0),
        "recess": (x0, x1, y0, y1, drop),
    }
    for name, (left, right, bottom, top, depth) in tiles.items():
        if name == "recess" and open_recess:
            continue
        tile_link = link
        if name == "recess" and removable_stand_support:
            model = ET.SubElement(world, "model", name="qualification_support_tile")
            ET.SubElement(model, "static").text = "true"
            tile_link = ET.SubElement(model, "link", name="tile")
        collision = ET.SubElement(tile_link, "collision", name=name)
        ET.SubElement(collision, "pose").text = (
            f"{(left + right) / 2} {(bottom + top) / 2} {-0.1 - depth} 0 0 0"
        )
        geometry = ET.SubElement(collision, "geometry")
        ET.SubElement(ET.SubElement(geometry, "box"), "size").text = f"{right - left} {top - bottom} 0.2"
        collision.append(deepcopy(surface))


def prepare_world(source, output, drop=0.0, foot="lf_foot", open_recess=False, removable_stand_support=False):
    tree = ET.parse(source)
    world = tree.find("world")
    if world is None or world.find("./model[@name='ground_plane']") is None:
        raise ValueError("the contact qualification requires the flat ground_plane world")
    if not math.isfinite(drop) or not 0.0 <= drop <= 0.10:
        raise ValueError("the contact test recess must be between zero and 0.10 m")
    if sum((drop > 0.0, open_recess, removable_stand_support)) > 1:
        raise ValueError("select one support disturbance")
    if drop > 0.0 or open_recess or removable_stand_support:
        contact_test_ground(world, drop, foot, open_recess, removable_stand_support)
    systems = (
        ("Physics", "gz-sim-physics-system"),
        ("SceneBroadcaster", "gz-sim-scene-broadcaster-system"),
        ("UserCommands", "gz-sim-user-commands-system"),
        ("Contact", "gz-sim-contact-system"),
    )
    for name, filename in systems:
        # UserCommands must spawn the model before Contact inspects new sensors.
        full_name = f"gz::sim::systems::{name}"
        existing = world.find(f"./plugin[@name='{full_name}']")
        if existing is not None:
            world.remove(existing)
            world.append(existing)
        else:
            ET.SubElement(world, "plugin", name=full_name, filename=filename)
    ET.SubElement(world, "plugin", name="wolf::qualification::ContactTruth",
                  filename="libwolf_qualification_contact_truth.so")
    ET.indent(tree, space="  ")
    tree.write(output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--drop-metres", type=float, default=0.0)
    parser.add_argument("--recess-foot", choices=RECESS_BOUNDS, default="lf_foot")
    parser.add_argument("--open-recess", action="store_true")
    parser.add_argument("--removable-stand-support", action="store_true")
    args = parser.parse_args()
    prepare_world(args.source, args.output, args.drop_metres, args.recess_foot, args.open_recess,
                  args.removable_stand_support)
