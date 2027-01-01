"""Add read-only physics contact telemetry to the flat Spot qualification world."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def prepare_world(source, output):
    tree = ET.parse(source)
    world = tree.find("world")
    if world is None or world.find("./model[@name='ground_plane']") is None:
        raise ValueError("the contact qualification requires the flat ground_plane world")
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
    args = parser.parse_args()
    prepare_world(args.source, args.output)
