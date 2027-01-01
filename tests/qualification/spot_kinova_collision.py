"""Check sampled Spot+Kinova configurations against the URDF collision meshes."""

import argparse
from itertools import combinations
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pinocchio as pin

from spot_kinova_limits import ARM_JOINTS


def robot_geometry(urdf, package_dirs):
    tree = ET.parse(urdf)
    joints = tree.findall("joint")
    adjacent = {
        frozenset((joint.find("parent").attrib["link"], joint.find("child").attrib["link"]))
        for joint in joints
    }
    model = pin.buildModelFromUrdf(str(urdf))
    if model.nv != 16 or not set(ARM_JOINTS) <= set(model.names):
        raise ValueError("Expected the fixed-base Spot+Kinova URDF and sixteen actuators")
    geometry = pin.buildGeomFromUrdf(
        model, str(urdf), pin.GeometryType.COLLISION, package_dirs=[str(path) for path in package_dirs])
    arm_objects = {index for index, obj in enumerate(geometry.geometryObjects)
                   if model.frames[obj.parentFrame].name.startswith("kinova_")}
    if not arm_objects:
        raise ValueError("Expanded model has no Kinova collision geometry")

    excluded = []
    for first, second in combinations(range(geometry.ngeoms), 2):
        if first not in arm_objects and second not in arm_objects:
            continue
        a, b = geometry.geometryObjects[first], geometry.geometryObjects[second]
        links = (model.frames[a.parentFrame].name, model.frames[b.parentFrame].name)
        # Pairs in the same rigid assembly or sharing a directly attached
        # joint include their mating surfaces.
        if a.parentJoint == b.parentJoint or frozenset(links) in adjacent:
            excluded.append(links)
        else:
            geometry.addCollisionPair(pin.CollisionPair(first, second))
    if not geometry.collisionPairs:
        raise ValueError("No arm collision pairs were selected")
    return model, geometry, excluded


def configuration(model, positions):
    q = pin.neutral(model)
    if set(positions) != set(model.names[1:]):
        raise ValueError("Collision check needs one position for each of the sixteen actuators")
    for index in range(1, model.njoints):
        joint = model.joints[index]
        angle = positions[model.names[index]]
        if not math.isfinite(angle):
            raise ValueError(f"{model.names[index]} has a non-finite position")
        if joint.nq == 1 and joint.nv == 1:
            q[joint.idx_q] = angle
        elif joint.nq == 2 and joint.nv == 1:
            q[joint.idx_q:joint.idx_q + 2] = [math.cos(angle), math.sin(angle)]
        else:
            raise ValueError(f"{model.names[index]} requires an unsupported coordinate mapping")
    return q


def sample_report(model, geometry, samples):
    data = model.createData()
    geometry_data = pin.GeometryData(geometry)
    minimum_clearance = math.inf
    failures = []
    count = 0
    for label, positions in samples:
        q = configuration(model, positions)
        pin.computeDistances(model, data, geometry, geometry_data, q)
        collision = pin.computeCollisions(model, data, geometry, geometry_data, q, False)
        minimum_clearance = min(minimum_clearance, *(result.min_distance
                                                    for result in geometry_data.distanceResults))
        if collision:
            pairs = [[geometry.geometryObjects[pair.first].name, geometry.geometryObjects[pair.second].name]
                     for pair, result in zip(geometry.collisionPairs, geometry_data.collisionResults)
                     if result.isCollision()]
            failures.append({"sample": label, "pairs": pairs})
        count += 1
    if not count or not math.isfinite(minimum_clearance):
        raise ValueError("No finite arm collision distances were sampled")
    return count, minimum_clearance, failures


def samples_from_srdf(srdf):
    for posture in ET.parse(srdf).findall("group_state"):
        if posture.get("name") in {"standup", "standdown"}:
            yield posture.get("name"), {joint.attrib["name"]: float(joint.attrib["value"])
                                       for joint in posture.findall("joint")}


def samples_from_trace(trace):
    with trace.open() as stream:
        for line in stream:
            record = json.loads(line)
            if record["event"] == "joint_configuration":
                yield [record["state"], record["sim_seconds"]], record["positions"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--package-dir", type=Path, action="append", required=True)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--srdf", type=Path)
    inputs.add_argument("--trace", type=Path)
    args = parser.parse_args()
    model, geometry, excluded = robot_geometry(args.urdf, args.package_dir)
    samples = samples_from_srdf(args.srdf) if args.srdf else samples_from_trace(args.trace)
    count, minimum_clearance, failures = sample_report(model, geometry, samples)
    print(json.dumps({"status": "FAIL" if failures else "PASS", "samples": count,
                      "selected_pairs": len(geometry.collisionPairs), "excluded_pairs": excluded,
                      "minimum_clearance_metres": minimum_clearance, "collisions": failures}, indent=2))
    return bool(failures)


if __name__ == "__main__":
    raise SystemExit(main())
