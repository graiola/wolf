"""Check Gazebo arm extrema against the limits of the expanded URDF."""

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ARM_JOINTS = tuple(f"kinova_joint_{index}" for index in range(1, 5))
CONTROLLED_STATES = ("INIT", "STANDING_UP", "ACTIVE", "STANDING_DOWN", "PARKED")


def arm_limits(robot_description):
    model = ET.fromstring(robot_description)
    limits = {}
    for name in ARM_JOINTS:
        joints = model.findall(f"joint[@name='{name}']")
        if len(joints) != 1 or joints[0].get("type") not in {"continuous", "revolute"}:
            raise ValueError(f"{name} must identify exactly one arm joint")
        joint = joints[0]
        limit = joint.find("limit")
        if limit is None:
            raise ValueError(f"{name} has no actuator limits")
        bounds = {
            "position_min": None if joint.get("type") == "continuous" else float(limit.attrib["lower"]),
            "position_max": None if joint.get("type") == "continuous" else float(limit.attrib["upper"]),
            "velocity_max": float(limit.attrib["velocity"]),
            "effort_max": float(limit.attrib["effort"]),
        }
        if any(value is not None and not math.isfinite(value) for value in bounds.values()):
            raise ValueError(f"{name} has non-finite limits")
        if (min(bounds["velocity_max"], bounds["effort_max"]) <= 0 or
                bounds["position_min"] is not None and bounds["position_min"] >= bounds["position_max"]):
            raise ValueError(f"{name} has invalid limits")
        limits[name] = bounds
    return limits


def evaluate(limits, extrema, incomplete=(), *, allowed_absent=(), require_park=False):
    """Check all four extrema of every arm actuator separately per control state."""
    failures = [{"state": state, "joint": name, "reason": "incomplete sample"}
                for state, name in sorted(incomplete)]
    for state in CONTROLLED_STATES:
        if (state in allowed_absent or (state == "PARKED" and not require_park)) and state not in extrema:
            continue
        for name, bounds in limits.items():
            values = extrema.get(state, {}).get(name)
            if (not values or len(values) != 4 or not all(math.isfinite(value) for value in values)
                    or values[0] > values[1] or min(values[2:]) < 0):
                failures.append({"state": state, "joint": name, "reason": "missing or invalid extrema"})
                continue
            for (quantity, limit), value in zip(bounds.items(), values):
                if limit is None:
                    continue
                sign = -1 if quantity == "position_min" else 1
                if sign * (value - limit) > 0.0:
                    failures.append({
                        "state": state, "joint": name, "limit": quantity,
                        "bound": limit, "measured": value,
                    })
    return failures


def replay(urdf, trace):
    limits = arm_limits(urdf)
    summary = next(record for record in reversed(trace) if record["event"] == "summary")
    reset_during_active = any(
        record["event"] == "clock_reset" and "controller_states" in record and (
            record["controller_states"].get("wolf_controller") != "active" or (
                record["last_controller_stamp"] < record["before_reset_stamp"] and
                record["last_controller_state"] == "IDLE"
            )
        )
        for record in trace
    )
    verified_fault = False
    for record in trace:
        terminal_fault = (
            (record["event"] == "coupled_policy_dropout" and record.get("state") == "IDLE") or
            (record["event"] == "missed_touchdown_fault" and record.get("idle") is True)
        )
        if terminal_fault:
            efforts = record.get("commanded_arm_efforts", {})
            if set(efforts) == set(ARM_JOINTS) and all(torque == 0.0 for torque in efforts.values()):
                verified_fault = True
                break
    return evaluate(limits, summary["state_joint_extrema"], summary.get("incomplete_joint_samples", ()),
                    allowed_absent=("STANDING_DOWN",) if reset_during_active or verified_fault else (),
                    require_park="PARKED" in summary.get("states", ()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("trace", type=Path)
    args = parser.parse_args()
    failures = replay(args.urdf.read_text(), [json.loads(line) for line in args.trace.read_text().splitlines()])
    print(json.dumps({"status": "FAIL" if failures else "PASS", "failures": failures}, indent=2))
    return bool(failures)


if __name__ == "__main__":
    raise SystemExit(main())
