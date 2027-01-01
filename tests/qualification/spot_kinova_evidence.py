"""Summarize a WoLF simulation trial and retain evidence digests."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re


def summary(directory, image_id, collision_path):
    trace = directory / "trace.jsonl"
    with trace.open() as stream:
        events = [json.loads(line) for line in stream]
    samples = [event for event in events if event["event"] == "sample"]
    walking = [sample for sample in samples if sample["velocity_command"] != 0.0]
    duration = [entry for entry in events if entry["event"] == "service"]
    extrema = events[-1]
    if extrema["event"] != "summary":
        raise ValueError("The trial has no final limit summary")

    launch_log = directory / "launch.log"
    launch_output = launch_log.read_text()
    timings = re.findall(r"WOLF_WBID_TIMING (.+)", launch_output)
    feasibility = re.findall(r"WOLF_WBID_FEASIBILITY (.+)", launch_output)
    evidence = {
        "trial": directory.name,
        "image_id": image_id,
        "exit_status": int((directory / "exit-status").read_text()),
        "source_revisions": json.loads((directory / "source-revisions.json").read_text()),
        "sha256": {file.name: hashlib.sha256(file.read_bytes()).hexdigest()
                   for file in (trace, launch_log)},
        "services": duration,
        "states": extrema["states"],
        "controlled_joint_extrema": {
            state: values for state, values in extrema["state_joint_extrema"].items()
            if state not in {"IDLE", "INITIALIZING"}
        },
        "limit_failures": extrema["limit_failures"],
        "observations": [event for event in events if event["event"] in {
            "arm_loss_hold", "clock_reset", "contact_baseline_trot", "contact_baseline_trot_end",
            "coupled_cancel", "coupled_direct_mode_rejection", "coupled_planner",
            "coupled_policy_dropout", "coupled_process_restart",
            "displacement_before_stop", "legacy_observation", "legacy_planner", "mid_trot_stand_down",
            "missed_touchdown_fault", "movement", "paused_clock", "powered_park_emergency_stop",
            "powered_park_restart", "powered_park_transition_fault", "rejected_reference", "restart",
            "restart_settled", "stance_drift", "tracking_distribution", "unpowered_rearm_rejected",
        }],
        "solver_timing": [dict(field.split("=") for field in timing.split()) for timing in timings],
        "solver_feasibility": [dict(field.split("=") for field in row.split()) for row in feasibility],
    }
    planner_timings = re.findall(r"WOLF_MPC_TIMING (.+)", launch_output)
    if planner_timings:
        evidence["mpc_timing"] = [dict(field.split("=") for field in timing.split()) for timing in planner_timings]
    policy_counts = re.findall(r"WOLF_MPC_POLICIES (.+)", launch_output)
    if policy_counts:
        evidence["mpc_policy_counts"] = [
            {key: int(count) for key, count in (field.split("=") for field in row.split())}
            for row in policy_counts
        ]
    if walking:
        start, end = walking[0], walking[-1]
        delta = [finish - initial for initial, finish in zip(start["base_position"], end["base_position"])]
        x, y, z, w = start["base_orientation"]
        heading = (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z))
        walking_events = [event for event in events if event["event"] == "walking"]
        evidence["walking"] = {
            "odometry_displacement_metres": math.hypot(*delta[:2]),
            "odometry_forward_displacement_metres": sum(axis * step for axis, step in zip(heading, delta)),
            "swing_feet": sorted({name for sample in walking for name, landed in sample["contacts"].items()
                                  if not landed}),
        }
        if walking_events:
            measurement = walking_events[-1]
            evidence["walking"]["odometry_displacement_metres"] = measurement["planar_displacement"]
            if "forward_displacement" in measurement:
                evidence["walking"]["odometry_forward_displacement_metres"] = measurement["forward_displacement"]
            if "gazebo_forward_displacement" in measurement:
                evidence["walking"]["gazebo_forward_displacement_metres"] = measurement["gazebo_forward_displacement"]
    stability_samples = walking or samples
    if stability_samples and all("waist_rpy" in sample for sample in stability_samples):
        evidence["stability"] = {
            "peak_abs_waist_roll_pitch_rad": [
                max(abs(sample["waist_rpy"][axis]) for sample in stability_samples)
                for axis in (0, 1)
            ],
            "minimum_measured_contacts": min(sum(sample["contacts"].values()) for sample in stability_samples),
        }
        heights = [sample["com_position"][2] for sample in stability_samples if sample.get("com_position")]
        if heights:
            evidence["stability"]["measured_com_height_range_metres"] = [min(heights), max(heights)]
        if planner_timings:
            counts = {foot: {"samples": 0, "disagreements": 0} for foot in stability_samples[0]["contacts"]}
            for sample in stability_samples:
                for foot, desired in sample["desired_contacts"].items():
                    if foot in counts and foot in sample["contacts"]:
                        counts[foot]["samples"] += 1
                        counts[foot]["disagreements"] += desired != sample["contacts"][foot]
            evidence["stability"]["planned_vs_estimated_contact"] = counts
    if collision_path:
        result = json.loads(collision_path.read_text())
        evidence["collision"] = {key: value for key, value in result.items() if key != "excluded_pairs"}
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--image-id", required=True)
    parser.add_argument("--collision", type=Path)
    parser.add_argument("--overlay-revisions", type=Path)
    parser.add_argument("--contact-comparison", type=Path)
    parser.add_argument("--contact-grade", type=Path)
    parser.add_argument("--extended-contact-comparison", type=Path)
    parser.add_argument("--extended-contact-grade", type=Path)
    parser.add_argument("--stance-grade", type=Path)
    parser.add_argument("--stand-down-grade", type=Path)
    parser.add_argument("--recess-grade", type=Path)
    args = parser.parse_args()
    evidence = summary(args.directory, args.image_id, args.collision)
    if args.overlay_revisions:
        evidence["overlay_revisions"] = dict(item.split("=", 1) for item in args.overlay_revisions.read_text().split())
    for key in ("contact_comparison", "contact_grade", "extended_contact_comparison", "extended_contact_grade",
                "stance_grade", "stand_down_grade", "recess_grade"):
        path = getattr(args, key)
        if path:
            evidence[key] = json.loads(path.read_text())
    for name in ("coupled-policy.cdr", "spot-kinova.urdf", "spot-kinova.srdf", "spot-leg-controller-params.ros2.yaml",
                 "qualification-tool-digests.txt", "contact-truth.jsonl", "contact-estimates.jsonl",
                 "contact-physics-force.jsonl", "contact-physics-pose.jsonl"):
        path = args.directory / name
        if path.is_file():
            evidence["sha256"][name] = hashlib.sha256(path.read_bytes()).hexdigest()
    print(json.dumps(evidence, separators=(",", ":")))


if __name__ == "__main__":
    main()
