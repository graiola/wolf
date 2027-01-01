"""Align flat-world ground contact and WoLF estimates by simulation time."""

import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path


FEET = ("lf_foot", "lh_foot", "rf_foot", "rh_foot")
SAMPLE_NS = 4_000_000


def rows(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream if line.strip()]


def epochs(samples):
    result = []
    previous = None
    for stamp, value in samples:
        if previous is None or stamp < previous:
            result.append({})
        result[-1][stamp] = value
        previous = stamp
    return result


def truth_samples(path):
    for message in rows(path):
        stamp = message["header"].get("stamp", {})
        data = message["data"]
        if len(data) != len(FEET) or any(status not in (-1, 0, 1) for status in data):
            raise ValueError(f"invalid Gazebo foot contact sample {message}")
        yield int(stamp.get("sec", 0)) * 1_000_000_000 + int(stamp.get("nsec", 0)), data


def nearby(stamps, values, stamp, tolerance):
    index = bisect_left(stamps, stamp)
    choices = stamps[max(index - 1, 0):index + 1]
    if not choices:
        return None
    closest = min(choices, key=lambda candidate: abs(stamp - candidate))
    return values[closest] if abs(stamp - closest) <= tolerance else None


def force_samples(path):
    for message in rows(path):
        seconds, nanoseconds, *data = message["data"]
        if len(data) != len(FEET) or any(not math.isfinite(value) for value in data):
            raise ValueError(f"invalid Gazebo foot force sample {message}")
        yield int(seconds) * 1_000_000_000 + int(nanoseconds), data


def pose_samples(path):
    for message in rows(path):
        stamp = message["header"].get("stamp", {})
        positions = {
            pose["name"]: [pose.get("position", {}).get(axis, 0.0) for axis in "xyz"]
            for pose in message.get("pose", [])
        }
        yield int(stamp.get("sec", 0)) * 1_000_000_000 + int(stamp.get("nsec", 0)), positions


def contact_edges(history, minimum_samples):
    edges = {True: [], False: []}
    stable = run_value = previous_stamp = None
    run_length = 0
    run_start = 0
    for stamp, value in history:
        if value is None or previous_stamp is None or stamp - previous_stamp != SAMPLE_NS:
            stable = run_value = None
            run_length = 0
        if value is not None:
            if value != run_value:
                run_value, run_length, run_start = value, 0, stamp
            run_length += 1
            if run_length == minimum_samples:
                if stable is not None and value != stable:
                    edges[value].append(run_start)
                stable = value
        previous_stamp = stamp
    return edges


def match_edges(actual, estimated, window_ns):
    """Match events in temporal order, within less than half a swing period."""
    delays = []
    missing = []
    extras = []
    index = 0
    for stamp in actual:
        while index < len(estimated) and estimated[index] < stamp - window_ns:
            extras.append(estimated[index])
            index += 1
        if index == len(estimated) or estimated[index] > stamp + window_ns:
            missing.append(stamp)
            continue
        delays.append(round((estimated[index] - stamp) / 1e6, 3))
        index += 1
    extras.extend(estimated[index:])
    return {"delay_ms": delays,
            "unmatched_truth": len(missing), "unmatched_truth_stamps_ns": missing,
            "unmatched_estimates": len(extras), "unmatched_estimates_stamps_ns": extras}


def report(truth, telemetry, *, start, end, tolerance, edge_window, aligned, physics=(), poses=()):
    channels = {
        kind: epochs((row["stamp_ns"], row) for row in telemetry if row["kind"] == kind)
        for kind in ("contacts", "normal", "state", "support", "waist")
    }
    counts = {foot: dict(matched=0, support_compared=0, confirmed_support=0,
                         truth_unavailable=0, estimate_unavailable=0, false_support=0,
                         missed_support=0, truth_contact=0, truth_no_contact=0,
                         support_unavailable=0, unsupported_wbc_ns=0, longest_unsupported_wbc_ns=0)
              for foot in FEET}
    edges = {
        foot: {kind: {"delay_ms": [], "unmatched_truth": 0, "unmatched_estimates": 0,
                      "unmatched_truth_edges": [], "unmatched_estimates_edges": []}
               for kind in ("touchdown", "liftoff", "sustained_touchdown", "sustained_liftoff")}
        for foot in FEET
    }
    force_errors = {foot: [] for foot in FEET}
    whole_body_forces = []
    covered = []
    observed_heartbeats = 0
    for epoch, truth_epoch in enumerate(truth):
        values = {kind: data[epoch] if epoch < len(data) else {} for kind, data in channels.items()}
        timestamps = {kind: sorted(data) for kind, data in values.items()}
        stamps = [stamp for stamp in sorted(truth_epoch) if start <= stamp < end]
        if not stamps:
            continue
        observed_heartbeats += len(stamps)
        covered.append({"epoch": epoch, "start_ns": stamps[0], "end_ns": stamps[-1],
                        "missing_truth_heartbeats": sum(
                            max(0, (current - previous) // SAMPLE_NS - 1)
                            for previous, current in zip(stamps, stamps[1:]))})
        previous = None
        histories = {foot: {key: [] for key in ("truth", "estimated")} for foot in FEET}
        unsupported_intervals = dict.fromkeys(FEET, 0)
        for index, stamp in enumerate(stamps):
            matches = {kind: nearby(timestamps[kind], values[kind], stamp, tolerance) for kind in channels}
            contacts = matches["contacts"]
            support = matches["support"]
            terrain = matches["normal"]
            state = matches["state"]
            waist = matches["waist"]
            sample = {"epoch": epoch, "stamp_ns": stamp, "state": state["state"] if state else None,
                      "waist_height_reference_m": waist["height_ref"] if waist else None, "feet": {}}
            # Credit only the span between consecutive observed heartbeats.
            step_ns = stamps[index + 1] - stamp if index + 1 < len(stamps) else 0
            forces = physics[epoch].get(stamp) if epoch < len(physics) else None
            positions = poses[epoch].get(stamp) if epoch < len(poses) else None
            for foot_index, (foot, truth_value) in enumerate(zip(FEET, truth_epoch[stamp], strict=True)):
                count = counts[foot]
                estimate = contacts["feet"].get(foot) if contacts else None
                estimated = estimate["estimated"] if estimate else None
                selected = support["feet"].get(foot) if support else None
                desired_force = estimate.get("desired_force_world_n") if estimate else None
                sample["feet"][foot] = {
                    "truth": None if truth_value < 0 else bool(truth_value),
                    "estimated": estimated,
                    "planned": estimate["planned"] if estimate else None,
                    "selected_support": selected,
                    "physics_normal_force_n": forces[foot_index] if forces and forces[foot_index] >= 0.0 else None,
                    "physics_position_m": positions.get(foot) if positions else None,
                    "estimated_normal_force_n": sum(a * b for a, b in zip(
                        estimate["force_world_n"], terrain["xyz"], strict=True)) if estimate and terrain else None,
                    "desired_normal_force_n": sum(a * b for a, b in zip(
                        desired_force, terrain["xyz"], strict=True)) if desired_force and terrain else None,
                }
                measured_force = sample["feet"][foot]["physics_normal_force_n"]
                estimated_force = sample["feet"][foot]["estimated_normal_force_n"]
                if measured_force is not None and estimated_force is not None and truth_value == 1:
                    force_errors[foot].append(estimated_force - measured_force)
                for key in ("truth", "estimated"):
                    histories[foot][key].append((stamp, sample["feet"][foot][key]))
                count["truth_unavailable"] += truth_value < 0
                count["estimate_unavailable"] += estimated is None
                count["support_unavailable"] += selected is None
                if selected is True and truth_value == 0 and step_ns == SAMPLE_NS:
                    count["unsupported_wbc_ns"] += step_ns
                    unsupported_intervals[foot] += step_ns
                    count["longest_unsupported_wbc_ns"] = max(
                        count["longest_unsupported_wbc_ns"], unsupported_intervals[foot])
                else:
                    unsupported_intervals[foot] = 0
                if estimated is None or truth_value < 0:
                    continue
                count["matched"] += 1
                if selected is not None:
                    count["support_compared"] += 1
                    count["confirmed_support"] += selected and estimated and truth_value == 1
                count["truth_contact"] += truth_value == 1
                count["truth_no_contact"] += truth_value == 0
                count["false_support"] += estimated and truth_value == 0
                count["missed_support"] += not estimated and truth_value == 1
            forces_by_source = [
                [foot[key] for foot in sample["feet"].values()]
                for key in ("estimated_normal_force_n", "desired_normal_force_n")
            ]
            if all(value is not None for source in forces_by_source for value in source):
                whole_body_forces.append(tuple(sum(source) for source in forces_by_source))
            if previous is not None and stamp - previous["stamp_ns"] != SAMPLE_NS:
                sample["truth_gap_before"] = True
            if aligned is not None:
                print(json.dumps(sample, separators=(",", ":"), allow_nan=False), file=aligned)
            previous = sample
        for foot, streams in histories.items():
            for minimum_samples, prefix in ((1, ""), (3, "sustained_")):
                actual = contact_edges(streams["truth"], minimum_samples)
                estimated = contact_edges(streams["estimated"], minimum_samples)
                for kind, landing in (("touchdown", True), ("liftoff", False)):
                    result = match_edges(actual[landing], estimated[landing], edge_window)
                    totals = edges[foot][prefix + kind]
                    totals["delay_ms"].extend(result["delay_ms"])
                    for key in ("unmatched_truth", "unmatched_estimates"):
                        totals[key] += result[key]
                        totals[f"{key}_edges"].extend(
                            {"epoch": epoch, "stamp_ns": stamp} for stamp in result[f"{key}_stamps_ns"])
    if not observed_heartbeats or not any(count["matched"] for count in counts.values()):
        raise ValueError("the selected time window has no comparable contact samples")
    for foot, count in counts.items():
        if count["support_unavailable"] == observed_heartbeats:
            count["unsupported_wbc_ns"] = None
            count["longest_unsupported_wbc_ns"] = None
        count.update(edges[foot])
        error = force_errors[foot]
        if error:
            count["force_error_when_touching_n"] = {
                "matched": len(error), "bias": sum(error) / len(error),
                "rms": math.sqrt(sum(value * value for value in error) / len(error)),
                "max_abs": max(map(abs, error)),
            }
    result = {"tolerance_ns": tolerance, "edge_window_ns": edge_window, "epochs": covered,
              "observed_heartbeats": observed_heartbeats,
              "telemetry_epochs": {kind: len(data) for kind, data in channels.items()}, "feet": counts}
    if len(truth) == 1 and math.isfinite(end):
        # Include missing heartbeats at both edges of an explicitly scored
        # window. The first observed physics sample sets the sampling phase.
        first = start + (covered[0]["start_ns"] - start) % SAMPLE_NS
        result["expected_heartbeats"] = 1 + (end - 1 - first) // SAMPLE_NS
    if whole_body_forces:
        estimated, desired = zip(*whole_body_forces)
        size = len(whole_body_forces)
        result["whole_body_normal_force_n"] = {
            "samples": size, "mean_estimated": sum(estimated) / size, "mean_desired": sum(desired) / size,
            "rms_error": math.sqrt(sum((a - b) ** 2 for a, b in whole_body_forces) / size),
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--start", type=float, default=0.0, help="first included simulation second")
    parser.add_argument("--end", type=float, help="first excluded simulation second")
    parser.add_argument("--tolerance-ms", type=float, default=3.0)
    parser.add_argument("--edge-window-ms", type=float, default=80.0)
    parser.add_argument("--aligned", type=Path)
    args = parser.parse_args()
    start = round(args.start * 1e9)
    end = round(args.end * 1e9) if args.end is not None else float("inf")
    tolerance = round(args.tolerance_ms * 1e6)
    edge_window = round(args.edge_window_ms * 1e6)
    if not 0 <= tolerance <= SAMPLE_NS or start >= end or edge_window <= 0:
        parser.error("require an increasing time window and timestamp tolerance within one truth heartbeat")
    truth = epochs(truth_samples(args.directory / "contact-truth.jsonl"))
    telemetry = rows(args.directory / "contact-estimates.jsonl")
    force_file = args.directory / "contact-physics-force.jsonl"
    physics = epochs(force_samples(force_file)) if force_file.exists() else ()
    pose_file = args.directory / "contact-physics-pose.jsonl"
    poses = epochs(pose_samples(pose_file)) if pose_file.exists() else ()
    if args.aligned is None:
        result = report(truth, telemetry, start=start, end=end, tolerance=tolerance, edge_window=edge_window, aligned=None, physics=physics, poses=poses)
    else:
        with args.aligned.open("x") as stream:
            result = report(truth, telemetry, start=start, end=end, tolerance=tolerance, edge_window=edge_window, aligned=stream, physics=physics, poses=poses)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
