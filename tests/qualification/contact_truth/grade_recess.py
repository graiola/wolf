"""Verify the recessed floor was exercised before reporting a touchdown result."""

import argparse
import json
from pathlib import Path

if __package__:
    from .compare import rows
    from .prepare_world import RECESS_BOUNDS
else:
    from compare import rows
    from prepare_world import RECESS_BOUNDS


def over_recess(sample, bounds):
    position = sample.get("physics_position_m")
    if position is None:
        return False
    x0, x1, y0, y1 = bounds
    return x0 + 0.01 <= position[0] <= x1 - 0.01 and y0 + 0.01 <= position[1] <= y1 - 0.01


def grade_recess(aligned, *, missed, fault_observed, target="lf_foot"):
    feet = [(row, row["feet"][target]) for row in aligned]
    bounds = RECESS_BOUNDS[target]
    searching = [
        row["stamp_ns"] for row, foot in feet
        if row["state"] == "ACTIVE" and over_recess(foot, bounds) and foot["planned"] is True and
        foot["truth"] is False and foot["selected_support"] is False
    ]
    first_search = searching[0] if searching else None
    subsequent_touchdown = next((
        row["stamp_ns"] for row, foot in feet
        if first_search is not None and row["stamp_ns"] > first_search and
        row["state"] == "ACTIVE" and over_recess(foot, bounds) and foot["truth"] is True and
        foot["estimated"] is True and foot["selected_support"] is True
    ), None)
    if missed:
        passed = first_search is not None and fault_observed and subsequent_touchdown is None
    else:
        passed = first_search is not None and subsequent_touchdown is not None and not fault_observed
    return {"status": "PASS" if passed else "FAIL", "first_unsupported_nominal_touchdown_ns": first_search,
            "confirmed_support_over_recess_ns": subsequent_touchdown, "search_limit_fault": fault_observed}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("aligned_trace", type=Path)
    parser.add_argument("trial", type=Path)
    parser.add_argument("--expect-missed", action="store_true")
    parser.add_argument("--recess-foot", choices=RECESS_BOUNDS, default="lf_foot")
    args = parser.parse_args()
    fault_observed = "WPG touchdown search reached its travel limit" in (args.trial / "launch.log").read_text()
    result = grade_recess(rows(args.aligned_trace), missed=args.expect_missed,
                          fault_observed=fault_observed, target=args.recess_foot)
    nominal = result["first_unsupported_nominal_touchdown_ns"]
    touchdown = result["confirmed_support_over_recess_ns"]
    if nominal is not None and touchdown is not None:
        result["touchdown_delay_ns"] = touchdown - nominal
    if args.expect_missed:
        fault = next((round(event["sim_seconds"] * 1e9) for event in rows(args.trial / "trace.jsonl")
                      if event["event"] == "state" and event["state"] == "ANOMALY"), None)
        result["fault_delay_ns"] = fault - nominal if fault is not None and nominal is not None else None
        if result["fault_delay_ns"] is None or result["fault_delay_ns"] < 0:
            result["status"] = "FAIL"
    result["target_foot"] = args.recess_foot
    result["trial_exit_status"] = int((args.trial / "exit-status").read_text())
    if result["trial_exit_status"] != 0:
        result["status"] = "FAIL"
    print(json.dumps(result, indent=2))
    return int(result["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
