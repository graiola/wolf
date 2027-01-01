"""Verify the recessed floor was exercised before reporting a touchdown result."""

import argparse
import json
from pathlib import Path

if __package__:
    from .compare import rows
else:
    from compare import rows


def over_recess(sample):
    position = sample.get("physics_position_m")
    return position is not None and 0.42 <= position[0] <= 0.55 and 0.12 <= position[1] <= 0.38


def grade_recess(aligned, *, missed, fault_observed):
    feet = [(row, row["feet"]["lf_foot"]) for row in aligned]
    searching = [
        row["stamp_ns"] for row, foot in feet
        if row["state"] == "ACTIVE" and over_recess(foot) and foot["planned"] is True and
        foot["truth"] is False and foot["selected_support"] is False
    ]
    first_search = searching[0] if searching else None
    subsequent_touchdown = next((
        row["stamp_ns"] for row, foot in feet
        if first_search is not None and row["stamp_ns"] > first_search and
        row["state"] == "ACTIVE" and over_recess(foot) and foot["truth"] is True and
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
    args = parser.parse_args()
    fault_observed = "WPG touchdown search reached its travel limit" in (args.trial / "launch.log").read_text()
    result = grade_recess(rows(args.aligned_trace), missed=args.expect_missed, fault_observed=fault_observed)
    result["trial_exit_status"] = int((args.trial / "exit-status").read_text())
    if result["trial_exit_status"] != 0:
        result["status"] = "FAIL"
    print(json.dumps(result, indent=2))
    return int(result["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
