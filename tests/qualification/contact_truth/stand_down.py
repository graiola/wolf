"""Check confirmation before lowering in an aligned mid-trot stand-down trace."""

import argparse
import json
from pathlib import Path

if __package__:
    from .compare import FEET, SAMPLE_NS, rows
else:
    from compare import FEET, SAMPLE_NS, rows


def stand_down_report(samples, min_support_ns=60_000_000, lowering_metres=0.0001):
    start = next((index for index, row in enumerate(samples) if row["state"] == "STANDING_DOWN"), 0)
    if start == 0:
        raise ValueError("the alignment must include ACTIVE immediately before STANDING_DOWN")
    previous = samples[start - 1]
    initial_height = previous["waist_height_reference_m"]
    if initial_height is None or previous["state"] != "ACTIVE":
        raise ValueError("the alignment is missing the previous ACTIVE waist reference")
    stable_since = None
    first_lowering = None
    stable_duration = None
    new_swings = []
    for row in samples[start:]:
        if row["epoch"] != previous["epoch"] or row["state"] != "STANDING_DOWN":
            break
        stamp = row["stamp_ns"]
        contiguous = stamp - previous["stamp_ns"] == SAMPLE_NS
        feet = row["feet"]
        solid = all(feet[foot]["truth"] is True and feet[foot]["estimated"] is True and
                    feet[foot]["selected_support"] is True for foot in FEET)
        if not solid or not contiguous:
            stable_since = None
        if solid and stable_since is None:
            stable_since = stamp
        # A pair already in swing when STANDING_DOWN is entered belongs to
        # the preceding WPG command. Compare consecutive stand-down frames.
        if contiguous and previous["state"] == "STANDING_DOWN":
            new_swings.extend({"stamp_ns": stamp, "foot": foot} for foot in FEET
                              if previous["feet"][foot]["planned"] is True and feet[foot]["planned"] is False)
        height = row["waist_height_reference_m"]
        if first_lowering is None and height is not None and height < initial_height - lowering_metres:
            first_lowering = stamp
            stable_duration = stamp - stable_since if stable_since is not None else 0
        previous = row
    passed = stable_duration is not None and stable_duration >= min_support_ns and not new_swings
    return {"status": "PASS" if passed else "FAIL", "first_lowering_ns": first_lowering,
            "confirmed_support_before_lowering_ns": stable_duration, "required_support_ns": min_support_ns,
            "lowering_detected_at_delta_m": lowering_metres, "new_swings": new_swings}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("aligned_trace", type=Path)
    args = parser.parse_args()
    result = stand_down_report(rows(args.aligned_trace))
    print(json.dumps(result, indent=2))
    return int(result["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
