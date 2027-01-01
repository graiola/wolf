"""Verify four-foot support during a bounded, settled stance window."""

import argparse
import json
from pathlib import Path

if __package__:
    from .compare import FEET
else:
    from compare import FEET


def grade_stance(summary):
    expected = summary.get("expected_heartbeats")
    if not expected or len(summary["epochs"]) != 1:
        raise ValueError("the stance grade needs a bounded window in one physics epoch")
    feet = {}
    for foot in FEET:
        metrics = summary["feet"][foot]
        compared = metrics["support_compared"]
        feet[foot] = {
            "coverage": compared / expected,
            "disagreements": compared - metrics["confirmed_support"],
        }
    passed = all(foot["coverage"] >= 0.995 and foot["disagreements"] == 0 for foot in feet.values())
    return {"status": "PASS" if passed else "FAIL", "expected_heartbeats": expected, "feet": feet}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summary", type=Path)
    args = parser.parse_args()
    result = grade_stance(json.loads(args.summary.read_text()))
    print(json.dumps(result, indent=2))
    return int(result["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
