"""Grade a five-second flat-world trot against the plan's contact bounds."""

import argparse
import json
import math
from pathlib import Path


def grade_trot(summary, *, nominal_swing_ms):
    expected = summary.get("expected_heartbeats")
    if expected is None:
        expected = sum(
            1 + (epoch["end_ns"] - epoch["start_ns"]) // 4_000_000 for epoch in summary["epochs"]
        )
    observed = summary.get("observed_heartbeats", expected)
    time_limit_ms = nominal_swing_ms / 4
    verdicts = {}
    for foot, metrics in summary["feet"].items():
        false_fraction = metrics["false_support"] / metrics["truth_no_contact"] if metrics["truth_no_contact"] else None
        missed_fraction = metrics["missed_support"] / metrics["truth_contact"] if metrics["truth_contact"] else None
        coverage = metrics["matched"] / expected if expected else 0
        timing = {}
        for edge in ("sustained_touchdown", "sustained_liftoff"):
            errors = sorted(map(abs, metrics[edge]["delay_ms"]))
            timing[edge] = errors[math.ceil(0.95 * len(errors)) - 1] if errors else None
        unsupported = metrics.get("unsupported_wbc_ns")
        longest = metrics.get("longest_unsupported_wbc_ns")
        failures = []
        support_coverage = (observed - metrics["support_unavailable"]) / expected if expected else 0
        if coverage < 0.995 or support_coverage < 0.995:
            failures.append("telemetry coverage")
        if false_fraction is None or false_fraction > 0.10:
            failures.append("false support")
        if missed_fraction is None or missed_fraction > 0.15:
            failures.append("missed support")
        if unsupported is None or unsupported > 100_000_000:
            failures.append("cumulative WBC support without ground contact")
        if longest is None or longest > time_limit_ms * 1_000_000:
            failures.append("longest WBC support without ground contact")
        for edge, error in timing.items():
            if error is None or error > time_limit_ms:
                failures.append(edge)
        verdicts[foot] = {
            "coverage": coverage, "support_coverage": support_coverage, "false_support_fraction": false_fraction,
            "missed_support_fraction": missed_fraction, "p95_abs_edge_error_ms": timing,
            "unsupported_wbc_ns": unsupported, "longest_unsupported_wbc_ns": longest,
            "failures": failures,
        }
    passed = expected > 0 and bool(verdicts) and not any(v["failures"] for v in verdicts.values())
    return {"status": "PASS" if passed else "FAIL", "nominal_swing_ms": nominal_swing_ms,
            "per_edge_limit_ms": time_limit_ms, "feet": verdicts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summary", type=Path)
    parser.add_argument("--profile", required=True, choices=("leg-only", "spot-kinova"))
    parser.add_argument("--nominal-swing-ms", type=float, help="override with the tested configuration's gait timing")
    args = parser.parse_args()
    if args.nominal_swing_ms is not None and (not math.isfinite(args.nominal_swing_ms) or args.nominal_swing_ms <= 0):
        parser.error("--nominal-swing-ms must be finite and positive")
    time = args.nominal_swing_ms if args.nominal_swing_ms is not None else (222.0 if args.profile == "leg-only" else 333.0)
    result = grade_trot(json.loads(args.summary.read_text()), nominal_swing_ms=time)
    print(json.dumps(result, indent=2))
    return int(result["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
