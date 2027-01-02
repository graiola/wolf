"""Audit every solved update against the 100 Hz wall-time budget."""

from collections import Counter
import csv
import math


BUDGET_NS = 10_000_000


def distribution(values):
    ordered = sorted(values)
    result = {"samples": len(ordered), "misses": sum(value > BUDGET_NS for value in ordered)}
    if ordered:
        for fraction, key in ((0.50, "p50_ms"), (0.95, "p95_ms"), (0.99, "p99_ms"), (1.0, "max_ms")):
            result[key] = ordered[math.ceil(fraction * len(ordered)) - 1] / 1e6
    return result


def outage_window(trace):
    pauses = [row["monotonic_ns"] for row in trace if row["event"] == "planner_pause_wall"]
    resumes = [row["monotonic_ns"] for row in trace if row["event"] == "planner_resume_wall"]
    if not pauses and not resumes:
        return None
    if len(pauses) != 1 or len(resumes) != 1 or pauses[0] >= resumes[0]:
        raise ValueError("Incomplete or invalid injected planner pause window")
    return pauses[0], resumes[0]


def grade_deadline(path, trace, summaries):
    window = outage_window(trace)
    durations = []
    ordinary = []
    injected = []
    intervals = []
    by_session = Counter()
    trace_misses = Counter()
    last_start = {}
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            session, update, start, finish, deadline = (
                int(row[key]) for key in ("session", "update", "start_ns", "finish_ns", "deadline_ns")
            )
            if (session < 1 or update != by_session[session] + 1 or
                deadline - start != BUDGET_NS or not 0 < start <= finish):
                raise ValueError(f"Invalid planner timing row {row}")
            if session in last_start:
                if last_start[session] >= start:
                    raise ValueError("Planner timing trace is not monotonic within a session")
                intervals.append(start - last_start[session])
            last_start[session] = start
            by_session[session] += 1
            elapsed = finish - start
            durations.append(elapsed)
            if elapsed > BUDGET_NS:
                trace_misses[session] += 1
            # Keep the entire raw sample. A solve running across a deliberate
            # SIGSTOP also measures the fault injection, so list it separately.
            if window is not None and start < window[1] and finish > window[0]:
                injected.append(elapsed)
            else:
                ordinary.append(elapsed)

    sessions_match = list(sorted(by_session)) == list(range(1, len(summaries) + 1)) and all(
        int(summary["updates"]) == int(summary["measured"]) == by_session[session]
        and int(summary["misses"]) == trace_misses[session]
        for session, summary in enumerate(summaries, 1)
    )
    ordinary_distribution = distribution(ordinary)
    return {
        "status": "PASS" if sessions_match and ordinary and not ordinary_distribution["misses"] else "FAIL",
        "deadline_ms": BUDGET_NS / 1e6,
        "shutdown_summaries_match_csv": sessions_match,
        "injected_planner_pause_monotonic_ns": window,
        "all_solves": distribution(durations),
        "ordinary_solves": ordinary_distribution,
        "solves_intersecting_injected_pause": distribution(injected),
        "start_intervals_ms": {key: value for key, value in distribution(intervals).items() if key != "misses"},
    }
