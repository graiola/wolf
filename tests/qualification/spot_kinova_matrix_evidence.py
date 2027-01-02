"""Score and retain the independent gates for an installed Gazebo trial."""

import gzip
from hashlib import file_digest
import io
import json
import math
from pathlib import Path
import re
import subprocess
import sys

from contact_truth.compare import FEET, SAMPLE_NS, epochs, force_samples, pose_samples, report, rows, truth_samples
from contact_truth.grade_recess import grade_recess
from contact_truth.grade_stance import grade_stance
from contact_truth.grade_trot import grade_trot
from contact_truth.stand_down import stand_down_report
from spot_kinova_deadline import grade_deadline
from spot_kinova_evidence import summary
from spot_kinova_limits import ARM_JOINTS


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def sha256sum(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def contact_report(directory, phase, *, start=0.0, end=float("inf"), edge_window_ms=100):
    output = directory / f"{phase}-aligned.jsonl.gz"
    comparison = directory / f"{phase}-comparison.json"
    truth = epochs(truth_samples(directory / "contact-truth.jsonl"))
    telemetry = rows(directory / "contact-estimates.jsonl")

    def optional_series(filename, reader):
        path = directory / filename
        return epochs(reader(path)) if path.exists() else ()

    physics = optional_series("contact-physics-force.jsonl", force_samples)
    poses = optional_series("contact-physics-pose.jsonl", pose_samples)
    start_ns = round(start * 1e9)
    end_ns = round(end * 1e9) if end != float("inf") else end
    with output.open("xb") as file, gzip.GzipFile(fileobj=file, mode="wb", mtime=0) as compressed:
        with io.TextIOWrapper(compressed) as aligned:
            result = report(truth, telemetry, start=start_ns, end=end_ns, tolerance=3_000_000,
                            edge_window=edge_window_ms * 1_000_000, aligned=aligned, physics=physics, poses=poses)
    write_json(comparison, result)
    return result, output


def aligned_rows(path):
    with gzip.open(path, "rt") as stream:
        return [json.loads(line) for line in stream]


def walking_window(trace, leg_only):
    if leg_only:
        start = next(row["start_sim_seconds"] for row in trace if row["event"] == "contact_baseline_trot")
        end = next(row["end_sim_seconds"] for row in trace if row["event"] == "contact_baseline_trot_end")
        return start, end
    walk = next(row for row in trace if row["event"] == "walking")
    return walk["gazebo_start"]["sim_seconds"], walk["gazebo_end"]["sim_seconds"]


def grade_initialization_handoff(trace, log):
    tagged = [line for line in log.splitlines() if "[wolf_joint_position_reset_system]" in line]
    release_lines = [line for line in tagged if "Released base and legs" in line]
    failed = [line for line in tagged if any(message in line for message in (
        "could not settle", "joint disappeared", "Stopping after", "Giving up",
    ))]
    releases = []
    for line in release_lines:
        match = re.search(r"Released base and legs at simulation time ([0-9.eE+-]+) s\.", line)
        if match:
            releases.append(float(match[1]))
    init = next((row["sim_seconds"] for row in trace if row["event"] == "state" and row["state"] == "INIT"), None)
    passed = (len(release_lines) == len(releases) == 1 and not failed and init is not None
              and math.isfinite(releases[0]) and 0 <= releases[0] < init)
    return {"status": "PASS" if passed else "FAIL", "first_controlled_init_sim_seconds": init,
            "release_sim_seconds": releases, "release_log_lines": release_lines, "reset_errors": failed,
            "release_to_init_seconds": init - releases[0] if passed else None}


def grade_support_watchdog(path, event, log):
    foot = event["removed_support"]
    start, idle = (round(event[key] * 1e9) for key in ("started_at", "idle_at"))
    observed = [row for row in aligned_rows(path) if start <= row["stamp_ns"] <= idle]
    intact = False
    first = None
    supports = {}
    for index, row in enumerate(observed):
        supports = {name: row["feet"][name]["truth"] for name in FEET}
        if all(value is True for value in supports.values()):
            intact = True
        if intact and supports[foot] is False:
            first = index
            break
    loss = observed[first]["stamp_ns"] if first is not None else None
    segment = observed[first:] if first is not None else []
    expected = 1 + (idle - loss) // SAMPLE_NS if loss is not None else 0
    compared = sum(all(row["feet"][name]["truth"] is not None for name in FEET) for row in segment)
    isolated = sum(row["feet"][foot]["truth"] is False and
                   all(row["feet"][name]["truth"] is True for name in FEET if name != foot) for row in segment)
    coverage = compared / expected if expected else 0
    observed_edge = (first is not None and first > 0 and
                     loss - observed[first - 1]["stamp_ns"] == SAMPLE_NS and
                     all(observed[first - 1]["feet"][name]["truth"] is True for name in FEET))
    efforts = event["commanded_arm_efforts"]
    passed = (foot == "lf_foot" and observed_edge and coverage >= 0.995 and isolated == compared and event["idle"] and
              event["fresh_stance_policies"] > 0 and set(efforts) == set(ARM_JOINTS) and
              all(value == 0.0 for value in efforts.values()) and
              f"Coupled MPC lost scheduled support at {foot}" in log)
    return {"status": "PASS" if passed else "FAIL", "physical_support_at_loss": supports,
            "expected_heartbeats": expected, "compared_heartbeats": compared, "isolated_heartbeats": isolated,
            "physical_support_coverage": coverage, "continuously_observed_loss_edge": observed_edge,
            "physical_support_loss_sim_seconds": loss / 1e9 if loss is not None else None,
            "physical_support_loss_to_idle_ms": (idle - loss) / 1e6 if loss is not None else None}


def grade_park_hold(directory, trace):
    parked = next(row["sim_seconds"] for row in trace if row["event"] == "state" and row["state"] == "PARKED")
    comparison, path = contact_report(directory, "park-hold", start=parked + 0.5, end=parked + 3.5)
    grade = grade_stance(comparison)
    sample_states = [row["state"] for row in aligned_rows(path)]
    grade["parked_samples"] = sample_states.count("PARKED")
    if (grade["parked_samples"] / grade["expected_heartbeats"] < 0.995 or
        any(state not in {None, "PARKED"} for state in sample_states)):
        grade["status"] = "FAIL"
    return grade


def grade_park_fault(path, trace):
    down = next(row["sim_seconds"] for row in trace if row["event"] == "state" and row["state"] == "STANDING_DOWN")
    idle = next(row["sim_seconds"] for row in trace if
                row["event"] == "state" and row["state"] == "IDLE" and row["sim_seconds"] > down)
    start_ns = round((down + 9.75) * 1e9)  # The existing probe lifts the body after 9.8 s.
    idle_ns = round(idle * 1e9)
    supported = None
    unloaded = None
    for row in aligned_rows(path):
        tick = row["stamp_ns"]
        if not start_ns <= tick <= idle_ns:
            continue
        truth = [row["feet"][foot]["truth"] for foot in FEET]
        if all(value is True for value in truth):
            supported = tick
        elif supported is not None and all(value is False for value in truth):
            unloaded = tick
            break
    return {"status": "PASS" if unloaded is not None else "FAIL",
            "last_four_contact_ns": supported, "first_zero_contact_ns": unloaded, "idle_ns": idle_ns}


def collect(directory, image_id, *, coupled, legacy, env, case, contact):
    evidence = summary(directory, image_id, None)
    trace = rows(directory / "trace.jsonl")
    log = (directory / "launch.log").read_text()
    grades = {}
    def check(name, run):
        try:
            result = run()
        except (OSError, ValueError, KeyError, TypeError, StopIteration, subprocess.SubprocessError) as error:
            result = {"status": "FAIL", "error": str(error) or type(error).__name__}
        grades[name] = result
        write_json(directory / f"{name}-grade.json", result)

    if coupled:
        check("initialization-handoff", lambda: grade_initialization_handoff(trace, log))
    if coupled or legacy:
        check("mpc-deadline", lambda: grade_deadline(
            directory / "mpc-solve-timing.csv", trace, evidence.get("mpc_timing", [])))

    if contact:
        try:
            _, aligned = contact_report(directory, "phases")
        except (OSError, ValueError, KeyError, TypeError) as error:
            grades["contact-collection"] = {"status": "FAIL", "error": str(error)}
            aligned = None
        if aligned is not None and env.get("WOLF_COUPLED_REMOVE_SUPPORT") == "1":
            check("support-watchdog", lambda: grade_support_watchdog(aligned, next(
                row for row in trace if row["event"] == "missed_touchdown_fault"), log))
        elif aligned is not None and "WOLF_CONTACT_DROP_METRES" in env:
            def recess_grade():
                missed = env.get("WOLF_CONTACT_EXPECT_MISSED") == "1"
                fault = "WPG touchdown search reached its travel limit" in log
                result = grade_recess(aligned_rows(aligned), missed=missed, fault_observed=fault,
                                     target=env.get("WOLF_CONTACT_RECESS_FOOT", "lf_foot"))
                nominal = result["first_unsupported_nominal_touchdown_ns"]
                if nominal is not None:
                    if missed:
                        end = next(round(row["sim_seconds"] * 1e9) for row in trace
                                   if row["event"] == "state" and row["state"] == "ANOMALY")
                    else:
                        end = result["confirmed_support_over_recess_ns"]
                    result["nominal_touchdown_to_result_ms"] = (end - nominal) / 1e6 if end is not None else None
                    if end is None or end < nominal or end - nominal > (151 if missed else 150) * 1e6:
                        result["status"] = "FAIL"
                return result
            check("touchdown-recovery", recess_grade)
        elif aligned is not None:
            if env.get("WOLF_POWERED_PARK_TRANSITION_FAULT") == "1":
                check("park-fault-physical-support", lambda: grade_park_fault(aligned, trace))
            elif env.get("WOLF_POWERED_PARK") == "1":
                check("park-physical-hold", lambda: grade_park_hold(directory, trace))
            if not coupled and (
                case in {"stationary", "walking", "leg-only"} and
                env.get("WOLF_POWERED_PARK") != "1" and env.get("WOLF_CONTACT_LEG_CLOCK_RESET") != "1"
            ):
                def stance_grade():
                    active = next(row["sim_seconds"] for row in trace
                                  if row["event"] == "state" and row["state"] == "ACTIVE")
                    result, _ = contact_report(directory, "stance", start=active + 0.7, end=active + 1.7)
                    return grade_stance(result)
                check("stance", stance_grade)
            if case == "walking" or env.get("WOLF_CONTACT_MID_TROT_DOWN") == "1":
                for pairing in (100, 150):
                    def trot_grade():
                        start, end = walking_window(trace, case == "leg-only")
                        result, _ = contact_report(directory, f"trot-{pairing}ms",
                                                   start=start, end=end, edge_window_ms=pairing)
                        return grade_trot(result, nominal_swing_ms=350 if coupled else 1000 / 3)
                    check(f"trot-{pairing}ms", trot_grade)
            if env.get("WOLF_CONTACT_MID_TROT_DOWN") == "1":
                def down_grade():
                    request = next(row["sim_seconds"] for row in trace if row["event"] == "mid_trot_stand_down")
                    _, path = contact_report(directory, "mid-trot-stand-down", start=request - 0.2, end=request + 4)
                    return stand_down_report(aligned_rows(path))
                check("mid-trot-stand-down", down_grade)


    inputs = ("coupled-policy.cdr", "qualification-tool-digests.txt", "mpc-solve-timing.csv", "spot-kinova.urdf",
              "spot-kinova.srdf", "contact-truth.jsonl", "contact-estimates.jsonl", "contact-physics-force.jsonl",
              "contact-physics-pose.jsonl", "spot-leg-controller-params.ros2.yaml")
    for path in [*(directory / name for name in inputs), *sorted(directory.glob("*-aligned.jsonl.gz"))]:
        if path.is_file():
            evidence["sha256"][path.name] = sha256sum(path)
    evidence["gates"] = grades
    return evidence


def sweep_collision(directory, collision_packages):
    result = subprocess.run(
        [sys.executable, Path(__file__).with_name("spot_kinova_collision.py"),
         "--urdf", directory / "spot-kinova.urdf", "--trace", directory / "trace.jsonl",
         "--package-dir", collision_packages, "--sweep"], capture_output=True, text=True,
    )
    if result.stderr:
        (directory / "collision.log").write_text(result.stderr)
    try:
        grade = json.loads(result.stdout)
    except ValueError as error:
        grade = {"status": "FAIL", "error": str(error)}
    if result.returncode:
        grade["status"] = "FAIL"
    write_json(directory / "collision-grade.json", grade)
    return grade
