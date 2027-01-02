"""Run the Spot + Kinova and leg-only qualification matrix on one installed image."""

import argparse
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import subprocess
import sys

from spot_kinova_matrix_evidence import collect, sha256sum, sweep_collision, write_json


HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
OBSERVER = "/evidence/observer/libwolf_qualification_contact_truth.so"
PROFILE = "/opt/wolf_ws/install/spot_description/share/spot_description/params/spot_params.ros2.yaml"


@dataclass
class Scenario:
    name: str
    group: str
    case: str
    env: dict = field(default_factory=dict)
    robot: str = "spot"
    contact: bool = True
    sweep: bool = False
    reduced_gait: bool = False


def scenarios():
    result = []
    for planner in ("default", "adaptive"):
        coupled = {
            "stationary": ("stationary", {"WOLF_COUPLED_CANCEL_TOOL": "1"}, True),
            "held": ("walking", {"WOLF_COUPLED_ARM_HOLD": "1"}, True),
            "moving": ("walking", {"WOLF_CONTACT_MID_TROT_DOWN": "1"}, True),
            "process-restart": ("stationary", {
                "WOLF_COUPLED_DROP_POLICY": "1",
                "WOLF_COUPLED_REPLAY_POLICY": f"/evidence/coupled-{planner}-stationary/coupled-policy.cdr",
            }, False),
            "clock": ("clock", {}, False),
            "support-loss": ("stationary", {"WOLF_COUPLED_REMOVE_SUPPORT": "1"}, False),
        }
        for name, (case, options, sweep) in coupled.items():
            result.append(Scenario(f"coupled-{planner}-{name}", "coupled", case,
                                   {"WOLF_COUPLED_PLANNER": planner, **options}, sweep=sweep))

    measured = {"WOLF_CONTACT_REQUIRE_MEASURED": "1"}
    mid_trot = {"WOLF_CONTACT_MID_TROT_DOWN": "1"}
    shallow = {"WOLF_CONTACT_DROP_METRES": "0.012"}
    displaced = {"WOLF_CONTACT_DISPLACED_RESTART": "1"}
    park = {"WOLF_POWERED_PARK": "1"}

    arm = {
        "stationary": ("stationary", {}, True),
        "walking": ("walking", mid_trot, True),
        "walking-repeat": ("walking", mid_trot, True),
        "shallow": ("walking", shallow, False),
        "missed": ("walking", {"WOLF_CONTACT_DROP_METRES": "0.080", "WOLF_CONTACT_EXPECT_MISSED": "1",
                               "WOLF_CONTACT_RECESS_FOOT": "rh_foot"}, False),
        "restart": ("restart", displaced, False),
        "clock": ("clock", {}, False),
        "unpowered-rearm": ("unpowered-rearm", {}, False),
        "park": ("stationary", park, False),
        "park-fault": ("stationary", {**park, "WOLF_POWERED_PARK_TRANSITION_FAULT": "1"}, False),
    }
    for name, (case, options, sweep) in arm.items():
        result.append(Scenario(f"wpg-arm-{name}", "wpg", case, {**measured, **options}, sweep=sweep))
    leg = {
        "walking": mid_trot,
        "shallow": shallow,
        "missed": {"WOLF_CONTACT_DROP_METRES": "0.040", "WOLF_CONTACT_EXPECT_MISSED": "1"},
        "restart": displaced,
        "clock": {"WOLF_CONTACT_LEG_CLOCK_RESET": "1"},
    }
    for name, options in leg.items():
        result.append(Scenario(f"wpg-leg-{name}", "wpg", "leg-only", {**measured, **options}, reduced_gait=True))

    for robot in ("spot", "go1", "vision60"):
        for planner in ("default", "adaptive"):
            result.append(Scenario(f"legacy-{robot}-{planner}", "legacy", "leg-only",
                                   {"WOLF_LEGACY_PLANNER": planner}, robot=robot, contact=False))
    return result


def git(*args):
    return subprocess.check_output(["git", "-C", REPO, *args], text=True).strip()


def runtime_revision(requested, harness):
    if requested is None:
        return harness
    runtime = git("rev-parse", "--verify", "--end-of-options", f"{requested}^{{commit}}")
    if subprocess.run(["git", "-C", REPO, "merge-base", "--is-ancestor", runtime, harness]).returncode != 0:
        raise ValueError("The installed revision must be an ancestor of the current harness")
    changed = git("diff", "--name-only", "--no-renames", runtime, harness).splitlines()
    if any(not name.startswith("tests/qualification/") for name in changed):
        raise ValueError("The qualification harness differs from the runtime outside tests/qualification/")
    return runtime


def installed_receipt(revision):
    return {
        name: obj
        for line in git("ls-tree", revision).splitlines()
        for mode, _, obj, name in [line.split(maxsplit=3)]
        if mode == "160000"
    }


def verify_receipt(path, revision, components):
    source = json.loads(path.read_text())
    actual = {name: sha for line in source["recursive_gitlinks"] if line.strip()
              for sha, name, *_ in [line.split()]}
    if source["wolf_revision"] != revision or actual != components:
        raise ValueError(f"{path} differs from the clean WoLF source tuple")


def docker_prefix(args, output):
    return ["docker", "run", "--rm", "--init", "--cpuset-cpus", args.cpus, "--shm-size=256m",
            "-v", f"{HERE}:/qualification:ro", "-v", f"{output}:/evidence"]


def run_logged(command, path):
    with path.open("x") as stream:
        return subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT).returncode


def preflight(args, output, image, revision, components):
    setup = REPO / "setup"
    if subprocess.check_output(["git", "-C", setup, "rev-parse", "HEAD"], text=True).strip() != components["setup"]:
        raise ValueError("The setup submodule is not checked out at the selected pin")
    prefix = docker_prefix(args, output)
    command = [
        *prefix, "-v", f"{setup / 'support/verify_runtime.sh'}:/verify-runtime.sh:ro",
        image, "bash", "-ec", """
cp /usr/share/wolf/source-revisions.json /evidence/image-source-revisions.json
bash /verify-runtime.sh --install /opt/wolf_ws/install --numerical-prefix /opt/wolf_ws/numerical \
    --robot spot --robot go1 --robot vision60 --robot spot-kinova
cmake -S /qualification/contact_truth -B /evidence/observer
cmake --build /evidence/observer --parallel 2
mkdir /evidence/collision-packages
for package in spot_description kinova_description sensors_description; do
    cp -RL "$(ros2 pkg prefix --share "$package")" /evidence/collision-packages/
done
cp "$(ros2 pkg prefix --share spot_description)/params/spot_params.ros2.yaml" /evidence/spot-installed.yaml
""",
    ]
    if status := run_logged(command, output / "installed-preflight.log"):
        raise ValueError(f"Installed closure or observer build failed with status {status}")
    verify_receipt(output / "image-source-revisions.json", revision, components)
    original = (output / "spot-installed.yaml").read_text()
    for name, value in (("default_swing_frequency", "3.0"), ("default_step_height", "0.06")):
        original, count = re.subn(rf"^(\s*{name}:\s*)[^\s#]+", lambda match: match[1] + value,
                                  original, flags=re.MULTILINE)
        if count != 1:
            raise ValueError(f"Expected exactly one installed Spot parameter {name}")
    (output / "spot-reduced-gait.yaml").write_text(original)


def execute(args, scenario, output, image, revision):
    env = {"ROS_DOMAIN_ID": str(args.domain), "GZ_PARTITION": f"wolf-qualification-{args.domain}-{scenario.name}",
           "WOLF_QUALIFICATION_REVISION": revision, "XDG_CACHE_HOME": "/evidence/cache",
           "WOLF_WBID_PROFILE_TIMING": "1", **scenario.env}
    if scenario.group != "wpg":
        env["WOLF_MPC_PROFILE_TIMING"] = "1"
    if scenario.contact:
        env.update(WOLF_CONTACT_TRUTH_LIB=OBSERVER, WOLF_CONTACT_CAPTURE_POSE="1")

    command = docker_prefix(args, output)
    if scenario.reduced_gait:
        env["WOLF_CONTACT_REDUCED_LEG_GAIT"] = "1"
        command.extend(["-v", f"{output / 'spot-reduced-gait.yaml'}:{PROFILE}:ro"])
    for key, value in env.items():
        command.extend(["-e", f"{key}={value}"])
    command.extend([image, "bash", "/qualification/run_spot_kinova.sh", scenario.case, f"/evidence/{scenario.name}"])
    if scenario.case == "leg-only":
        command.append(scenario.robot)
    started = datetime.now(timezone.utc).isoformat()
    status = run_logged(command, output / f"{scenario.name}-host.log")
    return {"scenario": scenario.name, "group": scenario.group, "case": scenario.case,
            "environment": env, "command": command, "started_utc": started,
            "finished_utc": datetime.now(timezone.utc).isoformat(), "container_exit_status": status}


def grading_directory(recording, output):
    # Gazebo runs as root in the app image. Keep the recordings read-only to
    # the host grader and write reports under a host-owned directory.
    directory = output / "grades" / recording.name
    directory.mkdir(parents=True)
    inputs = (
        "source-revisions.json", "exit-status", "launch.log", "trace.jsonl",
        "coupled-policy.cdr", "qualification-tool-digests.txt", "mpc-solve-timing.csv",
        "spot-kinova.urdf", "spot-kinova.srdf", "contact-truth.jsonl", "contact-estimates.jsonl",
        "contact-physics-force.jsonl", "contact-physics-pose.jsonl", "spot-leg-controller-params.ros2.yaml",
    )
    for name in inputs:
        source = recording / name
        if source.is_file():
            (directory / name).symlink_to(source.resolve())
    return directory


def score(scenario, output, image, revision, components, *, recordings=None):
    recording = (recordings or output) / scenario.name
    verify_receipt(recording / "source-revisions.json", revision, components)
    directory = grading_directory(recording, output)
    return collect(directory, image, coupled=scenario.group == "coupled", legacy=scenario.group == "legacy",
                   env=scenario.env, case=scenario.case, contact=scenario.contact)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", help="local Jazzy/Harmonic application image")
    parser.add_argument("output", type=Path, help="new host directory for trial inputs, traces and results")
    parser.add_argument("--cpus", required=True, help="isolated performance-core set for all timing scenarios")
    parser.add_argument("--domain", required=True, type=int, help="ROS domain reserved for this serial campaign")
    parser.add_argument("--revision", help="installed WoLF commit when the clean harness is a test-only descendant")
    parser.add_argument("--group", choices=("all", "coupled", "legacy", "wpg"), default="all")
    args = parser.parse_args()
    if not 0 <= args.domain <= 232:
        parser.error("--domain must be in [0, 232]")
    if git("status", "--porcelain"):
        parser.error("run qualification from a clean integrated checkout")
    harness = git("rev-parse", "HEAD")
    try:
        revision = runtime_revision(args.revision, harness)
    except (ValueError, subprocess.SubprocessError) as error:
        parser.error(str(error))
    components = installed_receipt(revision)
    image = subprocess.check_output(["docker", "image", "inspect", "--format", "{{.Id}}", args.image],
                                    text=True).strip()
    output = args.output.resolve()
    output.mkdir()
    selected = [s for s in scenarios() if args.group == "all" or s.group == args.group]
    campaign = {"revision": revision, "harness_revision": harness, "image_id": image, "components": components,
                "cpus": args.cpus, "domain": args.domain, "selected_group": args.group,
                "full_matrix": args.group == "all", "scenarios": [s.name for s in selected]}
    write_json(output / "campaign.json", campaign)
    def preflight_failed(status, error):
        write_json(output / "verdict.json", {**campaign, "status": status, "preflight_error": str(error),
                                            "outcomes": {scenario.name: "NOT_RUN" for scenario in selected}})
        print(f"Preflight {status} ({error})", file=sys.stderr)
        return 2

    if any(s.sweep for s in selected):
        try:
            subprocess.run([sys.executable, "-c", "import numpy, pinocchio"], check=True)
        except (OSError, subprocess.SubprocessError) as error:
            return preflight_failed("BLOCKED", error)
    try:
        preflight(args, output, image, revision, components)
    except (OSError, KeyError, ValueError, subprocess.SubprocessError) as error:
        return preflight_failed("FAIL", error)
    write_json(output / "fixture-digests.json", {
        name: sha256sum(output / name) for name in (
            "observer/libwolf_qualification_contact_truth.so", "spot-installed.yaml", "spot-reduced-gait.yaml")
    })

    runs = []
    for scenario in selected:
        replay = scenario.env.get("WOLF_COUPLED_REPLAY_POLICY")
        if replay and not (output / Path(replay).relative_to("/evidence")).is_file():
            run = {"scenario": scenario.name, "group": scenario.group, "status": "NOT_RUN",
                   "error": "The stationary trial did not produce its prior process policy"}
        else:
            run = execute(args, scenario, output, image, revision)
        if "container_exit_status" in run:
            try:
                run["evidence"] = score(scenario, output, image, revision, components)
            except (OSError, KeyError, TypeError, ValueError, subprocess.SubprocessError) as error:
                run["error"] = str(error) or type(error).__name__
            evidence = run.get("evidence", {})
            passed = (run["container_exit_status"] == evidence.get("exit_status") == 0 and
                      not evidence["limit_failures"] and
                      all(gate["status"] == "PASS" for gate in evidence["gates"].values()))
            run["status"] = "PASS" if passed else "FAIL"
        if scenario.sweep:
            run["mesh_sweep_status"] = "NOT_RUN"
        runs.append((scenario, run))
        write_json(output / f"{scenario.name}-execution.json", run)
        pending = " (mesh sweep pending)" if run["status"] == "PASS" and scenario.sweep else ""
        failing = [name for name, result in run.get("evidence", {}).get("gates", {}).items()
                   if result["status"] != "PASS"]
        reason = ": " + ", ".join(failing) if failing else ""
        print(f"{scenario.name} {run['status']}{pending}{reason}", flush=True)

    outcomes = {}
    with (output / "results.jsonl").open("x") as stream:
        for scenario, run in runs:
            if scenario.sweep and "evidence" in run:
                print(f"{scenario.name} mesh sweep", flush=True)
                directory = output / "grades" / scenario.name
                collision = sweep_collision(directory, output / "collision-packages")
                run["evidence"]["gates"]["collision"] = collision
                run["mesh_sweep_status"] = collision["status"]
                if collision["status"] != "PASS":
                    run["status"] = "FAIL"
            outcomes[scenario.name] = run["status"]
            print(f"{scenario.name} {run['status']}", flush=True)
            print(json.dumps(run, separators=(",", ":"), allow_nan=False), file=stream, flush=True)
    passed = all(value == "PASS" for value in outcomes.values())
    write_json(output / "verdict.json", {**campaign, "status": "PASS" if passed else "FAIL", "outcomes": outcomes})
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
