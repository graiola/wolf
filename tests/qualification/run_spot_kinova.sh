#!/usr/bin/env bash
# Run inside the selected Jazzy application image in an isolated Gazebo session.
set -euo pipefail

if [[ $# -lt 2 || $# -gt 3 || ! "$1" =~ ^(stationary|walking|restart|clock|unpowered-rearm|leg-only)$ ||
      ( "$1" != leg-only && $# != 2 ) || ! "${3:-spot}" =~ ^(spot|go1|vision60)$ ]]; then
    printf 'Usage: %s stationary|walking|restart|clock|unpowered-rearm|leg-only NEW_EVIDENCE_DIRECTORY [LEG_ROBOT]\n' "$0" >&2
    exit 2
fi
: "${ROS_DOMAIN_ID:?Set an isolated ROS_DOMAIN_ID}"
: "${GZ_PARTITION:?Set an isolated GZ_PARTITION}"
case_name=$1
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
planner_args=(launch_planner:=false)
if [[ -n "${WOLF_LEGACY_PLANNER:-}" ]]; then
    if [[ "$case_name" != leg-only || ! "$WOLF_LEGACY_PLANNER" =~ ^(default|adaptive)$ ]]; then
        printf 'WOLF_LEGACY_PLANNER requires the leg-only case and default or adaptive.\n' >&2
        exit 2
    fi
    planner_args=(launch_planner:=true planner_type:="$WOLF_LEGACY_PLANNER" planner_autostart:=true)
fi
if [[ -n "${WOLF_COUPLED_PLANNER:-}" ]]; then
    if [[ ! "$case_name" =~ ^(stationary|walking|clock)$ ||
          ! "$WOLF_COUPLED_PLANNER" =~ ^(default|adaptive)$ || -n "${WOLF_LEGACY_PLANNER:-}" ]]; then
        printf 'WOLF_COUPLED_PLANNER requires a stationary, walking or clock arm case and default or adaptive.\n' >&2
        exit 2
    fi
    planner_args=(launch_planner:=true planner_type:="$WOLF_COUPLED_PLANNER" planner_autostart:=true
                  mpc_contract_profile:=spot_kinova_v1)
fi
if [[ -n "${WOLF_QUALIFICATION_REVISION:-}" ]]; then
    python3 - "$WOLF_QUALIFICATION_REVISION" <<'PYREVISION'
import json
from pathlib import Path
import sys

actual = json.loads(Path("/usr/share/wolf/source-revisions.json").read_text())["wolf_revision"]
if actual != sys.argv[1]:
    raise SystemExit(f"Qualification requires {sys.argv[1]}, but the image contains {actual}")
PYREVISION
fi
mkdir -- "$2"
cd -- "$2"
if [[ "${WOLF_MPC_PROFILE_TIMING:-}" == 1 ]]; then
    export WOLF_MPC_TIMING_TRACE="$PWD/mpc-solve-timing.csv"
fi

cp /usr/share/wolf/source-revisions.json .
(cd "$here" && sha256sum run_spot_kinova.sh spot_kinova_probe.py spot_kinova_limits.py) > qualification-tool-digests.txt
robot=${3:-spot}
description_share="$(ros2 pkg prefix --share "${robot}_description")"
if [[ "${WOLF_CONTACT_REDUCED_LEG_GAIT:-}" == 1 ]]; then
    if [[ "$robot" != spot || "$case_name" != leg-only ||
          "${WOLF_CONTACT_REQUIRE_MEASURED:-}" != 1 || ! -f "${WOLF_CONTACT_TRUTH_LIB:-}" ]]; then
        printf 'The reduced leg gait requires the measured-contact leg-only Spot case.\n' >&2
        exit 2
    fi
    cp -- "$description_share/params/spot_params.ros2.yaml" spot-leg-controller-params.ros2.yaml
    python3 - spot-leg-controller-params.ros2.yaml <<'PYGAIT'
from pathlib import Path
import sys

import yaml

controllers = yaml.safe_load(Path(sys.argv[1]).read_text())
params = controllers["/${TF_PREFIX}/wolf_controller"]["ros__parameters"]
if params["default_swing_frequency"] != 3.0 or params["default_step_height"] != 0.06:
    raise SystemExit("The reduced gait requires a 3 Hz swing frequency and a 60 mm step height.")
PYGAIT
    sha256sum spot-leg-controller-params.ros2.yaml >> qualification-tool-digests.txt
fi
sensors_share="$(ros2 pkg prefix --share sensors_description)"
export GZ_SIM_RESOURCE_PATH="${description_share%/*}:${sensors_share%/*}${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
arm_args=()
probe_args=(--case "$case_name")
if [[ -n "${WOLF_COUPLED_PLANNER:-}" ]]; then
    probe_args+=(--coupled-planner)
fi
if [[ -n "${WOLF_COUPLED_REPLAY_POLICY:-}" ]]; then
    probe_args+=(--coupled-replay-policy "$WOLF_COUPLED_REPLAY_POLICY")
fi
if [[ "${WOLF_COUPLED_ARM_HOLD:-}" == 1 ]]; then
    probe_args+=(--coupled-arm-hold)
fi
if [[ "${WOLF_COUPLED_CANCEL_TOOL:-}" == 1 ]]; then
    probe_args+=(--coupled-cancel-tool)
fi
if [[ "${WOLF_COUPLED_DROP_POLICY:-}" == 1 ]]; then
    probe_args+=(--coupled-drop-policy)
    export WOLF_PROFILE_SUPPORT_SELECTION=1
fi
if [[ -n "${WOLF_LEGACY_PLANNER:-}" ]]; then
    probe_args+=(--require-ext)
fi
if [[ "$robot" == vision60 ]]; then
    probe_args+=(--odom-topic /odom)
fi
if [[ "$case_name" != leg-only ]]; then
    arm_args=(arm_name:=kinova)
    xacro "$description_share/robots/spot.urdf.xacro" "${arm_args[@]}" sensors:=false period:=0.001 \
        gazebo:=true floating_base_link:=false > spot-kinova.urdf
    xacro "$description_share/robots/spot_kinova.srdf.xacro" > spot-kinova.srdf
    probe_args+=(--urdf spot-kinova.urdf)
fi
world_args=()
recorder_pids=()
if [[ "${WOLF_CONTACT_OPEN_RECESS:-}" == 1 &&
      (-z "${WOLF_COUPLED_PLANNER:-}" || "${WOLF_CONTACT_EXPECT_MISSED:-}" != 1 ||
       ! -f "${WOLF_CONTACT_TRUTH_LIB:-}") ]]; then
    printf 'An open recess requires a coupled planned-support-loss trial and the contact observer.\n' >&2
    exit 2
fi
if [[ "${WOLF_COUPLED_REMOVE_SUPPORT:-}" == 1 &&
      (-z "${WOLF_COUPLED_PLANNER:-}" || "$case_name" != stationary || ! -f "${WOLF_CONTACT_TRUTH_LIB:-}") ]]; then
    printf 'A removable support requires a coupled stationary trial and the contact observer.\n' >&2
    exit 2
fi
if [[ -n "${WOLF_CONTACT_TRUTH_LIB:-}" ]]; then
    if [[ "$robot" != spot || -n "${WOLF_LEGACY_PLANNER:-}" || ! -f "$WOLF_CONTACT_TRUTH_LIB" ]]; then
        printf 'WOLF_CONTACT_TRUTH_LIB requires Spot in WPG and a built contact truth plugin.\n' >&2
        exit 2
    fi
    export WOLF_PROFILE_SUPPORT_SELECTION=1
    plugin_dir=$(dirname -- "$(realpath -- "$WOLF_CONTACT_TRUTH_LIB")")
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$plugin_dir${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
    utils_share="$(ros2 pkg prefix --share wolf_description_utils)"
    recess_args=(--drop-metres "${WOLF_CONTACT_DROP_METRES:-0}" --recess-foot "${WOLF_CONTACT_RECESS_FOOT:-lf_foot}")
    if [[ "${WOLF_CONTACT_OPEN_RECESS:-}" == 1 ]]; then
        recess_args+=(--open-recess)
    fi
    if [[ "${WOLF_COUPLED_REMOVE_SUPPORT:-}" == 1 ]]; then
        recess_args+=(--removable-stand-support)
        probe_args+=(--coupled-remove-support)
    fi
    python3 "$here/contact_truth/prepare_world.py" "$utils_share/worlds/empty.sdf" contact-world.sdf "${recess_args[@]}"
    sha256sum "$WOLF_CONTACT_TRUTH_LIB" contact-world.sdf >> qualification-tool-digests.txt
    (cd "$here" && sha256sum contact_truth/prepare_world.py contact_truth/record_estimates.py) \
        >> qualification-tool-digests.txt
    world_args=(world_file:="$PWD/contact-world.sdf")
    if [[ "${WOLF_POWERED_PARK:-}" == 1 ]]; then
        world_args+=(powered_park:=true)
        probe_args+=(--powered-park)
        if [[ "${WOLF_POWERED_PARK_TRANSITION_FAULT:-}" == 1 ]]; then
            probe_args+=(--powered-park-transition-fault)
        fi
    fi
    if [[ "${WOLF_CONTACT_REQUIRE_MEASURED:-}" == 1 ]]; then
        world_args+=(wpg_require_measured_touchdown:=true)
    fi
    stdbuf -oL gz topic -e --json-output -t /qualification/foot_contact_truth \
        > contact-truth.jsonl 2>contact-truth.log &
    recorder_pids+=("$!")
    stdbuf -oL gz topic -e --json-output -t /qualification/foot_contact_physics_force \
        > contact-physics-force.jsonl 2>contact-physics-force.log &
    recorder_pids+=("$!")
    python3 "$here/contact_truth/record_estimates.py" > contact-estimates.jsonl 2>contact-estimates.log &
    recorder_pids+=("$!")
    if [[ "${WOLF_CONTACT_DROP_METRES:-0}" != 0 || "${WOLF_CONTACT_OPEN_RECESS:-}" == 1 ||
          "${WOLF_COUPLED_REMOVE_SUPPORT:-}" == 1 || "${WOLF_CONTACT_CAPTURE_POSE:-}" == 1 ]]; then
        stdbuf -oL gz topic -e --json-output -t /qualification/foot_physics_pose \
            > contact-physics-pose.jsonl 2>contact-physics-pose.log &
        recorder_pids+=("$!")
    fi
    if [[ "${WOLF_CONTACT_EXPECT_MISSED:-}" == 1 ]]; then
        probe_args+=(--expect-missed-touchdown)
    fi
    if [[ "${WOLF_CONTACT_DISPLACED_RESTART:-}" == 1 ]]; then
        probe_args+=(--displaced-restart)
    fi
    if [[ "${WOLF_CONTACT_MID_TROT_DOWN:-}" == 1 ]]; then
        probe_args+=(--mid-trot-stand-down)
    fi
    if [[ "${WOLF_CONTACT_LEG_CLOCK_RESET:-}" == 1 ]]; then
        probe_args+=(--leg-clock-reset)
    fi
    if [[ "$case_name" == leg-only ]]; then
        probe_args+=(--walk-leg-only)
    fi
fi
if [[ "${WOLF_POWERED_PARK_TRANSITION_FAULT:-}" == 1 && "${WOLF_POWERED_PARK:-}" != 1 ]]; then
    printf 'A powered stand-down fault trial requires powered park.\n' >&2
    exit 2
fi
if [[ "${WOLF_POWERED_PARK:-}" == 1 &&
      ("$case_name" != stationary || "${WOLF_CONTACT_REQUIRE_MEASURED:-}" != 1 ||
       ! -f "${WOLF_CONTACT_TRUTH_LIB:-}") ]]; then
    printf 'Powered park requires a stationary arm trial with measured foot support.\n' >&2
    exit 2
fi
ros2 launch "${robot}_description" controller.launch.xml gazebo_gui:=false \
    input_device:=none "${planner_args[@]}" "${arm_args[@]}" "${world_args[@]}" > launch.log 2>&1 &
launch_pid=$!
cleanup() {
    if ((${#recorder_pids[@]})); then
        kill -TERM "${recorder_pids[@]}" 2>/dev/null || true
        wait "${recorder_pids[@]}" 2>/dev/null || true
    fi
    kill -INT "$launch_pid" 2>/dev/null || true
    for attempt in {1..50}; do
        kill -0 "$launch_pid" 2>/dev/null || break
        sleep 0.1
    done
    kill -TERM "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT

status=0
python3 "$here/spot_kinova_probe.py" "${probe_args[@]}" \
    > trace.jsonl 2>probe.log || status=$?
if [[ -n "${WOLF_COUPLED_PLANNER:-}" &&
      ("${WOLF_CONTACT_EXPECT_MISSED:-}" == 1 || "${WOLF_COUPLED_REMOVE_SUPPORT:-}" == 1) ]] &&
   ! LC_ALL=C grep -q 'Coupled MPC lost scheduled support at' launch.log; then
    printf 'The coupled trial did not fault for missing planned support.\n' >&2
    status=1
fi
timeout 15s ros2 control list_hardware_interfaces > hardware.txt 2>&1 || true
timeout 15s ros2 control list_controllers > controllers.txt 2>&1 || true
if LC_ALL=C grep -q 'Unable to find file.*kinova_description' launch.log; then
    printf 'Gazebo could not load the full Kinova geometry\n' >&2
    status=1
fi
if [[ "${WOLF_CONTACT_EXPECT_MISSED:-}" == 1 && -z "${WOLF_COUPLED_PLANNER:-}" ]] &&
   ! LC_ALL=C grep -Fq 'WPG touchdown search reached its travel limit' launch.log; then
    printf 'The recessed floor did not trigger the expected WPG touchdown limit.\n' >&2
    status=1
fi
if [[ "${WOLF_CONTACT_REDUCED_LEG_GAIT:-}" == 1 ]] &&
   ! LC_ALL=C grep -Fq 'Set step height to: 0.06' launch.log; then
    printf 'The controller did not report the reduced leg gait step height.\n' >&2
    status=1
fi
if ((${#recorder_pids[@]})); then
    for recorder in "${recorder_pids[@]}"; do
        if ! kill -0 "$recorder" 2>/dev/null; then
            printf 'A contact recorder exited during the trial.\n' >&2
            status=1
        fi
    done
    if [[ ! -s contact-truth.jsonl || ! -s contact-estimates.jsonl ]]; then
        printf 'The contact trial produced an empty stream.\n' >&2
        status=1
    fi
fi
printf '%s\n' "$status" > exit-status
exit "$status"
