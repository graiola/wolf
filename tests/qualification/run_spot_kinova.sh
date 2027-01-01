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
mkdir -- "$2"
cd -- "$2"

cp /usr/share/wolf/source-revisions.json .
(cd "$here" && sha256sum run_spot_kinova.sh spot_kinova_probe.py spot_kinova_limits.py) > qualification-tool-digests.txt
robot=${3:-spot}
description_share="$(ros2 pkg prefix --share "${robot}_description")"
sensors_share="$(ros2 pkg prefix --share sensors_description)"
export GZ_SIM_RESOURCE_PATH="${description_share%/*}:${sensors_share%/*}${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
arm_args=()
probe_args=(--case "$case_name")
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
ros2 launch "${robot}_description" controller.launch.xml gazebo_gui:=false \
    input_device:=none "${planner_args[@]}" "${arm_args[@]}" > launch.log 2>&1 &
launch_pid=$!
cleanup() {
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
timeout 15s ros2 control list_hardware_interfaces > hardware.txt 2>&1 || true
timeout 15s ros2 control list_controllers > controllers.txt 2>&1 || true
if LC_ALL=C grep -q 'Unable to find file.*kinova_description' launch.log; then
    printf 'Gazebo could not load the full Kinova geometry\n' >&2
    status=1
fi
printf '%s\n' "$status" > exit-status
exit "$status"
