#!/usr/bin/env bash
# Run inside the selected Jazzy application image in an isolated Gazebo session.
set -euo pipefail

if [[ $# != 2 || ! "$1" =~ ^(stationary|walking|restart|clock)$ ]]; then
    printf 'Usage: %s stationary|walking|restart|clock NEW_EVIDENCE_DIRECTORY\n' "$0" >&2
    exit 2
fi
: "${ROS_DOMAIN_ID:?Set an isolated ROS_DOMAIN_ID}"
: "${GZ_PARTITION:?Set an isolated GZ_PARTITION}"
case_name=$1
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
mkdir -- "$2"
cd -- "$2"

cp /usr/share/wolf/source-revisions.json .
(cd "$here" && sha256sum run_spot_kinova.sh spot_kinova_probe.py spot_kinova_limits.py) > qualification-tool-digests.txt
spot_share="$(ros2 pkg prefix --share spot_description)"
xacro "$spot_share/robots/spot.urdf.xacro" arm_name:=kinova sensors:=false period:=0.001 \
    gazebo:=true floating_base_link:=false > spot-kinova.urdf
xacro "$spot_share/robots/spot_kinova.srdf.xacro" > spot-kinova.srdf
ros2 launch spot_description controller.launch.xml arm_name:=kinova gazebo_gui:=false \
    input_device:=none launch_planner:=false > launch.log 2>&1 &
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
python3 "$here/spot_kinova_probe.py" --case "$case_name" --urdf spot-kinova.urdf \
    > trace.jsonl 2>probe.log || status=$?
timeout 15s ros2 control list_hardware_interfaces > hardware.txt 2>&1 || true
timeout 15s ros2 control list_controllers > controllers.txt 2>&1 || true
if LC_ALL=C grep -q 'Unable to find file.*kinova_description' launch.log; then
    printf 'Gazebo could not load the full Kinova geometry\n' >&2
    status=1
fi
printf '%s\n' "$status" > exit-status
exit "$status"
