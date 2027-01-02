# Spot + Kinova WPG qualification checks

Run the following checks on the controller-only Jazzy/Harmonic application
image built from the candidate's clean submodule tree. Use an isolated Gazebo
session and ROS domain for each trial. The trial writes the image's recorded
source revisions, expanded URDF and SRDF, launch logs, joint extrema, sampled
joint configurations, Cartesian tracking, support contacts, base odometry and
command wall/simulation durations to a new evidence directory.

```bash
docker run --rm --init --shm-size=256m \
  -e ROS_DOMAIN_ID=194 -e GZ_PARTITION=spot-kinova-stationary \
  -v "$PWD/tests/qualification:/qualification:ro" \
  -v /absolute/path/to/evidence:/evidence \
  wolf-app:jazzy bash /qualification/run_spot_kinova.sh stationary /evidence/stationary
```

Select `restart` to exercise emergency stop, verify that replay cannot rearm
the controller, and request stand-up after measuring that the arm has settled.
Select `clock` to exercise pause, resumed streaming after timeout and a
simulation clock reset during ACTIVE. Select `unpowered-rearm` to verify
that a stand-up request is rejected when gravity carries the stopped arm to
a mechanical stop. Run `walking` after stationary trials.
It commands a bounded forward speed and checks signed motion against both
odometry and Gazebo world poses, four-foot swing and Cartesian motion over
the same interval. The test compares
sampled position, velocity and effort in INIT, STANDING_UP, ACTIVE and
STANDING_DOWN with the unmodified URDF limits. Record samples during simulator
initialization separately. A pass at the topic sample rate does not certify
intersample behavior or solver deadlines.

The replay command below uses the extrema from the original full-mesh
`df3bd87f` stationary trial. It must exit 1 and report the published transition
limit violations. The evidence fixture contains the original image, source
revision and raw trace hash.

```bash
python3 tests/qualification/spot_kinova_limits.py /evidence/stationary/spot-kinova.urdf \
  tests/qualification/fixtures/df3bd87-arm-extrema.jsonl
python3 -m unittest discover -s tests/qualification
```

The offline collision check requires NumPy and the Pinocchio Python bindings
with collision support. Each package directory must contain the installed
description package directories used in the URDF mesh URIs. Pass more than
one `--package-dir` for isolated package prefixes.

```bash
python3 tests/qualification/spot_kinova_collision.py \
  --urdf /evidence/stationary/spot-kinova.urdf \
  --srdf /evidence/stationary/spot-kinova.srdf \
  --package-dir /absolute/path/to/ros/install/share
```

Replace `--srdf` with `--trace /evidence/stationary/trace.jsonl` to check the
sampled trajectory. Run the same command with
`--trace tests/qualification/fixtures/spot-kinova-folded-collision.jsonl` for a
known colliding configuration. It must exit 1. The check reports the selected
arm-related pairs and adjacent or rigidly attached pairs excluded at mating
surfaces. It assesses the sampled configurations using the URDF meshes.
Swept-volume and runtime rejection remain separate qualification requirements.

Add `--sweep` to a trace replay to check the shortest joint-space interpolation
between successive time-ordered samples. The checker uses geometry extent and
joint travel bounds, subdivides uncertain segments and reports any segment it
cannot certify. Measured joint motion between observations and runtime command
rejection remain separate gates.

Pass `-e WOLF_WBID_PROFILE_TIMING=1` to the trial container to record WBID and
QP timing distributions at IDLE. For publication, summarize completed trials
with their exact image ID and optional mesh replay report.

```bash
python3 tests/qualification/spot_kinova_evidence.py /evidence/stationary \
  --image-id "$(docker image inspect wolf-app:jazzy --format '{{.Id}}')" \
  --collision /evidence/stationary-collision.json
```

[The 830619e trial summaries](fixtures/830619e-trial-summaries.jsonl) capture
the exact image's stationary pass and the walking and recovery failures.

WBID's native arm collision test accepts an optional path to the exact
expanded Spot+Kinova URDF after the Jazzy application overlay is sourced.
The same native guard must accept the semantic posture and reject the
folded-arm fixture with real installed package meshes.

```bash
./build/wolf_wbid/arm_self_collision_test /evidence/stationary/spot-kinova.urdf
```

To check the leg-only controls, run the same isolated image command with
`leg-only /evidence/spot-leg-only spot` as the runner arguments. Repeat for
`go1` and `vision60` with distinct partitions and evidence directories.
Each trial checks 12 joints, four-foot stance, stand-down and the finite
24/24 legacy MPC observation. The runner uses each profile's configured
odometry topic and resolves the installed description's Gazebo resource root.
On the planner-enabled image, pass `-e WOLF_LEGACY_PLANNER=default` or
`-e WOLF_LEGACY_PLANNER=adaptive` to require sustained EXT in the leg-only trial.

The centroidal coordinate preflight uses the expanded arm URDF above.
It checks tool kinematics, CoM, mass and centroidal matrices while lifting
the original continuous coordinates to an equivalent scalar Pinocchio
representation. It does not activate either MPC planner.

```bash
python3 tests/qualification/spot_kinova_centroidal_preflight.py /evidence/stationary/spot-kinova.urdf
```

## Gazebo foot contact comparison

The flat Spot test world can publish an explicit per-foot physics label at
250 Hz. Build the observer inside the chosen Jazzy app and use its absolute
library path when running the existing scenarios.

```bash
cmake -S /qualification/contact_truth -B /evidence/contact-build
cmake --build /evidence/contact-build -j2
export WOLF_CONTACT_TRUTH_LIB=/evidence/contact-build/libwolf_qualification_contact_truth.so
bash /qualification/run_spot_kinova.sh leg-only /evidence/spot-contact-baseline
bash /qualification/run_spot_kinova.sh walking /evidence/spot-kinova-contact
python3 /qualification/contact_truth/compare.py /evidence/spot-contact-baseline \
  --start START_SIM_SECONDS --end END_SIM_SECONDS --aligned /evidence/spot-aligned.jsonl
```

The leg-only case adds a 5-second WPG trot when the observer is enabled and
records the absolute timestamps in `contact_baseline_trot` and
`contact_baseline_trot_end`. The combined walking trace records the corresponding
Gazebo timestamps under `walking`. The runner stores the world and observer
library digests with the exact source revisions.

The labels follow left-front, left-hind, right-front and right-hind. A value of
one means Gazebo reported a collision between the named Spot foot and the
flat ground model, including contact points carrying little or no force.
Zero means the collision sensor data is present and contains no matching
contact. Minus one identifies unavailable collision sensor data. The test
world loads Gazebo's Contact system after UserCommands so it observes the
spawned model. The observer publishes only on Gazebo Transport. WoLF keeps
its model-derived estimates and receives no truth inputs.

The recorder preserves ROS simulation timestamps, estimated contact, planned
gait state, world force, terrain normal, controller state and, when available,
the inverse dynamics support selection. The last stream is enabled with
`WOLF_PROFILE_SUPPORT_SELECTION=1` on controller revisions that support it.
The report joins by foot name, clock epoch and nearest simulation timestamp
within 3 ms. It reports absent samples separately and counts unsupported WBC
time only between consecutive truth heartbeats. Touchdown and liftoff use
one-to-one edge matches with an 80 ms diagnostic pairing window. Unmatched
edges remain visible. These windows define comparison mechanics and do not
set qualification tolerances.

Set `WOLF_CONTACT_MID_TROT_DOWN=1` for the extra stand-down trial. The probe
requests stand-down while a planned foot is in swing and records that
request's timestamp and foot names. The estimates trace also records the
simulation-stamped waist height reference when provided by the controller
telemetry overlay. Use it to compare confirmed support against the onset of
the lowering reference.

The test-only world generator accepts `WOLF_CONTACT_DROP_METRES` in the
runner. A nonzero value replaces the infinite plane with a flat floor and a
recessed tile below the left forefoot path. The default of zero keeps the
flat world. The generated SDF records the actual terrain geometry. Treat a
recess trial as a recovery result only if the foot approached the tile and
the trace showed the intended late or absent contact.

Set `WOLF_CONTACT_DISPLACED_RESTART=1` with `restart` or `leg-only` to
require at least 60 mm of measured Gazebo displacement and all four feet
swinging before the emergency stop and explicit restart.

Set `WOLF_CONTACT_LEG_CLOCK_RESET=1` for a dedicated `leg-only` contact trial.
It completes the measured-contact trot, pauses and resumes in ACTIVE, then
resets simulation time and checks that the controller drops the old session.

Use the plan's flat-trot grades and the mid-trot stand-down check on their
respective time windows. Include ACTIVE before the transition when aligning
a mid-trot stand-down. The grade defines lowering as a reference change of
at least 0.1 mm and reports the preceding continuous support interval.

```bash
python3 /qualification/contact_truth/grade_trot.py /evidence/trot-summary.json --profile spot-kinova
python3 /qualification/contact_truth/stand_down.py /evidence/mid-trot-aligned.jsonl
```

For settled stance, run `compare.py` with both `--start` and `--end` on a
settled window within one physics epoch. Run
`grade_stance.py /evidence/stance-summary.json` on the resulting report.
Each foot must have at least 99.5% coverage, and Gazebo contact, the controller
estimate and the actual WBC support selection must agree on every comparable
heartbeat.

The optional physics-force stream stores simulation seconds, nanoseconds and
the four vertical ground reactions in the same foot order as the labels.
The analysis joins it by exact Gazebo timestamp and reports error against the
model-derived normal force while touching. An unavailable wrench is recorded
separately from zero load. The recessed-world missed-touchdown probe requires
both an explicit search-limit fault and a stable IDLE state after the fault.
Use `WOLF_CONTACT_EXPECT_MISSED=1` for this negative-test case.

For the reduced leg-only contact experiment, set `wpg_require_measured_touchdown`
to true, `default_swing_frequency` to 3.0 Hz and `default_step_height` to
0.06 m in an isolated copy of the installed Spot YAML before bringup. Mount
the copy read-only at the path returned by
`ros2 pkg prefix --share spot_description` followed by
`/params/spot_params.ros2.yaml`. Set `WOLF_CONTACT_REQUIRE_MEASURED=1` and
`WOLF_CONTACT_REDUCED_LEG_GAIT=1` for the `leg-only` trial. The runner
checks the input values, copies the YAML into the trial receipt and checks the
height reported during bringup. Pass
`--nominal-swing-ms 333.333` to the trot grader for that configuration.
The baseline `leg-only` grading default is the 4.5 Hz Spot gait.

The recessed-world runner also records the four Gazebo foot positions. Run
`grade_recess.py ALIGNED_TRACE TRIAL_DIRECTORY` to verify that the left
forefoot entered the recess during a nominal touchdown before counting the
result. Add `--expect-missed` for the missed-touchdown negative test. The arm
fault check reads the stamped effort command and distinguishes it from the
measured joint effort while the unpowered arm coasts.

Use `WOLF_CONTACT_RECESS_FOOT=rh_foot` to place the recess under the rear
right foot and pass `--recess-foot rh_foot` to the grader. This lets the
negative test exercise the touchdown limit away from the arm. For the
installed controller profile, `WOLF_CONTACT_REQUIRE_MEASURED=1` forwards
`wpg_require_measured_touchdown:=true` at Spot bringup. It requires the
contact-observer library path as with the other contact trials.

The centroidal preflight also locks all four arm joints in the full model at
the semantic arm pose and checks the retained gravity terms and inertia block
against the reduced model. An isolated shoulder acceleration then checks the
fixed-base wrench demand and the floating-base and leg-effort response.
Independent finite differences check the tool-position cost gradient and
momentum velocity Jacobian. These are native model checks. The review
candidate still requires a coupled planner and controller to qualify MPC.

Set `WOLF_QUALIFICATION_REVISION` to the full WoLF SHA when testing a pinned
image. The runner checks the installed image's source receipt before creating
the trial directory.

## Coupled MPC

A coupled session returns to WPG Cartesian control through stand-down and a
fresh stand-up. The mode services reject direct WPG and RESET requests while
the coupled session owns the arm. For a powered restart, use
`powered_park:=true` and `wpg_require_measured_touchdown:=true` on the Spot
Kinova launch. Normal stand-down ends in the supported `PARKED` state with
the lowered posture held by inverse dynamics. The normal stand-up service
can then restart directly from the settled posture. An emergency stop or
fault uses the unpowered recovery path.

Use `WOLF_POWERED_PARK=1` in a stationary qualification run with measured
contact and the truth observer enabled. The probe verifies powered hold,
restart, another park, and zero arm effort after an emergency stop.
Set `WOLF_POWERED_PARK_TRANSITION_FAULT=1` for the separate late stand-down
fault scenario. The probe lifts the simulated base away from the floor
before the ramp completes and requires an interrupted service response,
unpowered IDLE and four zero arm-effort commands.

Use the paired Jazzy/Harmonic application with the version 3 Spot+Kinova
profile. Run `stationary` and `walking` separately with
`WOLF_COUPLED_PLANNER=default`, then repeat with
`WOLF_COUPLED_PLANNER=adaptive`. The runner launches
`mpc_contract_profile:=spot_kinova_v1` and the probe requires EXT before
publishing bounded tool position commands. Each run records the observed
profile, epoch, state and input lengths, measured tool tracking and arm limits.
Set `WOLF_COUPLED_ARM_HOLD=1` for the walking trial with a fixed arm target.
For both walking trials, save the contact comparison with the 100 ms pairing
window and repeat with 150 ms to expose earlier edges that the baseline
window omits. Use the same Gazebo timestamps from the `walking` trace
event for both runs. The 350 ms nominal swing sets the 87.5 ms p95
edge-error limit for both grades. Review unmatched sustained edge timestamps
against the scored window and aligned data.

```bash
for window in 100 150; do
  python3 /qualification/contact_truth/compare.py /evidence/spot-kinova-walking \
    --start START_SIM_SECONDS --end END_SIM_SECONDS --edge-window-ms "$window" \
    --aligned "/evidence/walking-aligned-${window}ms.jsonl" > "/evidence/contact-${window}ms.json"
  python3 /qualification/contact_truth/grade_trot.py "/evidence/contact-${window}ms.json" \
    --profile spot-kinova --nominal-swing-ms 350 > "/evidence/grade-${window}ms.json"
done
```

Attach both reports to the trial receipt using `--contact-comparison`,
`--contact-grade`, `--extended-contact-comparison` and `--extended-contact-grade`.

Set `WOLF_COUPLED_CANCEL_TOOL=1` in a stationary run to call the cancellation
service and check that replaying an earlier command leaves the tool holding.
Set `WOLF_COUPLED_DROP_POLICY=1` for a separate run that pauses its planner
after tracking. The probe sends invalid versions, epochs, velocities,
timestamps and sequences while the planner is paused. It checks the
watchdog stop, zero effort at all four arm joints and no automatic restart
after the planner resumes. For a process-restart check, preserve the
`coupled-policy.cdr` file from a successful run. Launch a second Gazebo
and controller/planner process with `WOLF_COUPLED_DROP_POLICY=1` and
`WOLF_COUPLED_REPLAY_POLICY=/evidence/original/coupled-policy.cdr`.
The probe verifies distinct epochs and submits the old policy with a
fresh timestamp and sequence while the new planner is paused.
The separate `walking` trial with `WOLF_CONTACT_OPEN_RECESS=1`,
`WOLF_CONTACT_EXPECT_MISSED=1` and the contact observer places an open
gap under one foot's path. The probe requires the coupled planned-support
fault and records commanded effort at all four arm joints in IDLE.
Use `WOLF_COUPLED_REMOVE_SUPPORT=1` for the controller-only watchdog
check in a separate `stationary` trial. Rebuild the contact observer
from this revision. The probe pauses the planner, keeps its last valid
stance policy fresh and removes the left-front support tile in Gazebo.
The controller must recognize lost scheduled support and reach unpowered
IDLE while the policy is still fresh. Run the
`clock` case with each coupled planner
to check that resetting simulation time invalidates the active session.
Set `WOLF_MPC_PROFILE_TIMING=1` to record MPC update percentiles and missed
deadlines. Keep all concurrent Gazebo partitions, ROS domains and evidence
directories separate.

Use the matching planner source and the actual URDF from a simulation trial to
run the native coupled checks inside the paired Jazzy application:

```bash
source /opt/wolf_ws/install/setup.bash
export ROS_PACKAGE_PATH="$(ros2 pkg prefix spot_description)/share:$(ros2 pkg prefix kinova_description)/share:$(ros2 pkg prefix sensors_description)/share"
cmake -S /source/wolf_planner/tests -B /evidence/planner-native \
  -DCMAKE_BUILD_TYPE=Release \
  -DWOLF_PLANNER_TEST_SPOT_KINOVA_URDF=/evidence/stationary/spot-kinova.urdf
cmake --build /evidence/planner-native --parallel 2
ctest --test-dir /evidence/planner-native --output-on-failure
```

The optional URDF registers two coupled tests. One checks the physical model,
joint order, momentum and inverse dynamics. The other solves the default and
adaptive problems, checks derivatives and validates the resulting horizons.
The same invocation runs the legacy planner checks.

## Installed qualification matrix

From a clean integrated checkout with its pinned `setup` submodule initialized,
run the full serial Gazebo matrix on the installed paired application image.
Reserve the host and ROS domain for the campaign. Use an isolated set of
performance cores for comparable solver measurements. The host Python must
include NumPy and Pinocchio with collision support to check swept meshes.

```bash
python3 tests/qualification/run_spot_kinova_matrix.py wolf-app:jazzy \
  /absolute/path/to/new-evidence --cpus 0-15 --domain 194
```

Use `--revision WOLF_COMMIT` when the image already exists and the
qualification checkout is a test-only descendant of that commit. The runner
checks ancestry and permits differences only under `tests/qualification/`.
The campaign records both SHAs and independently checks the image receipt
against the installed revision and its full component tuple.

The runner resolves the image to its ID, verifies the full installed source
tuple and runtime closure, and builds the test-only contact observer inside
that image. It runs both coupled planners through stationary tracking and
cancellation, fixed-target and moving-target walking, process restart with
invalid policy replay, clock interruption and isolated support loss. It also
runs the measured-contact WPG cases, powered park and fault injection, and
all six legacy robot/planner combinations. Reduced-gait Spot trials use a
fixture derived from the exact installed YAML with only swing frequency and
height set to 3 Hz and 60 mm. The runtime and default launch configuration
come from the selected image.

The grader writes reports under `grades/<scenario>`, separate from
the raw recordings written by the container.
The matrix archives raw scenario traces, exact command arguments, solver
timing, full-mesh checks and aligned contact reports. It reports both 100 ms
and 150 ms edge-pairing results while enforcing the quarter-swing threshold.
It separately checks supported stand-down, physical watchdog isolation,
and the Gazebo contact evidence for the powered hold and injected park fault.
Every coupled run checks that Gazebo releases the base and legs before
controlled INIT. All planner-enabled trials are scored for deadlines. Timing requires a complete
per-update trace and zero ordinary solves beyond 10 ms. Solves intersecting
an explicit test SIGSTOP are listed with all raw overruns and counted
separately. Start-to-start intervals are reported separately from solve times.

Inspect `verdict.json` for the campaign outcome and `results.jsonl` for all
individual gates. The contact and timing grades appear after each run.
Mesh sweeps follow the simulations so their CPU use stays out of MPC timing.
A failed or unexecuted scenario leaves the matrix open.
`--group coupled`, `--group wpg` or `--group legacy` runs a focused
diagnostic and records that it is a partial matrix.
