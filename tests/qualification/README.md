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
