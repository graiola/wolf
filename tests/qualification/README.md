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

Select `restart` to exercise emergency stop, hold after resumed messages and
explicit stand-up. Run `walking` only after the stationary safety gates pass.
It commands a bounded forward speed and checks odometry displacement, measured
foot swing and Cartesian motion over the same interval. The test compares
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
