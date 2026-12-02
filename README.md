# WoLF — Whole-body Locomotion Framework

WoLF is a ROS 2 locomotion stack for quadrupeds. The supported platform is
Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. `master` is the integration branch.
Legacy distribution and experiment branches are unsupported; their recoverable
retirement is recorded in the reviewed branch-maintenance manifest.

## Components

| Repository | Responsibility |
| --- | --- |
| `wolf_controller` | ros2_control plugin, lifecycle and command arbitration |
| `wolf_controller_core` | Robot state, controller modes and whole-body command orchestration |
| `wolf_wbid` | Whole-body inverse dynamics and task references |
| `wolf_controller_utils` | Reusable model, geometry and controller utilities |
| `wolf_estimation` | State estimation used by the controller |
| `wolf_msgs` | ROS 2 controller and planner interfaces |
| `wolf_planner` | Embedded SQP/MPC solver and default/adaptive locomotion planners |
| `wolf_descriptions` | Spot, Go1 and Vision60 models, shared sensors and simulation bringup |
| `setup` | Builds and runs the compiled ROS 2 Docker images |

The submodule commits select one coordinated source combination. The standalone
planner manifest and Tactix's source lock are separate consumers of those same
repositories; do not import two copies into one colcon workspace.

## Get started

```bash
git clone https://github.com/graiola/wolf-setup.git
cd wolf-setup
./install.sh
./run_docker.sh --gui -- ros2 launch vision60_description controller.launch.xml
```

Follow [`setup/README.md`](setup/README.md) to build the `wolf-app:jazzy` image.
Docker images containing compiled code are the deployment artifact. `install.sh`
delegates to the Docker builder; WoLF does not distribute Debian packages or
install a ROS workspace on the host. Standard Ubuntu and ROS packages remain
dependencies installed while constructing the image.

The build compiles the controller and MPC planner together from this repository
and its coordinated submodules. Its final stage contains installed packages,
the numerical prefix and licenses, without the source workspace or build tree.
The entrypoint loads the installed ROS 2 environment; startup does not compile
the workspace. The planner retains a native compiler and writable cache for
model-specific derivative generation. Use `--gui` with the Linux X11 setup
documented in setup's README, or omit it for non-graphical commands.

For reproducible release inputs, use setup's `--source` option with a clean
standalone clone checked out at the intended commit and all recursive submodules
initialized. The image records its actual source revisions in
`/usr/share/wolf/source-revisions.json`. The convenience branch build resolves
its source when building; it is not an immutable release selection. Setup also
documents prepared dependency images and caches for offline image builds.

Spot, Go1 and Vision60 use the same description layout and launch entrypoint:
`ros2 launch <robot>_description controller.launch.xml`. Shared sensor models,
simulation extensions and physical-model preparation live in
`sensors_description` and `wolf_description_utils`; robot packages keep their
geometry, mounts, joint/contact mappings and controller parameters.

The robot launch starts both components with the same model, namespace and
clock. After explicit operator stand-up, the planner can request guarded MPC
adoption once the controller and reference stream are ready. Setup and launch
commands never implicitly stand up a robot or activate real hardware.

Use setup's `--controller-only` to build a smaller image and
`launch_planner:=false` for its robot launch. `planner_autostart:=false` keeps
both components running while leaving MPC mode selection to the operator.
The controller is loaded through the standard ros2_control controller manager;
the planner remains a separate ROS 2 node with a single coordinated deployment.

The controller core currently owns process-wide robot configuration. One core
may be configured per process; concurrent instances are rejected before they
can overwrite that state. Multiple controller managers in one Gazebo process
are not isolated. Use separate processes for separate WoLF robots.

ROS 1, catkin, the rqt GUI/logger, legacy WoLF navigation, differential-drive
controllers, Husky, Gazebo Classic and custom legacy hardware interfaces are
outside the supported source graph. Ordinary ROS 2 diagnostics and the native
controller services replace the removed GUI tooling.

## MPC and third-party dependencies

The planner builds its numerical backend inside `wolf_planner`. No external
OCS2 workspace or ANYbotics terrain package is required. The embedded solver
retains its upstream licenses and provenance; this is dependency independence,
not a claim that the numerical implementation has no third-party ancestry.
See [`wolf_planner/README.md`](wolf_planner/README.md) for numerical dependencies,
offline build options and default/adaptive planner behavior.

## Vision60 and Tactix

Tactix uses WoLF below its existing Nav2 ground-vehicle provider. Core and UI
send commands through Edge and the Nav2 provider. Collision monitors feed the
WoLF command arbiter, which supplies the selected motion to MPC and the
whole-body controller, and ros2_control owns the robot interfaces.

`wolf_descriptions/vision60_description` supplies Vision60's physical model,
sensor mounts and controller parameters. Its MPC tuning lives alongside the
other robots in the `wolf_planner` package's `config/robots/vision60` directory.
There is no separate Vision60 checkout or robot-specific Python launch/export stack.

Tactix's native Nav2 source manifest selects this coordinated repository below
`source/nav2/wolf`. Its provider image compiles the pinned controller, planner
and description graph and delivers their installed packages. Do not install
another copy of those packages beside it.
Tactix continues to own world/spawn/bridge lifecycle and command authority.
The controller arbitrates navigation, direct control and stop before sending
the selected command to the planner.

Native numerical and source checks do not qualify physical locomotion. Use the
exact coordinated source/configuration tuple for controller-manager, DDS,
simulator, command-preemption and target-timing acceptance. The maintained
[Tactix integration plan](https://github.com/graiola/tactix/blob/master/engineering/plans/active/PLAN_TACTIX_WOLF_ROS2_MPC_MIGRATION.md)
records those gates and future arm/payload-control work.

## Maintenance

Changes belong in the repository that owns the component. Update submodule
pins only after reviewing the coordinated change. Preserve upstream license
notices and exact dependency revisions. See [branch maintenance](docs/BRANCH_MAINTENANCE.md)
for the recoverable retirement procedure used for legacy branches.
