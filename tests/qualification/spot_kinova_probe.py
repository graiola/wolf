"""Run a Spot+Kinova WPG trial inside its Jazzy application image."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time
from threading import Thread

import rclpy
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from wolf_msgs.msg import (
    Cartesian, CartesianTask, ComTask, ContactForces, ControllerState, LocoManipulationObservation,
    LocoManipulationPolicy, MpcObservation,
)
from wolf_msgs.srv import String

from spot_kinova_limits import ARM_JOINTS, CONTROLLED_STATES, arm_limits, evaluate

PREFIX = "/wolf_controller"
ARM_NAMES = set(ARM_JOINTS)


def xyz(vector):
    return [vector.x, vector.y, vector.z]


def emit(kind, **fields):
    print(json.dumps({"event": kind, **fields}), flush=True)


class GazeboPoseStream:
    def __init__(self):
        self.latest = None
        self.process = subprocess.Popen(
            ["gz", "topic", "-e", "--json-output", "-t", "/world/empty/dynamic_pose/info"],
            stdout=subprocess.PIPE, text=True,
        )
        self.worker = Thread(target=self.read_poses, daemon=True)
        self.worker.start()

    def read_poses(self):
        for line in self.process.stdout:
            if not line.strip():
                continue
            message = json.loads(line)
            for pose in message.get("pose", []):
                if pose.get("name") != "spot":
                    continue
                stamp = message["header"]["stamp"]
                self.latest = {
                    "sim_seconds": float(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9,
                    "position": [pose.get("position", {}).get(axis, 0.0) for axis in "xyz"],
                    "orientation": [pose.get("orientation", {}).get(axis, 0.0) for axis in "xyzw"],
                }
                break

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=2)
        self.worker.join(timeout=2)
        self.process.stdout.close()



class Probe:
    def __init__(self, *, leg_only=False, odom_topic="/odometry/robot", expect_missed=False, coupled=False,
                 coupled_dropout=False, powered_park=False):
        self.node = rclpy.create_node("wolf_lm_probe")
        self.leg_only = leg_only
        self.expect_missed = expect_missed
        self.coupled = coupled
        self.latest = {}
        self.states = []
        self.joint_names = set()
        self.state_joint_extrema = {}
        self.incomplete_joint_samples = set()
        self.last_configuration_state = None
        self.last_configuration_time = 0.0
        for key, msg, topic in (
            ("joints", JointState, "/joint_states"),
            ("state", ControllerState, PREFIX + "/controller_state"),
            ("contacts", ContactForces, PREFIX + "/contact_forces"),
            ("odom", Odometry, odom_topic),
            ("arm", CartesianTask, PREFIX + "/kinova_end_effector"),
            ("waist", CartesianTask, PREFIX + "/waist"),
            ("com", ComTask, PREFIX + "/com"),
        ):
            self.node.create_subscription(msg, topic, lambda value, k=key: self.update(k, value),
                                          qos_profile_sensor_data)
        if (expect_missed or coupled_dropout or powered_park) and not leg_only:
            self.node.create_subscription(JointState, PREFIX + "/support_arm_effort_command",
                                          lambda value: self.update("commanded_efforts", value),
                                          qos_profile_sensor_data)
        if leg_only:
            self.node.create_subscription(MpcObservation, PREFIX + "/mpc_observation",
                                          lambda value: self.update("legacy_observation", value),
                                          qos_profile_sensor_data)
        if coupled:
            self.node.create_subscription(LocoManipulationObservation, PREFIX + "/loco_manipulation/observation",
                                          lambda value: self.update("coupled_observation", value),
                                          qos_profile_sensor_data)
            self.node.create_subscription(LocoManipulationPolicy, PREFIX + "/loco_manipulation/policy",
                                          lambda value: self.update("coupled_policy", value), qos_profile_sensor_data)
            self.tool_target = self.node.create_publisher(PointStamped, "/wolf_planner/tool_target", 1)
        self.reference = self.node.create_publisher(Cartesian, PREFIX + "/reference/kinova_end_effector", 1)
        self.walk = self.node.create_publisher(Twist, PREFIX + "/twist", 1)

    def update(self, key, value):
        self.latest[key] = value
        if key == "state" and (not self.states or self.states[-1] != value.current_state):
            self.states.append(value.current_state)
            emit("state", state=value.current_state, mode=value.current_mode,
                 sim_seconds=stamp_seconds(value.header.stamp))
        if key != "joints":
            return

        self.joint_names = set(value.name)
        if self.leg_only:
            return
        state = self.latest.get("state")
        state_name = state.current_state if state else "INITIALIZING"
        observed = set()
        for name, pos, vel, effort in zip(value.name, value.position, value.velocity, value.effort):
            if name not in ARM_NAMES or not all(map(math.isfinite, (pos, vel, effort))):
                continue
            observed.add(name)
            extrema = self.state_joint_extrema.setdefault(state_name, {}).setdefault(
                name, [pos, pos, 0.0, 0.0])
            extrema[:] = [min(extrema[0], pos), max(extrema[1], pos),
                          max(extrema[2], abs(vel)), max(extrema[3], abs(effort))]
        if state_name in CONTROLLED_STATES:
            self.incomplete_joint_samples.update((state_name, name) for name in ARM_NAMES - observed)
        if len(value.name) == len(value.position) and len(value.name) == 16:
            stamp = stamp_seconds(value.header.stamp)
            if state_name != self.last_configuration_state or stamp - self.last_configuration_time >= 0.04:
                self.last_configuration_state = state_name
                self.last_configuration_time = stamp
                waist = self.latest.get("waist")
                contacts = self.latest.get("contacts")
                emit("joint_configuration", state=state_name, sim_seconds=stamp,
                     positions=dict(zip(value.name, value.position)),
                     arm_velocity={name: speed for name, speed in zip(value.name, value.velocity)
                                   if name in ARM_NAMES},
                     arm_efforts={name: effort for name, effort in zip(value.name, value.effort)
                                  if name in ARM_NAMES},
                     waist_position=xyz(waist.pose_actual.position) if waist else None,
                     waist_rpy=xyz(waist.rpy_actual) if waist else None,
                     measured_contacts=dict(zip(contacts.name, contacts.contact)) if contacts else None,
                     desired_contacts=dict(zip(contacts.name, contacts.des_contact)) if contacts else None)


    def spin_until(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if not predicate():
            raise RuntimeError(f"Timed out: {label}")

    def command(self, name, *, rejection_reason=None):
        client = self.node.create_client(Trigger, PREFIX + "/" + name)
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError(f"Missing service {name}")
        start_wall = time.monotonic()
        start_sim = stamp_seconds(self.latest["state"].header.stamp)
        future = client.call_async(Trigger.Request())
        self.spin_until(future.done, 70, name)
        value = future.result()
        emit("service", name=name, success=value.success, message=value.message,
             wall_seconds=time.monotonic() - start_wall,
             sim_seconds=stamp_seconds(self.latest["state"].header.stamp) - start_sim)
        if rejection_reason:
            assert not value.success and rejection_reason in value.message, "Unexpected service acceptance or rejection"
        return value.success

    def start_trot_for_stand_down(self):
        deadline = time.monotonic() + 15.0
        command = Twist()
        command.linear.x = 0.05
        next_command = 0.0
        while time.monotonic() < deadline:
            now = stamp_seconds(self.latest["state"].header.stamp)
            if now >= next_command:
                self.walk.publish(command)
                next_command = now + 0.04
            rclpy.spin_once(self.node, timeout_sec=0.01)
            planned = self.latest["contacts"]
            swing = [foot for foot, contact in zip(planned.name, planned.des_contact, strict=True)
                     if foot.endswith("_foot") and not contact]
            if swing:
                emit("mid_trot_stand_down", sim_seconds=stamp_seconds(planned.header.stamp), swing=swing)
                return
        raise RuntimeError("No planned swing observed before stand-down")

    def check_arm_mode_guard(self):
        client = self.node.create_client(String, PREFIX + "/set_control_mode")
        assert client.wait_for_service(timeout_sec=10)
        for name in ("MPC", "EXT"):
            request = String.Request()
            request.data = name
            future = client.call_async(request)
            self.spin_until(future.done, 10, name)
            response = future.result()
            emit("mode_request", mode=name, success=response.success)
            assert not response.success
        topics = dict(self.node.get_topic_names_and_types())
        assert PREFIX + "/mpc_observation" not in topics

    def check_rejected_references(self):
        hold = xyz(self.latest["arm"].pose_reference.position)
        for label in ("wrong_frame", "zero_orientation", "stale_stamp", "beyond_chain_reach", "inside_base_collision"):
            command = Cartesian()
            command.header.frame_id = "odom" if label == "wrong_frame" else "base_link"
            current_stamp = self.latest["state"].header.stamp
            command.header.stamp.sec = current_stamp.sec - (1 if label == "stale_stamp" else 0)
            command.header.stamp.nanosec = current_stamp.nanosec
            command.pose.orientation.w = 0.0 if label == "zero_orientation" else 1.0
            if label != "inside_base_collision":
                command.pose.position.x, command.pose.position.y, command.pose.position.z = hold
                command.pose.position.x += 1.0 if label == "beyond_chain_reach" else 0.02
            self.reference.publish(command)
            start = stamp_seconds(self.latest["state"].header.stamp)
            self.spin_until(lambda: stamp_seconds(self.latest["state"].header.stamp) >= start + 0.15,
                            8, label)
            actual_reference = xyz(self.latest["arm"].pose_reference.position)
            unchanged = math.dist(hold, actual_reference) < 1e-8
            emit("rejected_reference", case=label, unchanged=unchanged)
            assert unchanged, f"Arm applied {label} command"

    def trace(self, seconds, *, velocity=0.0, arm_target=None, arm_hold=False, require_contacts=True):
        state = self.latest["state"]
        start_sim = stamp_seconds(state.header.stamp)
        deadline = time.monotonic() + 45
        next_sample = 0.0
        swing_feet = set()
        position_errors = []
        while stamp_seconds(self.latest["state"].header.stamp) - start_sim < seconds:
            if time.monotonic() > deadline:
                raise RuntimeError("Simulation clock did not progress")
            rclpy.spin_once(self.node, timeout_sec=0.015)
            elapsed = stamp_seconds(self.latest["state"].header.stamp) - start_sim
            if self.latest["state"].current_state != "ACTIVE":
                raise RuntimeError(f"Robot left ACTIVE during trace: {self.latest['state'].current_state}")
            if self.coupled and self.latest["state"].current_mode != "EXT":
                raise RuntimeError("Robot left coupled EXT during trace")
            if elapsed < next_sample:
                continue
            contacts = self.latest["contacts"]
            if require_contacts and velocity == 0.0:
                assert len(contacts.contact) == 4 and all(contacts.contact), "A support contact was lost during stance"
            swing_feet.update(name for name, landed in zip(contacts.name, contacts.contact) if not landed)
            next_sample = elapsed + 0.04
            commanded_point = None
            if arm_target is not None:
                # A 2 cm smooth translation, centred on the measured rest pose.
                reference = Cartesian()
                reference.header.stamp = self.latest["state"].header.stamp
                reference.header.frame_id = "base_link"
                phase = math.pi * min(elapsed, 2.0) / 2.0
                offset = 0.0 if arm_hold else 0.01 * (1.0 - math.cos(phase))
                reference.pose.position.x = arm_target[0] + offset
                reference.pose.position.y = arm_target[1]
                reference.pose.position.z = arm_target[2]
                reference.pose.orientation.w = 1.0
                reference.twist.linear.x = 0.0 if arm_hold else 0.005 * math.pi * math.sin(phase)
                if self.coupled:
                    target = PointStamped()
                    target.header = reference.header
                    target.point = reference.pose.position
                    self.tool_target.publish(target)
                    self.last_tool_command = target
                    commanded_point = xyz(target.point)
                else:
                    self.reference.publish(reference)
            twist = Twist()
            twist.linear.x = velocity
            self.walk.publish(twist)
            arm = self.latest.get("arm")
            odom = self.latest.get("odom")
            waist = self.latest["waist"]
            com = self.latest["com"]
            joints = self.latest.get("joints")
            arm_joint_samples = {
                name: [position, speed, effort]
                for name, position, speed, effort in zip(joints.name, joints.position, joints.velocity, joints.effort)
                if name in ARM_NAMES
            } if joints else {}
            arm_reference = commanded_point or (xyz(arm.pose_reference.position) if arm else None)
            if arm_target is not None and arm is not None:
                position_errors.append(math.dist(arm_reference, xyz(arm.pose_actual.position)))
            policy = self.latest.get("coupled_policy")
            policy_sample = {
                "policy_epoch": policy.epoch, "policy_sequence": policy.sequence,
                "policy_arm_position": list(policy.joint_position[:4]),
                "policy_arm_velocity": list(policy.joint_velocity[:4]),
                "policy_contacts": list(policy.contact),
            } if policy is not None else {}
            emit("sample", sim_seconds=elapsed, velocity_command=velocity, arm_joints=arm_joint_samples,
                 arm_velocity=xyz(arm.twist_actual.linear) if arm else None,
                 arm_actual=xyz(arm.pose_actual.position) if arm else None,
                 arm_reference=arm_reference,
                 base_position=xyz(odom.pose.pose.position) if odom else None,
                 base_orientation=[odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
                                   odom.pose.pose.orientation.z, odom.pose.pose.orientation.w] if odom else None,
                 waist_position=xyz(waist.pose_actual.position), waist_rpy=xyz(waist.rpy_actual),
                 com_position=xyz(com.position_actual), com_reference=xyz(com.position_reference),
                 contacts=dict(zip(contacts.name, contacts.contact)),
                 desired_contacts=dict(zip(contacts.name, contacts.des_contact)), **policy_sample)
        if position_errors:
            emit("tracking_distribution", count=len(position_errors), maximum=max(position_errors),
                 rms=math.sqrt(sum(error * error for error in position_errors) / len(position_errors)))
        return swing_feet


def world_control(request):
    result = subprocess.run(
        ["gz", "service", "-s", "/world/empty/control", "--reqtype", "gz.msgs.WorldControl",
         "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", request],
        check=True, capture_output=True, text=True, timeout=8,
    )
    assert "data: true" in result.stdout, result.stdout + result.stderr
    emit("world_control", request=request, success=True)


def spin_walltime(probe, duration):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(probe.node, timeout_sec=0.02)


def pause_and_resume(probe):
    world_control("pause: true")
    try:
        spin_walltime(probe, 0.1)
        before = stamp_seconds(probe.latest["state"].header.stamp)
        spin_walltime(probe, 0.65)
        after = stamp_seconds(probe.latest["state"].header.stamp)
        emit("paused_clock", before=before, after=after)
        assert abs(after - before) <= 0.001, "Gazebo clock advanced while paused"
    finally:
        world_control("pause: false")


def check_restart_settling(probe, limits):
    settled_since = None
    latest_stamp = None
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        rclpy.spin_once(probe.node, timeout_sec=0.02)
        assert probe.latest["state"].current_state == "IDLE", "Robot reactivated while settling"
        joints = probe.latest["joints"]
        stamp = stamp_seconds(joints.header.stamp)
        if stamp == latest_stamp:
            continue
        latest_stamp = stamp
        speeds = dict(zip(joints.name, joints.velocity))
        if not all(name in speeds and abs(speeds[name]) <= limits[name]["velocity_max"] / 4
                   for name in ARM_NAMES):
            settled_since = None
        elif settled_since is None:
            settled_since = stamp
        elif stamp - settled_since >= 0.5:
            emit("restart_settled", sim_seconds=stamp, arm_speeds={name: speeds[name] for name in ARM_JOINTS})
            return
    raise RuntimeError("Arm did not settle before explicit restart")


def check_unpowered_rearm(probe, limits):
    def at_stop():
        joints = probe.latest["joints"]
        positions = dict(zip(joints.name, joints.position))
        return any(bounds["position_min"] is not None and
                   min(positions[name] - bounds["position_min"], bounds["position_max"] - positions[name]) < 0.01
                   for name, bounds in limits.items())

    probe.spin_until(at_stop, 15, "unpowered arm at a mechanical stop")
    probe.command("stand_up", rejection_reason="clear of their mechanical stops")
    spin_walltime(probe, 0.65)
    assert probe.latest["state"].current_state == "IDLE", "Rejected stand-up caused an implicit rearm"
    emit("unpowered_rearm_rejected", state=probe.latest["state"].current_state)



def check_reset(probe):
    service = probe.node.create_client(ListControllers, "/controller_manager/list_controllers")
    before_reset = stamp_seconds(probe.latest["state"].header.stamp)
    world_control("reset: {time_only: true}")
    spin_walltime(probe, 2.0)
    assert service.wait_for_service(timeout_sec=10), "Controller manager unavailable after clock reset"
    future = service.call_async(ListControllers.Request())
    probe.spin_until(future.done, 8, "query controller lifecycle after reset")
    controllers = {entry.name: entry.state for entry in future.result().controller}
    state = probe.latest["state"]
    stamp = stamp_seconds(state.header.stamp)
    emit("clock_reset", controller_states=controllers, last_controller_stamp=stamp,
         before_reset_stamp=before_reset, last_controller_state=state.current_state)
    assert controllers.get("wolf_controller") != "active" or (
        stamp < before_reset and state.current_state == "IDLE"
    ), "Controller retained an active session across clock reset"


def check_coupled_cancel(probe):
    client = probe.node.create_client(Trigger, "/wolf_planner/cancel_tool_target")
    assert client.wait_for_service(timeout_sec=5), "The coupled tool cancellation service is missing"
    future = client.call_async(Trigger.Request())
    probe.spin_until(future.done, 5, "cancel the coupled tool command")
    assert future.result().success, future.result().message
    hold = xyz(probe.latest["arm"].pose_actual.position)
    replay = deepcopy(probe.last_tool_command)
    replay.point.y += 0.04
    for _ in range(10):
        probe.tool_target.publish(replay)
        spin_walltime(probe, 0.02)
    probe.trace(1.0)
    drift = math.dist(hold, xyz(probe.latest["arm"].pose_actual.position))
    emit("coupled_cancel", held_position=hold, rejected_replay_point=xyz(replay.point), drift_metres=drift)
    assert drift <= 0.01, "Coupled tool cancellation did not hold the measured position"


def planner_process_id():
    launch_log = Path("launch.log").read_text()
    process = re.search(r"\[wolf_planner_node-\d+\]: process started with pid \[(\d+)\]", launch_log)
    if process is None:
        raise RuntimeError("The coupled qualification launch did not identify a planner process")
    pid = int(process[1])
    command = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\x00", 1)[0].decode()
    if Path(command).name != "wolf_planner_node":
        raise RuntimeError("The qualification planner process is no longer available")
    return pid


def check_coupled_dropout(probe, replay_path=None):
    pid = planner_process_id()
    probe.spin_until(lambda: "coupled_policy" in probe.latest, 5, "a live policy for rejection checks")
    valid = deepcopy(probe.latest["coupled_policy"])
    invalid_cases = ["version", "epoch", "nonfinite_velocity", "replayed_sequence",
                     "out_of_bounds_velocity", "stale_stamp"]
    previous = None
    if replay_path:
        old_policy = replay_path.read_bytes()
        previous = deserialize_message(old_policy, LocoManipulationPolicy)
        assert previous.profile == valid.profile and previous.version == valid.version
        assert previous.epoch != valid.epoch, "The restarted controller repeated the prior process epoch"
        invalid_cases.append("previous_process_epoch")
        emit("coupled_process_restart", previous_epoch=previous.epoch, current_epoch=valid.epoch,
             mode=probe.latest["state"].current_mode, previous_sha256=sha256(old_policy).hexdigest())
    rejected = probe.node.create_publisher(LocoManipulationPolicy, PREFIX + "/loco_manipulation/policy", 5)
    probe.spin_until(lambda: rejected.get_subscription_count() > 0, 5, "policy subscriber discovery")
    stopped_at = stamp_seconds(probe.latest["state"].header.stamp)
    stopped_wall = time.monotonic()
    log_start = len(Path("launch.log").read_bytes())
    paused_at = time.monotonic_ns()
    os.kill(pid, signal.SIGSTOP)
    emit("planner_pause_wall", monotonic_ns=paused_at)
    try:
        deadline = stopped_wall + 2.0
        next_publish = time.monotonic()
        transmissions = 0
        while probe.latest["state"].current_state != "IDLE" and time.monotonic() < deadline:
            if time.monotonic() >= next_publish:
                case = invalid_cases[transmissions % len(invalid_cases)]
                invalid = deepcopy(previous if case == "previous_process_epoch" else valid)
                invalid.sequence += 10_000 + transmissions
                invalid.header.stamp = probe.latest["state"].header.stamp
                if case == "version":
                    invalid.version += 1
                elif case == "epoch":
                    invalid.epoch += 1
                elif case == "nonfinite_velocity":
                    invalid.joint_velocity[0] = float("nan")
                elif case == "replayed_sequence":
                    invalid.sequence = valid.sequence
                elif case == "out_of_bounds_velocity":
                    invalid.joint_velocity[2] = 100.0
                elif case == "stale_stamp":
                    invalid.header.stamp.sec = 0
                    invalid.header.stamp.nanosec = 0
                rejected.publish(invalid)
                transmissions += 1
                next_publish += 0.02
            rclpy.spin_once(probe.node, timeout_sec=0.005)
        assert transmissions >= len(invalid_cases), "The probe did not exercise every invalid policy"
        assert probe.latest["state"].current_state == "IDLE", "Invalid or replayed policies renewed the coupled lease"
        idle_wall_seconds = time.monotonic() - stopped_wall
        probe.spin_until(lambda: "ANOMALY" in probe.states or
                         b"Change state to ANOMALY" in Path("launch.log").read_bytes()[log_start:],
                         2, "controller fault after the policy expired")
        probe.spin_until(lambda: "commanded_efforts" in probe.latest and all(
            value == 0.0 for value in probe.latest["commanded_efforts"].effort), 8, "released arm effort")
        efforts = probe.latest["commanded_efforts"]
        assert set(efforts.name) == ARM_NAMES
        emit("coupled_policy_dropout", state="IDLE", stopped_at=stopped_at,
             idle_at=stamp_seconds(probe.latest["state"].header.stamp),
             idle_wall_seconds=idle_wall_seconds,
             anomalous_state_observed="ANOMALY" in probe.states,
             invalid_policy_messages=transmissions,
             invalid_cases=invalid_cases,
             commanded_arm_efforts=dict(zip(efforts.name, efforts.effort, strict=True)))
    finally:
        os.kill(pid, signal.SIGCONT)
        emit("planner_resume_wall", monotonic_ns=time.monotonic_ns())
    spin_walltime(probe, 0.6)
    assert probe.latest["state"].current_state == "IDLE", "Resuming the planner rearmed the stopped controller"


def check_coupled_support_removal(probe):
    probe.trace(1.0)
    policy = deepcopy(probe.latest["coupled_policy"])
    assert all(policy.contact) and all(probe.latest["contacts"].contact)
    publisher = probe.node.create_publisher(LocoManipulationPolicy, PREFIX + "/loco_manipulation/policy", 5)
    probe.spin_until(lambda: publisher.get_subscription_count() > 0, 5, "policy subscriber discovery")
    stopped_at = stamp_seconds(probe.latest["state"].header.stamp)
    log_start = Path("launch.log").stat().st_size
    policy.sequence += 10_000
    samples = 0

    def keep_stance_policy():
        nonlocal samples
        policy.sequence += 1
        policy.header.stamp = probe.latest["state"].header.stamp
        publisher.publish(policy)
        samples += 1

    pid = planner_process_id()
    paused_at = time.monotonic_ns()
    os.kill(pid, signal.SIGSTOP)
    emit("planner_pause_wall", monotonic_ns=paused_at)
    timer = probe.node.create_timer(0.02, keep_stance_policy)
    try:
        # Keep the last valid stance policy fresh while disturbing the plant.
        # This isolates the controller watchdog from the planner's own fallback.
        keep_stance_policy()
        with subprocess.Popen(
            ["gz", "service", "-s", "/world/empty/remove", "--reqtype", "gz.msgs.Entity",
             "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req",
             'name: "qualification_support_tile" type: MODEL'],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        ) as removal:
            probe.spin_until(lambda: removal.poll() is not None, 6, "remove the left-front support tile")
            stdout, stderr = removal.communicate()
        assert removal.returncode == 0 and "data: true" in stdout, stdout + stderr
        probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 8,
                         "IDLE after removing the left-front support")
        assert b"Coupled MPC lost scheduled support at lf_foot" in Path("launch.log").read_bytes()[log_start:]
        state_stamp = stamp_seconds(probe.latest["state"].header.stamp)
        spin_walltime(probe, 0.25)
        command = probe.latest["commanded_efforts"]
        efforts = dict(zip(command.name, command.effort, strict=True))
        assert set(efforts) == ARM_NAMES and all(value == 0.0 for value in efforts.values())
        assert abs(stamp_seconds(command.header.stamp) - stamp_seconds(probe.latest["state"].header.stamp)) < 0.02
        emit("missed_touchdown_fault", idle=True, removed_support="lf_foot", started_at=stopped_at,
             idle_at=state_stamp, fresh_stance_policies=samples, commanded_arm_efforts=efforts)
    finally:
        probe.node.destroy_timer(timer)
        os.kill(pid, signal.SIGCONT)
        emit("planner_resume_wall", monotonic_ns=time.monotonic_ns())
    spin_walltime(probe, 0.5)
    assert probe.latest["state"].current_state == "IDLE", "Resuming the planner rearmed the stopped controller"


def signed_forward_motion(start, orientation, end):
    x, y, z, w = orientation
    heading = (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z))
    return sum(axis * (target - position) for axis, position, target in zip(heading, start, end))


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def check_powered_park(probe):
    parked = lambda: probe.latest["state"].current_state == "PARKED"
    probe.spin_until(parked, 5, "observe PARKED")
    start = stamp_seconds(probe.latest["state"].header.stamp)
    probe.spin_until(lambda: stamp_seconds(probe.latest["state"].header.stamp) >= start + 0.5,
                     8, "powered park settling")
    assert parked(), "Powered park faulted while settling"
    initial = xyz(probe.latest["arm"].pose_actual.position)
    peak_drift = 0.0
    hold_start = stamp_seconds(probe.latest["state"].header.stamp)
    last_sample_stamp = hold_start
    samples = 0

    def complete_hold():
        nonlocal peak_drift, last_sample_stamp, samples
        assert parked(), "Powered park left its hold without a stand-up request"
        assert sum(probe.latest["contacts"].contact) == 4, "Powered park hold lost measured support"
        peak_drift = max(peak_drift, math.dist(initial, xyz(probe.latest["arm"].pose_actual.position)))
        stamp = stamp_seconds(probe.latest["state"].header.stamp)
        if stamp > last_sample_stamp:
            samples += 1
            last_sample_stamp = stamp
        return stamp >= hold_start + 3.0

    probe.spin_until(complete_hold, 12, "observe three seconds of settled powered hold")
    command = probe.latest["commanded_efforts"]
    state_stamp = stamp_seconds(probe.latest["state"].header.stamp)
    assert abs(stamp_seconds(command.header.stamp) - state_stamp) < 0.02
    efforts = dict(zip(command.name, command.effort, strict=True))
    assert set(efforts) == ARM_NAMES and all(math.isfinite(value) for value in efforts.values())
    assert any(abs(value) > 0.01 for value in efforts.values()), "Powered hold issued no arm effort"
    assert samples >= 25 and peak_drift <= 0.01, "Powered park support coverage or tool hold failed"
    restart_index = len(probe.states)
    assert probe.command("stand_up"), "Powered park could not restart on a stand-up request"
    probe.spin_until(lambda: probe.latest["state"].current_state == "ACTIVE", 5, "observe ACTIVE after park restart")
    assert probe.states[restart_index:] == ["STANDING_UP", "ACTIVE"], "Park restart ran a cold-start or fault path"
    emit("powered_park_restart", hold_seconds=state_stamp - hold_start, peak_tool_drift_metres=peak_drift,
         samples=samples, measured_contacts=4, arm_efforts=efforts, states=probe.states[restart_index:])
    assert probe.command("stand_down"), "Second powered stand-down failed"
    probe.spin_until(parked, 5, "observe the second PARKED state")
    assert probe.command("emergency_stop"), "Emergency stop from powered park failed"
    probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 15, "unpowered IDLE after park stop")
    spin_walltime(probe, 0.5)
    command = probe.latest["commanded_efforts"]
    efforts = dict(zip(command.name, command.effort, strict=True))
    assert probe.latest["state"].current_state == "IDLE"
    assert abs(stamp_seconds(command.header.stamp) - stamp_seconds(probe.latest["state"].header.stamp)) < 0.02
    assert set(efforts) == ARM_NAMES and all(value == 0.0 for value in efforts.values())
    emit("powered_park_emergency_stop", idle=True, arm_efforts=efforts)


def check_powered_park_transition_fault(probe, truth):
    client = probe.node.create_client(Trigger, PREFIX + "/stand_down")
    assert client.wait_for_service(timeout_sec=10)
    future = client.call_async(Trigger.Request())
    probe.spin_until(lambda: probe.latest["state"].current_state == "STANDING_DOWN", 15, "enter powered stand-down")
    start = stamp_seconds(probe.latest["state"].header.stamp)
    probe.spin_until(lambda: stamp_seconds(probe.latest["state"].header.stamp) >= start + 9.8,
                     30, "reach the end of the powered stand-down ramp")
    assert not future.done(), "Stand-down completed before the fault injection"
    probe.spin_until(lambda: truth.latest is not None, 5, "read the Gazebo Spot pose")
    pose = truth.latest
    x, y, z = pose["position"]
    qx, qy, qz, qw = pose["orientation"]
    world_control("pause: true")
    try:
        # Lift the simulated model while preserving orientation and joint state.
        request = (
            f'name: "spot" position {{x:{x} y:{y} z:{z + 0.25}}} '
            f'orientation {{x:{qx} y:{qy} z:{qz} w:{qw}}}'
        )
        result = subprocess.run(
            ["gz", "service", "-s", "/world/empty/set_pose", "--reqtype", "gz.msgs.Pose",
             "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", request],
            capture_output=True, text=True, timeout=8, check=True,
        )
        assert "data: true" in result.stdout, result.stdout + result.stderr
    finally:
        world_control("pause: false")
    probe.spin_until(future.done, 20, "receive stand-down fault result")
    value = future.result()
    assert not value.success and "fault" in value.message.lower()
    probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 15, "IDLE after stand-down fault")
    spin_walltime(probe, 0.5)
    command = probe.latest["commanded_efforts"]
    efforts = dict(zip(command.name, command.effort, strict=True))
    assert set(efforts) == ARM_NAMES and all(value == 0.0 for value in efforts.values())
    assert probe.latest["state"].current_state == "IDLE" and "PARKED" not in probe.states
    assert abs(stamp_seconds(command.header.stamp) - stamp_seconds(probe.latest["state"].header.stamp)) < 0.02
    emit("powered_park_transition_fault", message=value.message, idle=True, arm_efforts=efforts)


def check_missed_touchdown(probe):
    try:
        probe.trace(8.0, velocity=0.05)
    except RuntimeError as error:
        if not str(error).startswith("Robot left ACTIVE") or (not probe.coupled and "ANOMALY" not in probe.states):
            raise
    else:
        raise AssertionError("The recessed floor did not trigger a fault during walking")
    probe.walk.publish(Twist())
    probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 15, "IDLE after missed touchdown")
    spin_walltime(probe, 0.5)
    assert probe.latest["state"].current_state == "IDLE", "Missed touchdown rearmed without command"
    efforts = {}
    if not probe.leg_only:
        command = probe.latest["commanded_efforts"]
        assert abs(stamp_seconds(command.header.stamp) - stamp_seconds(probe.latest["state"].header.stamp)) < 0.02
        efforts = dict(zip(command.name, command.effort, strict=True))
        assert set(efforts) == ARM_NAMES and all(value == 0.0 for value in efforts.values()), "Fault left commanded arm effort"
    emit("missed_touchdown_fault", idle=True, commanded_arm_efforts=efforts)


def displace_before_stop(probe, truth):
    probe.spin_until(lambda: truth.latest is not None, 10, "Gazebo model pose before displacement")
    initial = truth.latest
    swing_feet = probe.trace(3.0, velocity=0.05)
    probe.trace(1.0, require_contacts=False)
    final = truth.latest
    distance = math.dist(initial["position"][:2], final["position"][:2])
    emit("displacement_before_stop", planar_metres=distance,
         initial_sim_seconds=initial["sim_seconds"], final_sim_seconds=final["sim_seconds"],
         swing_feet=sorted(swing_feet))
    assert final["sim_seconds"] > initial["sim_seconds"] and distance >= 0.06, "Base did not displace"
    assert len(swing_feet) == 4, "Not all four feet swung during the displacement"


def check_leg_only(probe, *, require_ext, walk=False, mid_trot=False, displaced_truth=None, clock_reset=False):
    probe.spin_until(lambda: set(probe.latest) >= {"joints", "state", "contacts", "odom", "waist", "com",
                                                  "legacy_observation"},
                     90, "leg-only telemetry and legacy MPC observation")
    assert len(probe.joint_names) == 12 and not (probe.joint_names & ARM_NAMES), "Invalid leg-only joint mapping"
    assert probe.command("stand_up"), "Leg-only stand-up service failed"
    probe.spin_until(lambda: probe.latest["state"].current_state == "ACTIVE", 12, "observe leg-only ACTIVE")
    if require_ext:
        probe.spin_until(lambda: probe.latest["state"].current_mode == "EXT", 90, "observe paired planner EXT")
    probe.trace(2.0)
    if require_ext:
        assert probe.latest["state"].current_mode == "EXT", "Paired MPC mode dropped during stance"
        emit("legacy_planner", mode="EXT")
    if probe.expect_missed:
        check_missed_touchdown(probe)
        return
    if walk:
        start_stamp = stamp_seconds(probe.latest["state"].header.stamp)
        emit("contact_baseline_trot", start_sim_seconds=start_stamp)
        swing_feet = probe.trace(5.0, velocity=0.05)
        end_stamp = stamp_seconds(probe.latest["state"].header.stamp)
        emit("contact_baseline_trot_end", end_sim_seconds=end_stamp, swing_feet=sorted(swing_feet))
        probe.trace(2.0, require_contacts=False)
        assert len(swing_feet) == 4, "Expected four estimated swing feet in the contact baseline"
    observation = probe.latest["legacy_observation"]
    assert len(observation.state.value) == len(observation.input.value) == 24, "Legacy MPC dimensions changed"
    assert all(map(math.isfinite, [*observation.state.value, *observation.input.value]))
    emit("legacy_observation", state_dimensions=24, input_dimensions=24, joints=sorted(probe.joint_names))
    if clock_reset:
        pause_and_resume(probe)
        probe.trace(0.7)
        check_reset(probe)
        return
    if displaced_truth:
        displace_before_stop(probe, displaced_truth)
        assert probe.command("emergency_stop"), "Leg-only emergency stop failed"
        probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 15, "IDLE after stop")
        assert probe.command("stand_up"), "Leg-only restart failed after displacement"
        probe.spin_until(lambda: probe.latest["state"].current_state == "ACTIVE", 12, "observe leg-only restart")
        probe.trace(2.0)
    if mid_trot:
        probe.start_trot_for_stand_down()
    assert probe.command("stand_down"), "Leg-only stand-down service failed"
    probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 12, "observe leg-only IDLE")



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path)
    parser.add_argument("--odom-topic", default="/odometry/robot")
    parser.add_argument("--require-ext", action="store_true")
    parser.add_argument("--walk-leg-only", action="store_true")
    parser.add_argument("--mid-trot-stand-down", action="store_true")
    parser.add_argument("--displaced-restart", action="store_true")
    parser.add_argument("--leg-clock-reset", action="store_true")
    parser.add_argument("--coupled-planner", action="store_true")
    parser.add_argument("--coupled-arm-hold", action="store_true")
    parser.add_argument("--coupled-drop-policy", action="store_true")
    parser.add_argument("--coupled-remove-support", action="store_true")
    parser.add_argument("--coupled-replay-policy", type=Path)
    parser.add_argument("--coupled-cancel-tool", action="store_true")
    parser.add_argument("--expect-missed-touchdown", action="store_true")
    parser.add_argument("--powered-park", action="store_true")
    parser.add_argument("--powered-park-transition-fault", action="store_true")
    parser.add_argument("--case", choices=("stationary", "walking", "restart", "clock", "unpowered-rearm", "leg-only"), required=True)
    args = parser.parse_args()
    leg_only = args.case == "leg-only"
    if args.powered_park_transition_fault and not args.powered_park:
        parser.error("--powered-park-transition-fault requires --powered-park")
    if args.powered_park and (args.case != "stationary" or args.coupled_drop_policy):
        parser.error("--powered-park requires a stationary trial without planner dropout")
    if args.require_ext and not leg_only:
        parser.error("--require-ext requires the leg-only case")
    if args.coupled_planner and args.case not in ("stationary", "walking", "clock"):
        parser.error("--coupled-planner requires the stationary, walking or clock case")
    if args.coupled_arm_hold and not (args.coupled_planner and args.case == "walking"):
        parser.error("--coupled-arm-hold requires a coupled walking trial")
    if args.coupled_cancel_tool and not (args.coupled_planner and args.case == "stationary"):
        parser.error("--coupled-cancel-tool requires a coupled stationary trial")
    if args.coupled_replay_policy and not (args.coupled_drop_policy and args.coupled_replay_policy.is_file()):
        parser.error("--coupled-replay-policy requires dropout mode and a saved policy file")
    if args.coupled_remove_support and (not args.coupled_planner or args.case != "stationary"):
        parser.error("--coupled-remove-support requires a coupled stationary trial")
    if args.coupled_drop_policy and not args.coupled_planner:
        parser.error("--coupled-drop-policy requires a coupled planner trial")
    if args.walk_leg_only and (not leg_only or args.require_ext):
        parser.error("--walk-leg-only requires the leg-only WPG case")
    if args.mid_trot_stand_down and not (args.walk_leg_only or args.case == "walking"):
        parser.error("--mid-trot-stand-down requires a WPG walking trial")
    if args.displaced_restart and not (args.walk_leg_only or args.case == "restart"):
        parser.error("--displaced-restart requires the leg-only WPG or arm restart case")
    if args.leg_clock_reset and (not args.walk_leg_only or args.mid_trot_stand_down or
                                 args.displaced_restart or args.expect_missed_touchdown):
        parser.error("--leg-clock-reset requires a dedicated leg-only WPG walking trial")
    if args.expect_missed_touchdown and not (args.walk_leg_only or args.case == "walking"):
        parser.error("--expect-missed-touchdown requires a WPG walking trial")
    if not leg_only and args.urdf is None:
        parser.error("--urdf is required for Spot+Kinova trials")
    limits = {} if leg_only else arm_limits(args.urdf.read_text())
    failures = []
    rclpy.init()
    probe = Probe(leg_only=leg_only, odom_topic=args.odom_topic,
                  expect_missed=args.expect_missed_touchdown or args.coupled_remove_support,
                  coupled=args.coupled_planner, coupled_dropout=args.coupled_drop_policy, powered_park=args.powered_park)
    truth = GazeboPoseStream() if (args.case == "walking" or args.displaced_restart or
                                   args.powered_park_transition_fault) else None
    try:
        if leg_only:
            check_leg_only(probe, require_ext=args.require_ext, walk=args.walk_leg_only,
                           mid_trot=args.mid_trot_stand_down, displaced_truth=truth if args.displaced_restart else None,
                           clock_reset=args.leg_clock_reset)
            return 0
        probe.spin_until(lambda: set(probe.latest) >= {"joints", "state", "contacts", "odom", "arm", "waist", "com"}
                         and len(probe.joint_names) >= 16, 90, "actuator and controller telemetry")
        assert len(probe.joint_names) == 16 and ARM_NAMES <= probe.joint_names
        if probe.coupled:
            probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 15, "observe startup IDLE")
            idle_since = stamp_seconds(probe.latest["state"].header.stamp)
            probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE" and
                             stamp_seconds(probe.latest["state"].header.stamp) >= idle_since + 0.1,
                             10, "observe a running idle controller before stand-up")
        assert probe.command("stand_up"), "Stand-up service failed"
        probe.spin_until(lambda: probe.latest["state"].current_state == "ACTIVE", 12, "observe ACTIVE")
        if probe.coupled:
            probe.spin_until(lambda: probe.latest["state"].current_mode == "EXT" and
                             "coupled_observation" in probe.latest, 210, "observe coupled MPC EXT")
            observation = probe.latest["coupled_observation"]
            state_size = len(observation.observation.state.value)
            input_size = len(observation.observation.input.value)
            assert observation.version == 3 and observation.profile == "spot_kinova_v1" and observation.epoch > 0
            assert state_size == input_size == 28
            assert PREFIX + "/mpc_observation" not in dict(probe.node.get_topic_names_and_types())
            emit("coupled_planner", mode="EXT", epoch=observation.epoch, state_dimensions=state_size,
                 input_dimensions=input_size)
            probe.spin_until(lambda: "coupled_policy" in probe.latest and
                             probe.latest["coupled_policy"].epoch == observation.epoch,
                             5, "a policy from the current coupled session")
            Path("coupled-policy.cdr").write_bytes(serialize_message(probe.latest["coupled_policy"]))
            assert not probe.command("switch_control_mode", rejection_reason="Stand down and stand up")
            client = probe.node.create_client(String, PREFIX + "/set_control_mode")
            assert client.wait_for_service(timeout_sec=10)
            for unsafe_mode in ("WPG", "RESET"):
                request = String.Request(data=unsafe_mode)
                denied = client.call_async(request)
                probe.spin_until(denied.done, 5, "reject a direct exit from coupled EXT")
                assert not denied.result().success, "A direct mode switch interrupted coupled arm authority"
            assert probe.latest["state"].current_mode == "EXT"
            emit("coupled_direct_mode_rejection", mode="EXT", rejected=["WPG", "RESET", "toggle"])
        else:
            probe.check_arm_mode_guard()
        if args.expect_missed_touchdown or args.coupled_remove_support:
            if args.coupled_remove_support:
                check_coupled_support_removal(probe)
            else:
                check_missed_touchdown(probe)
            return int(bool(evaluate(limits, probe.state_joint_extrema, probe.incomplete_joint_samples,
                                     allowed_absent=("STANDING_DOWN",))))
        resting = xyz(probe.latest["arm"].pose_actual.position)
        probe.trace(2.0)
        initial = xyz(probe.latest["arm"].pose_actual.position)
        assert math.hypot(*initial) > 0.05, "Cartesian telemetry retained its default origin"
        drift = math.dist(resting, initial)
        emit("stance_drift", metres=drift)
        if drift > 0.02 and probe.coupled:
            assert probe.command("stand_down"), "Stand-down after stance drift failed"
        assert drift <= 0.02, "Arm drift exceeded the proposed 2 cm motion before command"
        if not probe.coupled:
            probe.check_rejected_references()

        walking = args.case == "walking"
        base_start = probe.latest["odom"].pose.pose
        ground_start = None
        if truth:
            probe.spin_until(lambda: truth.latest is not None, 10, "Gazebo model pose")
            ground_start = truth.latest
        swing_feet = probe.trace(5.0, arm_target=initial, arm_hold=args.coupled_arm_hold,
                                 velocity=0.05 if walking else 0.0)
        final = xyz(probe.latest["arm"].pose_actual.position)
        target = [initial[0] + (0.0 if args.coupled_arm_hold else 0.02), initial[1], initial[2]]
        error = math.dist(final, target)
        emit("movement", initial=initial, final=final, target=target, error=error, arm_hold=args.coupled_arm_hold)
        tracking_passed = error <= 0.01 and (args.coupled_arm_hold or final[0] - initial[0] >= 0.01)
        forward = None
        ground_forward = None
        if walking:
            base_end = probe.latest["odom"].pose.pose
            distance = math.dist(xyz(base_start.position)[:2], xyz(base_end.position)[:2])
            heading = base_start.orientation
            forward = signed_forward_motion(xyz(base_start.position), [*xyz(heading), heading.w],
                                            xyz(base_end.position))
            ground_end = truth.latest
            assert ground_end["sim_seconds"] > ground_start["sim_seconds"], "Gazebo pose stream stalled"
            ground_forward = signed_forward_motion(ground_start["position"], ground_start["orientation"],
                                                   ground_end["position"])
            emit("walking", planar_displacement=distance, forward_displacement=forward,
                 gazebo_forward_displacement=ground_forward, gazebo_start=ground_start,
                 gazebo_end=ground_end, swing_feet=sorted(swing_feet))
            probe.trace(1.0, require_contacts=False)

        walking_passed = not walking or (min(forward, ground_forward) >= 0.03 and len(swing_feet) == 4)
        if not (tracking_passed and walking_passed):
            assert probe.command("stand_down"), "Stand-down after tracking failure failed"
            assert tracking_passed, "Arm motion or final error failed"
            assert walking_passed, "Forward WPG motion or four-foot swing failed"

        if args.case == "clock" and not probe.coupled:
            pause_and_resume(probe)
        if args.case != "restart" and not probe.coupled:
            probe.trace(1.0)
            hold = xyz(probe.latest["arm"].pose_reference.position)
            probe.trace(0.7, arm_target=initial)
            after_replay = xyz(probe.latest["arm"].pose_reference.position)
            emit("arm_loss_hold", held_reference=hold, after_resumed_stream=after_replay)
            assert math.dist(hold, after_replay) < 1e-8, "An expired arm stream resumed without rearm"

        if args.case == "restart":
            if args.displaced_restart:
                displace_before_stop(probe, truth)
            assert probe.command("emergency_stop"), "Emergency stop service failed"
            probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 15, "IDLE after stop")
            for _ in range(10):
                reference = Cartesian()
                reference.header.frame_id = "base_link"
                reference.header.stamp = probe.latest["state"].header.stamp
                reference.pose.position.x, reference.pose.position.y, reference.pose.position.z = target
                reference.pose.orientation.w = 1.0
                probe.reference.publish(reference)
                rclpy.spin_once(probe.node, timeout_sec=0.05)
                assert probe.latest["state"].current_state == "IDLE", "Arm stream reactivated the stopped robot"
            check_restart_settling(probe, limits)
            assert probe.command("stand_up"), "Explicit restart stand-up failed"
            probe.spin_until(lambda: probe.latest["state"].current_state == "ACTIVE", 12, "observe ACTIVE after restart")
            resting = xyz(probe.latest["arm"].pose_actual.position)
            probe.trace(2.0)
            drift = math.dist(resting, xyz(probe.latest["arm"].pose_actual.position))
            emit("restart", active=True, hold_drift=drift)
            assert drift <= 0.02, "Restart did not recover stationary arm hold"

        if args.coupled_cancel_tool:
            check_coupled_cancel(probe)
        if args.coupled_drop_policy:
            check_coupled_dropout(probe, args.coupled_replay_policy)
        elif args.case == "clock":
            check_reset(probe)
        else:
            if args.mid_trot_stand_down:
                probe.start_trot_for_stand_down()
            if args.powered_park_transition_fault:
                check_powered_park_transition_fault(probe, truth)
            else:
                assert probe.command("stand_down"), "Stand-down service failed"
                if args.powered_park:
                    check_powered_park(probe)
                else:
                    probe.spin_until(lambda: probe.latest["state"].current_state == "IDLE", 12, "observe IDLE after stand-down")
            if args.case == "unpowered-rearm":
                check_unpowered_rearm(probe, limits)
    finally:
        if truth:
            truth.close()
        probe.walk.publish(Twist())
        if not leg_only:
            skip_stand_down = (args.case == "clock" or args.expect_missed_touchdown or
                               args.coupled_drop_policy or args.coupled_remove_support)
            failures = evaluate(limits, probe.state_joint_extrema, probe.incomplete_joint_samples,
                                allowed_absent=("STANDING_DOWN",) if skip_stand_down else (),
                                require_park=args.powered_park and not args.powered_park_transition_fault)
        emit("summary", states=probe.states, state_joint_extrema=probe.state_joint_extrema,
             incomplete_joint_samples=sorted(probe.incomplete_joint_samples), limit_failures=failures)
        probe.node.destroy_node()
        rclpy.shutdown()
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
