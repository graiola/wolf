"""Record controller contact telemetry, with no Gazebo subscription."""

import json
import sys

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from wolf_msgs.msg import ContactForces, ControllerState, TerrainEstimation


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def record(kind, header, **values):
    print(json.dumps({"kind": kind, "stamp_ns": stamp_ns(header), **values},
                     separators=(",", ":"), allow_nan=False))


def contacts(msg):
    record("contacts", msg.header, feet={
        name: {"estimated": estimated, "planned": planned,
               "force_world_n": [force.force.x, force.force.y, force.force.z],
               "desired_force_world_n": [desired.force.x, desired.force.y, desired.force.z]}
        for name, estimated, planned, force, desired in zip(
            msg.name, msg.contact, msg.des_contact, msg.contact_forces, msg.des_contact_forces, strict=True)
        if name.endswith("_foot")
    })


def main():
    rclpy.init()
    node = rclpy.create_node("foot_contact_qualification")
    for topic, message, callback in (
        ("contact_forces", ContactForces, contacts),
        ("controller_state", ControllerState, lambda msg: record(
            "state", msg.header, state=msg.current_state, mode=msg.current_mode)),
        ("terrain_estimation", TerrainEstimation, lambda msg: record(
            "normal", msg.header, xyz=[msg.terrain_normal.x, msg.terrain_normal.y, msg.terrain_normal.z])),
        ("support_waist_reference", PoseStamped, lambda msg: record(
            "waist", msg.header, height_ref=msg.pose.position.z)),
        ("support_selection", DiagnosticArray, lambda msg: record(
            "support", msg.header, feet={entry.key: entry.value == "1"
                                         for entry in msg.status[0].values})),
    ):
        node.create_subscription(message, f"/wolf_controller/{topic}", callback, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        sys.stdout.flush()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
