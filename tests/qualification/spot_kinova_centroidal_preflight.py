"""Compare the continuous and scalar Pinocchio coordinate models of Spot+Kinova."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin

from spot_kinova_limits import ARM_JOINTS


def euler_base():
    root = pin.JointModelComposite()
    root.addJoint(pin.JointModelTranslation())
    root.addJoint(pin.JointModelSphericalZYX())
    return root


def models(description):
    document = ET.fromstring(description)
    continuous = []
    for joint in document.findall("joint"):
        if joint.get("type") == "continuous" and joint.get("name") in ARM_JOINTS:
            continuous.append(joint.get("name"))
            joint.set("type", "revolute")
            # The URDF parser requires finite coefficients for revolute joints.
            # Remove these transport-only parsing placeholders on the model.
            limit = joint.find("limit")
            limit.set("lower", "-1")
            limit.set("upper", "1")
    original = pin.buildModelFromXML(description, euler_base())
    scalar = pin.buildModelFromXML(ET.tostring(document, encoding="unicode"), euler_base())
    if (original.nq, original.nv, scalar.nq, scalar.nv) != (24, 22, 22, 22):
        raise ValueError("Unexpected Spot+Kinova floating-base model dimensions")
    if set(continuous) != {"kinova_joint_1", "kinova_joint_4"} or list(original.names) != list(scalar.names):
        raise ValueError("Unexpected Spot+Kinova joint representation or order")
    for name in continuous:
        index = scalar.joints[scalar.getJointId(name)].idx_q
        scalar.lowerPositionLimit[index] = -np.inf
        scalar.upperPositionLimit[index] = np.inf
    return original, scalar


def lift_coordinates(original, scalar, angles):
    positions = pin.neutral(original)
    for index in range(1, original.njoints):
        source, target = scalar.joints[index], original.joints[index]
        angle = angles[source.idx_q:source.idx_q + source.nq]
        if target.nq == 2:
            angle = [np.cos(angle.item()), np.sin(angle.item())]
        positions[target.idx_q:target.idx_q + target.nq] = angle
    return positions


def model_values(model, data, positions):
    pin.framesForwardKinematics(model, data, positions)
    tool = data.oMf[model.getFrameId("kinova_end_effector")].homogeneous.copy()
    center = pin.centerOfMass(model, data, positions).copy()
    centroidal = pin.computeCentroidalMap(model, data, positions).copy()
    inertia = pin.crba(model, data, positions).copy()
    return tool, center, centroidal, inertia


def derivative_checks(model, data, home):
    tool = model.getFrameId("kinova_end_effector")
    pin.framesForwardKinematics(model, data, home)
    target = data.oMf[tool].translation.copy() + np.array([0.015, -0.005, 0.008])
    position_error = data.oMf[tool].translation - target
    jac = pin.computeFrameJacobian(model, data, home, tool, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
    analytic_cost = jac[:3].T @ position_error
    analytic_momentum = pin.computeCentroidalMap(model, data, home).copy()
    cost = np.zeros(model.nv)
    momentum = np.zeros_like(analytic_momentum)
    step = 1e-6
    for index in range(model.nv):
        tangent = np.zeros(model.nv)
        tangent[index] = step
        pin.framesForwardKinematics(model, data, pin.integrate(model, home, tangent))
        forward = data.oMf[tool].translation - target
        pin.framesForwardKinematics(model, data, pin.integrate(model, home, -tangent))
        backward = data.oMf[tool].translation - target
        cost[index] = (forward @ forward - backward @ backward) / (4 * step)
        h_forward = pin.computeCentroidalMomentum(model, data, home, tangent).vector.copy()
        h_backward = pin.computeCentroidalMomentum(model, data, home, -tangent).vector.copy()
        momentum[:, index] = (h_forward - h_backward) / (2 * step)
    return {
        "tool_position_cost_gradient_max_error": float(np.max(np.abs(analytic_cost - cost))),
        "centroidal_momentum_velocity_jacobian_max_error": float(np.max(np.abs(analytic_momentum - momentum))),
    }


def locked_arm_dynamics(model, data, home, shoulder):
    arm_ids = [model.getJointId(name) for name in ARM_JOINTS]
    reduced = pin.buildReducedModel(model, arm_ids, home)
    reduced_home = pin.neutral(reduced)
    kept = []
    for index in range(1, reduced.njoints):
        source = model.joints[model.getJointId(reduced.names[index])]
        target = reduced.joints[index]
        reduced_home[target.idx_q:target.idx_q + target.nq] = home[source.idx_q:source.idx_q + source.nq]
        kept.extend(range(source.idx_v, source.idx_v + source.nv))

    still = np.zeros(model.nv)
    reduced_still = np.zeros(reduced.nv)
    gravity = pin.rnea(model, data, home, still, still).copy()
    locked_gravity = pin.rnea(reduced, reduced.createData(), reduced_home, reduced_still, reduced_still).copy()
    inertia = pin.crba(model, data, home).copy()
    locked_inertia = pin.crba(reduced, reduced.createData(), reduced_home).copy()
    acceleration = still.copy()
    acceleration[shoulder.idx_v] = 0.7
    base_reaction = (pin.rnea(model, data, home, still, acceleration) - gravity)[:6].copy()

    # With no imposed change in base wrench, the same arm acceleration
    # requires the floating base to respond and changes the leg joint effort.
    acceleration[:6] = -np.linalg.solve(inertia[:6, :6], base_reaction)
    response = pin.rnea(model, data, home, still, acceleration) - gravity
    return {
        "locked_nq_nv": [reduced.nq, reduced.nv],
        "locked_inertia_max_error": float(np.max(np.abs(locked_inertia - inertia[np.ix_(kept, kept)]))),
        "locked_gravity_max_error": float(np.max(np.abs(locked_gravity - gravity[kept]))),
        "shoulder_acceleration_rad_s2": 0.7,
        "fixed_base_linear_reaction_n": float(np.linalg.norm(base_reaction[:3])),
        "fixed_base_angular_reaction_generalized": float(np.linalg.norm(base_reaction[3:])),
        "unconstrained_base_linear_acceleration_m_s2": float(np.linalg.norm(acceleration[:3])),
        "unconstrained_base_residual_wrench_max": float(np.max(np.abs(response[:6]))),
        "unconstrained_leg_effort_change_norm_nm": float(np.linalg.norm(response[kept[6:]])),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    args = parser.parse_args()
    original, scalar = models(args.urdf.read_text())
    original_data, scalar_data = original.createData(), scalar.createData()
    rng = np.random.default_rng(1404)
    home = np.zeros(scalar.nq)
    for name, value in zip(ARM_JOINTS, (0.0, 3.4, 5.0, 3.14)):
        home[scalar.joints[scalar.getJointId(name)].idx_q] = value
    samples = 128
    errors = np.zeros(4)
    for _ in range(samples):
        angles = home + rng.normal(0.0, 0.1, size=scalar.nq)
        reference = model_values(original, original_data, lift_coordinates(original, scalar, angles))
        actual = model_values(scalar, scalar_data, angles)
        errors = np.maximum(errors, [np.max(np.abs(a - b)) for a, b in zip(reference, actual)])
    shoulder = scalar.joints[scalar.getJointId("kinova_joint_2")]
    momentum_map = pin.computeCentroidalMap(scalar, scalar_data, home).copy()
    moving_arm_momentum = 0.10 * momentum_map[:, shoulder.idx_v]
    perturbed_home = home.copy()
    perturbed_home[shoulder.idx_q] += 0.05
    map_change = np.linalg.norm(pin.computeCentroidalMap(scalar, scalar_data, perturbed_home) - momentum_map)
    locked = locked_arm_dynamics(scalar, scalar_data, home, shoulder)
    derivative_errors = derivative_checks(scalar, scalar_data, home)
    passed = bool(np.all(errors < 1e-10) and np.linalg.norm(moving_arm_momentum) > 1e-8 and map_change > 1e-8
                  and locked["locked_nq_nv"] == [18, 18]
                  and locked["locked_inertia_max_error"] < 1e-10
                  and locked["locked_gravity_max_error"] < 1e-10
                  and locked["unconstrained_base_residual_wrench_max"] < 1e-10
                  and locked["unconstrained_leg_effort_change_norm_nm"] > 1e-8
                  and max(derivative_errors.values()) < 1e-8)
    print(json.dumps({
        "status": "PASS" if passed else "FAIL",
        "samples": samples,
        "original_nq_nv": [original.nq, original.nv],
        "scalar_nq_nv": [scalar.nq, scalar.nv],
        "mass_kg": float(pin.computeTotalMass(scalar)),
        "shoulder_0_10_rad_s_linear_momentum_norm": float(np.linalg.norm(moving_arm_momentum[:3])),
        "shoulder_0_10_rad_s_angular_momentum_norm": float(np.linalg.norm(moving_arm_momentum[3:])),
        "centroidal_map_change_norm_for_0_05_rad_shoulder": float(map_change),
        "locked_arm_dynamics": locked,
        "derivative_errors": derivative_errors,
        "max_absolute_errors": dict(zip(("tool_transform", "com", "centroidal_map", "mass_matrix"), errors.tolist())),
    }, indent=2))
    return not passed


if __name__ == "__main__":
    raise SystemExit(main())
