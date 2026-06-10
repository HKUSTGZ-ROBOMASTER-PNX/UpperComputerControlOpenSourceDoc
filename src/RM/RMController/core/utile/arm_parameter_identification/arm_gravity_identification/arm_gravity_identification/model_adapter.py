"""Pinocchio model helpers for active-chain gravity torque evaluation."""

from typing import Dict, Sequence

import numpy as np
import pinocchio as pin


def load_pinocchio_model(urdf_path: str, gravity_vector: Sequence[float]) -> pin.Model:
    """Build a Pinocchio model from URDF and apply the configured gravity vector."""
    model = pin.buildModelFromUrdf(urdf_path)
    model.gravity = pin.Motion(np.asarray(gravity_vector, dtype=float), np.zeros(3))
    return model


def validate_model_joints(
    model: pin.Model,
    active_joint_names: Sequence[str],
    frozen_joint_names: Sequence[str],
) -> None:
    """Validate active and frozen joints against the Pinocchio model."""
    for joint_name in active_joint_names:
        if not model.existJointName(joint_name):
            raise ValueError(f"Active joint '{joint_name}' does not exist in URDF")
        joint = model.joints[model.getJointId(joint_name)]
        if joint.nq != 1 or joint.nv != 1:
            raise ValueError(
                f"Active joint '{joint_name}' must be a one-DoF revolute joint "
                f'(nq={joint.nq}, nv={joint.nv})'
            )
        if not _is_revolute_joint(joint):
            raise ValueError(
                f"Active joint '{joint_name}' must be revolute, got {joint.shortname()}"
            )

    for joint_name in frozen_joint_names:
        if not model.existJointName(joint_name):
            raise ValueError(f"Frozen joint '{joint_name}' does not exist in URDF")
        joint = model.joints[model.getJointId(joint_name)]
        if joint.nq != 1:
            raise ValueError(
                f"Frozen joint '{joint_name}' must have exactly one position variable "
                f'(nq={joint.nq})'
            )


def validate_optimized_links(model: pin.Model, optimized_link_names: Sequence[str]) -> None:
    """Validate optimized links and their inertial placement in the model."""
    inertia_to_link = {}
    for link_name in optimized_link_names:
        inertia_index = get_link_inertia_index(model, link_name)
        if inertia_index == 0:
            raise ValueError(
                f"Optimized link '{link_name}' maps to universe/base inertia; "
                'base link inertial optimization is not supported'
            )
        if inertia_index in inertia_to_link:
            other_link = inertia_to_link[inertia_index]
            raise ValueError(
                f"Optimized links '{other_link}' and '{link_name}' share Pinocchio "
                f'inertia index {inertia_index}; fixed-joint-collapsed link inertials '
                'must not be optimized individually'
            )
        inertia_to_link[inertia_index] = link_name
        if model.inertias[inertia_index].mass <= 0.0:
            raise ValueError(f"Optimized link '{link_name}' must have positive mass")


def _is_revolute_joint(joint: object) -> bool:
    """Return true for Pinocchio one-DoF revolute joint model names."""
    shortname = joint.shortname()
    return 'Revolute' in shortname or shortname in ('JointModelRX', 'JointModelRY', 'JointModelRZ')


def get_link_inertia_index(model: pin.Model, link_name: str) -> int:
    """Return the model.inertias index corresponding to a URDF link BODY frame."""
    if not model.existFrame(link_name):
        raise ValueError(f"Link '{link_name}' does not exist in URDF")
    frame_id = model.getFrameId(link_name)
    frame = model.frames[frame_id]
    if frame.type != pin.FrameType.BODY:
        raise ValueError(f"Frame '{link_name}' exists but is not a BODY link frame")
    if not frame.placement.isIdentity():
        raise ValueError(
            f"Link '{link_name}' inertial is collapsed through a fixed transform in "
            'Pinocchio; optimize the moving parent link instead or remove it from '
            'optimized_link_names'
        )
    parent_joint = int(frame.parentJoint)
    if parent_joint < 0 or parent_joint >= len(model.inertias):
        raise ValueError(f"Link '{link_name}' has invalid parent joint index {parent_joint}")
    return parent_joint


def assemble_full_q(
    model: pin.Model,
    active_joint_names: Sequence[str],
    q_active: Sequence[float],
    frozen_joint_positions: Dict[str, float],
) -> np.ndarray:
    """Construct full model q from active CSV positions and configured frozen joints."""
    q_full = pin.neutral(model)

    for joint_name, q_value in zip(active_joint_names, q_active):
        joint_id = model.getJointId(joint_name)
        q_index = model.joints[joint_id].idx_q
        q_full[q_index] = float(q_value)

    for joint_name, q_value in frozen_joint_positions.items():
        joint_id = model.getJointId(joint_name)
        q_index = model.joints[joint_id].idx_q
        q_full[q_index] = float(q_value)

    return q_full


def select_active_tau(
    model: pin.Model,
    tau_full: np.ndarray,
    active_joint_names: Sequence[str],
) -> np.ndarray:
    """Select active joint torque entries using Pinocchio velocity indexes."""
    values = []
    for joint_name in active_joint_names:
        joint_id = model.getJointId(joint_name)
        values.append(float(tau_full[model.joints[joint_id].idx_v]))
    return np.asarray(values, dtype=float)


def compute_active_gravity(
    model: pin.Model,
    data: pin.Data,
    active_joint_names: Sequence[str],
    q_active: Sequence[float],
    frozen_joint_positions: Dict[str, float],
) -> np.ndarray:
    """Compute active joint gravity torque for one active joint posture."""
    q_full = assemble_full_q(
        model,
        active_joint_names,
        q_active,
        frozen_joint_positions,
    )
    tau_full = pin.computeGeneralizedGravity(model, data, q_full)
    return select_active_tau(model, tau_full, active_joint_names)


def snapshot_link_inertials(
    model: pin.Model,
    link_names: Sequence[str],
) -> Dict[str, tuple[float, np.ndarray]]:
    """Read mass and COM for configured links from Pinocchio model inertias."""
    result = {}
    for link_name in link_names:
        inertia = model.inertias[get_link_inertia_index(model, link_name)]
        result[link_name] = (float(inertia.mass), np.asarray(inertia.lever, dtype=float).copy())
    return result


def apply_link_inertials(
    model: pin.Model,
    link_values: Dict[str, tuple[float, np.ndarray]],
) -> None:
    """Update model inertias with supplied mass and COM values."""
    for link_name, (mass, com) in link_values.items():
        inertia = model.inertias[get_link_inertia_index(model, link_name)]
        inertia.mass = float(mass)
        inertia.lever = np.asarray(com, dtype=float)
