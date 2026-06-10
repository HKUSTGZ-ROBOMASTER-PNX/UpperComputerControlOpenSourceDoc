import csv
from pathlib import Path

from arm_gravity_identification.config import IdentificationConfig, LinkParameterConfig
from arm_gravity_identification.identification import run_identification
from arm_gravity_identification.model_adapter import (
    assemble_full_q,
    compute_active_gravity,
    load_pinocchio_model,
    select_active_tau,
    validate_optimized_links,
)
from arm_gravity_identification.urdf_inertial_io import (
    read_urdf_link_inertials,
    write_urdf_link_inertials,
)
import numpy as np
import pinocchio as pin
import pytest


REPO_ROOT = Path(__file__).resolve().parents[5]
TEST_URDF = REPO_ROOT / 'core/models/test_2joint_model/urdf/test_2joint_model.urdf'


def test_select_active_tau_uses_idx_v_not_joint_order():
    model = load_pinocchio_model(str(TEST_URDF), (0.0, 0.0, -9.81))
    tau_full = np.asarray([11.0, 22.0])

    selected = select_active_tau(model, tau_full, ['j2', 'j1'])

    np.testing.assert_allclose(selected, [22.0, 11.0])


def test_assemble_full_q_uses_configured_joint_order():
    model = load_pinocchio_model(str(TEST_URDF), (0.0, 0.0, -9.81))

    q_full = assemble_full_q(model, ['j2', 'j1'], [2.0, 1.0], {})

    np.testing.assert_allclose(q_full, [1.0, 2.0])


def test_run_identification_improves_synthetic_gravity_fit(tmp_path):
    true_urdf = TEST_URDF
    input_urdf = tmp_path / 'disturbed.urdf'
    output_urdf = tmp_path / 'identified.urdf'
    csv_path = tmp_path / 'samples.csv'

    true_inertials = read_urdf_link_inertials(str(true_urdf), ['j1_Link', 'j2_Link'])
    disturbed = {
        'j1_Link': (
            true_inertials['j1_Link'][0] * 0.82,
            true_inertials['j1_Link'][1] + np.asarray([0.015, -0.01, 0.0]),
        ),
        'j2_Link': (
            true_inertials['j2_Link'][0] * 1.18,
            true_inertials['j2_Link'][1] + np.asarray([-0.012, 0.008, 0.0]),
        ),
    }
    write_urdf_link_inertials(str(true_urdf), str(input_urdf), disturbed)
    _write_synthetic_csv(csv_path, str(true_urdf))

    config = IdentificationConfig(
        input_csv_path=str(csv_path),
        input_urdf_path=str(input_urdf),
        output_urdf_path=str(output_urdf),
        active_joint_names=('j1', 'j2'),
        optimized_link_names=('j1_Link', 'j2_Link'),
        link_parameters={
            'j1_Link': LinkParameterConfig(
                mass_lower_ratio=0.5,
                mass_upper_ratio=1.5,
                com_delta_lower_xyz=(-0.05, -0.05, -0.05),
                com_delta_upper_xyz=(0.05, 0.05, 0.05),
                sigma_mass_rel=0.5,
                sigma_com_xyz=(0.05, 0.05, 0.05),
            ),
            'j2_Link': LinkParameterConfig(
                mass_lower_ratio=0.5,
                mass_upper_ratio=1.5,
                com_delta_lower_xyz=(-0.05, -0.05, -0.05),
                com_delta_upper_xyz=(0.05, 0.05, 0.05),
                sigma_mass_rel=0.5,
                sigma_com_xyz=(0.05, 0.05, 0.05),
            ),
        },
        static_filter_enabled=True,
        velocity_abs_threshold=0.02,
        static_window_enabled=False,
        min_static_sample_count=8,
        torque_bias_enabled=False,
        lambda_mass=0.0,
        lambda_com=0.0,
        max_nfev=120,
    )

    result = run_identification(config)

    assert output_urdf.exists()
    assert result.optimization.rmse_after < result.optimization.rmse_before * 0.2
    assert _rmse_for_csv(str(output_urdf), csv_path) < result.optimization.rmse_before * 0.2


def test_validate_optimized_links_rejects_fixed_child_link(tmp_path):
    urdf_path = tmp_path / 'fixed_child.urdf'
    urdf_path.write_text(
        """<?xml version="1.0"?>
<robot name="fixed_child">
  <link name="base"/>
  <link name="link1">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="1"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>
    </inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="link1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <link name="fixed_child">
    <inertial>
      <origin xyz="0.1 0 0" rpy="0 0 0"/>
      <mass value="2"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>
    </inertial>
  </link>
  <joint name="fixed_joint" type="fixed">
    <parent link="link1"/>
    <child link="fixed_child"/>
    <origin xyz="0.2 0 0" rpy="0 0 0"/>
  </joint>
</robot>
"""
    )
    model = load_pinocchio_model(str(urdf_path), (0.0, 0.0, -9.81))

    with pytest.raises(ValueError, match='fixed transform'):
        validate_optimized_links(model, ['fixed_child'])


def _write_synthetic_csv(csv_path: Path, urdf_path: str) -> None:
    model = pin.buildModelFromUrdf(urdf_path)
    data = model.createData()
    q_samples = [
        (-1.0, -0.8),
        (-0.8, 0.3),
        (-0.6, 1.0),
        (-0.2, -0.5),
        (0.0, 0.8),
        (0.3, -1.1),
        (0.5, 0.2),
        (0.8, 1.2),
        (1.0, -0.2),
        (1.2, 0.7),
        (1.4, -1.0),
        (1.6, 0.4),
    ]
    with open(csv_path, 'w', newline='') as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(
            [
                'time_sec',
                'stamp_sec',
                'j1/position',
                'j1/velocity',
                'j1/effort',
                'j2/position',
                'j2/velocity',
                'j2/effort',
            ]
        )
        for index, q_values in enumerate(q_samples):
            q = np.asarray(q_values, dtype=float)
            tau = pin.computeGeneralizedGravity(model, data, q)
            writer.writerow(
                [
                    float(index),
                    1000.0 + float(index),
                    q[0],
                    0.0,
                    tau[0],
                    q[1],
                    0.0,
                    tau[1],
                ]
            )


def _rmse_for_csv(urdf_path: str, csv_path: Path) -> float:
    model = load_pinocchio_model(urdf_path, (0.0, 0.0, -9.81))
    data = model.createData()
    errors = []
    with open(csv_path, newline='') as csv_file:
        reader = csv.DictReader(csv_file)
        for row in reader:
            q_active = np.asarray(
                [float(row['j1/position']), float(row['j2/position'])],
                dtype=float,
            )
            tau = np.asarray(
                [float(row['j1/effort']), float(row['j2/effort'])],
                dtype=float,
            )
            pred = compute_active_gravity(model, data, ['j1', 'j2'], q_active, {})
            errors.append(pred - tau)
    return float(np.sqrt(np.mean(np.square(np.asarray(errors, dtype=float)))))
