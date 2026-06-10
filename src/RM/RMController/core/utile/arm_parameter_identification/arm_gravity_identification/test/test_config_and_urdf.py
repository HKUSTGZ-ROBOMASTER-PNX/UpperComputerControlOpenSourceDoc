import xml.etree.ElementTree as ET

from arm_gravity_identification.config import (
    IdentificationConfig,
    LinkParameterConfig,
    validate_config,
)
from arm_gravity_identification.urdf_inertial_io import (
    read_urdf_link_inertials,
    write_urdf_link_inertials,
)
import numpy as np
import pytest


URDF = """<?xml version="1.0"?>
<robot name="test">
  <link name="base_link"/>
  <link name="link1">
    <inertial>
      <origin xyz="0.1 0.2 0.3" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>
    </inertial>
  </link>
  <link name="link2">
    <inertial>
      <origin xyz="0.4 0.5 0.6" rpy="0 0 0"/>
      <mass value="2.0"/>
      <inertia ixx="2" ixy="0" ixz="0" iyy="2" iyz="0" izz="2"/>
    </inertial>
  </link>
</robot>
"""


def make_config(**overrides):
    values = {
        'input_csv_path': '/tmp/in.csv',
        'input_urdf_path': '/tmp/in.urdf',
        'output_urdf_path': '/tmp/out.urdf',
        'active_joint_names': ('j1',),
        'optimized_link_names': ('link1',),
        'frozen_joint_names': (),
        'frozen_joint_positions': (),
        'link_parameters': {'link1': LinkParameterConfig()},
    }
    values.update(overrides)
    return IdentificationConfig(**values)


def test_validate_config_rejects_active_frozen_overlap():
    config = make_config(frozen_joint_names=('j1',), frozen_joint_positions=(0.0,))

    with pytest.raises(ValueError, match='overlap'):
        validate_config(config)


def test_validate_config_rejects_frozen_length_mismatch():
    config = make_config(frozen_joint_names=('tail',), frozen_joint_positions=())

    with pytest.raises(ValueError, match='same length'):
        validate_config(config)


def test_validate_config_rejects_missing_link_parameter():
    config = make_config(optimized_link_names=('missing',))

    with pytest.raises(ValueError, match='Missing per-link'):
        validate_config(config)


def test_urdf_read_write_only_updates_target_link(tmp_path):
    input_path = tmp_path / 'input.urdf'
    output_path = tmp_path / 'output.urdf'
    input_path.write_text(URDF)

    inertials = read_urdf_link_inertials(str(input_path), ['link1'])
    assert inertials['link1'][0] == 1.0
    np.testing.assert_allclose(inertials['link1'][1], [0.1, 0.2, 0.3])

    write_urdf_link_inertials(
        str(input_path),
        str(output_path),
        {'link1': (1.5, np.asarray([0.7, 0.8, 0.9]))},
    )
    root = ET.parse(output_path).getroot()
    link1 = root.find("./link[@name='link1']")
    link2 = root.find("./link[@name='link2']")

    assert link1.find('inertial/mass').get('value') == '1.5'
    assert link1.find('inertial/origin').get('xyz') == '0.7 0.8 0.9'
    assert link2.find('inertial/mass').get('value') == '2.0'
    assert link2.find('inertial/origin').get('xyz') == '0.4 0.5 0.6'
