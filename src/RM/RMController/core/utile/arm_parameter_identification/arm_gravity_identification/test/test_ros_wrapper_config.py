import sys
from types import ModuleType
from types import SimpleNamespace

import pytest


def setup_module():
    fake_module = ModuleType('arm_gravity_identification.arm_gravity_identification_parameters')
    fake_module.arm_gravity_identification = SimpleNamespace(ParamListener=object)
    sys.modules[fake_module.__name__] = fake_module


def test_wrapper_rejects_missing_required_names():
    from arm_gravity_identification.arm_gravity_identification_node import (  # noqa: WPS433
        _config_from_generated_params,
    )

    params = make_params(
        active_joint_names=['__required__'],
        optimized_link_names=['link1'],
    )

    with pytest.raises(ValueError, match='active_joint_names'):
        _config_from_generated_params(params)


def test_wrapper_converts_none_frozen_sentinel_to_empty_config():
    from arm_gravity_identification.arm_gravity_identification_node import (  # noqa: WPS433
        _config_from_generated_params,
    )

    config = _config_from_generated_params(make_params())

    assert config.frozen_joint_names == ()
    assert config.frozen_joint_positions == ()
    assert config.active_joint_names == ('j1',)
    assert config.optimized_link_names == ('link1',)
    assert config.input_csv_paths == ()


def test_wrapper_converts_multiple_input_csv_paths():
    from arm_gravity_identification.arm_gravity_identification_node import (  # noqa: WPS433
        _config_from_generated_params,
    )

    config = _config_from_generated_params(
        make_params(input_csv_paths=['/tmp/a.csv', '/tmp/b.csv'])
    )

    assert config.resolved_input_csv_paths == ('/tmp/a.csv', '/tmp/b.csv')


def make_params(**overrides):
    link_entry = SimpleNamespace(
        optimize_mass=True,
        optimize_com=True,
        mass_lower_ratio=0.7,
        mass_upper_ratio=1.3,
        com_delta_lower_xyz=[-0.03, -0.03, -0.03],
        com_delta_upper_xyz=[0.03, 0.03, 0.03],
        sigma_mass_rel=0.2,
        sigma_com_xyz=[0.02, 0.02, 0.02],
    )
    values = {
        'input_csv_path': '/tmp/in.csv',
        'input_csv_paths': ['__none__'],
        'input_urdf_path': '/tmp/in.urdf',
        'output_urdf_path': '/tmp/out.urdf',
        'time_column': 'time_sec',
        'stamp_column': 'stamp_sec',
        'position_suffix': '/position',
        'velocity_suffix': '/velocity',
        'effort_suffix': '/effort',
        'active_joint_names': ['j1'],
        'frozen_joint_names': ['__none__'],
        'frozen_joint_positions': [0.0],
        'optimized_link_names': ['link1'],
        'gravity_vector': [0.0, 0.0, -9.81],
        'static_filter_enabled': True,
        'velocity_abs_threshold': 0.02,
        'static_window_enabled': True,
        'static_window_min_duration_sec': 0.3,
        'static_window_trim_start_sec': 0.2,
        'static_window_trim_end_sec': 0.0,
        'static_window_max_gap_sec': 0.0,
        'static_window_aggregate': 'median',
        'min_static_sample_count': 4,
        'loss': 'soft_l1',
        'f_scale': 1.0,
        'max_nfev': 300,
        'ftol': 1.0e-8,
        'xtol': 1.0e-8,
        'gtol': 1.0e-8,
        'torque_scale_auto': True,
        'min_torque_scale': 0.2,
        'torque_scale': [1.0],
        'torque_bias_enabled': True,
        'torque_bias_bound_abs': 1.0,
        'torque_bias_sigma': 0.5,
        'lambda_mass': 2.0,
        'lambda_com': 2.0,
        'lambda_bias': 0.2,
    }
    values.update(overrides)

    def get_entry(name):
        assert name == 'link1'
        return link_entry

    params = SimpleNamespace(**values)
    params.get_entry = get_entry
    return params
