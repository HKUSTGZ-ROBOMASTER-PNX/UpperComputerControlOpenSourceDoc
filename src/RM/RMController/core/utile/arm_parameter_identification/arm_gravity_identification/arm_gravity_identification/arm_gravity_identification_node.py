"""ROS2 wrapper for the pure gravity identification core."""

from typing import Iterable

from arm_gravity_identification.arm_gravity_identification_parameters import (
    arm_gravity_identification,
)
from arm_gravity_identification.config import IdentificationConfig, LinkParameterConfig
from arm_gravity_identification.identification import run_identification
import rclpy
from rclpy.node import Node


class ArmGravityIdentificationNode(Node):
    """Load generated parameters, run fitting once, and exit."""

    def __init__(self) -> None:
        super().__init__('arm_gravity_identification')
        self._param_listener = arm_gravity_identification.ParamListener(self)
        self._params = self._param_listener.get_params()

    def run_once(self) -> None:
        """Execute one identification run."""
        config = _config_from_generated_params(self._params)
        self.get_logger().info(
            'Starting gravity identification: csv=%s, urdf=%s, output=%s'
            % (config.input_csv_path, config.input_urdf_path, config.output_urdf_path)
        )
        result = run_identification(config)
        opt = result.optimization
        self.get_logger().info(
            (
                'Gravity identification finished: raw_samples=%d, static_samples=%d, '
                'links=%d, rmse_before=%.6g, rmse_after=%.6g, output=%s'
            )
            % (
                result.raw_sample_count,
                result.static_sample_count,
                result.optimized_link_count,
                opt.rmse_before,
                opt.rmse_after,
                result.output_urdf_path,
            )
        )


def _config_from_generated_params(params) -> IdentificationConfig:
    active_joint_names = _required_names(params.active_joint_names, 'active_joint_names')
    optimized_link_names = _required_names(params.optimized_link_names, 'optimized_link_names')
    frozen_joint_names, frozen_joint_positions = _optional_name_value_pairs(
        params.frozen_joint_names,
        params.frozen_joint_positions,
        'frozen_joint_names',
        'frozen_joint_positions',
    )

    link_parameters = {}
    for link_name in optimized_link_names:
        entry = params.get_entry(link_name)
        link_parameters[link_name] = LinkParameterConfig(
            optimize_mass=bool(entry.optimize_mass),
            optimize_com=bool(entry.optimize_com),
            mass_lower_ratio=float(entry.mass_lower_ratio),
            mass_upper_ratio=float(entry.mass_upper_ratio),
            com_delta_lower_xyz=_tuple3(entry.com_delta_lower_xyz, 'com_delta_lower_xyz'),
            com_delta_upper_xyz=_tuple3(entry.com_delta_upper_xyz, 'com_delta_upper_xyz'),
            sigma_mass_rel=float(entry.sigma_mass_rel),
            sigma_com_xyz=_tuple3(entry.sigma_com_xyz, 'sigma_com_xyz'),
        )

    return IdentificationConfig(
        input_csv_path=params.input_csv_path,
        input_urdf_path=params.input_urdf_path,
        output_urdf_path=params.output_urdf_path,
        input_csv_paths=_optional_string_array(params.input_csv_paths, 'input_csv_paths'),
        active_joint_names=active_joint_names,
        optimized_link_names=optimized_link_names,
        link_parameters=link_parameters,
        time_column=params.time_column,
        stamp_column=params.stamp_column,
        position_suffix=params.position_suffix,
        velocity_suffix=params.velocity_suffix,
        effort_suffix=params.effort_suffix,
        frozen_joint_names=frozen_joint_names,
        frozen_joint_positions=frozen_joint_positions,
        gravity_vector=_tuple3(params.gravity_vector, 'gravity_vector'),
        static_filter_enabled=bool(params.static_filter_enabled),
        velocity_abs_threshold=float(params.velocity_abs_threshold),
        static_window_enabled=bool(params.static_window_enabled),
        static_window_min_duration_sec=float(params.static_window_min_duration_sec),
        static_window_trim_start_sec=float(params.static_window_trim_start_sec),
        static_window_trim_end_sec=float(params.static_window_trim_end_sec),
        static_window_max_gap_sec=float(params.static_window_max_gap_sec),
        static_window_aggregate=params.static_window_aggregate,
        min_static_sample_count=int(params.min_static_sample_count),
        loss=params.loss,
        f_scale=float(params.f_scale),
        max_nfev=int(params.max_nfev),
        ftol=float(params.ftol),
        xtol=float(params.xtol),
        gtol=float(params.gtol),
        torque_scale_auto=bool(params.torque_scale_auto),
        min_torque_scale=float(params.min_torque_scale),
        torque_scale=tuple(float(value) for value in params.torque_scale),
        torque_bias_enabled=bool(params.torque_bias_enabled),
        torque_bias_bound_abs=float(params.torque_bias_bound_abs),
        torque_bias_sigma=float(params.torque_bias_sigma),
        lambda_mass=float(params.lambda_mass),
        lambda_com=float(params.lambda_com),
        lambda_bias=float(params.lambda_bias),
    )


def _tuple3(values: Iterable[float], parameter_name: str) -> tuple[float, float, float]:
    result = tuple(float(value) for value in values)
    if len(result) != 3:
        raise ValueError(f"Parameter '{parameter_name}' must have exactly 3 values")
    return result


def _required_names(values: Iterable[str], parameter_name: str) -> tuple[str, ...]:
    result = tuple(values)
    if result == ('__required__',):
        raise ValueError(f"Parameter '{parameter_name}' must be explicitly set")
    if '__required__' in result:
        raise ValueError(f"Parameter '{parameter_name}' contains reserved value '__required__'")
    if '__none__' in result:
        raise ValueError(f"Parameter '{parameter_name}' contains reserved value '__none__'")
    return result


def _optional_string_array(
    values: Iterable[str],
    parameter_name: str,
) -> tuple[str, ...]:
    result = tuple(values)
    if result == ('__none__',):
        return ()
    if '__required__' in result or '__none__' in result:
        raise ValueError(
            f"Parameter '{parameter_name}' contains reserved sentinel mixed with real values"
        )
    return result


def _optional_name_value_pairs(
    names: Iterable[str],
    values: Iterable[float],
    names_parameter: str,
    values_parameter: str,
) -> tuple[tuple[str, ...], tuple[float, ...]]:
    name_tuple = tuple(names)
    value_tuple = tuple(float(value) for value in values)
    if name_tuple == ('__none__',):
        if value_tuple != (0.0,):
            raise ValueError(
                f"Parameter '{values_parameter}' must stay [0.0] when "
                f"'{names_parameter}' is ['__none__']"
            )
        return (), ()
    if '__required__' in name_tuple or '__none__' in name_tuple:
        raise ValueError(
            f"Parameter '{names_parameter}' contains reserved sentinel mixed with real names"
        )
    return name_tuple, value_tuple


def main(args=None) -> None:
    """Run the arm gravity identification node."""
    rclpy.init(args=args)
    node = None
    try:
        node = ArmGravityIdentificationNode()
        node.run_once()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
