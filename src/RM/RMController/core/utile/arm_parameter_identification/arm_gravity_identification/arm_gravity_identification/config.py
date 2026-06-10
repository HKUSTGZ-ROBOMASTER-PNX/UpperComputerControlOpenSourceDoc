"""Configuration objects for gravity identification core code."""

from dataclasses import dataclass
from typing import Dict, Sequence, Tuple


Vector3 = Tuple[float, float, float]


@dataclass(frozen=True)
class LinkParameterConfig:
    """Optimization bounds and priors for one URDF link."""

    optimize_mass: bool = True
    optimize_com: bool = True
    mass_lower_ratio: float = 0.7
    mass_upper_ratio: float = 1.3
    com_delta_lower_xyz: Vector3 = (-0.03, -0.03, -0.03)
    com_delta_upper_xyz: Vector3 = (0.03, 0.03, 0.03)
    sigma_mass_rel: float = 0.2
    sigma_com_xyz: Vector3 = (0.02, 0.02, 0.02)


@dataclass(frozen=True)
class IdentificationConfig:
    """Complete pure-Python configuration for one identification run."""

    input_csv_path: str
    input_urdf_path: str
    output_urdf_path: str
    active_joint_names: Tuple[str, ...]
    optimized_link_names: Tuple[str, ...]
    link_parameters: Dict[str, LinkParameterConfig]
    input_csv_paths: Tuple[str, ...] = ()
    time_column: str = 'time_sec'
    stamp_column: str = 'stamp_sec'
    position_suffix: str = '/position'
    velocity_suffix: str = '/velocity'
    effort_suffix: str = '/effort'
    frozen_joint_names: Tuple[str, ...] = ()
    frozen_joint_positions: Tuple[float, ...] = ()
    gravity_vector: Vector3 = (0.0, 0.0, -9.81)
    static_filter_enabled: bool = True
    velocity_abs_threshold: float = 0.02
    static_window_enabled: bool = True
    static_window_min_duration_sec: float = 0.3
    static_window_trim_start_sec: float = 0.2
    static_window_trim_end_sec: float = 0.0
    static_window_max_gap_sec: float = 0.0
    static_window_aggregate: str = 'median'
    min_static_sample_count: int = 4
    loss: str = 'soft_l1'
    f_scale: float = 1.0
    max_nfev: int = 300
    ftol: float = 1.0e-8
    xtol: float = 1.0e-8
    gtol: float = 1.0e-8
    torque_scale_auto: bool = True
    min_torque_scale: float = 0.2
    torque_scale: Tuple[float, ...] = ()
    torque_bias_enabled: bool = True
    torque_bias_bound_abs: float = 1.0
    torque_bias_sigma: float = 0.5
    lambda_mass: float = 2.0
    lambda_com: float = 2.0
    lambda_bias: float = 0.2

    @property
    def frozen_joint_map(self) -> Dict[str, float]:
        """Return frozen joint positions keyed by joint name."""
        return dict(zip(self.frozen_joint_names, self.frozen_joint_positions))

    @property
    def resolved_input_csv_paths(self) -> Tuple[str, ...]:
        """Return the effective input CSV list, preserving single-file compatibility."""
        if self.input_csv_paths:
            return self.input_csv_paths
        return (self.input_csv_path,)


def _require_non_empty_unique(values: Sequence[str], parameter_name: str) -> None:
    if not values:
        raise ValueError(f"Parameter '{parameter_name}' must not be empty")

    seen = set()
    for value in values:
        if not value:
            raise ValueError(f"Parameter '{parameter_name}' contains an empty name")
        if value in seen:
            raise ValueError(f"Parameter '{parameter_name}' contains duplicate name: {value}")
        seen.add(value)


def _require_unique(values: Sequence[str], parameter_name: str) -> None:
    seen = set()
    for value in values:
        if not value:
            raise ValueError(f"Parameter '{parameter_name}' contains an empty name")
        if value in seen:
            raise ValueError(f"Parameter '{parameter_name}' contains duplicate name: {value}")
        seen.add(value)


def validate_config(config: IdentificationConfig) -> None:
    """Validate relationships that generated parameter validators cannot express."""
    if not config.input_csv_path and not config.input_csv_paths:
        raise ValueError("Either 'input_csv_path' or 'input_csv_paths' must not be empty")
    _require_unique(config.input_csv_paths, 'input_csv_paths')
    if not config.input_urdf_path:
        raise ValueError("Parameter 'input_urdf_path' must not be empty")
    if not config.output_urdf_path:
        raise ValueError("Parameter 'output_urdf_path' must not be empty")

    _require_non_empty_unique(config.active_joint_names, 'active_joint_names')
    _require_non_empty_unique(config.optimized_link_names, 'optimized_link_names')
    _require_unique(config.frozen_joint_names, 'frozen_joint_names')

    overlap = set(config.active_joint_names).intersection(config.frozen_joint_names)
    if overlap:
        names = ', '.join(sorted(overlap))
        raise ValueError(f'Active and frozen joints overlap: {names}')

    if len(config.frozen_joint_names) != len(config.frozen_joint_positions):
        raise ValueError(
            "Parameters 'frozen_joint_names' and 'frozen_joint_positions' must have "
            'the same length'
        )

    for csv_path in config.resolved_input_csv_paths:
        if not csv_path:
            raise ValueError("Parameter 'input_csv_paths' contains an empty path")

    if config.static_window_aggregate not in ('median', 'mean'):
        raise ValueError("Parameter 'static_window_aggregate' must be 'median' or 'mean'")
    _require_positive('velocity_abs_threshold', config.velocity_abs_threshold)
    _require_nonnegative('static_window_min_duration_sec', config.static_window_min_duration_sec)
    _require_nonnegative('static_window_trim_start_sec', config.static_window_trim_start_sec)
    _require_nonnegative('static_window_trim_end_sec', config.static_window_trim_end_sec)
    _require_nonnegative('static_window_max_gap_sec', config.static_window_max_gap_sec)
    _require_positive_int('min_static_sample_count', config.min_static_sample_count)

    if config.loss not in ('linear', 'soft_l1', 'huber', 'cauchy', 'arctan'):
        raise ValueError("Parameter 'loss' contains an unsupported scipy loss name")
    _require_positive('f_scale', config.f_scale)
    _require_positive_int('max_nfev', config.max_nfev)
    _require_nonnegative('ftol', config.ftol)
    _require_nonnegative('xtol', config.xtol)
    _require_nonnegative('gtol', config.gtol)
    _require_positive('min_torque_scale', config.min_torque_scale)
    _require_nonnegative('torque_bias_bound_abs', config.torque_bias_bound_abs)
    _require_positive('torque_bias_sigma', config.torque_bias_sigma)
    _require_nonnegative('lambda_mass', config.lambda_mass)
    _require_nonnegative('lambda_com', config.lambda_com)
    _require_nonnegative('lambda_bias', config.lambda_bias)

    if not config.torque_scale_auto:
        if len(config.torque_scale) != len(config.active_joint_names):
            raise ValueError(
                "Parameter 'torque_scale' length must match 'active_joint_names' "
                'when torque_scale_auto is false'
            )
        if any(value <= 0.0 for value in config.torque_scale):
            raise ValueError("Parameter 'torque_scale' entries must be positive")

    for link_name in config.optimized_link_names:
        if link_name not in config.link_parameters:
            raise ValueError(f'Missing per-link parameter entry for optimized link: {link_name}')
        link_config = config.link_parameters[link_name]
        if not link_config.optimize_mass and not link_config.optimize_com:
            raise ValueError(f"Link '{link_name}' has both optimize_mass and optimize_com false")
        if link_config.mass_lower_ratio > link_config.mass_upper_ratio:
            raise ValueError(f"Link '{link_name}' mass lower ratio exceeds upper ratio")
        _require_positive(f'{link_name}.mass_lower_ratio', link_config.mass_lower_ratio)
        _require_positive(f'{link_name}.mass_upper_ratio', link_config.mass_upper_ratio)
        _require_positive(f'{link_name}.sigma_mass_rel', link_config.sigma_mass_rel)
        for lower, upper in zip(
            link_config.com_delta_lower_xyz,
            link_config.com_delta_upper_xyz,
        ):
            if lower > upper:
                raise ValueError(f"Link '{link_name}' COM lower bound exceeds upper bound")
        if any(value <= 0.0 for value in link_config.sigma_com_xyz):
            raise ValueError(f"Link '{link_name}' sigma_com_xyz entries must be positive")


def _require_positive(parameter_name: str, value: float) -> None:
    if value <= 0.0:
        raise ValueError(f"Parameter '{parameter_name}' must be positive")


def _require_nonnegative(parameter_name: str, value: float) -> None:
    if value < 0.0:
        raise ValueError(f"Parameter '{parameter_name}' must be nonnegative")


def _require_positive_int(parameter_name: str, value: int) -> None:
    if value <= 0:
        raise ValueError(f"Parameter '{parameter_name}' must be positive")
