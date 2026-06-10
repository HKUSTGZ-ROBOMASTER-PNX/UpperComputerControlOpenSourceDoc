"""Bounded least-squares optimizer for URDF gravity parameters."""

from dataclasses import dataclass
from typing import Dict, List, Sequence

from arm_gravity_identification.config import IdentificationConfig
from arm_gravity_identification.model_adapter import (
    apply_link_inertials,
    compute_active_gravity,
)
from arm_gravity_identification.static_window import GravityStaticSample
import numpy as np
import pinocchio as pin
from scipy.optimize import least_squares, OptimizeResult


@dataclass(frozen=True)
class FittedParameters:
    """Decoded optimizer result."""

    link_values: Dict[str, tuple[float, np.ndarray]]
    torque_bias: np.ndarray


@dataclass(frozen=True)
class OptimizationSummary:
    """Result object for gravity parameter optimization."""

    fitted: FittedParameters
    scipy_result: OptimizeResult
    torque_scale: np.ndarray
    rmse_before: float
    rmse_after: float


@dataclass(frozen=True)
class _VariableLayout:
    link_names: tuple[str, ...]
    mass_indices: Dict[str, int]
    com_indices: Dict[str, tuple[int, int, int]]
    bias_start: int
    size: int


def optimize_gravity_parameters(
    model: pin.Model,
    samples: Sequence[GravityStaticSample],
    initial_link_values: Dict[str, tuple[float, np.ndarray]],
    config: IdentificationConfig,
) -> OptimizationSummary:
    """Fit link mass and COM values against static active joint efforts."""
    if not samples:
        raise ValueError('No static samples are available for optimization')

    layout = _build_variable_layout(config)
    x0, lower_bounds, upper_bounds = _build_initial_vector_and_bounds(
        layout,
        initial_link_values,
        config,
    )
    torque_scale = _compute_torque_scale(samples, config)
    frozen_joint_map = config.frozen_joint_map

    model_data = model.createData()
    before_errors = _compute_errors(
        model,
        model_data,
        samples,
        config.active_joint_names,
        frozen_joint_map,
        np.zeros(len(config.active_joint_names), dtype=float),
    )
    rmse_before = _rmse(before_errors)

    def residual(x_values: np.ndarray) -> np.ndarray:
        fitted = _decode_variables(layout, x_values, initial_link_values, config)
        apply_link_inertials(model, fitted.link_values)
        residuals: List[float] = []

        for sample in samples:
            tau_pred = compute_active_gravity(
                model,
                model_data,
                config.active_joint_names,
                sample.q_active,
                frozen_joint_map,
            )
            if config.torque_bias_enabled:
                tau_pred = tau_pred + fitted.torque_bias
            residuals.extend(((tau_pred - sample.tau_active) / torque_scale).tolist())

        _append_regularization_residuals(
            residuals,
            fitted,
            initial_link_values,
            config,
        )
        return np.asarray(residuals, dtype=float)

    result = least_squares(
        residual,
        x0,
        bounds=(lower_bounds, upper_bounds),
        method='trf',
        loss=config.loss,
        f_scale=config.f_scale,
        x_scale='jac',
        max_nfev=config.max_nfev,
        ftol=config.ftol,
        xtol=config.xtol,
        gtol=config.gtol,
    )

    fitted = _decode_variables(layout, result.x, initial_link_values, config)
    apply_link_inertials(model, fitted.link_values)
    after_errors = _compute_errors(
        model,
        model.createData(),
        samples,
        config.active_joint_names,
        frozen_joint_map,
        fitted.torque_bias if config.torque_bias_enabled else np.zeros_like(fitted.torque_bias),
    )

    return OptimizationSummary(
        fitted=fitted,
        scipy_result=result,
        torque_scale=torque_scale,
        rmse_before=rmse_before,
        rmse_after=_rmse(after_errors),
    )


def _build_variable_layout(config: IdentificationConfig) -> _VariableLayout:
    mass_indices: Dict[str, int] = {}
    com_indices: Dict[str, tuple[int, int, int]] = {}
    index = 0
    for link_name in config.optimized_link_names:
        link_config = config.link_parameters[link_name]
        if link_config.optimize_mass:
            mass_indices[link_name] = index
            index += 1
        if link_config.optimize_com:
            com_indices[link_name] = (index, index + 1, index + 2)
            index += 3

    bias_start = index
    if config.torque_bias_enabled:
        index += len(config.active_joint_names)

    return _VariableLayout(
        link_names=tuple(config.optimized_link_names),
        mass_indices=mass_indices,
        com_indices=com_indices,
        bias_start=bias_start,
        size=index,
    )


def _build_initial_vector_and_bounds(
    layout: _VariableLayout,
    initial_link_values: Dict[str, tuple[float, np.ndarray]],
    config: IdentificationConfig,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    x0 = np.zeros(layout.size, dtype=float)
    lower = np.zeros(layout.size, dtype=float)
    upper = np.zeros(layout.size, dtype=float)

    for link_name in layout.link_names:
        mass0, _ = initial_link_values[link_name]
        link_config = config.link_parameters[link_name]

        if link_name in layout.mass_indices:
            index = layout.mass_indices[link_name]
            x0[index] = mass0
            lower[index] = mass0 * link_config.mass_lower_ratio
            upper[index] = mass0 * link_config.mass_upper_ratio

        if link_name in layout.com_indices:
            indexes = layout.com_indices[link_name]
            x0[list(indexes)] = 0.0
            lower[list(indexes)] = np.asarray(link_config.com_delta_lower_xyz, dtype=float)
            upper[list(indexes)] = np.asarray(link_config.com_delta_upper_xyz, dtype=float)

    if config.torque_bias_enabled:
        bias_slice = slice(layout.bias_start, layout.bias_start + len(config.active_joint_names))
        x0[bias_slice] = 0.0
        lower[bias_slice] = -config.torque_bias_bound_abs
        upper[bias_slice] = config.torque_bias_bound_abs

    if np.any(lower > upper):
        raise ValueError('At least one optimizer lower bound exceeds its upper bound')
    return x0, lower, upper


def _decode_variables(
    layout: _VariableLayout,
    x_values: np.ndarray,
    initial_link_values: Dict[str, tuple[float, np.ndarray]],
    config: IdentificationConfig,
) -> FittedParameters:
    link_values = {}
    for link_name in layout.link_names:
        mass0, com0 = initial_link_values[link_name]
        mass = mass0
        com = com0.copy()
        if link_name in layout.mass_indices:
            mass = float(x_values[layout.mass_indices[link_name]])
        if link_name in layout.com_indices:
            indexes = layout.com_indices[link_name]
            com = com0 + x_values[list(indexes)]
        link_values[link_name] = (mass, np.asarray(com, dtype=float))

    if config.torque_bias_enabled:
        end = layout.bias_start + len(config.active_joint_names)
        torque_bias = np.asarray(x_values[layout.bias_start:end], dtype=float).copy()
    else:
        torque_bias = np.zeros(len(config.active_joint_names), dtype=float)

    return FittedParameters(link_values=link_values, torque_bias=torque_bias)


def _compute_torque_scale(
    samples: Sequence[GravityStaticSample],
    config: IdentificationConfig,
) -> np.ndarray:
    if config.torque_scale_auto:
        tau = np.asarray([sample.tau_active for sample in samples], dtype=float)
        scale = np.std(tau, axis=0)
        return np.maximum(scale, config.min_torque_scale)

    return np.asarray(config.torque_scale, dtype=float)


def _append_regularization_residuals(
    residuals: List[float],
    fitted: FittedParameters,
    initial_link_values: Dict[str, tuple[float, np.ndarray]],
    config: IdentificationConfig,
) -> None:
    sqrt_lambda_mass = np.sqrt(config.lambda_mass)
    sqrt_lambda_com = np.sqrt(config.lambda_com)
    sqrt_lambda_bias = np.sqrt(config.lambda_bias)

    for link_name in config.optimized_link_names:
        link_config = config.link_parameters[link_name]
        mass0, com0 = initial_link_values[link_name]
        mass, com = fitted.link_values[link_name]
        if link_config.optimize_mass and config.lambda_mass > 0.0:
            residuals.append(
                float(sqrt_lambda_mass * (mass - mass0) / (link_config.sigma_mass_rel * mass0))
            )
        if link_config.optimize_com and config.lambda_com > 0.0:
            sigma_com = np.asarray(link_config.sigma_com_xyz, dtype=float)
            residuals.extend((sqrt_lambda_com * (com - com0) / sigma_com).tolist())

    if config.torque_bias_enabled and config.lambda_bias > 0.0:
        bias_residuals = sqrt_lambda_bias * fitted.torque_bias / config.torque_bias_sigma
        residuals.extend(bias_residuals.tolist())


def _compute_errors(
    model: pin.Model,
    data: pin.Data,
    samples: Sequence[GravityStaticSample],
    active_joint_names: Sequence[str],
    frozen_joint_map: Dict[str, float],
    torque_bias: np.ndarray,
) -> np.ndarray:
    errors = []
    for sample in samples:
        tau_pred = compute_active_gravity(
            model,
            data,
            active_joint_names,
            sample.q_active,
            frozen_joint_map,
        )
        errors.append(tau_pred + torque_bias - sample.tau_active)
    return np.asarray(errors, dtype=float)


def _rmse(errors: np.ndarray) -> float:
    if errors.size == 0:
        return 0.0
    return float(np.sqrt(np.mean(np.square(errors))))
