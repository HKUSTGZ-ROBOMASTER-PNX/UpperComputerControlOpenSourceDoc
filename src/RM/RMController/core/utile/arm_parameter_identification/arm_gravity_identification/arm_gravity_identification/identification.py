"""Top-level pure core workflow for URDF gravity identification."""

from dataclasses import dataclass

from arm_gravity_identification.config import IdentificationConfig, validate_config
from arm_gravity_identification.dataset import load_gravity_csvs
from arm_gravity_identification.model_adapter import (
    load_pinocchio_model,
    snapshot_link_inertials,
    validate_model_joints,
    validate_optimized_links,
)
from arm_gravity_identification.optimizer import OptimizationSummary, optimize_gravity_parameters
from arm_gravity_identification.static_window import extract_static_samples, GravityStaticSample
from arm_gravity_identification.urdf_inertial_io import write_urdf_link_inertials


@dataclass(frozen=True)
class IdentificationResult:
    """Artifacts and metrics from one identification run."""

    output_urdf_path: str
    raw_sample_count: int
    static_sample_count: int
    optimized_link_count: int
    optimization: OptimizationSummary


def run_identification(config: IdentificationConfig) -> IdentificationResult:
    """Run CSV loading, static extraction, optimization, and URDF writing."""
    validate_config(config)

    model = load_pinocchio_model(config.input_urdf_path, config.gravity_vector)
    validate_model_joints(model, config.active_joint_names, config.frozen_joint_names)
    validate_optimized_links(model, config.optimized_link_names)

    dataset = load_gravity_csvs(
        config.resolved_input_csv_paths,
        config.active_joint_names,
        config.time_column,
        config.stamp_column,
        config.position_suffix,
        config.velocity_suffix,
        config.effort_suffix,
    )
    samples = extract_static_samples(
        dataset,
        config.static_filter_enabled,
        config.velocity_abs_threshold,
        config.static_window_enabled,
        config.static_window_min_duration_sec,
        config.static_window_trim_start_sec,
        config.static_window_trim_end_sec,
        config.static_window_max_gap_sec,
        config.static_window_aggregate,
    )
    _validate_static_samples(samples, config.min_static_sample_count)

    initial_link_values = snapshot_link_inertials(model, config.optimized_link_names)
    optimization = optimize_gravity_parameters(
        model,
        samples,
        initial_link_values,
        config,
    )
    write_urdf_link_inertials(
        config.input_urdf_path,
        config.output_urdf_path,
        optimization.fitted.link_values,
    )

    return IdentificationResult(
        output_urdf_path=config.output_urdf_path,
        raw_sample_count=dataset.sample_count,
        static_sample_count=len(samples),
        optimized_link_count=len(config.optimized_link_names),
        optimization=optimization,
    )


def _validate_static_samples(
    samples: list[GravityStaticSample],
    min_static_sample_count: int,
) -> None:
    if len(samples) < min_static_sample_count:
        raise ValueError(
            f'Only {len(samples)} static samples remain, '
            f'but min_static_sample_count is {min_static_sample_count}'
        )
