"""CSV dataset loading for static gravity identification."""

import csv
from dataclasses import dataclass
from typing import Sequence

import numpy as np


@dataclass(frozen=True)
class GravityRawDataset:
    """Raw per-row CSV samples for active joints."""

    time_sec: np.ndarray
    stamp_sec: np.ndarray
    q_active: np.ndarray
    qdot_active: np.ndarray
    tau_active: np.ndarray

    @property
    def sample_count(self) -> int:
        """Return the number of rows."""
        return int(self.time_sec.shape[0])


def _required_columns(
    active_joint_names: Sequence[str],
    time_column: str,
    stamp_column: str,
    position_suffix: str,
    velocity_suffix: str,
    effort_suffix: str,
) -> list[str]:
    columns = [time_column, stamp_column]
    for joint_name in active_joint_names:
        columns.extend(
            [
                f'{joint_name}{position_suffix}',
                f'{joint_name}{velocity_suffix}',
                f'{joint_name}{effort_suffix}',
            ]
        )
    return columns


def load_gravity_csv(
    csv_path: str,
    active_joint_names: Sequence[str],
    time_column: str = 'time_sec',
    stamp_column: str = 'stamp_sec',
    position_suffix: str = '/position',
    velocity_suffix: str = '/velocity',
    effort_suffix: str = '/effort',
) -> GravityRawDataset:
    """Load active joint position, velocity, and effort arrays from a wide CSV file."""
    required = _required_columns(
        active_joint_names,
        time_column,
        stamp_column,
        position_suffix,
        velocity_suffix,
        effort_suffix,
    )

    with open(csv_path, newline='') as csv_file:
        reader = csv.DictReader(csv_file)
        if reader.fieldnames is None:
            raise ValueError(f'CSV file has no header: {csv_path}')
        for column in required:
            if column not in reader.fieldnames:
                raise ValueError(f'Missing required column: {column}')

        time_values = []
        stamp_values = []
        q_rows = []
        qdot_rows = []
        tau_rows = []
        for row_index, row in enumerate(reader, start=2):
            try:
                time_values.append(float(row[time_column]))
                stamp_values.append(float(row[stamp_column]))
                q_rows.append(
                    [float(row[f'{name}{position_suffix}']) for name in active_joint_names]
                )
                qdot_rows.append(
                    [float(row[f'{name}{velocity_suffix}']) for name in active_joint_names]
                )
                tau_rows.append(
                    [float(row[f'{name}{effort_suffix}']) for name in active_joint_names]
                )
            except ValueError as exc:
                raise ValueError(f'CSV row {row_index} contains a non-numeric value') from exc

    dataset = GravityRawDataset(
        time_sec=np.asarray(time_values, dtype=float),
        stamp_sec=np.asarray(stamp_values, dtype=float),
        q_active=np.asarray(q_rows, dtype=float),
        qdot_active=np.asarray(qdot_rows, dtype=float),
        tau_active=np.asarray(tau_rows, dtype=float),
    )
    _validate_dataset_arrays(dataset, len(active_joint_names), csv_path)
    return dataset


def load_gravity_csvs(
    csv_paths: Sequence[str],
    active_joint_names: Sequence[str],
    time_column: str = 'time_sec',
    stamp_column: str = 'stamp_sec',
    position_suffix: str = '/position',
    velocity_suffix: str = '/velocity',
    effort_suffix: str = '/effort',
) -> GravityRawDataset:
    """Load and concatenate multiple CSV files with the same active joint schema."""
    if not csv_paths:
        raise ValueError('At least one CSV path is required')

    datasets = [
        load_gravity_csv(
            csv_path,
            active_joint_names,
            time_column,
            stamp_column,
            position_suffix,
            velocity_suffix,
            effort_suffix,
        )
        for csv_path in csv_paths
    ]
    if len(datasets) == 1:
        return datasets[0]

    dataset = GravityRawDataset(
        time_sec=np.concatenate([item.time_sec for item in datasets]),
        stamp_sec=np.concatenate([item.stamp_sec for item in datasets]),
        q_active=np.concatenate([item.q_active for item in datasets], axis=0),
        qdot_active=np.concatenate([item.qdot_active for item in datasets], axis=0),
        tau_active=np.concatenate([item.tau_active for item in datasets], axis=0),
    )
    _validate_dataset_arrays(dataset, len(active_joint_names), ', '.join(csv_paths))
    return dataset


def _validate_dataset_arrays(
    dataset: GravityRawDataset,
    active_joint_count: int,
    csv_path: str,
) -> None:
    if dataset.sample_count == 0:
        raise ValueError(f'CSV file contains no data rows: {csv_path}')

    expected_shape = (dataset.sample_count, active_joint_count)
    if dataset.q_active.shape != expected_shape:
        raise ValueError(
            f'Position array shape is {dataset.q_active.shape}, expected {expected_shape}'
        )
    if dataset.qdot_active.shape != expected_shape:
        raise ValueError(
            f'Velocity array shape is {dataset.qdot_active.shape}, expected {expected_shape}'
        )
    if dataset.tau_active.shape != expected_shape:
        raise ValueError(
            f'Effort array shape is {dataset.tau_active.shape}, expected {expected_shape}'
        )

    arrays = [
        ('time_sec', dataset.time_sec),
        ('stamp_sec', dataset.stamp_sec),
        ('q_active', dataset.q_active),
        ('qdot_active', dataset.qdot_active),
        ('tau_active', dataset.tau_active),
    ]
    for name, values in arrays:
        if not np.all(np.isfinite(values)):
            raise ValueError(f'CSV contains NaN or Inf in {name}')
