"""Static sample filtering and aggregation."""

from dataclasses import dataclass
from typing import List

from arm_gravity_identification.dataset import GravityRawDataset
import numpy as np


@dataclass(frozen=True)
class GravityStaticSample:
    """One posture-level static sample used by the optimizer."""

    time_start: float
    time_end: float
    q_active: np.ndarray
    tau_active: np.ndarray
    sample_count: int


def extract_static_samples(
    dataset: GravityRawDataset,
    static_filter_enabled: bool,
    velocity_abs_threshold: float,
    static_window_enabled: bool,
    min_duration_sec: float,
    trim_start_sec: float,
    trim_end_sec: float,
    max_gap_sec: float,
    aggregate: str,
) -> List[GravityStaticSample]:
    """Filter raw rows and optionally aggregate consecutive static windows."""
    if aggregate not in ('median', 'mean'):
        raise ValueError("aggregate must be 'median' or 'mean'")

    order = np.argsort(dataset.time_sec, kind='stable')
    time_sec = dataset.time_sec[order]
    q_active = dataset.q_active[order]
    qdot_active = dataset.qdot_active[order]
    tau_active = dataset.tau_active[order]

    if static_filter_enabled:
        static_mask = np.all(np.abs(qdot_active) < velocity_abs_threshold, axis=1)
    else:
        static_mask = np.ones(time_sec.shape[0], dtype=bool)

    if static_window_enabled:
        return _aggregate_static_windows(
            time_sec,
            q_active,
            tau_active,
            static_mask,
            min_duration_sec,
            trim_start_sec,
            trim_end_sec,
            max_gap_sec,
            aggregate,
        )

    samples = []
    for index in np.flatnonzero(static_mask):
        samples.append(
            GravityStaticSample(
                time_start=float(time_sec[index]),
                time_end=float(time_sec[index]),
                q_active=q_active[index].copy(),
                tau_active=tau_active[index].copy(),
                sample_count=1,
            )
        )
    return samples


def _aggregate_static_windows(
    time_sec: np.ndarray,
    q_active: np.ndarray,
    tau_active: np.ndarray,
    static_mask: np.ndarray,
    min_duration_sec: float,
    trim_start_sec: float,
    trim_end_sec: float,
    max_gap_sec: float,
    aggregate: str,
) -> List[GravityStaticSample]:
    samples = []
    start = None
    for index, is_static in enumerate(static_mask):
        gap_break = (
            start is not None
            and is_static
            and _is_gap_break(time_sec, static_mask, index, max_gap_sec)
        )
        if gap_break:
            samples.extend(
                _make_window_sample(
                    time_sec,
                    q_active,
                    tau_active,
                    start,
                    index,
                    min_duration_sec,
                    trim_start_sec,
                    trim_end_sec,
                    aggregate,
                )
            )
            start = index
        if is_static and start is None:
            start = index
        if start is not None and (not is_static or index == len(static_mask) - 1):
            end_exclusive = index if not is_static else index + 1
            samples.extend(
                _make_window_sample(
                    time_sec,
                    q_active,
                    tau_active,
                    start,
                    end_exclusive,
                    min_duration_sec,
                    trim_start_sec,
                    trim_end_sec,
                    aggregate,
                )
            )
            start = None
    return samples


def _is_gap_break(
    time_sec: np.ndarray,
    static_mask: np.ndarray,
    index: int,
    configured_max_gap_sec: float,
) -> bool:
    if index <= 0 or not static_mask[index - 1]:
        return False
    gap = float(time_sec[index] - time_sec[index - 1])
    max_gap_sec = configured_max_gap_sec
    if max_gap_sec <= 0.0:
        max_gap_sec = _estimate_max_gap_sec(time_sec, static_mask)
    return gap > max_gap_sec


def _estimate_max_gap_sec(time_sec: np.ndarray, static_mask: np.ndarray) -> float:
    static_indexes = np.flatnonzero(static_mask)
    if static_indexes.size < 2:
        return float('inf')
    gaps = np.diff(time_sec[static_indexes])
    positive_gaps = gaps[gaps > 0.0]
    if positive_gaps.size == 0:
        return float('inf')
    return float(np.median(positive_gaps) * 5.0)


def _make_window_sample(
    time_sec: np.ndarray,
    q_active: np.ndarray,
    tau_active: np.ndarray,
    start: int,
    end_exclusive: int,
    min_duration_sec: float,
    trim_start_sec: float,
    trim_end_sec: float,
    aggregate: str,
) -> List[GravityStaticSample]:
    if end_exclusive <= start:
        return []

    window_start = float(time_sec[start])
    window_end = float(time_sec[end_exclusive - 1])
    if window_end - window_start + 1.0e-12 < min_duration_sec:
        return []

    trimmed_start_time = window_start + trim_start_sec
    trimmed_end_time = window_end - trim_end_sec
    keep = np.arange(start, end_exclusive)
    keep = keep[(time_sec[keep] >= trimmed_start_time) & (time_sec[keep] <= trimmed_end_time)]
    if keep.size == 0:
        return []

    if aggregate == 'median':
        q_value = np.median(q_active[keep], axis=0)
        tau_value = np.median(tau_active[keep], axis=0)
    else:
        q_value = np.mean(q_active[keep], axis=0)
        tau_value = np.mean(tau_active[keep], axis=0)

    return [
        GravityStaticSample(
            time_start=float(time_sec[keep[0]]),
            time_end=float(time_sec[keep[-1]]),
            q_active=np.asarray(q_value, dtype=float),
            tau_active=np.asarray(tau_value, dtype=float),
            sample_count=int(keep.size),
        )
    ]
