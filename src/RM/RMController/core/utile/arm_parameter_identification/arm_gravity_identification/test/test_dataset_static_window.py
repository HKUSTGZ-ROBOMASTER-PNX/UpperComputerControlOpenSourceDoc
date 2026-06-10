import csv

from arm_gravity_identification.dataset import (
    GravityRawDataset,
    load_gravity_csv,
    load_gravity_csvs,
)
from arm_gravity_identification.static_window import extract_static_samples
import numpy as np
import pytest


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(header)
        writer.writerows(rows)


def test_load_gravity_csv_uses_active_joint_order(tmp_path):
    csv_path = tmp_path / 'samples.csv'
    write_csv(
        csv_path,
        [
            'time_sec',
            'stamp_sec',
            'j2/position',
            'j2/velocity',
            'j2/effort',
            'j1/position',
            'j1/velocity',
            'j1/effort',
        ],
        [[0.0, 10.0, 2.0, 0.02, 20.0, 1.0, 0.01, 10.0]],
    )

    dataset = load_gravity_csv(str(csv_path), ['j1', 'j2'])

    assert dataset.sample_count == 1
    np.testing.assert_allclose(dataset.q_active, [[1.0, 2.0]])
    np.testing.assert_allclose(dataset.qdot_active, [[0.01, 0.02]])
    np.testing.assert_allclose(dataset.tau_active, [[10.0, 20.0]])


def test_load_gravity_csv_rejects_missing_column(tmp_path):
    csv_path = tmp_path / 'samples.csv'
    write_csv(csv_path, ['time_sec', 'stamp_sec', 'j1/position', 'j1/velocity'], [[0, 0, 1, 0]])

    with pytest.raises(ValueError, match='Missing required column: j1/effort'):
        load_gravity_csv(str(csv_path), ['j1'])


def test_load_gravity_csv_rejects_nan(tmp_path):
    csv_path = tmp_path / 'samples.csv'
    write_csv(
        csv_path,
        ['time_sec', 'stamp_sec', 'j1/position', 'j1/velocity', 'j1/effort'],
        [[0, 0, 'nan', 0, 1]],
    )

    with pytest.raises(ValueError, match='NaN or Inf'):
        load_gravity_csv(str(csv_path), ['j1'])


def test_load_gravity_csvs_concatenates_multiple_files(tmp_path):
    header = ['time_sec', 'stamp_sec', 'j1/position', 'j1/velocity', 'j1/effort']
    first_path = tmp_path / 'first.csv'
    second_path = tmp_path / 'second.csv'
    write_csv(first_path, header, [[0.0, 10.0, 1.0, 0.01, 100.0]])
    write_csv(second_path, header, [[1.0, 11.0, 2.0, 0.02, 200.0]])

    dataset = load_gravity_csvs([str(first_path), str(second_path)], ['j1'])

    assert dataset.sample_count == 2
    np.testing.assert_allclose(dataset.time_sec, [0.0, 1.0])
    np.testing.assert_allclose(dataset.q_active, [[1.0], [2.0]])
    np.testing.assert_allclose(dataset.tau_active, [[100.0], [200.0]])


def test_extract_static_samples_filters_velocity_without_windows():
    dataset = GravityRawDataset(
        time_sec=np.asarray([0.0, 0.1, 0.2]),
        stamp_sec=np.asarray([10.0, 10.1, 10.2]),
        q_active=np.asarray([[1.0], [2.0], [3.0]]),
        qdot_active=np.asarray([[0.001], [0.1], [0.002]]),
        tau_active=np.asarray([[10.0], [20.0], [30.0]]),
    )

    samples = extract_static_samples(
        dataset,
        static_filter_enabled=True,
        velocity_abs_threshold=0.02,
        static_window_enabled=False,
        min_duration_sec=0.0,
        trim_start_sec=0.0,
        trim_end_sec=0.0,
        max_gap_sec=0.0,
        aggregate='median',
    )

    assert len(samples) == 2
    np.testing.assert_allclose([sample.q_active[0] for sample in samples], [1.0, 3.0])


def test_extract_static_samples_aggregates_trimmed_window():
    dataset = GravityRawDataset(
        time_sec=np.asarray([0.0, 0.1, 0.2, 0.3, 0.4]),
        stamp_sec=np.asarray([10.0, 10.1, 10.2, 10.3, 10.4]),
        q_active=np.asarray([[0.0], [1.0], [2.0], [3.0], [4.0]]),
        qdot_active=np.zeros((5, 1)),
        tau_active=np.asarray([[0.0], [10.0], [20.0], [30.0], [40.0]]),
    )

    samples = extract_static_samples(
        dataset,
        static_filter_enabled=True,
        velocity_abs_threshold=0.02,
        static_window_enabled=True,
        min_duration_sec=0.3,
        trim_start_sec=0.1,
        trim_end_sec=0.1,
        max_gap_sec=0.0,
        aggregate='median',
    )

    assert len(samples) == 1
    assert samples[0].sample_count == 3
    np.testing.assert_allclose(samples[0].q_active, [2.0])
    np.testing.assert_allclose(samples[0].tau_active, [20.0])


def test_extract_static_samples_splits_large_time_gaps():
    dataset = GravityRawDataset(
        time_sec=np.asarray([0.0, 0.1, 0.2, 10.0, 10.1, 10.2]),
        stamp_sec=np.asarray([10.0, 10.1, 10.2, 20.0, 20.1, 20.2]),
        q_active=np.asarray([[1.0], [1.1], [1.2], [2.0], [2.1], [2.2]]),
        qdot_active=np.zeros((6, 1)),
        tau_active=np.asarray([[10.0], [11.0], [12.0], [20.0], [21.0], [22.0]]),
    )

    samples = extract_static_samples(
        dataset,
        static_filter_enabled=True,
        velocity_abs_threshold=0.02,
        static_window_enabled=True,
        min_duration_sec=0.2,
        trim_start_sec=0.0,
        trim_end_sec=0.0,
        max_gap_sec=0.5,
        aggregate='mean',
    )

    assert len(samples) == 2
    np.testing.assert_allclose(samples[0].q_active, [1.1])
    np.testing.assert_allclose(samples[1].q_active, [2.1])
