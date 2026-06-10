from types import SimpleNamespace

from arm_data_recorder.recording import (
    build_csv_row,
    EFFORT,
    extract_joint_values,
    get_message_stamp_sec,
    make_csv_header,
    POSITION,
    selected_interfaces,
    validate_configuration,
    VELOCITY,
)
import pytest


def make_msg(names, positions=None, velocities=None, efforts=None, stamp_sec=0, stamp_nanosec=0):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp_sec, nanosec=stamp_nanosec)),
        name=list(names),
        position=list(positions or []),
        velocity=list(velocities or []),
        effort=list(efforts or []),
    )


def test_selected_interfaces_preserves_csv_order():
    assert selected_interfaces(True, True, True) == [POSITION, VELOCITY, EFFORT]
    assert selected_interfaces(True, False, True) == [POSITION, EFFORT]


def test_validate_configuration_rejects_empty_joint_names():
    with pytest.raises(ValueError, match='joint_names'):
        validate_configuration([], [POSITION])


def test_validate_configuration_rejects_duplicate_joint_names():
    with pytest.raises(ValueError, match='duplicate'):
        validate_configuration(['joint1', 'joint1'], [POSITION])


def test_validate_configuration_rejects_no_recorded_interfaces():
    with pytest.raises(ValueError, match='At least one'):
        validate_configuration(['joint1'], [])


def test_make_csv_header_uses_wide_table_format():
    assert make_csv_header(['joint1', 'joint2'], [POSITION, VELOCITY]) == [
        'time_sec',
        'stamp_sec',
        'joint1/position',
        'joint1/velocity',
        'joint2/position',
        'joint2/velocity',
    ]


def test_extract_joint_values_in_requested_joint_order():
    msg = make_msg(
        ['joint2', 'joint1'],
        positions=[2.0, 1.0],
        velocities=[20.0, 10.0],
        efforts=[200.0, 100.0],
    )

    result = extract_joint_values(
        msg,
        ['joint1', 'joint2'],
        [POSITION, VELOCITY, EFFORT],
        allow_missing_interfaces=False,
    )

    assert result.ok
    assert result.values == [1.0, 10.0, 100.0, 2.0, 20.0, 200.0]


def test_extract_joint_values_drops_missing_joint():
    msg = make_msg(['joint1'], positions=[1.0], velocities=[10.0], efforts=[100.0])

    result = extract_joint_values(
        msg,
        ['joint1', 'joint2'],
        [POSITION],
        allow_missing_interfaces=True,
    )

    assert not result.ok
    assert 'joint2' in result.error_reason


def test_extract_joint_values_writes_empty_missing_interfaces_when_allowed():
    msg = make_msg(['joint1', 'joint2'], positions=[1.0, 2.0], velocities=[10.0])

    result = extract_joint_values(
        msg,
        ['joint1', 'joint2'],
        [POSITION, VELOCITY, EFFORT],
        allow_missing_interfaces=True,
    )

    assert result.ok
    assert result.values == [1.0, 10.0, '', 2.0, '', '']
    assert result.missing_interface_reasons == (
        "joint_states message is missing interface 'effort' for joint 'joint1'",
        "joint_states message is missing interface 'velocity' for joint 'joint2'",
        "joint_states message is missing interface 'effort' for joint 'joint2'",
    )


def test_extract_joint_values_drops_missing_interfaces_when_disallowed():
    msg = make_msg(['joint1', 'joint2'], positions=[1.0, 2.0], velocities=[10.0])

    result = extract_joint_values(
        msg,
        ['joint1', 'joint2'],
        [POSITION, VELOCITY],
        allow_missing_interfaces=False,
    )

    assert not result.ok
    assert "interface 'velocity'" in result.error_reason
    assert "joint 'joint2'" in result.error_reason


def test_build_csv_row_adds_time_prefix_columns():
    assert build_csv_row(1.25, 10.5, [1.0, '', 3.0]) == [1.25, 10.5, 1.0, '', 3.0]


def test_get_message_stamp_sec_uses_header_stamp_when_present():
    msg = make_msg(['joint1'], stamp_sec=12, stamp_nanosec=500000000)

    assert get_message_stamp_sec(msg, fallback_stamp_sec=2.0) == 12.5


def test_get_message_stamp_sec_uses_fallback_for_zero_stamp():
    msg = make_msg(['joint1'])

    assert get_message_stamp_sec(msg, fallback_stamp_sec=2.0) == 2.0
