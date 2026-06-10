"""CSV row helpers for JointState recording."""

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple


POSITION = 'position'
VELOCITY = 'velocity'
EFFORT = 'effort'
PREFIX_COLUMNS = ['time_sec', 'stamp_sec']


@dataclass(frozen=True)
class ExtractionResult:
    """Result of extracting configured JointState fields."""

    values: Optional[List[object]]
    error_reason: str = ''
    missing_interface_reasons: Tuple[str, ...] = ()

    @property
    def ok(self) -> bool:
        """Return true when values were extracted."""
        return self.values is not None


def selected_interfaces(
    record_position: bool,
    record_velocity: bool,
    record_effort: bool,
) -> List[str]:
    """Return enabled JointState interfaces in CSV order."""
    interfaces = []
    if record_position:
        interfaces.append(POSITION)
    if record_velocity:
        interfaces.append(VELOCITY)
    if record_effort:
        interfaces.append(EFFORT)
    return interfaces


def make_csv_header(joint_names: Sequence[str], interfaces: Sequence[str]) -> List[str]:
    """Build the CSV header for the wide table format."""
    header = list(PREFIX_COLUMNS)
    for joint_name in joint_names:
        for interface in interfaces:
            header.append(f'{joint_name}/{interface}')
    return header


def validate_configuration(joint_names: Sequence[str], interfaces: Sequence[str]) -> None:
    """Validate recorder configuration that generate_parameter_library cannot express."""
    if not joint_names:
        raise ValueError("Parameter 'joint_names' must not be empty")

    seen = set()
    for joint_name in joint_names:
        if not joint_name:
            raise ValueError("Parameter 'joint_names' contains an empty joint name")
        if joint_name in seen:
            raise ValueError(
                f"Parameter 'joint_names' contains duplicate joint name: {joint_name}"
            )
        seen.add(joint_name)

    if not interfaces:
        raise ValueError(
            'At least one of record_position, record_velocity, or record_effort must be true'
        )


def stamp_to_seconds(stamp: object) -> float:
    """Convert a ROS builtin_interfaces/Time-like object to floating-point seconds."""
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def is_zero_stamp(stamp: object) -> bool:
    """Return true when a ROS Time stamp is unset."""
    return int(stamp.sec) == 0 and int(stamp.nanosec) == 0


def extract_joint_values(
    msg: object,
    joint_names: Sequence[str],
    interfaces: Sequence[str],
    allow_missing_interfaces: bool,
) -> ExtractionResult:
    """Extract configured joint values from a JointState-like message."""
    name_to_index = {}
    for index, name in enumerate(msg.name):
        if name not in name_to_index:
            name_to_index[name] = index

    missing_joints = [joint_name for joint_name in joint_names if joint_name not in name_to_index]
    if missing_joints:
        return ExtractionResult(
            None,
            'joint_states message is missing joints: ' + ', '.join(missing_joints),
        )

    values = []
    missing_interface_reasons = []
    for joint_name in joint_names:
        joint_index = name_to_index[joint_name]
        for interface in interfaces:
            interface_values = getattr(msg, interface)
            if joint_index >= len(interface_values):
                missing_interface_reason = (
                    f"joint_states message is missing interface '{interface}' "
                    f"for joint '{joint_name}'"
                )
                if not allow_missing_interfaces:
                    return ExtractionResult(None, missing_interface_reason)
                missing_interface_reasons.append(missing_interface_reason)
                values.append('')
                continue
            values.append(interface_values[joint_index])

    return ExtractionResult(values, missing_interface_reasons=tuple(missing_interface_reasons))


def build_csv_row(
    elapsed_sec: float,
    stamp_sec: float,
    values: Sequence[object],
) -> List[object]:
    """Build one CSV row with time columns followed by data values."""
    return [elapsed_sec, stamp_sec, *values]


def get_message_stamp_sec(msg: object, fallback_stamp_sec: float) -> float:
    """Return message header stamp seconds, falling back when the stamp is zero."""
    if is_zero_stamp(msg.header.stamp):
        return fallback_stamp_sec
    return stamp_to_seconds(msg.header.stamp)
