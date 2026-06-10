"""ROS node that records selected JointState fields to CSV."""

import csv
from pathlib import Path
import threading
import time
from typing import Optional

from arm_data_recorder.arm_data_recorder_parameters import arm_data_recorder
from arm_data_recorder.recording import (
    build_csv_row,
    extract_joint_values,
    get_message_stamp_sec,
    make_csv_header,
    selected_interfaces,
    stamp_to_seconds,
    validate_configuration,
)
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class ArmDataRecorderNode(Node):
    """Record selected fields from the latest JointState message to CSV."""

    def __init__(self) -> None:
        super().__init__('arm_data_recorder')

        self._param_listener = arm_data_recorder.ParamListener(self)
        self._params = self._param_listener.get_params()
        self._interfaces = selected_interfaces(
            self._params.record_position,
            self._params.record_velocity,
            self._params.record_effort,
        )
        validate_configuration(self._params.joint_names, self._interfaces)

        self._lock = threading.Lock()
        self._latest_msg: Optional[JointState] = None
        self._latest_receive_stamp_sec = 0.0
        self._latest_sequence = 0
        self._last_processed_sequence = 0
        self._start_monotonic_sec = time.monotonic()
        self._csv_file = None
        self._csv_writer = None

        self._open_csv()

        self._subscription = self.create_subscription(
            JointState,
            self._params.joint_state_topic,
            self._joint_state_callback,
            qos_profile_sensor_data,
        )
        self._timer = self.create_timer(1.0 / self._params.record_rate, self._timer_callback)

        self.get_logger().info(
            'ArmDataRecorder started: topic=%s, joints=%d, rate=%.3f Hz, output=%s'
            % (
                self._params.joint_state_topic,
                len(self._params.joint_names),
                self._params.record_rate,
                self._params.output_csv_path,
            )
        )

    def destroy_node(self) -> bool:
        """Close the CSV file before destroying ROS interfaces."""
        self.close()
        return super().destroy_node()

    def close(self) -> None:
        """Flush and close the CSV file if it is open."""
        if self._csv_file is None:
            return
        self._csv_file.flush()
        self._csv_file.close()
        self._csv_file = None
        self._csv_writer = None

    def _open_csv(self) -> None:
        if not self._params.output_csv_path:
            raise ValueError("Parameter 'output_csv_path' must not be empty")

        output_path = Path(self._params.output_csv_path)

        output_path.parent.mkdir(parents=True, exist_ok=True)
        self._csv_file = output_path.open('w', newline='')
        self._csv_writer = csv.writer(self._csv_file)
        self._csv_writer.writerow(make_csv_header(self._params.joint_names, self._interfaces))
        self._csv_file.flush()

    def _joint_state_callback(self, msg: JointState) -> None:
        receive_stamp_sec = stamp_to_seconds(self.get_clock().now().to_msg())
        with self._lock:
            self._latest_msg = msg
            self._latest_receive_stamp_sec = receive_stamp_sec
            self._latest_sequence += 1

    def _timer_callback(self) -> None:
        with self._lock:
            msg = self._latest_msg
            receive_stamp_sec = self._latest_receive_stamp_sec
            latest_sequence = self._latest_sequence

        if msg is None:
            self.get_logger().warn(
                'No JointState message received yet; skipping CSV sample',
                throttle_duration_sec=2.0,
            )
            return

        if latest_sequence == self._last_processed_sequence:
            return
        self._last_processed_sequence = latest_sequence

        extraction = extract_joint_values(
            msg,
            self._params.joint_names,
            self._interfaces,
            self._params.allow_missing_interfaces,
        )
        if not extraction.ok:
            self.get_logger().warn(
                f'Drop sample: {extraction.error_reason}',
                throttle_duration_sec=2.0,
            )
            return

        if extraction.missing_interface_reasons:
            self.get_logger().warn(
                'Write empty CSV fields: ' + '; '.join(extraction.missing_interface_reasons),
                throttle_duration_sec=2.0,
            )

        elapsed_sec = time.monotonic() - self._start_monotonic_sec
        stamp_sec = get_message_stamp_sec(msg, receive_stamp_sec)
        row = build_csv_row(elapsed_sec, stamp_sec, extraction.values)
        self._csv_writer.writerow(row)

        if self._params.flush_each_sample:
            self._csv_file.flush()


def main(args=None) -> None:
    """Run the arm data recorder node."""
    rclpy.init(args=args)
    node = None
    try:
        node = ArmDataRecorderNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
