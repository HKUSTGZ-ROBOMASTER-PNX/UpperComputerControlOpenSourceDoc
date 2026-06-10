from typing import List

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    joint_state_topic = LaunchConfiguration('joint_state_topic')
    joint_names = LaunchConfiguration('joint_names')
    output_csv_path = LaunchConfiguration('output_csv_path')
    record_rate = LaunchConfiguration('record_rate')
    record_position = LaunchConfiguration('record_position')
    record_velocity = LaunchConfiguration('record_velocity')
    record_effort = LaunchConfiguration('record_effort')
    allow_missing_interfaces = LaunchConfiguration('allow_missing_interfaces')
    flush_each_sample = LaunchConfiguration('flush_each_sample')

    return LaunchDescription([
        DeclareLaunchArgument(
            'joint_state_topic',
            default_value='/joint_states',
            description='JointState topic to record.',
        ),
        DeclareLaunchArgument(
            'joint_names',
            description='YAML list of joint names to record.',
            default_value="['j0', 'j1', 'j2', 'j3', 'j4', 'end_differential_controller/j5', 'end_differential_controller/j6']"
        ),
        DeclareLaunchArgument(
            'output_csv_path',
            default_value='/tmp/arm_data_record.csv',
            description='CSV output file path.',
        ),
        DeclareLaunchArgument(
            'record_rate',
            default_value='20.0',
            description='Sampling rate in Hz.',
        ),
        DeclareLaunchArgument(
            'record_position',
            default_value='true',
            description='Record JointState position values.',
        ),
        DeclareLaunchArgument(
            'record_velocity',
            default_value='true',
            description='Record JointState velocity values.',
        ),
        DeclareLaunchArgument(
            'record_effort',
            default_value='true',
            description='Record JointState effort values.',
        ),
        DeclareLaunchArgument(
            'allow_missing_interfaces',
            default_value='true',
            description='Write empty CSV fields when enabled interfaces are missing.',
        ),
        DeclareLaunchArgument(
            'flush_each_sample',
            default_value='false',
            description='Flush the CSV file after every written sample.',
        ),
        Node(
            package='arm_data_recorder',
            executable='arm_data_recorder_node',
            name='arm_data_recorder',
            output='screen',
            parameters=[{
                'joint_state_topic': joint_state_topic,
                'joint_names': ParameterValue(joint_names, value_type=List[str]),
                'output_csv_path': output_csv_path,
                'record_rate': ParameterValue(record_rate, value_type=float),
                'record_position': ParameterValue(record_position, value_type=bool),
                'record_velocity': ParameterValue(record_velocity, value_type=bool),
                'record_effort': ParameterValue(record_effort, value_type=bool),
                'allow_missing_interfaces': ParameterValue(
                    allow_missing_interfaces,
                    value_type=bool,
                ),
                'flush_each_sample': ParameterValue(flush_each_sample, value_type=bool),
            }],
        ),
    ])
