from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_PARAMETERS = {
    'input_csv_path': '/home/pnx/code/RMController/arm_data_record.csv',
    'input_csv_paths': ['__none__'],
    'input_urdf_path': (
        '/home/pnx/code/RMController/core/models/rm26_version3_engineering_model/'
        'urdf/rm26_version3_engineering_model.urdf'
    ),
    'output_urdf_path': (
        '/home/pnx/code/RMController/finished_urdf/'
        'rm26_version3_engineering_model_identified.urdf'
    ),
    'active_joint_names': [
        'j0',
        'j1',
        'j2',
        'j3',
        'j4',
        'end_differential_controller/j5',
        'end_differential_controller/j6',
    ],
    'frozen_joint_names': ['__none__'],
    'frozen_joint_positions': [0.0],
    'optimized_link_names': [
        'j0_link',
        'j1_link',
        'j2_link',
        'j3_link',
        'j4_link',
        'j5_link',
        'j6_link',
    ],
    'static_filter_enabled': False,
    'static_window_enabled': False,
}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value='',
            description='Optional YAML parameter file for arm_gravity_identification.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])


def _launch_setup(context):
    params_file = LaunchConfiguration('params_file').perform(context)
    parameters = [DEFAULT_PARAMETERS]
    if params_file:
        params_path = Path(params_file).expanduser()
        if not params_path.is_file():
            raise RuntimeError(f'params_file is not a file: {params_file}')
        parameters.append(str(params_path))

    return [
        Node(
            package='arm_gravity_identification',
            executable='arm_gravity_identification_node',
            name='arm_gravity_identification',
            output='screen',
            parameters=parameters,
        ),
    ]
