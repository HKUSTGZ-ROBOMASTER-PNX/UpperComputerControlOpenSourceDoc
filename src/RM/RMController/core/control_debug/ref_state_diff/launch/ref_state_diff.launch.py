from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ref_topic', default_value='/left_rm_mit_controller/left_j2/ref/position'),
        DeclareLaunchArgument('state_topic', default_value='/left_rm_mit_controller/left_j2/state/position'),
        DeclareLaunchArgument('error_topic', default_value='~/ref_state_error'),
        DeclareLaunchArgument('abs_error_topic', default_value='~/ref_state_abs_error'),
        DeclareLaunchArgument('mean_topic', default_value='~/ref_state_error_mean'),
        DeclareLaunchArgument('variance_topic', default_value='~/ref_state_error_variance'),
        DeclareLaunchArgument('abs_mean_topic', default_value='~/ref_state_abs_error_mean'),
        DeclareLaunchArgument('abs_variance_topic', default_value='~/ref_state_abs_error_variance'),
        DeclareLaunchArgument('publish_abs_error', default_value='true'),
        DeclareLaunchArgument('max_staleness_sec', default_value='20.0'),
        DeclareLaunchArgument('log_throttle_sec', default_value='1.0'),
        DeclareLaunchArgument('window_duration_sec', default_value='1.0'),

        Node(
            package='ref_state_diff',
            executable='ref_state_diff_node',
            name='ref_state_diff',
            output='screen',
            parameters=[{
                'ref_topic': LaunchConfiguration('ref_topic'),
                'state_topic': LaunchConfiguration('state_topic'),
                'error_topic': LaunchConfiguration('error_topic'),
                'abs_error_topic': LaunchConfiguration('abs_error_topic'),
                'mean_topic': LaunchConfiguration('mean_topic'),
                'variance_topic': LaunchConfiguration('variance_topic'),
                'abs_mean_topic': LaunchConfiguration('abs_mean_topic'),
                'abs_variance_topic': LaunchConfiguration('abs_variance_topic'),
                'publish_abs_error': LaunchConfiguration('publish_abs_error'),
                'max_staleness_sec': LaunchConfiguration('max_staleness_sec'),
                'log_throttle_sec': LaunchConfiguration('log_throttle_sec'),
                'window_duration_sec': LaunchConfiguration('window_duration_sec'),
            }]
        )
    ])
