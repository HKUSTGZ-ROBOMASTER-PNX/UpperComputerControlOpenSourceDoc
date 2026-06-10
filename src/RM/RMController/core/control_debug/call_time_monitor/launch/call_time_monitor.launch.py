from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('topic_name', default_value='/call_time'),
        DeclareLaunchArgument('window_duration_sec', default_value='5.0'),
        DeclareLaunchArgument('report_period_sec', default_value='1.0'),

        Node(
            package='call_time_monitor',
            executable='call_time_monitor_node',
            name='call_time_monitor',
            output='screen',
            parameters=[{
                'topic_name': LaunchConfiguration('topic_name'),
                'window_duration_sec': LaunchConfiguration('window_duration_sec'),
                'report_period_sec': LaunchConfiguration('report_period_sec')
            }]
        )
    ])