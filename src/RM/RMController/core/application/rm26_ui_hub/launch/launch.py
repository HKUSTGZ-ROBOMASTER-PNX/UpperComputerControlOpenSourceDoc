from launch import LaunchDescription
from launch_ros.actions import Node


def get_master_slave_arm_ui_launch() -> Node:
    params = {
        'master_arm_joint_state_topic': '/custom_controller/joint_states',
        'slave_arm_joint_state_topic': '/joint_states',
        'following_service_status_topic': '/rm_custom_controller/is_following',
        'master_joint_names': ['j0', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6'],
        'slave_joint_names': [
            'j0',
            'j1',
            'j2',
            'j3',
            'j4',
            'end_differential_controller/j5',
            'end_differential_controller/j6',
        ],
        'zero_point_joint_positions_in_rand': [
            0.0,
            0.35,
            0.35,
            0.0,
            0.0,
            0.0,
            0.0,
        ],
        'link_lengths': [
            0.0,
            200.0,
            100.0,
            0.0,
            40.0,
            40.0,
            0.0,
        ],
        'circle_radius': 20.0,
        'base_x': 1000,
        'base_y': 150,
        'slave_color': 1,
        'master_color': 2,
        'layer': 0,
        'width': 4,
        'font_size': 20,
        'no_following_color': 3,
        'following_color': 4,
        'time_out_s': 0.1,
        'character_baise_x': 150,
        'character_baise_y': 10,
        'arc_full_angle_in_degree': 60.0,
    }

    return Node(
        package='rm26_ui_hub',
        executable='master_slave_arm_ui_node',
        name='master_slave_arm_ui',
        output='screen',
        parameters=[params],
    )


def get_string_topic_ui_launch() -> Node:
    params = {
        'text_topic': '~/text',
        'shape_name': 'STR',
        'base_x': 0,
        'base_y': 0,
        'character_baise_x': 10,
        'character_baise_y': 10,
        'color': 1,
        'layer': 0,
        'width': 4,
        'font_size': 20,
        'time_out_s': 0.1,
        'max_text_length': 30,
    }

    return Node(
        package='rm26_ui_hub',
        executable='string_topic_ui_node',
        name='string_topic_ui',
        output='screen',
        parameters=[params],
    )


def get_chassis_control_source_ui_launch() -> Node:
    params = {
        'service_name': '/remote_controller/get_current_chassis_control_source',
        'query_period_s': 0.5,
        'response_timeout_s': 1.0,
        'shape_name': 'CCS',
        'base_x': 0,
        'base_y': 40,
        'character_baise_x': 0,
        'character_baise_y': 0,
        'color': 1,
        'unavailable_color': 3,
        'layer': 1,
        'width': 4,
        'font_size': 20,
        'text_prefix': 'SRC:',
        'unavailable_text': 'SRC:N/A',
        'timeout_text': 'SRC:TIMEOUT',
        'max_text_length': 30,
    }

    return Node(
        package='rm26_ui_hub',
        executable='chassis_control_source_ui_node',
        name='chassis_control_source_ui',
        output='screen',
        parameters=[params],
    )


def get_supporter_state_ui_launch() -> Node:
    params = {
        'left_zero_topic': '/left_supporter_controller/is_zero',
        'left_state_topic': '/left_supporter_controller/state',
        'right_zero_topic': '/right_supporter_controller/is_zero',
        'right_state_topic': '/right_supporter_controller/state',
        'left_shape_name': 'LSP',
        'right_shape_name': 'RSP',
        'left_base_x': 0,
        'left_base_y': 120,
        'right_base_x': 0,
        'right_base_y': 150,
        'left_zero_color': 3,
        'left_motion_color': 2,
        'right_zero_color': 3,
        'right_motion_color': 2,
        'width': 4,
        'font_size': 20,
        'layer': 1,
        'character_baise_x': 0,
        'character_baise_y': 0,
        'time_out_s': 0.1,
        'subscription_queue_size': 1,
        'left_prefix': 'L:',
        'right_prefix': 'R:',
        'unknown_text': 'Unknown',
    }

    return Node(
        package='rm26_ui_hub',
        executable='supporter_state_ui_node',
        name='supporter_state_ui',
        output='screen',
        parameters=[params],
    )


def get_energy_unit_control_ui_launch() -> Node:
    params = {
        'target_scroll_button_topic': '~/target_scroll',
        'op1_button_topic': '~/op1',
        'op2_button_topic': '~/op2',
        'target_scroll_button_name': 'Key',
        'op1_button_name': 'Key',
        'op2_button_name': 'Key',
        'is_button_target_scroll_trigger': False,
        'is_button_op1_trigger': False,
        'is_button_op2_trigger': False,
        'target_names': [],
        'place_trigger_service': [],
        'get_trigger_service': [],
        'mode_label': 'Inside',
        'op1_name': 'Place',
        'op2_name': 'Get',
        'no_target_text': 'None',
        'info_shape_name': 'EUI',
        'hint_shape_name': 'EUH',
        'info_base_x': 0,
        'info_base_y': 80,
        'hint_base_x': 0,
        'hint_base_y': 110,
        'character_baise_x': 0,
        'character_baise_y': 0,
        'info_color': 1,
        'hint_color': 1,
        'busy_color': 3,
        'layer': 1,
        'width': 4,
        'font_size': 20,
        'max_text_length': 30,
        'render_frequency_hz': 5.0,
        'subscription_queue_size': 10,
        'wait_for_service_timeout_s': 0.0,
        'service_response_timeout_s': 5.0,
    }

    return Node(
        package='rm26_ui_hub',
        executable='energy_unit_control_ui_node',
        name='energy_unit_control_ui',
        output='screen',
        parameters=[params],
    )


def get_gripper_state_ui_launch() -> Node:
    params = {
        'state_topic': '~/state',
        'shape_name': 'GRP',
        'base_x': 0,
        'base_y': 0,
        'character_baise_x': 10,
        'character_baise_y': 10,
        'color': 1,
        'layer': 0,
        'width': 4,
        'font_size': 20,
        'time_out_s': 0.1,
    }

    return Node(
        package='rm26_ui_hub',
        executable='gripper_state_ui_node',
        name='gripper_state_ui',
        output='screen',
        parameters=[params],
    )


def get_line_ui_launch() -> Node:
    params = {
        'shape_name': 'LIN',
        'start_x': 915,
        'start_y': 0,
        'end_x': 915,
        'end_y': 1000,
        'color': 5,
        'layer': 5,
        'width': 4,
        'time_out_s': 0.1,
        'auto_resolve_conflicts': True,
    }

    return Node(
        package='rm26_ui_hub',
        executable='line_ui_node',
        name='line_ui',
        output='screen',
        parameters=[params],
    )


def get_rotate_z_velocity_ui_launch() -> Node:
    params = {
        'input_topic': '~/trigger',
        'velocity_topic': '/rotate_z_velocity_ui/cmd_vel',
        'activation_mode': 'true_hold',
        'z_velocity': 0.5,
        'publish_rate_hz': 20.0,
        'frame_id': 'base_link',
        'subscription_queue_size': 10,
        'get_current_chassis_control_source_service_name':
            '/remote_controller/get_current_chassis_control_source',
        'set_current_chassis_control_source_service_name':
            '/remote_controller/set_current_chassis_control_source',
        'service_response_timeout_s': 2.0,
        'service_retry_period_s': 0.5,
        'publish_zero_on_stop': True,
        'restore_previous_source_on_stop': True,
        'shape_name': 'RTZ',
        'base_x': 0,
        'base_y': 180,
        'character_baise_x': 0,
        'character_baise_y': 0,
        'color': 1,
        'active_color': 2,
        'switching_color': 6,
        'error_color': 3,
        'layer': 1,
        'width': 4,
        'font_size': 20,
        'max_text_length': 30,
        'render_frequency_hz': 5.0,
        'status_prefix': 'Rotate:',
    }

    return Node(
        package='rm26_ui_hub',
        executable='rotate_z_velocity_ui_node',
        name='rotate_z_velocity_ui',
        output='screen',
        parameters=[params],
    )


def get_image_pitch_motor_ui_launch() -> Node:
    params = {
        'joint_state_topic': '/joint_states',
        'joint_name': 'image_pitch_motor',
        'min_angle_rad': -1.2,
        'max_angle_rad': 1.5707963,
        'center_x': 1200,
        'center_y': 420,
        'arc_x_semiaxis': 100,
        'arc_y_semiaxis': 100,
        'current_line_length': 110,
        'zero_line_length': 90,
        'limit_line_length': 100,
        'range_arc_shape_names': ['IPA', 'IPB'],
        'current_line_shape_name': 'IPC',
        'zero_line_shape_name': 'IPZ',
        'min_line_shape_name': 'IPN',
        'max_line_shape_name': 'IPX',
        'value_text_shape_name': 'IPT',
        'range_color': 6,
        'current_color': 2,
        'out_of_range_color': 3,
        'zero_color': 8,
        'limit_color': 1,
        'value_text_color': 2,
        'range_width': 3,
        'current_width': 4,
        'zero_width': 2,
        'limit_width': 2,
        'value_text_width': 2,
        'font_size': 18,
        'layer': 1,
        'time_out_s': 0.1,
        'show_zero_line': True,
        'show_limit_lines': True,
        'show_value_text': True,
        'value_text_prefix': 'Pitch:',
        'value_text_precision': 2,
        'value_text_x': 1200,
        'value_text_y': 540,
        'max_text_length': 30,
    }

    return Node(
        package='rm26_ui_hub',
        executable='image_pitch_motor_ui_node',
        name='image_pitch_motor_ui',
        output='screen',
        parameters=[params],
    )


def generate_launch_description():
    return LaunchDescription([
        # get_master_slave_arm_ui_launch(),
        # get_string_topic_ui_launch(),
        # get_chassis_control_source_ui_launch(),
        # get_supporter_state_ui_launch(),
        # get_energy_unit_control_ui_launch(),
        # get_image_pitch_motor_ui_launch(),
        # get_gripper_state_ui_launch(),
        # get_rotate_z_velocity_ui_launch(),
        get_line_ui_launch(),
    ])
