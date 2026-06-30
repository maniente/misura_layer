from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_ugello_to_camera_link',
            arguments=['--x', '0.05', '--y', '0.0175', '--z', '0.27', '--roll', '0', '--pitch', '1.5708', '--yaw', '0', '--frame-id', 'ugello_link', '--child-frame-id', 'camera_link']
        ),

        Node(
            package='misura_layer',
            executable='static_slice_extractor_node',
            name='static_slice_extractor',
            output='screen',
            parameters=[
                {'slice_center_x': 0.03},
                {'slice_center_y': 0.0},
                {'slice_center_z': 0.0},
                {'slice_roll': 0.0},
                {'slice_pitch': 0.0},
                {'slice_yaw': 0.0},
                {'slice_thickness_m': 0.005},
                {'slice_width_m': 0.035},
                {'slice_height_m': 0.04}
            ]
        ),
        Node(
            package='misura_layer',
            executable='profile_measurement_node',
            name='profile_measurement_node',
            output='screen',
            parameters=[
                {'deriv_threshold': 1.3},
                {'dstep': 2},
                {'ema_alpha': 0.5},
                {'max_jump_mm': 5.0},
                {'max_valley_width_mm': 5.0}
            ]
        ),
        Node(
            package='misura_layer',
            executable='moving_average_node',
            name='moving_average_node',
            output='screen'
        )
    ])
