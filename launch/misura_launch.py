import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo/rosbag) clock if true'
        ),
        
        # 0. Publish camera info for the depth camera
        ExecuteProcess(
            cmd=[
                'ros2', 'topic', 'pub', '-r', '10',
                '/camera/camera/depth/camera_info',
                'sensor_msgs/msg/CameraInfo',
                '{header: {stamp: {sec: 1781692889, nanosec: 543901611}, frame_id: "camera_depth_optical_frame"}, height: 240, width: 424, distortion_model: "plumb_bob", d: [0.0, 0.0, 0.0, 0.0, 0.0], k: [212.36692810058594, 0.0, 215.25607299804688, 0.0, 212.36692810058594, 126.54882049560547, 0.0, 0.0, 1.0], r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], p: [212.36692810058594, 0.0, 215.25607299804688, 0.0, 0.0, 212.36692810058594, 126.54882049560547, 0.0, 0.0, 0.0, 1.0, 0.0], binning_x: 0, binning_y: 0, roi: {x_offset: 0, y_offset: 0, height: 0, width: 0, do_rectify: false}}'
            ],
           #output='screen'
        ),
        
        # 1. ugello -> Camera link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_ugello_to_camera_link',
            arguments=['--x', '0.1', '--y', '0.0175', '--z', '0.27', '--roll', '0', '--pitch', '1.5708', '--yaw', '0', '--frame-id', 'ugello_link', '--child-frame-id', 'camera_link']
        ),

        # 2. NODO TRACKING E ACQUISIZIONE (Inseguimento e ROI)
        Node(
            package='misura_layer',
            executable='layer_tangent_tracker_node',
            name='layer_tangent_tracker_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            remappings=[
                # SINTASSI: ('topic_hardcodato_nel_cpp', 'nuovo_topic_reale')
                # Esempio: se vuoi che ascolti "/sensore_nuovo/roi", cambia la seconda stringa
                ('/camera/camera/depth/image_rect_raw', '/camera/reconstructed_depth/image_raw')
            ]
        ),
        
        # 3. NODO ELABORAZIONE (Voxel e/o Fitting)
        Node(
            package='misura_layer',
            executable='profile_measurement_node',
            name='profile_measurement_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            remappings=[
                # SINTASSI: ('topic_hardcodato_nel_cpp', 'nuovo_topic_reale')
                # Esempio: se vuoi che ascolti "/sensore_nuovo/roi", cambia la seconda stringa
                ('/misura/flattened_roi', '/misura/flattened_roi')
            ]
        ),

        # 4. NODO FILTRO MEDIA (Media mobile)
        Node(
            package='misura_layer',
            executable='moving_average_node',
            name='moving_average_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]
        ),
    ])