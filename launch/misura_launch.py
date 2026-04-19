import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        
        # 1. World -> Stand (Altezza dello stand)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_world_to_stand',
            arguments=['--x', '0', '--y', '0', '--z', '0.0', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'world', '--child-frame-id', 'stand_link']
        ),
        
        # 2. Stand -> parte rotante (Distanza Z e rotazione Yaw)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_stand_to_parte_rotante',
            arguments=['--x', '0', '--y', '0', '--z', '0.26', '--roll', '0', '--pitch', '0', '--yaw', '0.0', '--frame-id', 'stand_link', '--child-frame-id', 'parte_rotante_link']
        ),
        
        # 3. parte rotante -> Camera Link (Posizionamento fisico della camera)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_parte_rotante_to_cameralink',
            arguments=['--x', '0.06335', '--y', '-0.005', '--z', '-0.00545', '--roll', '0', '--pitch', '1.5708', '--yaw', '0', '--frame-id', 'parte_rotante_link', '--child-frame-id', 'camera_link']
        ),

        # 4. Camera Link -> Camera Optical Frame (Rotazione ottica standard)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_cameralink_to_optical',
            # ATTENZIONE: Assicurati che questo child-frame-id coincida con quello che 
            # pubblichi in Gazebo o usi nel nodo C++. Se nel nodo usavi 'cam_1_optical_link', 
            # cambialo qui in 'cam_1_optical_link' invece di 'camera_optical_frame'.
            #arguments=['--x', '0', '--y', '0', '--z', '0', '--roll', '-1.5708', '--pitch', '0', '--yaw', '-1.5708', '--frame-id', 'camera_link', '--child-frame-id', 'pcl']
            arguments=['--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'camera_link', '--child-frame-id', 'pcl']
        ),

        # 5. IL NOSTRO NODO C++ DI MISURAZIONE
        Node(
            package='misura_layer',
            executable='misura_pc_node',
            name='misura_pc_node',
            output='screen' # Fa in modo che i messaggi RCLCPP_INFO appaiano nel terminale
        ),

        # 6. NUOVO NODO FILTRO MEDIA
        Node(
            package='misura_layer',
            executable='moving_average_node',
            name='moving_average_node',
            output='screen'
        )
    ])