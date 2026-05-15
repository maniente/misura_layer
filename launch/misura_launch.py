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
            arguments=['--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'camera_link', '--child-frame-id', 'pcl']
        ),

        # 5. NODO ACQUISIZIONE (Estrazione ROI e appiattimento)
        Node(
            package='misura_layer',
            executable='data_acquisition_node',
            name='data_acquisition_node',
            output='screen',
            remappings=[
                ('/cubeeye_camera_node/points', '/camera/camera/depth/color/points')
            ]
        ),
        
        #6. NODO ELABORAZIONE (Voxel e/o Fitting)
        Node(
            package='misura_layer',
            executable='profile_measurement_node',
            name='profile_measurement_node',
            output='screen',
            remappings=[
                # SINTASSI: ('topic_hardcodato_nel_cpp', 'nuovo_topic_reale')
                # Esempio: se vuoi che ascolti "/sensore_nuovo/roi", cambia la seconda stringa
                ('/misura/flattened_roi', '/misura/flattened_roi')
            ]
        ),

        # 7. NODO FILTRO MEDIA (Media mobile)
        Node(
            package='misura_layer',
            executable='moving_average_node',
            name='moving_average_node',
            output='screen'
        ),
    ])