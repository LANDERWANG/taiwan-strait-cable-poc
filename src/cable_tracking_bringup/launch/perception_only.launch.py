#!/usr/bin/env python3

"""
Perception-only launch file for testing cable detection
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

def generate_launch_description():
    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    model_path_arg = DeclareLaunchArgument(
        'cable_model_path',
        default_value='models/cable_segmentation.pt',
        description='Path to cable detection model'
    )
    
    # Parameters
    use_sim_time = LaunchConfiguration('use_sim_time')
    model_path = LaunchConfiguration('cable_model_path')
    
    # AirSim Bridge (cameras only)
    airsim_bridge_node = Node(
        package='airsim_ros2_bridge',
        executable='airsim_bridge_node.py',
        name='airsim_bridge',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'vehicle_name': 'BlueROV2'},
            {'publish_rate': 30.0}
        ],
        output='screen'
    )
    
    # Cable Detection
    cable_detector_node = Node(
        package='cable_perception',
        executable='cable_detector_node.py',
        name='cable_detector',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'model_path': model_path},
            {'confidence_threshold': 0.3},
            {'input_size': [640, 640]}
        ],
        output='screen'
    )
    
    # Static transforms
    base_to_camera_front_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_camera_front_tf',
        arguments=['0.3', '0.0', '0.1', '0', '0', '0', 'base_link', 'camera_front']
    )
    
    camera_front_to_optical_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_front_to_optical_tf',
        arguments=['0', '0', '0', '-1.5708', '0', '-1.5708', 'camera_front', 'camera_front_optical']
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        model_path_arg,
        SetParameter(name='use_sim_time', value=use_sim_time),
        airsim_bridge_node,
        cable_detector_node,
        base_to_camera_front_tf,
        camera_front_to_optical_tf
    ])