#!/usr/bin/env python3

"""
Full simulation launch file for Taiwan Strait Cable PoC

This launch file starts all necessary nodes for the complete cable tracking simulation:
- AirSim bridge
- Cable perception
- Navigation planning
- Control system
- Localization
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    vehicle_name_arg = DeclareLaunchArgument(
        'vehicle_name',
        default_value='BlueROV2',
        description='AirSim vehicle name'
    )
    
    enable_visualization_arg = DeclareLaunchArgument(
        'enable_visualization',
        default_value='true',
        description='Enable RViz visualization'
    )
    
    enable_nmpc_arg = DeclareLaunchArgument(
        'enable_nmpc',
        default_value='true',
        description='Enable NMPC controller'
    )
    
    model_path_arg = DeclareLaunchArgument(
        'cable_model_path',
        default_value='models/cable_segmentation.pt',
        description='Path to cable detection model'
    )
    
    # Set parameters
    use_sim_time = LaunchConfiguration('use_sim_time')
    vehicle_name = LaunchConfiguration('vehicle_name')
    enable_visualization = LaunchConfiguration('enable_visualization')
    enable_nmpc = LaunchConfiguration('enable_nmpc')
    model_path = LaunchConfiguration('cable_model_path')
    
    # Package paths
    bringup_share = FindPackageShare('cable_tracking_bringup')
    
    # AirSim Bridge
    airsim_bridge_node = Node(
        package='airsim_ros2_bridge',
        executable='airsim_bridge_node.py',
        name='airsim_bridge',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'vehicle_name': vehicle_name},
            {'publish_rate': 30.0},
            {'camera_front_name': 'front_center'},
            {'camera_down_name': 'front_down'}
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
            {'confidence_threshold': 0.5},
            {'input_size': [640, 640]},
            {'use_gpu': True}
        ],
        output='screen'
    )
    
    # Cable Follower
    cable_follower_node = Node(
        package='navigation_planner',
        executable='cable_follower_node.py',
        name='cable_follower',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'target_speed': 0.5},
            {'lookahead_distance': 2.0},
            {'max_cross_track_error': 1.0},
            {'target_depth': -5.0},
            {'depth_tolerance': 0.5},
            {'min_detection_confidence': 0.5}
        ],
        output='screen'
    )
    
    # NMPC Controller (conditional)
    nmpc_controller_node = Node(
        package='bluerov2_control',
        executable='nmpc_controller_node.py',
        name='nmpc_controller',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'prediction_horizon': 10},
            {'control_horizon': 5},
            {'dt': 0.1},
            {'max_thrust': 1.0},
            {'vehicle_mass': 11.5},
            {'vehicle_length': 0.457}
        ],
        output='screen',
        condition=IfCondition(enable_nmpc)
    )
    
    # Robot Localization (EKF)
    ekf_config_path = PathJoinSubstitution([
        bringup_share,
        'config',
        'ekf.yaml'
    ])
    
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[
            ekf_config_path,
            {'use_sim_time': use_sim_time}
        ],
        output='screen'
    )
    
    # Static TF Publishers
    base_to_camera_front_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_camera_front_tf',
        arguments=['0.3', '0.0', '0.1', '0', '0', '0', 'base_link', 'camera_front']
    )
    
    base_to_camera_down_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_camera_down_tf',
        arguments=['0.0', '0.0', '-0.2', '0', '1.5708', '0', 'base_link', 'camera_down']
    )
    
    base_to_imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu_tf',
        arguments=['0.0', '0.0', '0.0', '0', '0', '0', 'base_link', 'imu_link']
    )
    
    # Camera optical frame transforms
    camera_front_to_optical_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_front_to_optical_tf',
        arguments=['0', '0', '0', '-1.5708', '0', '-1.5708', 'camera_front', 'camera_front_optical']
    )
    
    camera_down_to_optical_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_down_to_optical_tf',
        arguments=['0', '0', '0', '-1.5708', '0', '-1.5708', 'camera_down', 'camera_down_optical']
    )
    
    # RViz (conditional)
    rviz_config_path = PathJoinSubstitution([
        bringup_share,
        'rviz',
        'cable_tracking.rviz'
    ])
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(enable_visualization)
    )
    
    # Group all static transforms
    static_transforms_group = GroupAction([
        base_to_camera_front_tf,
        base_to_camera_down_tf,
        base_to_imu_tf,
        camera_front_to_optical_tf,
        camera_down_to_optical_tf
    ])
    
    return LaunchDescription([
        # Launch arguments
        use_sim_time_arg,
        vehicle_name_arg,
        enable_visualization_arg,
        enable_nmpc_arg,
        model_path_arg,
        
        # Set global parameters
        SetParameter(name='use_sim_time', value=use_sim_time),
        
        # Core nodes
        airsim_bridge_node,
        cable_detector_node,
        cable_follower_node,
        ekf_node,
        
        # Control system
        nmpc_controller_node,
        
        # Static transforms
        static_transforms_group,
        
        # Visualization
        rviz_node
    ])

# Import IfCondition after the function definition to avoid circular imports
from launch.conditions import IfCondition