#!/usr/bin/env python3
"""
Launch file for camera streaming system
Launches camera bridge and viewer nodes
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    
    # Declare launch arguments
    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic',
        default_value='/camera/image_raw',
        description='Input camera topic from Gazebo'
    )
    
    output_topic_arg = DeclareLaunchArgument(
        'output_topic',
        default_value='/uav/camera/image',
        description='Output camera topic'
    )
    
    enable_viewer_arg = DeclareLaunchArgument(
        'enable_viewer',
        default_value='true',
        description='Enable OpenCV camera viewer'
    )
    
    # Camera bridge node
    camera_bridge = Node(
        package='camera_streaming',
        executable='camera_bridge',
        name='camera_bridge',
        output='screen',
        parameters=[{
            'input_topic': LaunchConfiguration('camera_topic'),
            'output_topic': LaunchConfiguration('output_topic'),
            'camera_info_topic': '/uav/camera/camera_info',
            'frame_id': 'camera_link'
        }]
    )
    
    # Camera viewer node (OpenCV)
    camera_viewer = Node(
        package='camera_streaming',
        executable='camera_viewer',
        name='camera_viewer',
        output='screen',
        parameters=[{
            'camera_topic': LaunchConfiguration('output_topic')
        }],
        condition=IfCondition(LaunchConfiguration('enable_viewer'))
    )
    
    return LaunchDescription([
        camera_topic_arg,
        output_topic_arg,
        enable_viewer_arg,
        camera_bridge,
        camera_viewer,
    ])
