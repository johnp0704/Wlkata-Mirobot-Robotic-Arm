#!/usr/bin/env python3

# imports
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    description_pkg_name = "mirobot_description"
    control_pkg_name = "mirobot_control"
    
    # Load URDF file
    urdf_file_name = 'mirobot_description.urdf'
    urdf = os.path.join(get_package_share_directory(description_pkg_name), 'urdf', urdf_file_name)
    
    with open(urdf, 'r') as infp:
        robot_desc = infp.read()

    #RViz config path
    rviz_config_file = os.path.join(get_package_share_directory(description_pkg_name), 'rviz', 'mirobot.rviz')

    return LaunchDescription([
        # robot state publisher node
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),

        # rviz2 node (use ./rviz/mirobot.rviz configuration file)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file]
        ),

        # mirobot driver node
        Node(
            package='mirobot_control',
            executable='mirobot_driver',
            name='mirobot_driver',
            output='screen',
        ),
    
        # inverse kinematics solver node
        Node(
            package='mirobot_control',
            executable='mirobot_ik_solver',
            name='mirobot_ik_solver',
            output='screen',
        ),

        # mirobot draw node
        Node(
            package='mirobot_control',
            executable='mirobot_draw',
            name='mirobot_draw',
            output='screen',
        ),

        # mirobot pure pursuit node
        Node(
            package='mirobot_control',
            executable='mirobot_pure_pursuit',
            name='mirobot_pure_pursuit',
            output='screen',
        ),

    ])