#!/usr/bin/env python3
"""MediGuard world + UR5e with suction cup + MoveIt 2 move_group.

Includes mediguard_launch.py (Webots, supervisor, UR5e, controllers) and starts the MoveIt
planner next to it. The robot model, SRDF, kinematics and controller mapping come from the
webots_ros2_universal_robot package (Apache 2.0, Cyberbotics); only the wiring is ours.
"""
import os
import pathlib

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

UR_PACKAGE = 'webots_ros2_universal_robot'
OWN_PACKAGE = 'mediguard_simulation'


def generate_launch_description():
    ur_dir = get_package_share_directory(UR_PACKAGE)
    own_dir = get_package_share_directory(OWN_PACKAGE)

    def load_file(name):
        return pathlib.Path(os.path.join(ur_dir, 'resource', name)).read_text()

    urdf = xacro.process_file(os.path.join(own_dir, 'resource', 'ur5e_with_suction.urdf.xacro')).toxml()
    srdf = pathlib.Path(os.path.join(own_dir, 'resource', 'moveit_ur5e_suction.srdf')).read_text()

    def load_yaml(name):
        return yaml.safe_load(load_file(name))

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(own_dir, 'launch', 'mediguard_launch.py')))

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            {'robot_description': urdf},
            {'robot_description_semantic': srdf},
            {'robot_description_kinematics': load_yaml('moveit_kinematics.yaml')},
            {'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
             'moveit_simple_controller_manager': load_yaml('moveit_controllers.yaml')},
            {'move_group': load_yaml('moveit_movegroup.yaml')},
            {'use_sim_time': True},
        ],
        remappings=[('/joint_states', '/ur5e/joint_states')],
    )

    return LaunchDescription([simulation, move_group])
