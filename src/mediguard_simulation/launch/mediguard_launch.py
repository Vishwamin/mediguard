#!/usr/bin/env python3
"""Starts Webots with the MediGuard world and a ROS 2 controlled UR5e with a simulated suction cup.

Adapted from webots_ros2_universal_robot/multirobot_launch.py (Apache 2.0, Cyberbotics),
reduced to a single UR5e and without the demo motion node.
"""
import os

import launch
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.substitutions.path_join_substitution import PathJoinSubstitution
from launch_ros.actions import Node
from webots_ros2_driver.urdf_spawner import URDFSpawner, get_webots_driver_node
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

OWN_PACKAGE = 'mediguard_simulation'
ROBOT_TRANSLATION = '0 0 0.62'     # on the table surface
ROBOT_ROTATION = '0 0 1 3.14159'   # base yawed by pi so the arm starts clear of the shelf
WEBOTS_HOME = os.environ.get('WEBOTS_HOME', '/usr/local/webots')


def get_ros2_nodes(*args):
    own_dir = get_package_share_directory(OWN_PACKAGE)
    description = xacro.process_file(
        os.path.join(own_dir, 'resource', 'ur5e_with_suction.urdf.xacro')).toxml()

    spawn_ur5e = URDFSpawner(
        name='UR5e',
        robot_description=description,
        relative_path_prefix=os.path.join(own_dir, 'resource'),
        translation=ROBOT_TRANSLATION,
        rotation=ROBOT_ROTATION,
    )

    timeout = ['--controller-manager-timeout', '500']
    spawners = [
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=[name, '-c', 'ur5e/controller_manager'] + timeout)
        for name in ('ur_joint_trajectory_controller', 'ur_joint_state_broadcaster')
    ]
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': '<robot name=""><link name=""/></robot>'}],
        namespace='ur5e')

    return [
        spawn_ur5e,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessIO(
                target_action=spawn_ur5e,
                on_stdout=lambda event: get_webots_driver_node(event, [state_publisher] + spawners),
            )
        ),
    ]


def generate_launch_description():
    own_dir = get_package_share_directory(OWN_PACKAGE)

    webots = WebotsLauncher(
        world=PathJoinSubstitution([own_dir, 'worlds', LaunchConfiguration('world')]),
        ros2_supervisor=True,
    )

    driver = WebotsController(
        robot_name='UR5e',
        namespace='ur5e',
        parameters=[
            {'robot_description': os.path.join(own_dir, 'resource', 'ur5e_with_suction.urdf.xacro')},
            {'use_sim_time': True},
            {'set_robot_state_publisher': True},
            os.path.join(own_dir, 'resource', 'ros2_control_suction.yaml'),
        ],
        respawn=True,
    )

    # Extern controller of the "SuctionSupervisor" robot in the world: attaches / releases boxes.
    env = dict(os.environ)
    env['WEBOTS_CONTROLLER_URL'] = 'ipc://1234/SuctionSupervisor'
    env['WEBOTS_HOME'] = WEBOTS_HOME
    env['PYTHONPATH'] = os.path.join(WEBOTS_HOME, 'lib', 'controller', 'python') + ':' + env.get('PYTHONPATH', '')
    env['LD_LIBRARY_PATH'] = os.path.join(WEBOTS_HOME, 'lib', 'controller') + ':' + env.get('LD_LIBRARY_PATH', '')
    suction = ExecuteProcess(cmd=['python3', '-m', 'mediguard_simulation.suction_supervisor'],
                             output='screen', additional_env=env)

    # Respawn the ROS 2 nodes when the simulation is reset (the supervisor process ends).
    reset_handler = launch.actions.RegisterEventHandler(
        event_handler=launch.event_handlers.OnProcessExit(
            target_action=webots._supervisor,
            on_exit=get_ros2_nodes,
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='mediguard.wbt'),
        webots,
        webots._supervisor,
        driver,
        suction,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[
                    launch.actions.UnregisterEventHandler(event_handler=reset_handler.event_handler),
                    launch.actions.EmitEvent(event=launch.events.Shutdown()),
                ],
            )
        ),
        reset_handler,
    ] + get_ros2_nodes())
