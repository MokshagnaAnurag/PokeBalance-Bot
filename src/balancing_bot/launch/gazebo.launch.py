import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_balancing_bot = get_package_share_directory('balancing_bot')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    urdf_path = os.path.join(pkg_balancing_bot, 'resource', 'balancer_gazebo.urdf')
    world_path = os.path.join(pkg_balancing_bot, 'worlds', 'gazebo_world.world')

    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    # Launch Gazebo server
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world_path}.items()
    )

    # Launch Gazebo client (GUI)
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        )
    )

    # Robot State Publisher — NO namespace so gazebo plugins can find it
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }]
    )

    # Spawn robot from file (more reliable than from topic)
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'balancer',
            '-file', urdf_path,
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.12',
            '-robot_namespace', 'balancer',
        ],
        output='screen'
    )

    return LaunchDescription([
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_entity,
    ])
