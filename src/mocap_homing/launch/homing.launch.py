"""Launch VRPN mocap client, pose transformer, and holonomic homing controller."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('mocap_homing')
    vrpn_share = get_package_share_directory('vrpn_mocap')

    params_file = os.path.join(pkg_share, 'config', 'homing_params.yaml')
    vrpn_launch_file = os.path.join(vrpn_share, 'launch', 'client.launch.yaml')

    server_arg = DeclareLaunchArgument(
        'server',
        default_value='127.0.0.1',
        description='VRPN mocap server IP address',
    )
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='3883',
        description='VRPN mocap server port',
    )

    vrpn_mocap_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(vrpn_launch_file),
        launch_arguments={
            'server': LaunchConfiguration('server'),
            'port': LaunchConfiguration('port'),
        }.items(),
    )

    pose_transformer = Node(
        package='mocap_homing',
        executable='pose_transformer_node',
        name='pose_transformer_node',
        parameters=[params_file],
        output='screen',
    )

    homing_controller = Node(
        package='mocap_homing',
        executable='homing_controller_node',
        name='homing_controller_node',
        parameters=[params_file],
        output='screen',
    )

    return LaunchDescription([
        server_arg,
        port_arg,
        vrpn_mocap_launch,
        pose_transformer,
        homing_controller,
    ])