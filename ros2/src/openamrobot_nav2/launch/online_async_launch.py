# SPDX-License-Identifier: MIT
# Copyright (c) 2021-2026 OpenAMRobot (Botshare LTD)
"""
SLAM mapping, asynchronous mode.

This file only includes the launch file that the slam_toolbox package installs
and passes the OpenAMRobot parameter file as the default. slam_toolbox is a
separate ROS 2 package under its own licence; none of its source is copied here.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('openamrobot_nav2'), 'config', 'slam.yaml')
    upstream_launch = os.path.join(
        get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')

    # (name, default, description). The names are the arguments of the installed
    # slam_toolbox launch file, so existing callers keep working.
    arguments = (
        ('slam_params_file', default_params, 'Parameter file for the slam_toolbox node'),
        ('use_sim_time', 'true', 'Use the simulation clock'),
        ('autostart', 'true',
         'Configure and activate slam_toolbox at start; ignored with use_lifecycle_manager'),
        ('use_lifecycle_manager', 'false', 'Leave activation to a lifecycle manager'),
    )

    actions = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description in arguments
    ]
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(upstream_launch),
        launch_arguments={
            name: LaunchConfiguration(name) for name, _, _ in arguments
        }.items(),
    ))
    return LaunchDescription(actions)
