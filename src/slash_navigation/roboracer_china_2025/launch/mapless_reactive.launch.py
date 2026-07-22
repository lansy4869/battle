# Copyright 2026 jetson
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Fail-locked Slash-MARC hardware, perception and planner bringup."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package, relative_launch, condition=None, arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), relative_launch)),
        launch_arguments=(arguments or {}).items(), condition=condition)


def generate_launch_description():
    share = get_package_share_directory('roboracer_china_2025')
    planner_config = os.path.join(
        share, 'config', 'mapless_reactive.yaml')
    mux_config = os.path.join(
        share, 'config', 'mapless_reactive_mux.yaml')
    joy_config = os.path.join(
        share, 'config', 'mapless_joy_teleop.yaml')
    start_hardware = LaunchConfiguration('start_hardware')
    start_perception = LaunchConfiguration('start_perception')
    start_planner = LaunchConfiguration('start_planner')

    watchdog = Node(
        package='roboracer_china_2025',
        executable='command_watchdog_node',
        name='command_watchdog_node', output='screen',
        parameters=[planner_config], respawn=True, respawn_delay=1.0)
    hardware = TimerAction(period=1.0, actions=[_include(
        'f1tenth_stack', 'launch/bringup_launch.py',
        condition=IfCondition(start_hardware), arguments={
            'mux_config': mux_config,
            'mux_output_topic': '/safety/mux_cmd_debug',
            'joy_config': joy_config,
        })])
    perception = TimerAction(period=1.0, actions=[
        _include('livox_ros_driver2', 'launch/msg_MID360_launch.py',
                 condition=IfCondition(start_perception)),
        _include('linefit_ground_segmentation_ros',
                 'launch/segmentation.launch.py',
                 condition=IfCondition(start_perception)),
        _include('pointcloud_to_laserscan',
                 'launch/pointcloud_to_laserscan_launch.py',
                 condition=IfCondition(start_perception)),
    ])
    planner = TimerAction(period=2.0, actions=[Node(
        package='roboracer_china_2025',
        executable='mapless_reactive_node',
        name='mapless_reactive_node', output='screen',
        condition=IfCondition(start_planner), parameters=[planner_config],
        respawn=True, respawn_delay=1.0)])
    return LaunchDescription([
        DeclareLaunchArgument('start_hardware', default_value='true'),
        DeclareLaunchArgument('start_perception', default_value='true'),
        DeclareLaunchArgument('start_planner', default_value='true'),
        watchdog, hardware, perception, planner,
    ])
