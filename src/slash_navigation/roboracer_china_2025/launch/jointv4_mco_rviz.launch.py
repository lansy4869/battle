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

"""MCO visual simulation for Joint v4 without starting vehicle hardware."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node


def generate_launch_description():
    slash_share = get_package_share_directory('roboracer_china_2025')
    gym_share = get_package_share_directory('f1tenth_gym_ros')
    planner_config = os.path.join(
        slash_share, 'config', 'mapless_reactive.yaml')
    sim_config = os.path.join(
        slash_share, 'config', 'jointv4_mco_sim.yaml')
    mux_config = os.path.join(
        slash_share, 'config', 'mapless_reactive_mux.yaml')
    map_stem = '/home/jetson/f1tenth_drl/maps/mco'

    bridge = Node(
        package='roboracer_china_2025',
        executable='jointv4_mco_sim_node',
        name='jointv4_mco_bridge',
        output='screen',
        parameters=[{
            'ego_namespace': 'ego_racecar',
            'ego_scan_topic': '/scan',
            'ego_odom_topic': 'odom',
            'ego_opp_odom_topic': 'opp_odom',
            'ego_drive_topic': '/ackermann_cmd',
            'opp_namespace': 'opp_racecar',
            'opp_scan_topic': '/opp_scan',
            'opp_odom_topic': 'odom',
            'opp_ego_odom_topic': 'opp_odom',
            'opp_drive_topic': '/opp_drive',
            'scan_distance_to_base_link': 0.27,
            'scan_fov': 4.7,
            'scan_beams': 1080,
            'map_path': map_stem,
            'map_img_ext': '.png',
            'num_agent': 1,
            'sx': 0.0,
            'sy': 0.0,
            'stheta': 0.24497866312686414,
            'sx1': 2.0,
            'sy1': 0.5,
            'stheta1': 0.0,
            'kb_teleop': False,
        }],
        remappings=[('ego_racecar/odom', '/odom')])

    mux = Node(
        package='ackermann_mux',
        executable='ackermann_mux',
        name='ackermann_mux',
        output='screen',
        parameters=[mux_config],
        remappings=[('ackermann_cmd', '/safety/mux_cmd_debug')])

    watchdog = Node(
        package='roboracer_china_2025',
        executable='command_watchdog_node',
        name='command_watchdog_node',
        output='screen',
        parameters=[planner_config])

    planner = Node(
        package='roboracer_china_2025',
        executable='mapless_reactive_node',
        name='mapless_reactive_node',
        output='screen',
        parameters=[planner_config, sim_config])

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_stem + '.yaml',
            'topic': 'map',
            'frame_id': 'map',
            'use_sim_time': False,
        }])
    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_jointv4_sim',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server'],
        }])

    robot_description = Command([
        'xacro ',
        os.path.join(gym_share, 'launch', 'ego_racecar.xacro')])
    robot_state = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
        remappings=[('/robot_description', '/ego_robot_description')])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='jointv4_mco_rviz',
        output='screen',
        arguments=['-d', os.path.join(
            gym_share, 'launch', 'gym_bridge.rviz')])

    return LaunchDescription([
        watchdog,
        mux,
        bridge,
        map_server,
        lifecycle,
        robot_state,
        planner,
        rviz,
    ])
