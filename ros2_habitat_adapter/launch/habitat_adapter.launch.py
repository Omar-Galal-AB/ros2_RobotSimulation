#!/usr/bin/env python3

# ===================================== COPYRIGHT ===================================== #
#                                                                                       #
#  IFRA (Intelligent Flexible Robotics and Assembly) Group, CRANFIELD UNIVERSITY        #
#  Created on behalf of the IFRA Group at Cranfield University, United Kingdom          #
#  E-mail: IFRA@cranfield.ac.uk                                                         #
#                                                                                       #
#  Licensed under the Apache-2.0 License.                                               #
#  You may not use this file except in compliance with the License.                     #
#  You may obtain a copy of the License at: http://www.apache.org/licenses/LICENSE-2.0  #
#                                                                                       #
#  Unless required by applicable law or agreed to in writing, software distributed      #
#  under the License is distributed on an "as-is" basis, without warranties or          #
#  conditions of any kind, either express or implied. See the License for the specific  #
#  language governing permissions and limitations under the License.                    #
#                                                                                       #
#  IFRA Group - Cranfield University                                                    #
#  AUTHORS: IFRA Group                                                                  #
#                                                                                       #
#  Date: November, 2025.                                                                #
#                                                                                       #
# ===================================== COPYRIGHT ===================================== #

"""
Launch file for Habitat Adapter

This launch file starts the Habitat adapter node that bridges ROS2 robot actions
with Meta's AI Habitat embodied AI simulation platform.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for Habitat adapter."""
    
    # Declare launch arguments
    robot_model_arg = DeclareLaunchArgument(
        'robot_model',
        default_value='ur3',
        description='Robot model to use (ur3, ur5, ur10, panda, iiwa, irb120, irb1200, irb6640, cr35ia)'
    )
    
    scene_path_arg = DeclareLaunchArgument(
        'scene_path',
        default_value='',
        description='Path to Habitat scene file (optional)'
    )
    
    config_path_arg = DeclareLaunchArgument(
        'config_path',
        default_value='',
        description='Path to Habitat configuration file (optional)'
    )
    
    # Create Habitat adapter node
    habitat_adapter_node = Node(
        package='ros2_habitat_adapter',
        executable='habitat_adapter.py',
        name='habitat_adapter',
        output='screen',
        parameters=[{
            'robot_model': LaunchConfiguration('robot_model'),
            'scene_path': LaunchConfiguration('scene_path'),
            'config_path': LaunchConfiguration('config_path'),
        }]
    )
    
    return LaunchDescription([
        robot_model_arg,
        scene_path_arg,
        config_path_arg,
        habitat_adapter_node,
    ])
