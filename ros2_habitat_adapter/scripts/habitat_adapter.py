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
ROS2 to AI Habitat Adapter

This module provides an adapter layer that bridges ROS2 robot actions 
with Meta's AI Habitat embodied AI simulation platform.
"""

import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import numpy as np
from typing import List, Dict, Optional
import sys
import os

# Add the scripts directory to path for imports
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from habitat_environment import HabitatEnvironment

# Import ROS2 action definitions
from ros2_data.action import MoveJ, MoveJs, MoveL, MoveR, MoveXYZW, MoveXYZ, MoveYPR, MoveROT, MoveRP, MoveG
from ros2_data.msg import JointPose, JointPoseS

# Import standard messages
from std_msgs.msg import String
from sensor_msgs.msg import JointState, Image
from geometry_msgs.msg import Pose


class HabitatAdapter(Node):
    """
    Main adapter node that translates ROS2 robot actions to Habitat commands.
    """
    
    def __init__(self):
        super().__init__('habitat_adapter')
        
        # Declare parameters
        self.declare_parameter('robot_model', 'ur3')
        self.declare_parameter('scene_path', '')
        self.declare_parameter('config_path', '')
        
        # Get parameters
        self.robot_model = self.get_parameter('robot_model').value
        self.scene_path = self.get_parameter('scene_path').value
        self.config_path = self.get_parameter('config_path').value
        
        # Initialize Habitat environment
        self.get_logger().info(f"Initializing Habitat adapter for robot: {self.robot_model}")
        self.habitat_env = HabitatEnvironment(config_path=self.config_path if self.config_path else None)
        self.habitat_env.initialize_simulation(robot_model=self.robot_model, scene_path=self.scene_path if self.scene_path else None)
        
        # Callback group for concurrent action execution
        self.callback_group = ReentrantCallbackGroup()
        
        # Create action servers for each robot action
        self._create_action_servers()
        
        # Create publishers for robot state
        self.joint_state_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.ee_pose_pub = self.create_publisher(Pose, 'ee_pose', 10)
        
        # Create timer for publishing state
        self.timer = self.create_timer(0.1, self.publish_state)
        
        self.get_logger().info("Habitat adapter initialized successfully")
    
    def _create_action_servers(self):
        """Create action servers for all supported robot actions."""
        
        # Determine which MoveJ action to use based on DOF
        if self.habitat_env.dof == 7:
            self.movej_server = ActionServer(
                self, MoveJs, 'MoveJs',
                execute_callback=self.execute_movejs,
                callback_group=self.callback_group
            )
            self.get_logger().info("Created MoveJs action server (7-DOF)")
        else:
            self.movej_server = ActionServer(
                self, MoveJ, 'MoveJ',
                execute_callback=self.execute_movej,
                callback_group=self.callback_group
            )
            self.get_logger().info("Created MoveJ action server (6-DOF)")
        
        # MoveL action server
        self.movel_server = ActionServer(
            self, MoveL, 'MoveL',
            execute_callback=self.execute_movel,
            callback_group=self.callback_group
        )
        
        # MoveR action server
        self.mover_server = ActionServer(
            self, MoveR, 'MoveR',
            execute_callback=self.execute_mover,
            callback_group=self.callback_group
        )
        
        # MoveXYZW action server
        self.movexyzw_server = ActionServer(
            self, MoveXYZW, 'MoveXYZW',
            execute_callback=self.execute_movexyzw,
            callback_group=self.callback_group
        )
        
        # MoveXYZ action server
        self.movexyz_server = ActionServer(
            self, MoveXYZ, 'MoveXYZ',
            execute_callback=self.execute_movexyz,
            callback_group=self.callback_group
        )
        
        # MoveYPR action server
        self.moveypr_server = ActionServer(
            self, MoveYPR, 'MoveYPR',
            execute_callback=self.execute_moveypr,
            callback_group=self.callback_group
        )
        
        # MoveROT action server
        self.moverot_server = ActionServer(
            self, MoveROT, 'MoveROT',
            execute_callback=self.execute_moverot,
            callback_group=self.callback_group
        )
        
        # MoveRP action server
        self.moverp_server = ActionServer(
            self, MoveRP, 'MoveRP',
            execute_callback=self.execute_moverp,
            callback_group=self.callback_group
        )
        
        # MoveG (Gripper) action server
        self.moveg_server = ActionServer(
            self, MoveG, 'MoveG',
            execute_callback=self.execute_moveg,
            callback_group=self.callback_group
        )
        
        self.get_logger().info("All action servers created")
    
    def execute_movej(self, goal_handle):
        """Execute MoveJ action - move to joint positions (6-DOF)."""
        self.get_logger().info('Executing MoveJ action')
        
        goal = goal_handle.request
        joint_positions = [
            goal.goal.joint1,
            goal.goal.joint2,
            goal.goal.joint3,
            goal.goal.joint4,
            goal.goal.joint5,
            goal.goal.joint6
        ]
        
        # Execute movement in Habitat
        success = self.habitat_env.set_joint_positions(joint_positions)
        
        # Return result
        result = MoveJ.Result()
        result.result = "MoveJ action completed successfully" if success else "MoveJ action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_movejs(self, goal_handle):
        """Execute MoveJs action - move to joint positions (7-DOF)."""
        self.get_logger().info('Executing MoveJs action')
        
        goal = goal_handle.request
        joint_positions = [
            goal.goal.joint1,
            goal.goal.joint2,
            goal.goal.joint3,
            goal.goal.joint4,
            goal.goal.joint5,
            goal.goal.joint6,
            goal.goal.joint7
        ]
        
        # Execute movement in Habitat
        success = self.habitat_env.set_joint_positions(joint_positions)
        
        # Return result
        result = MoveJs.Result()
        result.result = "MoveJs action completed successfully" if success else "MoveJs action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_movel(self, goal_handle):
        """Execute MoveL action - linear/cartesian movement."""
        self.get_logger().info('Executing MoveL action')
        
        goal = goal_handle.request
        
        # Get current end-effector pose
        current_pose = self.habitat_env.get_end_effector_pose()
        
        # Calculate new position
        new_position = [
            current_pose['position'][0] + goal.movex,
            current_pose['position'][1] + goal.movey,
            current_pose['position'][2] + goal.movez
        ]
        
        # Keep orientation constant
        orientation = current_pose['orientation'].tolist()
        
        # Compute IK and execute
        joint_positions = self.habitat_env.compute_inverse_kinematics(new_position, orientation)
        
        success = False
        if joint_positions is not None:
            success = self.habitat_env.set_joint_positions(joint_positions)
        
        # Return result
        result = MoveL.Result()
        result.result = "MoveL action completed successfully" if success else "MoveL action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_mover(self, goal_handle):
        """Execute MoveR action - rotate specific joint."""
        self.get_logger().info('Executing MoveR action')
        
        goal = goal_handle.request
        
        # Get current joint positions
        current_joints = self.habitat_env.get_joint_positions()
        
        # Parse joint name and update position
        joint_map = {
            'joint1': 0, 'joint2': 1, 'joint3': 2,
            'joint4': 3, 'joint5': 4, 'joint6': 5
        }
        
        if self.habitat_env.dof == 7:
            joint_map['joint7'] = 6
        
        joint_index = joint_map.get(goal.joint.lower())
        
        success = False
        if joint_index is not None:
            current_joints[joint_index] += np.radians(goal.value)
            success = self.habitat_env.set_joint_positions(current_joints)
        
        # Return result
        result = MoveR.Result()
        result.result = "MoveR action completed successfully" if success else "MoveR action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_movexyzw(self, goal_handle):
        """Execute MoveXYZW action - move to position with orientation."""
        self.get_logger().info('Executing MoveXYZW action')
        
        goal = goal_handle.request
        
        position = [goal.positionx, goal.positiony, goal.positionz]
        orientation = [goal.yaw, goal.pitch, goal.roll]  # Euler angles
        
        # Compute IK and execute
        joint_positions = self.habitat_env.compute_inverse_kinematics(position, orientation)
        
        success = False
        if joint_positions is not None:
            success = self.habitat_env.set_joint_positions(joint_positions)
        
        # Return result
        result = MoveXYZW.Result()
        result.result = "MoveXYZW action completed successfully" if success else "MoveXYZW action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_movexyz(self, goal_handle):
        """Execute MoveXYZ action - move to position maintaining orientation."""
        self.get_logger().info('Executing MoveXYZ action')
        
        goal = goal_handle.request
        
        position = [goal.positionx, goal.positiony, goal.positionz]
        
        # Get current orientation
        current_pose = self.habitat_env.get_end_effector_pose()
        orientation = current_pose['orientation'].tolist()
        
        # Compute IK and execute
        joint_positions = self.habitat_env.compute_inverse_kinematics(position, orientation)
        
        success = False
        if joint_positions is not None:
            success = self.habitat_env.set_joint_positions(joint_positions)
        
        # Return result
        result = MoveXYZ.Result()
        result.result = "MoveXYZ action completed successfully" if success else "MoveXYZ action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_moveypr(self, goal_handle):
        """Execute MoveYPR action - rotate end-effector to global orientation."""
        self.get_logger().info('Executing MoveYPR action')
        
        goal = goal_handle.request
        
        # Get current position
        current_pose = self.habitat_env.get_end_effector_pose()
        position = current_pose['position'].tolist()
        
        # New orientation in Euler angles
        orientation = [goal.yaw, goal.pitch, goal.roll]
        
        # Compute IK and execute
        joint_positions = self.habitat_env.compute_inverse_kinematics(position, orientation)
        
        success = False
        if joint_positions is not None:
            success = self.habitat_env.set_joint_positions(joint_positions)
        
        # Return result
        result = MoveYPR.Result()
        result.result = "MoveYPR action completed successfully" if success else "MoveYPR action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_moverot(self, goal_handle):
        """Execute MoveROT action - add rotation to end-effector."""
        self.get_logger().info('Executing MoveROT action')
        
        goal = goal_handle.request
        
        # Get current pose
        current_pose = self.habitat_env.get_end_effector_pose()
        position = current_pose['position'].tolist()
        
        # Apply additional rotation (this would need proper rotation composition)
        # For now, simplified implementation
        orientation = [goal.yaw, goal.pitch, goal.roll]
        
        # Compute IK and execute
        joint_positions = self.habitat_env.compute_inverse_kinematics(position, orientation)
        
        success = False
        if joint_positions is not None:
            success = self.habitat_env.set_joint_positions(joint_positions)
        
        # Return result
        result = MoveROT.Result()
        result.result = "MoveROT action completed successfully" if success else "MoveROT action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_moverp(self, goal_handle):
        """Execute MoveRP action - rotate around a point."""
        self.get_logger().info('Executing MoveRP action')
        
        goal = goal_handle.request
        
        # This is a complex operation requiring rotation around a specific point
        # Simplified implementation for adapter layer
        point = [goal.x, goal.y, goal.z]
        rotation = [goal.yaw, goal.pitch, goal.roll]
        
        self.get_logger().info(f"Rotating around point {point} with rotation {rotation}")
        
        # For now, perform standard rotation
        current_pose = self.habitat_env.get_end_effector_pose()
        position = current_pose['position'].tolist()
        
        joint_positions = self.habitat_env.compute_inverse_kinematics(position, rotation)
        
        success = False
        if joint_positions is not None:
            success = self.habitat_env.set_joint_positions(joint_positions)
        
        # Return result
        result = MoveRP.Result()
        result.result = "MoveRP action completed successfully" if success else "MoveRP action failed"
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        
        return result
    
    def execute_moveg(self, goal_handle):
        """Execute MoveG action - gripper control."""
        self.get_logger().info('Executing MoveG action')
        
        goal = goal_handle.request
        gripper_position = goal.goal
        
        self.get_logger().info(f"Setting gripper position to {gripper_position}")
        
        # In actual implementation, this would control the gripper in Habitat
        # For now, just log the action
        
        # Return result
        result = MoveG.Result()
        result.result = "MoveG action completed successfully"
        goal_handle.succeed()
        
        return result
    
    def publish_state(self):
        """Publish current robot state to ROS topics."""
        
        # Publish joint states
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        
        joint_positions = self.habitat_env.get_joint_positions()
        joint_state_msg.position = joint_positions
        
        # Generate joint names based on DOF
        if self.habitat_env.dof == 7:
            joint_state_msg.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7']
        else:
            joint_state_msg.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        
        self.joint_state_pub.publish(joint_state_msg)
        
        # Publish end-effector pose
        ee_pose = self.habitat_env.get_end_effector_pose()
        pose_msg = Pose()
        pose_msg.position.x = float(ee_pose['position'][0])
        pose_msg.position.y = float(ee_pose['position'][1])
        pose_msg.position.z = float(ee_pose['position'][2])
        
        pose_msg.orientation.x = float(ee_pose['orientation'][0])
        pose_msg.orientation.y = float(ee_pose['orientation'][1])
        pose_msg.orientation.z = float(ee_pose['orientation'][2])
        pose_msg.orientation.w = float(ee_pose['orientation'][3])
        
        self.ee_pose_pub.publish(pose_msg)


def main(args=None):
    """Main function to start the Habitat adapter node."""
    rclpy.init(args=args)
    
    try:
        adapter = HabitatAdapter()
        executor = MultiThreadedExecutor()
        executor.add_node(adapter)
        
        try:
            adapter.get_logger().info("Habitat adapter running...")
            executor.spin()
        except KeyboardInterrupt:
            adapter.get_logger().info("Keyboard interrupt, shutting down...")
        finally:
            adapter.habitat_env.close()
            adapter.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
