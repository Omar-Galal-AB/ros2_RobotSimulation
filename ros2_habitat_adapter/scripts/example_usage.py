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
Example usage of the Habitat Adapter

This script demonstrates how to use the Habitat adapter with various robot actions.
"""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from ros2_data.action import MoveJ, MoveL, MoveXYZW
from ros2_data.msg import JointPose


class HabitatAdapterExample(Node):
    """Example node demonstrating Habitat adapter usage."""
    
    def __init__(self):
        super().__init__('habitat_adapter_example')
        
        # Create action clients
        self.movej_client = ActionClient(self, MoveJ, 'MoveJ')
        self.movel_client = ActionClient(self, MoveL, 'MoveL')
        self.movexyzw_client = ActionClient(self, MoveXYZW, 'MoveXYZW')
        
        self.get_logger().info("Waiting for action servers...")
        self.movej_client.wait_for_server()
        self.movel_client.wait_for_server()
        self.movexyzw_client.wait_for_server()
        self.get_logger().info("Action servers ready!")
    
    def send_movej_goal(self, joint_positions, speed=1.0):
        """Send a MoveJ goal to the adapter."""
        goal_msg = MoveJ.Goal()
        
        # Create JointPose message
        jp = JointPose()
        jp.joint1 = joint_positions[0]
        jp.joint2 = joint_positions[1]
        jp.joint3 = joint_positions[2]
        jp.joint4 = joint_positions[3]
        jp.joint5 = joint_positions[4]
        jp.joint6 = joint_positions[5]
        
        goal_msg.goal = jp
        goal_msg.speed = speed
        
        self.get_logger().info(f"Sending MoveJ goal: {joint_positions}")
        future = self.movej_client.send_goal_async(goal_msg)
        return future
    
    def send_movel_goal(self, move_xyz, speed=1.0):
        """Send a MoveL goal to the adapter."""
        goal_msg = MoveL.Goal()
        goal_msg.movex = move_xyz[0]
        goal_msg.movey = move_xyz[1]
        goal_msg.movez = move_xyz[2]
        goal_msg.speed = speed
        
        self.get_logger().info(f"Sending MoveL goal: {move_xyz}")
        future = self.movel_client.send_goal_async(goal_msg)
        return future
    
    def send_movexyzw_goal(self, position, orientation, speed=1.0):
        """Send a MoveXYZW goal to the adapter."""
        goal_msg = MoveXYZW.Goal()
        goal_msg.positionx = position[0]
        goal_msg.positiony = position[1]
        goal_msg.positionz = position[2]
        goal_msg.yaw = orientation[0]
        goal_msg.pitch = orientation[1]
        goal_msg.roll = orientation[2]
        goal_msg.speed = speed
        
        self.get_logger().info(f"Sending MoveXYZW goal: pos={position}, ori={orientation}")
        future = self.movexyzw_client.send_goal_async(goal_msg)
        return future
    
    def run_example_sequence(self):
        """Run an example sequence of robot movements."""
        
        self.get_logger().info("=" * 60)
        self.get_logger().info("Starting example sequence with Habitat adapter")
        self.get_logger().info("=" * 60)
        
        # Example 1: Move to home position
        self.get_logger().info("\n[1/3] Moving to home position...")
        future = self.send_movej_goal([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if future.result() is not None:
            self.get_logger().info("✓ Home position reached")
        
        # Example 2: Execute linear movement
        self.get_logger().info("\n[2/3] Executing linear movement...")
        future = self.send_movel_goal([0.1, 0.0, 0.1], speed=0.5)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if future.result() is not None:
            self.get_logger().info("✓ Linear movement completed")
        
        # Example 3: Move to specific pose
        self.get_logger().info("\n[3/3] Moving to specific pose...")
        future = self.send_movexyzw_goal(
            position=[0.5, 0.2, 0.3],
            orientation=[0.0, 0.0, 1.57],
            speed=0.8
        )
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if future.result() is not None:
            self.get_logger().info("✓ Pose reached")
        
        self.get_logger().info("\n" + "=" * 60)
        self.get_logger().info("Example sequence completed!")
        self.get_logger().info("=" * 60)


def main(args=None):
    """Main function."""
    rclpy.init(args=args)
    
    try:
        example_node = HabitatAdapterExample()
        
        # Run the example sequence
        example_node.run_example_sequence()
        
        example_node.get_logger().info("\nExample completed. Press Ctrl+C to exit.")
        
        # Keep node running
        rclpy.spin(example_node)
        
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
