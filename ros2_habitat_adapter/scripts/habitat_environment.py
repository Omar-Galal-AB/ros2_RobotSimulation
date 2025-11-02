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
Habitat Environment Wrapper

This module provides a wrapper interface for AI Habitat simulation environment.
It abstracts the Habitat API to provide a consistent interface for robot control
compatible with the ros2_RobotSimulation framework.
"""

import numpy as np
from typing import Dict, List, Optional, Tuple, Any
import logging

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class HabitatEnvironment:
    """
    Wrapper class for AI Habitat environment.
    
    This class provides an interface to control robots in Habitat simulation,
    bridging the gap between ROS2 robot commands and Habitat's API.
    """
    
    def __init__(self, config_path: Optional[str] = None):
        """
        Initialize the Habitat environment.
        
        Args:
            config_path: Path to Habitat configuration file (optional)
        """
        self.config_path = config_path
        self.sim = None
        self.agent_id = 0
        self.current_joint_positions = None
        self.current_ee_pose = None
        
        # Robot model specific parameters
        self.robot_model = None
        self.dof = 6  # Default degrees of freedom
        
        logger.info("HabitatEnvironment initialized")
    
    def initialize_simulation(self, robot_model: str = "ur3", scene_path: Optional[str] = None):
        """
        Initialize the Habitat simulation with specified robot and scene.
        
        Args:
            robot_model: Robot model name (e.g., 'ur3', 'panda', 'irb120')
            scene_path: Path to scene file for Habitat
        """
        self.robot_model = robot_model
        
        # Set DOF based on robot model
        if robot_model == "iiwa" or robot_model == "panda":
            self.dof = 7
        else:
            self.dof = 6
        
        # Initialize default joint positions
        self.current_joint_positions = np.zeros(self.dof)
        self.current_ee_pose = {
            'position': np.array([0.0, 0.0, 0.0]),
            'orientation': np.array([0.0, 0.0, 0.0, 1.0])  # quaternion (x, y, z, w)
        }
        
        logger.info(f"Simulation initialized with robot model: {robot_model} (DOF: {self.dof})")
        
        # Note: Actual Habitat sim initialization would happen here
        # For now, this is a mock implementation that can be extended
        # when habitat-sim is available in the environment
        try:
            import habitat_sim
            # Initialize actual Habitat simulation
            logger.info("Habitat-sim package detected, initializing simulation...")
            # self.sim = habitat_sim.Simulator(...)
        except ImportError:
            logger.warning("habitat-sim not installed. Running in mock mode.")
            logger.warning("Install habitat-sim for full functionality: pip install habitat-sim")
    
    def set_joint_positions(self, joint_positions: List[float]) -> bool:
        """
        Set robot joint positions in Habitat simulation.
        
        Args:
            joint_positions: List of joint angle values in radians
            
        Returns:
            True if successful, False otherwise
        """
        if len(joint_positions) != self.dof:
            logger.error(f"Expected {self.dof} joint positions, got {len(joint_positions)}")
            return False
        
        self.current_joint_positions = np.array(joint_positions)
        
        # In actual implementation, this would send commands to Habitat
        if self.sim is not None:
            # self.sim.set_agent_state(...)
            pass
        
        logger.info(f"Joint positions set: {joint_positions}")
        return True
    
    def get_joint_positions(self) -> List[float]:
        """
        Get current robot joint positions from Habitat simulation.
        
        Returns:
            List of current joint angle values in radians
        """
        return self.current_joint_positions.tolist()
    
    def set_end_effector_pose(self, position: List[float], orientation: List[float]) -> bool:
        """
        Set end-effector pose in Habitat simulation.
        
        Args:
            position: [x, y, z] position in meters
            orientation: Orientation as quaternion [x, y, z, w] or euler angles [roll, pitch, yaw]
            
        Returns:
            True if successful, False otherwise
        """
        self.current_ee_pose['position'] = np.array(position)
        self.current_ee_pose['orientation'] = np.array(orientation)
        
        logger.info(f"End-effector pose set - Position: {position}, Orientation: {orientation}")
        return True
    
    def get_end_effector_pose(self) -> Dict[str, np.ndarray]:
        """
        Get current end-effector pose from Habitat simulation.
        
        Returns:
            Dictionary with 'position' and 'orientation' keys
        """
        return self.current_ee_pose
    
    def compute_inverse_kinematics(self, position: List[float], orientation: List[float]) -> Optional[List[float]]:
        """
        Compute inverse kinematics to get joint positions for desired end-effector pose.
        
        Args:
            position: Target position [x, y, z]
            orientation: Target orientation (quaternion or euler angles)
            
        Returns:
            List of joint positions, or None if IK fails
        """
        # This would use Habitat's IK solver or an external one
        # For now, return current joint positions as placeholder
        logger.info(f"IK computation requested for position: {position}, orientation: {orientation}")
        
        # In real implementation:
        # if self.sim is not None:
        #     joint_positions = self.sim.inverse_kinematics(position, orientation)
        #     return joint_positions
        
        return self.current_joint_positions.tolist()
    
    def get_observations(self) -> Dict[str, Any]:
        """
        Get current observations from Habitat simulation (RGB, depth, sensor data).
        
        Returns:
            Dictionary containing observation data
        """
        observations = {
            'rgb': None,
            'depth': None,
            'joint_positions': self.current_joint_positions.tolist(),
            'ee_pose': self.current_ee_pose
        }
        
        if self.sim is not None:
            # Get actual observations from Habitat
            # observations = self.sim.get_sensor_observations()
            pass
        
        return observations
    
    def step(self, action: Optional[Dict] = None) -> Dict[str, Any]:
        """
        Step the simulation forward.
        
        Args:
            action: Optional action to execute
            
        Returns:
            Observations after the step
        """
        if self.sim is not None:
            # self.sim.step(action)
            pass
        
        return self.get_observations()
    
    def reset(self):
        """Reset the Habitat simulation to initial state."""
        self.current_joint_positions = np.zeros(self.dof)
        self.current_ee_pose = {
            'position': np.array([0.0, 0.0, 0.0]),
            'orientation': np.array([0.0, 0.0, 0.0, 1.0])
        }
        
        if self.sim is not None:
            # self.sim.reset()
            pass
        
        logger.info("Habitat environment reset")
    
    def close(self):
        """Close the Habitat simulation."""
        if self.sim is not None:
            # self.sim.close()
            pass
        
        logger.info("Habitat environment closed")
    
    def execute_trajectory(self, waypoints: List[List[float]], speed: float = 1.0) -> bool:
        """
        Execute a trajectory through multiple waypoints.
        
        Args:
            waypoints: List of joint position waypoints
            speed: Speed factor (0.0 to 1.0)
            
        Returns:
            True if successful, False otherwise
        """
        logger.info(f"Executing trajectory with {len(waypoints)} waypoints at speed {speed}")
        
        for i, waypoint in enumerate(waypoints):
            success = self.set_joint_positions(waypoint)
            if not success:
                logger.error(f"Failed to reach waypoint {i}")
                return False
            
            # Step simulation
            self.step()
        
        logger.info("Trajectory execution completed")
        return True
