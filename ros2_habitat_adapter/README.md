# ros2_habitat_adapter

## Overview

The `ros2_habitat_adapter` package provides an adapter layer that bridges the ROS2 robot simulation framework with Meta's **AI Habitat** embodied AI simulation platform. This adapter enables seamless integration between the ros2_RobotSimulation ecosystem and Habitat's advanced simulation capabilities for embodied AI research.

## Features

- **ROS2 Action Server Integration**: Implements action servers for all standard robot actions (MoveJ, MoveL, MoveXYZW, etc.)
- **Habitat Environment Wrapper**: Provides a clean Python interface to Habitat's simulation API
- **Multi-Robot Support**: Compatible with all robots supported by ros2_RobotSimulation (UR3/5/10, Panda, IIWA, IRB series, CR35iA)
- **Real-time State Publishing**: Publishes joint states and end-effector poses to ROS2 topics
- **Configurable**: YAML-based configuration for Habitat settings and robot parameters
- **Extensible Design**: Easy to extend with additional Habitat features and sensors

## Architecture

```
┌─────────────────────┐
│   ROS2 Actions      │
│  (MoveJ, MoveL,     │
│   MoveXYZ, etc.)    │
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│  Habitat Adapter    │
│  (habitat_adapter.  │
│        py)          │
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│ Habitat Environment │
│     Wrapper         │
│ (habitat_environ-   │
│     ment.py)        │
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│   AI Habitat API    │
│  (habitat-sim/lab)  │
└─────────────────────┘
```

## Installation

### Prerequisites

1. **ROS2 Foxy** (or later) installed and configured
2. **ros2_RobotSimulation** repository installed
3. **AI Habitat** (habitat-sim and optionally habitat-lab)

### Installing AI Habitat

```bash
# Install habitat-sim (basic simulation)
conda install habitat-sim -c conda-forge -c aihabitat

# Or install from source for latest features
git clone https://github.com/facebookresearch/habitat-sim.git
cd habitat-sim
pip install -r requirements.txt
python setup.py install

# Optional: Install habitat-lab (for embodied AI tasks)
git clone https://github.com/facebookresearch/habitat-lab.git
cd habitat-lab
pip install -e .
```

### Installing ros2_habitat_adapter

The adapter is part of the ros2_RobotSimulation repository:

```bash
cd ~/dev_ws/src/ros2_RobotSimulation
# The ros2_habitat_adapter package should already be present

# Build the workspace
cd ~/dev_ws
colcon build --packages-select ros2_habitat_adapter
source install/setup.bash
```

## Usage

### Launching the Adapter

Launch the Habitat adapter for a specific robot:

```bash
# Launch with UR3 robot
ros2 launch ros2_habitat_adapter habitat_adapter.launch.py robot_model:=ur3

# Launch with Panda robot
ros2 launch ros2_habitat_adapter habitat_adapter.launch.py robot_model:=panda

# Launch with custom scene
ros2 launch ros2_habitat_adapter habitat_adapter.launch.py robot_model:=ur5 scene_path:=/path/to/scene.glb

# Launch with custom configuration
ros2 launch ros2_habitat_adapter habitat_adapter.launch.py robot_model:=irb120 config_path:=/path/to/config.yaml
```

### Supported Robot Models

- `ur3`, `ur5`, `ur10` - Universal Robots
- `panda` - Franka Emika Panda
- `iiwa` - KUKA LBR iiwa
- `irb120`, `irb1200`, `irb6640` - ABB Robots
- `cr35ia` - Fanuc CR-35iA

### Testing Robot Actions

Once the adapter is running, you can test robot actions using ROS2 action commands:

```bash
# Test MoveJ action (6-DOF robots)
ros2 action send_goal -f /MoveJ ros2_data/action/MoveJ "{goal: {joint1: 0.5, joint2: -0.5, joint3: 0.5, joint4: -0.5, joint5: 0.5, joint6: -0.5}, speed: 1.0}"

# Test MoveJs action (7-DOF robots like Panda)
ros2 action send_goal -f /MoveJs ros2_data/action/MoveJs "{goal: {joint1: 0.0, joint2: 0.0, joint3: 0.0, joint4: -1.57, joint5: 0.0, joint6: 1.87, joint7: 0.0}, speed: 1.0}"

# Test MoveL action (linear movement)
ros2 action send_goal -f /MoveL ros2_data/action/MoveL "{movex: 0.1, movey: 0.0, movez: 0.1, speed: 0.5}"

# Test MoveXYZW action (position + orientation)
ros2 action send_goal -f /MoveXYZW ros2_data/action/MoveXYZW "{positionx: 0.5, positiony: 0.2, positionz: 0.3, yaw: 0.0, pitch: 0.0, roll: 1.57, speed: 1.0}"
```

### Integration with ros2_execution

The adapter is fully compatible with the ros2_execution package for running programmed sequences:

```bash
# Run a program using Habitat adapter
ros2 run ros2_execution ros2_execution.py --ros-args -p PROGRAM_FILENAME:="your_program" -p ROBOT_MODEL:="ur3" -p EE_MODEL:="none"
```

### Monitoring Robot State

The adapter publishes robot state to standard ROS2 topics:

```bash
# View joint states
ros2 topic echo /joint_states

# View end-effector pose
ros2 topic echo /ee_pose
```

## Configuration

The adapter can be configured using the `config/habitat_config.yaml` file. Key configuration sections:

### Habitat Settings

```yaml
habitat:
  scene:
    dataset: "default"
    scene_id: "default"
  sensors:
    rgb_sensor:
      enabled: true
      width: 640
      height: 480
```

### Robot Parameters

```yaml
robots:
  ur3:
    dof: 6
    joint_limits:
      - [-3.14159, 3.14159]
      # ... more joints
```

### Adapter Settings

```yaml
adapter:
  state_publish_rate: 10.0
  action_timeout: 30.0
  debug: false
```

## Supported Actions

The adapter implements the following ROS2 actions:

| Action | Description | Supported Robots |
|--------|-------------|------------------|
| **MoveJ** | Move to joint positions (6-DOF) | UR3/5/10, IRB series, CR35iA |
| **MoveJs** | Move to joint positions (7-DOF) | Panda, IIWA |
| **MoveL** | Linear/Cartesian movement | All |
| **MoveR** | Rotate specific joint | All |
| **MoveXYZW** | Move to position with orientation | All |
| **MoveXYZ** | Move to position (maintain orientation) | All |
| **MoveYPR** | Set global end-effector orientation | All |
| **MoveROT** | Add rotation to end-effector | All |
| **MoveRP** | Rotate around a point | All |
| **MoveG** | Gripper control | All with gripper |

## Development

### Extending the Adapter

To add custom functionality:

1. **Extend HabitatEnvironment class** in `habitat_environment.py`:
   ```python
   def custom_function(self):
       # Your custom Habitat interaction
       pass
   ```

2. **Add new action server** in `habitat_adapter.py`:
   ```python
   self.custom_server = ActionServer(
       self, CustomAction, 'CustomAction',
       execute_callback=self.execute_custom,
       callback_group=self.callback_group
   )
   ```

### Mock Mode

The adapter includes a mock mode that works without habitat-sim installed, useful for development and testing. The adapter will automatically detect if habitat-sim is available and switch modes accordingly.

## Troubleshooting

### habitat-sim not found

If you see warnings about habitat-sim not being installed:

```bash
pip install habitat-sim
# or
conda install habitat-sim -c conda-forge -c aihabitat
```

### Action server timeout

Increase the timeout in the configuration:

```yaml
adapter:
  action_timeout: 60.0
```

### Joint limit violations

Check the robot-specific joint limits in `habitat_config.yaml` and ensure your commands respect these limits.

## Architecture Details

### HabitatEnvironment Class

The `HabitatEnvironment` class (`habitat_environment.py`) provides:

- Robot joint position control
- End-effector pose management
- Inverse kinematics computation
- Sensor observation retrieval
- Trajectory execution

### HabitatAdapter Class

The `HabitatAdapter` class (`habitat_adapter.py`) provides:

- ROS2 action server implementations
- State publishing to ROS2 topics
- Parameter management
- Multi-threaded action execution

## Performance Considerations

- The adapter publishes state at 10 Hz by default (configurable)
- Action execution is non-blocking using ROS2's action server architecture
- Multiple actions can be handled concurrently using callback groups

## Future Enhancements

Potential improvements for the adapter:

- Full sensor integration (RGB, depth, semantic segmentation)
- Advanced IK solvers integration
- Collision detection and avoidance
- Multi-agent support
- Real-time trajectory optimization
- Integration with Habitat's task and evaluation framework

## References

- [AI Habitat Project](https://aihabitat.org/)
- [Habitat-Sim GitHub](https://github.com/facebookresearch/habitat-sim)
- [Habitat-Lab GitHub](https://github.com/facebookresearch/habitat-lab)
- [ros2_RobotSimulation](https://github.com/IFRA-Cranfield/ros2_RobotSimulation)

## License

Licensed under the Apache-2.0 License. See the main repository LICENSE file for details.

## Citation

If you use this adapter in your research, please cite:

```
IFRA Group (2025) ROS2 Habitat Adapter - ros2_RobotSimulation. 
Cranfield University, UK.
```

## Contact

IFRA Group - Cranfield University  
E-mail: IFRA@cranfield.ac.uk

---

*Created by the IFRA (Intelligent Flexible Robotics and Assembly) Group at Cranfield University*
