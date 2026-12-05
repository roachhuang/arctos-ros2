# arctos_bringup

Launch files, controller config and scripts to run the Arctos arm with ros2_control and
MoveIt. The servo driver is `actuator_pid_control/ActuatorSystem` (MKS SERVO42D/57D over
CAN); see `actuator_pid_control/README.md` for the driver, PID tuning and CAN setup.

## Start the real arm

```bash
# Servos powered, arm in its zero pose (encoders zero at power-up), can0 up at 500 kbit/s
src/arctos_bringup/scripts/realbot.sh                     # everything
src/arctos_bringup/scripts/realbot.sh use_remote:=false   # without the Alexa interface
src/arctos_bringup/scripts/realbot.sh use_rviz:=false     # headless
```

Ctrl-C stops the launch normally, so the hardware interface stops the servos.

## Start the simulation

```bash
src/arctos_bringup/scripts/gz.sh                          # Gazebo, MoveIt, RViz
src/arctos_bringup/scripts/gz.sh headless:=true           # no Gazebo window
```

Gazebo runs the same `real_controllers.yaml` through gz_ros2_control (URDF `is_sim:=true`).
Don't run `gz.sh` and `realbot.sh` at the same time: both use the same controller and
MoveIt names in the same ROS domain.

## Launch structure

```
realbot.sh                      sources the workspace, checks can0, then:
└── real_robot.launch.py
    ├── controller.launch.py
    │   ├── robot_state_publisher         /robot_description, TF
    │   └── controller_manager            100 Hz, config/real_controllers.yaml
    │       ├── arm (ActuatorSystem)      MKS servos X..C over CAN: 0x31 encoder read,
    │       │                             0xF6 speed command, every cycle
    │       ├── gripper (GenericSystem)   Right_jaw_joint, simulated
    │       ├── joint_state_broadcaster   /joint_states
    │       ├── arm_controller            JointTrajectoryController, velocity command,
    │       │                             PID gains tuned per joint
    │       └── gripper_controller        JointTrajectoryController, position command
    ├── arctos_moveit_config/move_group.launch.py
    ├── arctos_moveit_config/moveit_rviz.launch.py   (use_rviz)
    └── arctos_remote/alexa.launch.py                (use_remote)
```

## Control loop

```
MoveIt trajectory → arm_controller:  cmd = ff * desired_velocity + p * position_error
                  → ActuatorSystem:  rad/s → motor RPM → CAN 0xF6
                  → MKS servo:       its own speed and current (FOC) loops
encoder (0x31)    → ActuatorSystem → joint position → arm_controller, /joint_states
```

The position loop runs in ROS; the servos close only their speed and current loops. Gains
are in `config/real_controllers.yaml` (`gains` per joint) and match
`actuator_pid_control/config/arctos_pid.yaml`.

## Files

| File | Purpose |
|---|---|
| `config/real_controllers.yaml` | The controller config for the arm and gripper |
| `launch/real_robot.launch.py` | Full real-robot bringup (used by `realbot.sh`) |
| `launch/controller.launch.py` | robot_state_publisher, controller manager and spawners |
| `launch/sim_robot.launch.py` | Gazebo Sim + MoveIt + RViz (used by `gz.sh`) |
| `scripts/realbot.sh` | Start the real arm |
| `scripts/gz.sh` | Start the simulation (`headless:=true` for no Gazebo window) |

## Checks

```bash
ros2 control list_controllers            # arm_controller, gripper_controller, joint_state_broadcaster active
ros2 control list_hardware_components    # arm (ActuatorSystem) and gripper active
ros2 topic hz /arm_controller/controller_state   # ~100 Hz
```
