# arctos-ros2

ROS 2 Jazzy workspace for the Arctos 6-axis robot arm: MKS SERVO42D/57D servos over CAN,
ros2_control with PID position loops tuned per joint, MoveIt 2, and a Gazebo Sim model.

## Layout

```
src/
├── actuator_pid_control/   MKS servo CAN driver (ActuatorSystem ros2_control plugin),
│                           PID tuning launches, reference generator, tuning guide
├── arctos_bringup/         real-robot and Gazebo launches, real_controllers.yaml,
│                           realbot.sh and gz.sh
├── arctos_description/     URDF/xacro, meshes, ros2_control tags, display launches
├── arctos_moveit_config/   MoveIt 2 configuration (SRDF, kinematics, joint limits)
├── arctos_interfaces/      messages and actions (PoseCommand, Alexa)
├── arctos_remote/          task action server and Alexa skill bridge
└── experimental/           not used by realbot.sh or gz.sh: MoveIt commander examples,
                            MTC pick-and-place demo, RL training
docs/
├── pid.md                  how the arm's PID control works
├── control_loops_2026-12-03.pdf   before/after diagram of the control loops (snapshot)
├── setup.md                hardware prerequisites and setup notes
└── notes/                  git, ROS 2 actions, ros2_control, Raspberry Pi notes
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

This also builds the packages under `src/experimental/`; `mtc_tutorial` needs MoveIt Task
Constructor (`moveit_task_constructor_core`). To build only what the arm needs:

```bash
colcon build --symlink-install --packages-up-to arctos_bringup
```

The Alexa bridge (`arctos_remote`, started by `realbot.sh` unless `use_remote:=false`) also
needs the Python packages `flask`, `ask-sdk-core` and `flask-ask-sdk`.

## Run

```bash
# Real arm: servos powered, arm in its zero pose, can0 up at 500 kbit/s
src/arctos_bringup/scripts/realbot.sh            # ros2_control + MoveIt + RViz (+ Alexa)

# Simulation
src/arctos_bringup/scripts/gz.sh                 # Gazebo Sim + MoveIt + RViz
```

Run one or the other, not both. Details: [arctos_bringup/README.md](src/arctos_bringup/README.md).
PID tuning: [actuator_pid_control/README.md](src/actuator_pid_control/README.md) and
[docs/pid.md](docs/pid.md).

## Shell setup

Add to the end of `~/.bashrc`:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:/opt/ros/jazzy/lib
source /opt/ros/jazzy/setup.bash
source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash
source ~/projects/arctos-ros2/install/setup.bash
```

## License

Apache-2.0, see [LICENSE](LICENSE). `arctos_moveit_config` is BSD-3-Clause (MoveIt Setup
Assistant output).
