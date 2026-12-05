# CLAUDE.md

ROS 2 Jazzy workspace for the Arctos 6-axis arm (MKS SERVO42D/57D servos on CAN `can0`).
Layout, build and run instructions are in `README.md`; how the control loop works is in
`docs/pid.md`.

## Real hardware

- Never move a joint on the real arm without the user's explicit OK for that specific move.
  The user starts and stops the real hardware (`realbot.sh`); don't launch it yourself.
- Mock and Gazebo tests share ROS names with the real arm. Before starting one, export a
  non-zero `ROS_DOMAIN_ID` and a unique `GZ_PARTITION` in the same shell, and abort if they
  aren't set. Otherwise a second controller manager can open the real CAN bus.
- Only stop processes you started: check a process's `ROS_DOMAIN_ID` in `/proc/<pid>/environ`
  before killing it.
- There is no homing: the encoders zero at power-up, so the arm must be in its zero pose then.

## Build and test

```bash
colcon build --symlink-install --packages-up-to arctos_bringup
colcon test --packages-select actuator_pid_control && colcon test-result --verbose
```

## Decisions to keep

- `arm_controller` sends velocity commands (CAN 0xF6) with the tuned per-joint gains in
  `src/arctos_bringup/config/real_controllers.yaml`; the position loop runs in ROS.
- B/C form a differential wrist mechanically, but the joint-to-servo mapping stays 1:1.
- The home pose (`task_server` task 0) is all joints at zero.
- Bringup (real arm and Gazebo) uses one controller config, `real_controllers.yaml`. The
  `actuator_pid_control/config/*_pid.yaml` files belong to the PID tuning launches.

## Repo

- Work on a branch and open a PR; PRs are merged with merge commits.
- `gh pr edit` fails on this repo (Projects classic); edit a PR description with
  `gh api -X PATCH repos/roachhuang/arctos-ros2/pulls/<n> -F body=@<file>`.
