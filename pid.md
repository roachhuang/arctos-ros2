# PID control of the Arctos arm

How the arm's joints are controlled now that the tuned PID gains are in use, why it is
built this way, and answers to the questions that came up while switching over.

## The core idea: the position loop moved from the servo into ROS

Each MKS SERVO42D / 57D runs three nested loops in its firmware: position, speed and
current (FOC). Whoever closes the **position** loop decides how the joint follows a
trajectory.

![Before and now: who closes the position loop](pid_control_loops.svg)

**Before**, ROS only forwarded target positions. The servo's own position loop, whose
gains cannot be set over CAN, did the control:

```
MoveIt ─► arm_controller (JTC, 10 Hz, no gains) ─position─► ArctosHardwareInterface
       ─► CAN 0xF5 absolute move (100 RPM, acc 10) ─► servo: [position loop] ─► speed ─► current ─► motor
                                                     joint state back to ROS: monitoring only
```

**Now**, the trajectory controller closes the position loop at 100 Hz with gains tuned on
this arm, and commands velocity. The servo's position loop is bypassed; its speed and
current loops still do the fast work:

```
MoveIt ─► arm_controller (JTC, 100 Hz) ─velocity─► ActuatorSystem
          [position loop: ff·v* + p·(q* − q)]
       ─► CAN 0xF6 speed (acc 245–250) ─► servo: position loop (bypassed) ─► [speed] ─► current ─► motor
                                           joint state (0x31 encoder) back to ROS: closes the loop
```

The control law, per joint, every 10 ms:

```
velocity command = ff · v_planned + p · (q_planned − q_measured),   clamped to ±max_velocity
```

- **Feedforward** (`ff`, 0.90–0.98) does most of the work during a move: it passes the
  planned velocity straight to the servo.
- **P** corrects what is left. The error decays with time constant 1/p, about 0.1 s at p = 10.
- **i = d = 0.** The servos hold against gravity on their own, and the motor already
  integrates velocity into position, so an integral term only wound up.

Merged in PR #4 (switch to `ActuatorSystem`, behaviour unchanged) and PR #5 (velocity
control with the tuned gains).

## What runs now

| Part | What | Where it is set |
|---|---|---|
| `arm_controller` | `JointTrajectoryController`, velocity command, position + velocity state, per-joint gains, 100 Hz | `src/arctos_bringup/config/real_controllers.yaml` |
| `joint_state_broadcaster` | publishes `/joint_states` | same file |
| `gripper_controller` | `parallel_gripper_action_controller`; **does not load** (plugin not installed, and it names `Left_jaw_joint`, which has no ros2_control interface) | same file |
| Arm hardware | `actuator_pid_control/ActuatorSystem` on `can0` | `src/arctos_description/urdf/arctos.ros2_control.xacro` |
| Gripper hardware | `mock_components/GenericSystem`; motor 7 is not driven | same file |
| Planning speed | MoveIt `default_velocity_scaling_factor` 0.05 | `src/arctos_moveit_config/config/joint_limits.yaml` |

The real-robot launch (`real_robot.launch.py` → `controller.launch.py`) loads
`arctos_bringup/config/real_controllers.yaml`. `use_fake_hardware:=true` simulates the arm
with `GenericSystem`, which integrates velocity into position (`calculate_dynamics`).

### Gains

Copied from `src/actuator_pid_control/config/arctos_pid.yaml`, where they were tuned on
the arm on 2026-12-03 (`feedforward_gain` there is `ff_velocity_scale` here).

| Joint | Motor, gear | p (1/s) | ff | Clamp (rad/s) | Acc byte | Tuned 0.2 rad step |
|---|---|---:|---:|---:|---:|---|
| X | 57D, 13.5:1 | 10 | 0.90 | 1.5 | 250 | 2.5 mrad overshoot, 395 ms settle, 0.58 mrad residual |
| Y | 57D, −150:1 | 5 | 0.98 | 0.5 | 250 | no overshoot, 753 ms settle, 0.05 mrad residual |
| Z | 42D, 150:1 | 6 | 0.98 | 0.5 | 245 | 1.5 mrad overshoot, 620 ms settle, 0.05 mrad residual |
| A | 42D, 48:1 | 8 | 0.95 | 1.5 | 245 | 1.4 mrad overshoot, 385 ms settle, 0.14 mrad residual |
| B | 42D, 67.82:1 | 8 | 0.95 | 1.5 | 245 | 0.3 mrad overshoot, 410 ms settle, 0.08 mrad residual |
| C | 42D, 67.82:1 | 8 | 0.96 | 1.5 | 245 | 0.2 mrad overshoot, 410 ms settle, 0.05 mrad residual |

If you retune, change both `arctos_pid.yaml` (tuning bench) and `real_controllers.yaml`
(robot). How to tune: `src/actuator_pid_control/README.md`, including the sine procedure
for `feedforward_gain`.

### Three setups compared

| | Before | Tuning bench (`arctos_pid.launch.py`) | Now |
|---|---|---|---|
| Reference | MoveIt trajectory | `reference_generator.py` (step, square, sine) | MoveIt trajectory |
| Controller | JTC, no gains | six `pid_controller` (`x_pid` … `c_pid`) | JTC with the tuned gains |
| Command interface | position | velocity | velocity |
| Update rate | 10 Hz | 100 Hz | 100 Hz |
| Hardware plugin | `ArctosHardwareInterface` | `ActuatorSystem` | `ActuatorSystem` |
| CAN command | 0xF5 absolute move | 0xF6 speed | 0xF6 speed |
| Position loop closed by | servo firmware | `pid_controller` in ROS | JTC in ROS |
| Servo acc byte | 10 | 245–250 | 245–250 |
| Lost servo reply | keeps the last position, no error | error after 20 missed reads | error after 20 missed reads |
| Joint limits in hardware | no | yes, with braking | yes, with braking |

## Questions and answers

### Is the PID stacked on top of the original controller?

On top of the servo's **speed and current** loops, yes; it **replaces** the servo's
**position** loop. ROS commands velocity (0xF6), so the servo's speed loop turns that into
motion and its current loop drives the coils. The servo's position loop (used by 0xF5
moves) is bypassed.

No `pid_controller` is stacked under the trajectory controller either. The JTC computes
the same law itself (next answer), so the tuned gains go straight into its `gains`.
Chaining the JTC into six `pid_controller`s is possible but adds complexity without
changing the control law.

`config/cascade_pid.yaml` shows a deeper cascade (ROS position loop → ROS velocity loop →
servo speed loop) for a single joint. The Arctos tuning did not need it.

### Why does the PID only apply to the velocity command interface?

1. **It is how the JTC works.** Its "closed-loop PID adapter" switches on only when the
   command interface is velocity alone, or effort. With a position interface it sends the
   planned position straight through and ignores `gains`. A position interface means the
   hardware closes the position loop, and a second position loop around it would fight it.
2. **Velocity is the natural output of a position loop.** The motor integrates velocity
   into position, so P on the position error, output as velocity, gives a clean
   first-order loop (time constant 1/p). Feedforward handles the planned motion.
3. **It is the only command that works for this on the MKS servos.**
   - 0xF5 (position) starts a whole move with the servo's own speed profile. Sending a
     new target 100 times a second keeps restarting it, and its gains cannot be set
     over CAN.
   - 0xF6 (speed) reaches the speed loop directly. With acc 245–250 it responds fast,
     and it is what the gains were tuned against.
   - There is no current or torque command over CAN, so effort is not an option.

### Is there duplication between `actuator_pid_control` and `arctos_hardware_interface`?

No files are copied between them, but they did the same job twice: each has its own
SocketCAN code, MKS command codes, CAN checksum, encoder decoding and ros2_control plugin.
Now that the robot uses `ActuatorSystem`, `arctos_hardware_interface` only provides launch
files and the simulation controller config. Its plugin and `MksServoDriver` are no longer
loaded. Its unused backup files were removed in PR #3.

### Which features did only `ArctosHardwareInterface` have?

Little that was in use:
- **Gripper joint:** it reported the commanded gripper position back as the measured
  one and never drove motor 7. Now a `GenericSystem` does the same.
- **±π wrapping of X, A and C:** applied to the measured position but not to the command.
  All joints are `revolute`, so it was not needed, and past ±π it would have produced a
  2π jump between command and measurement. Dropped.
- **In `MksServoDriver` but never called:** homing (0x91), set zero (0x92), limit-switch
  inputs (0x34), emergency stop, holding current, commands that wait for the servo's
  status reply. Nothing provides the `/go_home` service that `auto_home_client` calls.

Neither plugin has homing. If you want it, rebuild it on the `ActuatorSystem` side, using
`MksServoDriver` as a reference for the CAN messages.

### Why switch to `ActuatorSystem` at all?

- **It fails loudly.** It stops with an error after 20 missed encoder replies. The old
  plugin kept reporting the last position, so a dead servo looked healthy.
- **Joint limits in the hardware layer,** with braking before the limit, and checks that
  CAN ids are valid and not duplicated.
- **It made the tuned PID usable:** a velocity interface, at the rate it was tuned at.
- **One driver to maintain,** with unit tests and a simulated-motor mode.

## Before the first run on the arm

1. `colcon build`, because the launches read the installed copies of the configs.
2. Keep the MoveIt speed scaling (and the RViz slider) at 0.05 or lower. At 0.1, X would
   be planned at its 1.5 rad/s clamp, leaving no room for the correction.
3. Check `/joint_states` at startup. If an X, A or C encoder reads past ±π, its position is
   outside the URDF limits and MoveIt won't plan from it.
4. Start with a small move and watch the tracking error in
   `/arm_controller/controller_state` (`error.positions`). In simulation the peak error was
   1.4–6.2 mrad during a move, and the final error 0.05–0.26 mrad.

**Rollback:** to go back to the servo's own position moves, revert PR #5 (merge commit
`82f412d`). To go back to the old plugin as well, also revert PR #4 (`b0590f3`).

## Open items

- `gripper_controller` does not load (plugin not installed, wrong joint name).
- No homing.
- Not yet run on the real arm.
