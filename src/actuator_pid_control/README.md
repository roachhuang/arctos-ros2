# actuator_pid_control

Position and cascaded position→velocity PID control of **MKS SERVO42D / SERVO57D**
closed-loop stepper servos with **ROS 2 Jazzy** and **ros2_control**, over **CAN**.
It includes live plots and a GUI for changing gains.

- **Position PID**: `pid_controller` turns position error, plus velocity feedforward, into a
  velocity command for the servo's speed mode.
- **Cascaded position + velocity PID**: two chained `pid_controller` instances. The outer loop
  outputs a velocity reference into the inner loop's *reference interface*.
- **One launch file**: chooses the mode, starts the controllers, a test-signal generator,
  PlotJuggler with a ready-made layout, and rqt_reconfigure to change gains live.
- **Mock hardware**: a simulated MKS servo (1 RPM command resolution, acceleration ramp,
  speed-loop lag, load slip, 16384-count encoder), so you can tune without a motor.
- **Replaceable hardware**: the plugin talks to an `ActuatorBus` interface. To use another
  servo or protocol, implement one class.

> **Why velocity, not torque?** The MKS SERVO42D/57D accept speed (0xF6) and position
> (0xF5/0xFE) commands over CAN, but no real-time torque or current command. So the ROS PID
> loops sit on top of the servo's internal FOC speed loop and output **velocity**.

---

## 1. Requirements

| | |
|---|---|
| OS | Ubuntu 24.04 (Noble). ROS 2 Jazzy targets Noble. Ubuntu 22.04 "Jammy" is only supported by Humble. |
| ROS | ROS 2 Jazzy or newer |
| Hardware (optional) | MKS SERVO42D or SERVO57D (CAN version), plus a SocketCAN adapter (CANable/slcan, PEAK, Waveshare, ...) |

```bash
sudo apt install \
  ros-jazzy-ros2-control ros-jazzy-ros2controlcli \
  ros-jazzy-pid-controller ros-jazzy-joint-state-broadcaster \
  ros-jazzy-plotjuggler-ros ros-jazzy-rqt-reconfigure \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher can-utils
```

## 2. Build

```bash
cd ~/projects/arctos-ros2
source /opt/ros/jazzy/setup.bash
colcon build --packages-select actuator_pid_control
source install/setup.bash
colcon test --packages-select actuator_pid_control && colcon test-result --verbose
```

## 3. Quick start (no hardware)

```bash
ros2 launch actuator_pid_control pid.launch.py                 # position PID
ros2 launch actuator_pid_control pid.launch.py mode:=cascade   # cascaded PID
```

This starts a simulated servo and a ±0.5 rad square-wave reference. PlotJuggler opens with
the plots (answer **Yes** when it asks to start the ROS 2 subscriber), and rqt_reconfigure
opens for the gains. The mock has 10 % load slip (`mock_speed_ratio` 0.9) by default, so
you can see the I term working.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `mode` | `position` | `position` or `cascade` |
| `use_mock_hardware` | `true` | `false` = real MKS servo over CAN |
| `can_interface` | `can0` | SocketCAN device |
| `can_id` | `1` | Servo CAN id (menu `CanID`) |
| `gear_ratio` | `1.0` | Motor revolutions per joint revolution. Negative flips the joint direction |
| `max_velocity` | `6.0` | Joint speed limit [rad/s] |
| `acceleration` | `0` | MKS acc byte 0..255. 0 = no ramp (best for PID) |
| `invert_speed_direction` | `false` | See [Direction check](#direction-check) |
| `use_reference` | `true` | Start `reference_generator.py` |
| `reference` | `square` | `none`, `step`, `square`, `sine` |
| `amplitude` / `period` | `0.5` / `2.0` | Reference amplitude [rad] / period [s] |
| `plot` / `gui` / `rviz` | `true` / `true` / `false` | PlotJuggler / rqt_reconfigure / RViz |

## 4. Control architectures

### Position PID (`config/position_pid.yaml`)

```
 /position_pid/reference ──► [ position_pid ] ──► joint1/velocity ──► MKS speed mode (0xF6)
  values, values_dot             ▲        ▲
                    joint1/position    joint1/velocity
```

`u = feedforward_gain · values_dot + P·e + I·∫e + D·(values_dot − v)`

- `reference_and_state_interfaces: [position, velocity]` lets the controller use the reference
  velocity (`values_dot`) for **feedforward** (`enable_feedforward: true`,
  `feedforward_gain: 1.0`). The PID then corrects only the tracking error, so sine waves and
  trajectories are followed without lag.
- `u_clamp_*` limits only the PID part. The plugin also clamps the total to `max_velocity`.

### Cascaded position → velocity PID (`config/cascade_pid.yaml`)

```
 reference ──► [ position_pid ] ──► velocity_pid/joint1/velocity ──► [ velocity_pid ] ──► joint1/velocity ──► MKS 0xF6
                   ▲ joint1/position                                     ▲ joint1/velocity
```

- **Outer** `position_pid`: P (plus feedforward) produces a velocity reference.
- **Inner** `velocity_pid`: `output = v_ref + P·(v_ref − v) + I·∫(v_ref − v)`, using
  `feedforward_gain: 1.0` on a single `[velocity]` interface. The servo's own speed loop does
  the fast work. The inner ROS loop removes what the servo misses: slip under load, the
  1 RPM command resolution, and gearbox friction.

`pid_controller` is a chainable controller. The inner controller exports the reference
interface `velocity_pid/joint1/velocity`, and the outer one claims it:

```yaml
position_pid:
  ros__parameters:
    dof_names: [velocity_pid/joint1]          # what it commands (the inner controller)
    reference_and_state_dof_names: [joint1]   # what it measures (the real joint)
    command_interface: velocity
    reference_and_state_interfaces: [position, velocity]
    gains:
      velocity_pid/joint1: {p: 10.0, ...}     # gains are keyed by dof_names
```

The spawner activates `velocity_pid` first, then `position_pid`.

## 5. Tuning

### Changing gains

- **GUI**: in rqt_reconfigure, select `/position_pid` (or `/velocity_pid`) and edit
  `gains.<dof>.p / i / d / feedforward_gain / u_clamp_*`. Changes apply on the next cycle.
- **CLI**:
  ```bash
  ros2 param set /position_pid gains.joint1.p 25.0
  ros2 param set /position_pid gains.velocity_pid/joint1.p 12.0   # cascade outer loop
  ```
- **Save** the gains you settle on, then copy them into the YAML:
  `ros2 param dump /position_pid > my_gains.yaml`

### Changing the test signal at runtime

```bash
ros2 param set /reference_generator waveform sine     # none | step | square | sine
ros2 param set /reference_generator amplitude 1.0
ros2 param set /reference_generator period 4.0
```

Each time a waveform starts, its offset is the joint's current position, so the joint never
jumps back to where it was at launch. `waveform none` stops publishing; the controller keeps
its last reference, and your own targets are not overwritten.

Or send one target yourself (`values_dot` must always be filled):

```bash
ros2 topic pub --once /position_pid/reference control_msgs/msg/MultiDOFCommand \
  "{dof_names: [joint1], values: [1.0], values_dot: [0.0]}"
```

### Plots

PlotJuggler subscribes to `/position_pid/controller_state`, `/velocity_pid/controller_state`
(`control_msgs/MultiDOFStateStamped`: reference, feedback, error, output) and `/joint_states`.
If a curve stays empty because your PlotJuggler version names array fields differently, drag
the field from the topic tree onto the plot and use **File → Save layout** to overwrite
`config/plotjuggler_*.xml`.

### Procedure

**Position PID**
1. Set `i = 0`. Raise `p` until a step overshoots slightly or starts to ring, then back off
   about 30 %. The servo's speed loop and the one-cycle delay set the limit, typically
   p ≈ 15–30 1/s at 200 Hz.
2. Add `i` to remove the error left by slip or gravity. If overshoot grows on large steps,
   lower `i` or tighten `u_clamp_*`.
3. Switch the reference to `sine` and check that `feedforward_gain: 1.0` removes the
   phase lag.

**Cascade: always tune the inner loop first**
1. Inner loop: launch with `mode:=cascade use_reference:=false`. Then run `velocity_pid` on its
   own, unchained, and drive it from its topic:
   ```bash
   ros2 control switch_controllers --deactivate position_pid velocity_pid
   ros2 control switch_controllers --activate velocity_pid
   ros2 topic pub -r 2 /velocity_pid/reference control_msgs/msg/MultiDOFCommand \
     "{dof_names: [joint1], values: [1.0], values_dot: [0.0]}"
   ```
   With `p = i = 0` the output is just the reference. Add `i` until the measured velocity
   reaches the reference, then a little `p`. Copy the gains into `cascade_pid.yaml`.
2. Relaunch with `mode:=cascade` so both loops start chained again. Use mostly `p` on the
   outer loop. Keep its bandwidth below the inner loop's, and keep `u_clamp_*` at the
   speed limit you want.

### Default gains

The YAML defaults suit the mock servo at 200 Hz (10 ms speed-loop lag, 10 % slip,
gear ratio 1). Against a ±0.5 rad square wave they give about 5 mrad overshoot (position PID,
p=20, i=10) and none for the cascade (outer p=10, inner p=0.5, i=20).

On a bare motor (gear ratio 1), one RPM is 0.105 rad/s, so the position loop has a dead
band of a few mrad. A gearbox shrinks it by the gear ratio. **On real hardware, start with
half of each gain.**

## 6. Running on a real MKS SERVO42D / 57D

### 6.1 Servo setup (once, on the servo menu or with the MKS tool)

| Setting | Value |
|---|---|
| `Mode` | **SR_vFOC** (serial bus FOC). Required for CAN motion commands (up to 3000 RPM) |
| `CanRate` | the bitrate you use below (e.g. 500K) |
| `CanID` | unique per servo (1, 2, ...) |
| `Ma` (working current) | enough torque for your load. It sets the current limit; there is no live torque control |
| `Cal` | run the encoder calibration once with the motor unloaded |

Set the zero position with your existing tool, the same as for the Arctos arm (0x92 "set zero").

### 6.2 Bring up CAN

```bash
# CANable in slcan mode (see MKS.md), -s6 = 500 kbit/s
sudo slcand -o -c -s6 /dev/ttyACM0 can0 && sudo ip link set can0 up
# or a native SocketCAN adapter
sudo ip link set can0 type can bitrate 500000 && sudo ip link set can0 up
candump can0                     # in another terminal
```

### 6.3 Direction check

The joint direction must agree between the speed command and the encoder, or the loop
pushes the joint away from its target and it runs away. Check it once per servo (id 1
shown; the last byte of each frame is the checksum):

```bash
cansend can0 001#F301F5          # enable
cansend can0 001#3132            # read encoder  -> 001#31 <6 bytes> <crc>, note the value
cansend can0 001#F6000A0001      # spin at +10 RPM (dir bit 0)
sleep 2; cansend can0 001#F6000000F7   # stop
cansend can0 001#3132            # read the encoder again
```

If the encoder value **decreased**, set `invert_speed_direction:=true`. Use `gear_ratio`'s sign
(not this flag) to choose which way is positive for the joint.

### 6.4 Launch

```bash
ros2 launch actuator_pid_control pid.launch.py use_mock_hardware:=false \
    can_id:=1 gear_ratio:=13.5 use_reference:=false
```

The controller holds the current position at start (`set_current_state_as_first_setpoint`).
Then try small steps: `reference:=step amplitude:=0.1`.

> **Safety**: keep `max_velocity` low at first and secure the load. Ctrl-C (hardware
> deactivate) sends speed 0, and the servo holds position. Set `release_on_deactivate` to
> `true` in the URDF to also disable the motor. A loaded arm joint will then fall unless the
> gearbox is self-locking.
>
> Don't run two controller managers on the same CAN bus at the same time (for example this
> launch and `arctos_bringup/scripts/realbot.sh`): both would command the same servo ids.

### CAN traffic per control cycle

| Step | Frame | Purpose |
|---|---|---|
| `write()` | `0xF6` speed (velocity mode) or `0xF5` absolute axis (position mode) | sent only when the encoded command changes, or every `refresh_cycles` (20) cycles |
| `read()` | `0x31` read encoder (+ `0x32` speed if `velocity_source` = `speed_register`) | multi-turn position, 16384 counts per motor revolution |

At 500 kbit/s that is about 1 ms per servo per cycle, so a few servos fit at 200 Hz.
`read()` waits at most `reply_timeout_us` (3 ms). After `max_missed_reads` (20) consecutive
timeouts the hardware reports an error and ros2_control stops the controllers.

Velocity feedback defaults to the encoder derivative, timed by when each reply arrives and
low-pass filtered at `velocity_filter_hz` (30 Hz). This adds no bus traffic.
`velocity_source: speed_register` reads 0x32 instead, at 1 RPM resolution (motor side).

### Protocol notes

`mks_protocol.cpp` implements the MKS SERVO42D/57D CAN protocol:
- the CAN id is the servo id
- the last byte is `(id + all data bytes) & 0xFF`
- fields are big-endian
- 0xF6 speed: bit 7 = direction, 12-bit RPM, acc byte
- 0xF5 position: absolute axis, int24 counts
- 0x31 encoder: int48 counts

The unit tests in `test/test_mks_protocol.cpp` include the speed-frame example from the MKS
manual (`01 F6 01 40 02 3A`). The acc byte means 0 = no ramp; otherwise the speed changes by
1 RPM every (256 − acc) × 50 µs. If your firmware behaves differently, set `acceleration`
accordingly.

## 7. Tuning the Arctos arm (six joints)

Every joint has its own motor, gear ratio and load, so each gets its **own single-joint PID
controller**, tuned one at a time:

| Joint | Controller | CAN id | Motor | Gear | Tuning speed limit | acc byte | Limits [rad] |
|---|---|---|---|---|---|---|---|
| X (base) | `x_pid` | 1 | 57D | 13.5 | 1.5 rad/s | 250 | ±π |
| Y (shoulder) | `y_pid` | 2 | 57D | −150 | 0.5 rad/s | 250 | −0.96 … 2.18 |
| Z (elbow) | `z_pid` | 3 | 42D | 150 | 0.5 rad/s | 245 | −π/2 … 1.22 |
| A | `a_pid` | 4 | 42D | 48 | 1.5 rad/s | 245 | ±π |
| B | `b_pid` | 5 | 42D | 67.82 | 1.5 rad/s | 245 | ±1.55 |
| C | `c_pid` | 6 | 42D | 67.82 | 1.5 rad/s | 245 | ±π |

- **Files:** `urdf/arctos_pid.urdf.xacro` (Arctos kinematics from `arctos_description` + all six
  servos) and `config/arctos_pid.yaml` (six controllers, 100 Hz).
- **Gripper:** not included. Its links get no joint state while this runs.
- **Speed limits are low on purpose** for tuning. Raise `max_velocity` (URDF) and `u_clamp_*`
  once a joint is tuned.
- **acc byte:** a lower value is a gentler ramp. The 42D has less torque, so it gets 245 (1818 RPM/s
  at the motor) against the 57D's 250 (3333 RPM/s). Raise it if a joint feels sluggish or
  overshoots; lower it if the motor stalls or buzzes.
- **Joint limits** come from `arctos_arm.xacro`. The plugin brakes before them using the joint's
  ramp, and blocks outward motion at them. In the mock, commanding Y to 3.0 rad stops at exactly
  2.18 rad. Keep test amplitudes small anyway.

```bash
# one joint: its controller, plots and reference generator; other servos hold position
ros2 launch actuator_pid_control arctos_pid.launch.py joint:=X                  # mock
ros2 launch actuator_pid_control arctos_pid.launch.py joint:=X use_mock_hardware:=false
ros2 launch actuator_pid_control arctos_pid.launch.py joint:=X reference:=square amplitude:=0.1

# all six PIDs together; the generator starts on X and can be moved to any joint (see below)
ros2 launch actuator_pid_control arctos_pid.launch.py joint:=all
```

`reference` defaults to `none`: the joint holds its position until you start a waveform:

```bash
ros2 param set /reference_generator waveform square
ros2 param set /y_pid gains.Y_joint.p 8.0
ros2 param set /reference_generator waveform none   # stop: holds at the current position
```

**Order:** X first (no gravity load), then the wrist B, C, A (light), then Z and Y. Tune Z and Y
with the arm stretched out horizontally, the worst case for gravity: gains stable there are
stable everywhere.

**Tuned gains** (real arm, 2026-12-03, d = 0), already in `config/arctos_pid.yaml`. Steps are a
±0.1 rad square wave; tracking is a ±0.1 rad, 4 s sine (peak 0.16 rad/s):

| Joint | p | i | ff | Step overshoot | Step settle (2 %) | Step residual | Sine RMS (ff = 1 → tuned) |
|---|---|---|---|---|---|---|---|
| X | 10 | 0 | 0.90 | 2.5 mrad | 395 ms | 0.58 mrad | 1.37 → 0.92 mrad |
| Y | 5 | 0 | 0.98 | 0 | 753 ms (640 down / 870 up) | 0.05 mrad | 0.58 → 0.38 mrad |
| Z | 6 | 0 | 0.98 | 1.5 mrad | 620 ms | 0.05 mrad | 0.47 → 0.32 mrad |
| A | 8 | 0 | 0.95 | 1.4 mrad | 385 ms | 0.14 mrad | 1.28 → 1.10 mrad |
| B | 8 | 0 | 0.95 | 0.3 mrad | 410 ms | 0.08 mrad | 0.90 → 0.60 mrad |
| C | 8 | 0 | 0.96 | 0.2 mrad | 410 ms | 0.05 mrad | (≈ B) → 0.47 mrad |

Z and Y were tuned in a compact pose, not stretched out; recheck them with the arm extended or
loaded before relying on them there.

What the tuning showed:

- **Use i = 0** where you can. The MKS servo closes its own speed loop and holds against gravity,
  so the joint is a pure integrator: P alone reaches zero error. The I term only winds up during
  moves and unwinds slowly (B: 1373 ms and 3.5 mrad residual with i = 2, 410 ms and 0.08 mrad
  with i = 0).
- **Feedforward slightly below 1.** With ff = 1 every joint led a sine by 0.3–1.1 mrad (the
  servos move a little faster than the commanded RPM). Tune it on a sine, not on steps (a square
  wave has zero reference velocity): if the error is negative while moving up and positive while
  moving down, lower ff; roughly ff ≈ 1 − p · |mean error| / mean |speed|.
- **d stays 0.** Overshoot here comes from the servo's fixed deceleration ramp (acc byte) and the
  arm's weight, not from loop oscillation; lowering p fixes it without amplifying encoder noise.
- **More p does not mean faster.** Speed is bound by `max_velocity` and the acc byte. Past that,
  p only adds overshoot (B: p = 12 saved 30 ms for 10× overshoot; Y: p = 6 overshot 6.7 mrad on
  downward, gravity-assisted steps, so p = 5).
- **Low gear ratios hunt at rest.** Commands are whole motor RPM, and the servo reacts about
  0.1 s late at 1 RPM. On X (13.5:1, 1 RPM = 7.8 mrad/s at the joint) this gives a ±0.5 mrad
  limit cycle at any useful p; it was accepted. Higher p makes it worse (p = 15 hunted 4 mrad).
  `error_deadband` does not help: it only stops integration, P still acts.

### Sine tuning procedure (all joints, one launch)

Steps (square wave) set **p** and **i**; a sine sets **feedforward_gain**, which steps cannot
show because a square wave has zero reference velocity. Do the step tuning first, then this.
Tune the joints in turn (X, A, B, C, Z, Y) from **one launch**: every controller runs, the
untuned joints hold, and the reference generator is moved from joint to joint. Below, `J` is
the joint letter and `j` the same letter in lower case (`/y_pid`, `gains.Y_joint`).

1. **Launch once** on the real arm, standing clear of the arm's swing. PlotJuggler opens with
   one tab per joint; the generator starts on X, stopped:
   ```bash
   ros2 launch actuator_pid_control arctos_pid.launch.py joint:=all use_mock_hardware:=false
   ros2 param set /reference_generator amplitude 0.1     # rad
   ros2 param set /reference_generator period 4.0        # s, peak speed 0.16 rad/s
   ```
2. **Aim the generator at joint J.** This is only accepted while the waveform is `none`, and a
   waveform only starts if the controller reports that joint, so a half-done switch cannot move
   the wrong joint:
   ```bash
   ros2 param set /reference_generator controller j_pid
   ros2 param set /reference_generator joint J_joint
   ```
3. **Run a sine for three periods (about 12 s), then stop.** Stopping holds the joint where it is:
   ```bash
   ros2 param set /reference_generator waveform sine
   ros2 param set /reference_generator waveform none
   ```
4. **Read the Error plot** on the joint's PlotJuggler tab over the last two periods:
   - **Bias:** error negative while the joint moves up and positive while it moves down means
     the joint leads the reference, so lower ff. The opposite sign means it lags, so raise ff.
   - **Size:** the peak-to-peak error, after removing the bias.
5. **Adjust one gain per run and repeat steps 3–4:**
   - **ff:** first guess `ff = 1 − p · |mean error| / mean speed` (mean speed ≈ 0.1 rad/s
     here), then steps of 0.01–0.02:
     ```bash
     ros2 param set /j_pid gains.J_joint.feedforward_gain 0.95
     ```
   - **p:** keep the step-tuned value. Change it only if the error stays large with zero bias,
     and then rerun a square wave (`waveform square`), so step overshoot does not come back.
   - **i, d:** leave at 0.
6. **Stop when** the bias is gone (error centred on zero in both directions) and one more
   0.01 step in either direction makes it worse. That is the best value. What remains is the
   whole-RPM ripple, which gains cannot remove (largest on low gear ratios such as X and A).
   Write the value down.
7. **Next joint:** back to step 2. The joint you just tuned keeps its new gains live.

When all six are done, **save** the values in `config/arctos_pid.yaml` (`gains.J_joint.
feedforward_gain`, and `p` if changed) with a one-line comment giving each result, then
rebuild, because the launch reads the installed copy:
```bash
cd ~/projects/arctos-ros2 && colcon build --packages-select actuator_pid_control
```
At the next launch, confirm: `ros2 param get /j_pid gains.J_joint.feedforward_gain`.

**Bus load:** six servos read every cycle is about 4.8 ms at 500 kbit/s, hence 100 Hz. At
1 Mbit/s (servo `CanRate` 1M) you can try `update_rate: 200`.

## 8. Using another servo or protocol

The plugin (`ActuatorSystem`) never talks CAN directly. It calls `ActuatorBus`
(`include/actuator_pid_control/actuator_bus.hpp`) in SI joint units:

```cpp
class ActuatorBus {
  virtual bool open() = 0;                     // on_configure
  virtual void close() = 0;                    // on_cleanup
  virtual void enable() = 0;                   // on_activate
  virtual void stop(bool release) = 0;         // on_deactivate
  virtual void write(const std::vector<CommandMode>&, const std::vector<double>&) = 0;
  virtual bool read(double period_s, std::vector<JointFeedback>&) = 0;
};
```

To add your hardware:
1. Implement `ActuatorBus`, using `MksCanBus` as a template (and `SocketCan` if the
   transport is CAN).
2. Pick it in `ActuatorSystem::on_configure()`, for example from a new `<param name="driver">`.
3. Add any per-joint parameters to `JointConfig`. If your actuator has a torque mode, add an
   `effort` command interface and point the inner `velocity_pid` at `command_interface: effort`.

To control **several joints**, add one `<joint>` per servo in the `<ros2_control>` block,
each with its own `can_id` and `gear_ratio`. The Arctos arm, for example, uses
13.5 / −150 / 150 / 48 / 67.82 / 67.82. Then list the joints in `dof_names`
(and `reference_and_state_dof_names`) with one `gains` entry each.

## 9. Reference

### Interfaces exported by `ActuatorSystem`

| Interface | Type | Unit |
|---|---|---|
| `<joint>/position` | state, command | rad (command = the servo's own absolute move, 0xF5) |
| `<joint>/velocity` | state, command | rad/s (command = speed mode, 0xF6; used by the PIDs) |

Only one command interface per joint can be claimed at a time.

### Joint parameters

| Parameter | Default | |
|---|---|---|
| `can_id` | required | servo id, 1..2047 |
| `gear_ratio` | 1.0 | motor revs per joint rev, signed |
| `counts_per_rev` | 16384 | encoder counts per motor revolution |
| `max_velocity` | 3.0 | joint speed clamp [rad/s], also the position-mode speed |
| `max_motor_rpm` | 3000 | motor speed clamp [RPM] |
| `acceleration` | 0 | MKS acc byte |
| `position_offset` | 0.0 | rad subtracted from the measured angle |
| `min_position` / `max_position` | ±inf | joint limits [rad]: velocity is braked before them and zeroed at them |
| `invert_speed_direction` | false | see 6.3 |

### Topics

| Topic | Type | |
|---|---|---|
| `/position_pid/reference` | `control_msgs/MultiDOFCommand` | outer reference (sub) |
| `/velocity_pid/reference` | `control_msgs/MultiDOFCommand` | inner reference (sub, only when not chained) |
| `/<controller>/controller_state` | `control_msgs/MultiDOFStateStamped` | reference, feedback, error, output |
| `/joint_states` | `sensor_msgs/JointState` | position, velocity |

### Package layout

```
actuator_pid_control/
├── include/actuator_pid_control/
│   ├── actuator_bus.hpp      # hardware-agnostic interface + JointConfig
│   ├── actuator_system.hpp   # ros2_control SystemInterface plugin
│   ├── mks_protocol.hpp      # MKS SERVO42D/57D frame encode/decode (no ROS)
│   ├── mks_can_bus.hpp       # ActuatorBus for MKS servos over SocketCAN
│   ├── socketcan.hpp         # raw CAN socket wrapper
│   └── mock_bus.hpp          # simulated servo
├── src/                      # implementations of the above
├── config/
│   ├── position_pid.yaml     # controller_manager + position PID
│   ├── cascade_pid.yaml      # controller_manager + chained velocity/position PIDs
│   └── plotjuggler_*.xml     # plot layouts
├── launch/pid.launch.py
├── scripts/reference_generator.py
├── urdf/actuator.urdf.xacro  # single-joint bench with <ros2_control> tag
└── test/                     # gtest: protocol bytes, mock behaviour
```

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `Cannot open CAN: unknown CAN interface` | `can0` is not up (see 6.2) |
| `No encoder reply from one or more servos` | wrong `can_id` or bitrate (`CanRate`), missing 120 Ω termination, servo not powered |
| Servo reads fine but does not move | servo not in `SR_vFOC` mode, or shaft (locked-rotor) protection tripped: send `0x3D` or power-cycle |
| Joint runs away from the target | direction mismatch: flip `invert_speed_direction` (see 6.3) |
| `at position limit ... velocity command blocked` | the joint reached `min/max_position`. Send a reference inside the limits |
| Small oscillation around the target | 1 RPM command resolution: lower `p`, or use a gearbox |
| Motor stalls or buzzes on steps | raise `acceleration` (e.g. 200–240), lower `max_velocity`, or raise `Ma` |
| `Servo reply timeout` warnings | bus too slow for the rate: lower `update_rate`, raise `reply_timeout_us`, or use 1 Mbit/s |
| Outer controller fails to activate in cascade | the inner `velocity_pid` must be active first; spawn it first |
| `Size of input data names ... not matching` | the reference message needs `dof_names`, `values` **and** `values_dot` of equal length |
