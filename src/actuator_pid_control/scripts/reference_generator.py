#!/usr/bin/env python3
"""Publish test references (step, square, sine) to a pid_controller for tuning.

Publishes control_msgs/MultiDOFCommand on /<controller>/reference. Each time a
waveform starts (at launch, or when switching away from "none"), the joint's
current position becomes the offset and the waveform restarts at t = 0, so the
joint never jumps back to an old position. Switching to "none" publishes one hold
reference (current position, zero velocity) and then stops publishing.

After that hold, waveform "none" publishes nothing: the controller keeps the hold, and
you can send your own targets to /<controller>/reference without interference.

Parameters (all can be changed at runtime with rqt_reconfigure or ros2 param):
    controller  name of the outermost pid_controller (default "position_pid")
    joint       joint name (default "joint1")
    waveform    "none" | "step" | "square" | "sine" (default "square")
    amplitude   rad (default 0.5)
    period      s, full period of square/sine; step fires after period/2 (default 2.0)
    rate        Hz publish rate (default 100.0)

Example:
    ros2 run actuator_pid_control reference_generator.py --ros-args \
        -p waveform:=sine -p amplitude:=1.0 -p period:=4.0
"""

import math

import rclpy
from control_msgs.msg import MultiDOFCommand
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ReferenceGenerator(Node):
    """Generate a periodic position reference and its derivative."""

    def __init__(self):
        """Declare parameters and set up the publisher and joint-state subscription."""
        super().__init__('reference_generator')
        self.declare_parameter('controller', 'position_pid')
        self.declare_parameter('joint', 'joint1')
        self.declare_parameter('waveform', 'square')
        self.declare_parameter('amplitude', 0.5)
        self.declare_parameter('period', 2.0)
        self.declare_parameter('rate', 100.0)

        controller = self.get_parameter('controller').value
        self.joint = self.get_parameter('joint').value
        self.pub = self.create_publisher(MultiDOFCommand, f'/{controller}/reference', 10)
        self.sub = self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)
        self.position = None
        self.offset = None
        self.t0 = None
        self.timer = self.create_timer(1.0 / self.get_parameter('rate').value, self.on_timer)
        self.get_logger().info(f'Waiting for /joint_states ({self.joint}) ...')

    def on_joint_state(self, msg):
        """Keep the joint's latest measured position."""
        if self.joint in msg.name:
            self.position = msg.position[msg.name.index(self.joint)]

    def sample(self, t):
        """Return (value, derivative) of the selected waveform at time t seconds."""
        waveform = self.get_parameter('waveform').value
        a = float(self.get_parameter('amplitude').value)
        period = max(float(self.get_parameter('period').value), 1e-3)
        if waveform == 'step':
            return (a if t >= period / 2.0 else 0.0), 0.0
        if waveform == 'square':
            return (a if (t % period) < period / 2.0 else -a), 0.0
        if waveform == 'sine':
            w = 2.0 * math.pi / period
            return a * math.sin(w * t), a * w * math.cos(w * t)
        return 0.0, 0.0

    def on_timer(self):
        """Publish one reference sample, (re)starting the waveform when it becomes active."""
        if self.get_parameter('waveform').value == 'none' or self.position is None:
            if self.offset is not None and self.position is not None:
                # Without this the controller keeps the last sample's velocity as
                # feedforward, which balances P and parks the joint off its reference.
                self.publish(self.position, 0.0)
                self.get_logger().info(f'Waveform none: holding at {self.position:.4f} rad, '
                                       'not publishing.')
            self.offset = None
            return
        if self.offset is None:
            self.offset = self.position
            self.t0 = self.get_clock().now()
            self.get_logger().info(f'Offset {self.offset:.4f} rad. Publishing '
                                   f"{self.get_parameter('waveform').value} reference.")
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        value, value_dot = self.sample(t)
        self.publish(self.offset + value, value_dot)

    def publish(self, value, value_dot):
        """Publish one reference (position, velocity) for the joint."""
        msg = MultiDOFCommand()
        msg.dof_names = [self.joint]
        msg.values = [value]
        # pid_controller indexes values_dot unconditionally, so it must always be filled.
        msg.values_dot = [value_dot]
        self.pub.publish(msg)


def main():
    """Run the node until interrupted."""
    rclpy.init()
    node = ReferenceGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
