"""Turns a joystick axis into shoulder targets for both of Reachy 2's arms.

Subscribes  /joy                    sensor_msgs/Joy        axes[0]: +1 raise, -1 lower
            /reachy/joint_states    sensor_msgs/JointState where the joints really are
Publishes   /reachy/joint_commands  sensor_msgs/JointState position targets, radians

Unity publishes /joy from the arrow keys; a real gamepad (ros2 run joy joy_node)
or `ros2 topic pub` works just as well, because this node only sees ROS messages.

It only speaks while a key is held. The rest of the time other nodes (the reach node of
Tutorial 6, say) can drive the arms without this one dragging them back.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy, JointState


class ArmLift(Node):
    def __init__(self):
        super().__init__('arm_lift')
        self.speed = self.declare_parameter('speed', 1.2).value            # rad/s at full stick
        self.lowest = self.declare_parameter('lowest', 0.0).value          # arms hanging down
        self.highest = self.declare_parameter('highest', -2.6).value       # arms raised forward and up
        self.joints = self.declare_parameter(
            'joints', ['r_shoulder_pitch', 'l_shoulder_pitch']).value
        rate = self.declare_parameter('rate', 50.0).value
        # Dead man's switch: if /joy goes quiet (Unity stopped, publisher killed),
        # stop moving instead of carrying on with the last key press for ever.
        self.timeout = self.declare_parameter('joy_timeout', 0.5).value

        self.axis = 0.0
        self.last_joy = None
        self.last_state = None
        self.angle = None          # unknown until the robot reports in
        self.dt = 1.0 / rate
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_subscription(JointState, '/reachy/joint_states', self.on_state, 10)
        self.pub = self.create_publisher(JointState, '/reachy/joint_commands', 10)
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'Driving {self.joints}: hold Up/Down in Unity to move the arms')

    def on_joy(self, msg: Joy):
        self.axis = msg.axes[0] if msg.axes else 0.0
        self.last_joy = self.get_clock().now()

    def on_state(self, msg: JointState):
        # Pick up from wherever the robot actually is whenever it (re)appears, e.g. after
        # Unity leaves and re-enters Play mode, or after another node moved the arms, so the
        # arms never jump when a key is pressed.
        now = self.get_clock().now()
        fresh = self.last_state is None or (now - self.last_state).nanoseconds > 3e9
        self.last_state = now
        if self.joints[0] not in msg.name:
            return
        if fresh:
            self.get_logger().info(f'Robot connected, arms at {msg.position[msg.name.index(self.joints[0])]:.2f} rad')
        if fresh or self.axis == 0.0:
            self.angle = msg.position[msg.name.index(self.joints[0])]

    def tick(self):
        if self.angle is None:
            return
        if self.last_joy is None or \
                (self.get_clock().now() - self.last_joy).nanoseconds > self.timeout * 1e9:
            self.axis = 0.0
        if self.axis == 0.0:
            return
        # Negative shoulder pitch swings Reachy's arms forward, so "up" means negative.
        step = -self.axis * self.speed * self.dt
        lo, hi = sorted((self.lowest, self.highest))
        self.angle = min(max(self.angle + step, lo), hi)

        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(self.joints)
        cmd.position = [self.angle] * len(self.joints)
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = ArmLift()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
