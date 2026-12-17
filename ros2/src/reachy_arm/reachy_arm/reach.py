"""Reaches for the red cube: camera position -> robot coordinates -> arm angles -> motion.

Subscribes  /vision/red_cube         geometry_msgs/PointStamped  where the camera sees the cube
            /reachy/joint_states     sensor_msgs/JointState      where the joints are now
            /tf, /tf_static          where the camera is, from robot_state_publisher
            /reach/home              std_msgs/Empty              back out the way it came; move the cube
                                                                 and it reaches for it again
Publishes   /reachy/joint_commands   sensor_msgs/JointState      the arm's and the gripper's targets
            /reach/status            std_msgs/String             what it's doing, for Foxglove or a test

    ros2 launch reachy_arm reach.launch.py
"""
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

from .kinematics import Chain
from .reach_plan import Unreachable, arm_joints, plan_reach


def quaternion_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Reach(Node):
    def __init__(self):
        super().__init__('reach')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.base = p('base_frame', 'base_link')
        self.arm = p('arm', 'auto')                     # right, left, or auto: whichever side the cube is on
        self.tilt = p('approach_tilt', 0.35)            # fingers this many radians below horizontal
        self.standoff = p('standoff', 0.12)             # metres: line up this far out, then go straight in
        self.stop_short = p('stop_short', 0.01)         # metres: and stop this much before the cube's centre
        self.gripper_open = p('gripper_open', 2.0)      # r/l_hand_finger: 0 shut, 2.27 wide open (12 cm)
        self.samples = p('samples', 10)                 # sightings to agree on before moving
        self.spread = p('max_spread', 0.005)            # metres they may disagree by
        urdf = p('robot_description_file', '/robot/reachy2.urdf')
        with open(urdf) as f:
            text = f.read()
        self.chains = {side: Chain(text, self.base, f'{side[0]}_arm_tip') for side in ('right', 'left')}

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.joints, self.last_joints = {}, 0.0
        self.sightings = deque(maxlen=self.samples)
        self.state, self.plan, self.started, self.side, self.cube = 'looking', None, 0.0, None, None
        self.create_subscription(PointStamped, p('cube_topic', '/vision/red_cube'), self.on_cube, 10)
        self.create_subscription(JointState, '/reachy/joint_states', self.on_joints, 10)
        self.create_subscription(Empty, '/reach/home', self.on_home, 1)
        self.commands = self.create_publisher(JointState, '/reachy/joint_commands', 10)
        self.status = self.create_publisher(String, '/reach/status', 10)
        self.create_timer(0.02, self.tick)
        self.say('looking for the red cube')

    def say(self, text):
        self.get_logger().info(text)
        self.status.publish(String(data=text))

    # ------------------------------------------------------------------ inputs

    def on_joints(self, msg):
        # A gap means Unity left Play mode and came back with a fresh robot: start over.
        now = time.monotonic()
        if self.joints and now - self.last_joints > 3.0:
            self.say('the robot restarted: looking for the red cube again')
            self.sightings.clear()
            self.state, self.side, self.cube = 'looking', None, None
        self.last_joints = now
        self.joints.update(zip(msg.name, msg.position))

    def on_cube(self, msg):
        if self.state != 'looking':
            return                  # the moving arm hides the cube: trust what we saw before it set off
        try:
            # The camera rides on the torso, which can slide up and down on its tripod, so
            # ask TF where it is rather than writing the numbers in here.
            t = self.tf.lookup_transform(self.base, msg.header.frame_id, Time())
        except TransformException as e:
            self.get_logger().warn(f'no transform from the camera yet: {e}', throttle_duration_sec=2.0)
            return
        r = quaternion_matrix(t.transform.rotation)
        o = t.transform.translation
        self.sightings.append(r @ [msg.point.x, msg.point.y, msg.point.z] + [o.x, o.y, o.z])

    def on_home(self, _):
        if self.state != 'holding':
            self.get_logger().info(f'not going home while {self.state}')
            return
        self.plan = self.plan.reversed()
        self.started, self.state = time.monotonic(), 'going home'
        self.say('going home')

    # ------------------------------------------------------------------ the loop

    def tick(self):
        if self.state == 'looking':
            self.look()
        elif self.state in ('reaching', 'going home'):
            self.move()

    def look(self):
        if len(self.sightings) < self.samples:
            return
        points = np.array(self.sightings)
        if points.std(axis=0).max() > self.spread:
            return                  # still moving, or the picture is noisy: keep watching
        cube = np.median(points, axis=0)
        if self.cube is not None and np.linalg.norm(cube - self.cube) < 0.02:
            return                  # been there, done that: wait for the cube to go somewhere new
        side = self.arm if self.arm != 'auto' else ('right' if cube[1] < 0 else 'left')
        chain = self.chains[side]
        if any(n not in self.joints for n in chain.names):
            return
        q_now = np.array([self.joints[n] for n in chain.names])
        self.say(f'red cube at x={cube[0]:.3f} y={cube[1]:+.3f} z={cube[2]:.3f} m from the base: '
                 f'planning a {side}-arm reach')
        t0 = time.monotonic()
        try:
            plan = plan_reach(chain, q_now, side, cube, tilt=self.tilt, standoff=self.standoff,
                              stop_short=self.stop_short)
        except Unreachable as e:
            self.say(f'cannot reach it: {e}. Move the cube and I will try again')
            self.cube = cube
            return
        self.say(f'planned in {time.monotonic() - t0:.1f} s: {plan.duration:.1f} s to get there')
        self.plan, self.side, self.cube = plan, side, cube
        self.started, self.state = time.monotonic(), 'reaching'

    def move(self):
        t = time.monotonic() - self.started
        targets = {n: float(v) for n, v in zip(self.plan.names, self.plan.at(t)) if n in arm_joints(self.side)}
        targets[f'{self.side[0]}_hand_finger'] = self.gripper_open
        cmd = JointState(name=list(targets), position=list(targets.values()))
        cmd.header.stamp = self.get_clock().now().to_msg()
        self.commands.publish(cmd)
        if t < self.plan.duration + 1.0:    # a second more, for the arm to catch up with its targets
            return
        if self.state == 'reaching':
            chain = self.chains[self.side]
            tip = chain.fk(np.array([self.joints[n] for n in chain.names]))[:3, 3]
            miss = np.linalg.norm(tip - self.cube) * 1000
            self.say(f'reached: the {self.side} hand is {miss:.0f} mm from where the camera put the cube. '
                     f'Publish /reach/home to put it back')
            self.state = 'holding'
        else:
            self.say('home: move the red cube and I will reach for it again')
            self.sightings.clear()
            self.state, self.side = 'looking', None


def main():
    rclpy.init()
    node = Reach()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
