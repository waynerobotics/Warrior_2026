"""Run a camera-to-action policy (VLA, VLM, or anything else) in the Self Drive tests.

The policy is a Python class loaded from the `policy` parameter
("package.module:ClassName"). It sees only what a competitor sees: camera
images, the natural-language instruction and the referee's public status.

    class MyPolicy:
        def __init__(self, **params): ...          # params from `policy_params` (JSON)
        def reset(self, instruction): ...
        def act(self, obs):
            # obs = {'images': {'camera': HxWx3 uint8 RGB, 'front_camera': ...},
            #        'instruction': str, 'status': dict, 'time': float}
            return {'vx': 0.0, 'vy': 0.0, 'wz': 0.0, 'answer': None}

vx/vy are m/s in base_footprint (x forward, y left), wz is rad/s. The robot
is holonomic (swerve). Simulator limits: |vx| <= 1.0, |vy| <= 0.8, |wz| <= 1.5.
`act` may be slow: it runs in its own thread and the last action is re-sent
at 20 Hz until it returns (or zeroed after `action_timeout_s`).
"""

import importlib
import json
import threading
import time

from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

LIMITS = {'vx': 1.0, 'vy': 0.8, 'wz': 1.5}


def to_rgb(msg):
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(msg.encoding)
    if channels is None:
        raise ValueError(f'unsupported image encoding {msg.encoding}')
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    image = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if msg.encoding.startswith('bgr'):
        image = image[..., 2::-1]
    elif channels == 1:
        image = np.repeat(image, 3, axis=2)
    return np.ascontiguousarray(image[..., :3])


class HoldPolicy:
    """Does nothing; a placeholder showing the interface."""

    def __init__(self, **params):
        pass

    def reset(self, instruction):
        pass

    def act(self, obs):
        return {'vx': 0.0, 'vy': 0.0, 'wz': 0.0, 'answer': None}


def load_policy(spec, params):
    module, _, name = spec.partition(':')
    return getattr(importlib.import_module(module), name)(**params)


class AgentNode(Node):
    def __init__(self):
        super().__init__('selfdrive_agent')
        spec = self.declare_parameter(
            'policy', 'warrior_selfdrive_eval.agent_node:HoldPolicy').value
        params = json.loads(self.declare_parameter('policy_params', '{}').value or '{}')
        cameras = self.declare_parameter('cameras', ['camera', 'front_camera']).value
        self.period = 1.0 / self.declare_parameter('rate_hz', 2.0).value
        self.timeout = self.declare_parameter('action_timeout_s', 3.0).value
        self.policy = load_policy(spec, params)
        self.images, self.status, self.instruction = {}, {}, ''
        self.action, self.action_time = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}, 0.0
        self.lock = threading.Lock()
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.answer = self.create_publisher(String, '/selfdrive/answer', 10)
        for name in cameras:
            self.create_subscription(Image, f'/{name}/image_raw',
                                     lambda msg, n=name: self.on_image(n, msg),
                                     qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/selfdrive/instruction', self.on_instruction, latched)
        self.create_subscription(String, '/selfdrive/status',
                                 lambda m: setattr(self, 'status', json.loads(m.data)), 10)
        self.create_timer(0.05, self.publish)
        self.get_logger().info(f'policy {spec}, cameras {cameras}, {1 / self.period:.1f} Hz')
        threading.Thread(target=self.loop, daemon=True).start()

    def on_image(self, name, msg):
        with self.lock:
            self.images[name] = msg

    def on_instruction(self, msg):
        if msg.data and msg.data != self.instruction:
            self.instruction = msg.data
            self.policy.reset(msg.data)

    def loop(self):
        while rclpy.ok():
            start = time.monotonic()
            if self.status.get('started') and not self.status.get('finished'):
                with self.lock:
                    images = {n: to_rgb(m) for n, m in self.images.items()}
                obs = dict(images=images, instruction=self.instruction, status=dict(self.status),
                           time=self.get_clock().now().nanoseconds * 1e-9)
                try:
                    out = self.policy.act(obs) or {}
                except Exception as error:   # keep the run alive; log the policy error
                    self.get_logger().error(f'policy failed: {error!r}')
                    out = {}
                self.action = {k: max(-v, min(v, float(out.get(k, 0.0))))
                               for k, v in LIMITS.items()}
                self.action_time = time.monotonic()
                if out.get('answer'):
                    self.answer.publish(String(data=str(out['answer'])))
            time.sleep(max(0.0, self.period - (time.monotonic() - start)))

    def publish(self):
        msg = Twist()
        if time.monotonic() - self.action_time < self.timeout:
            msg.linear.x, msg.linear.y = self.action['vx'], self.action['vy']
            msg.angular.z = self.action['wz']
        self.cmd.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AgentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
