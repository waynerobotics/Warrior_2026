"""Record (images, instruction, action) episodes, e.g. oracle demonstrations for VLA training.

Layout: <output_dir>/<scenario>_<stamp>/
    meta.json                          scenario, instruction, cameras, rate
    <camera>/000000.jpg ...            frames at rate_hz while the run is in progress
    steps.jsonl                        one line per frame: t, frame, action, status
    result.json                        the referee's result
The action is the command the referee relayed to the robot (/cmd_vel_stamped).
"""

from datetime import datetime
import json
from pathlib import Path

from geometry_msgs.msg import TwistStamped
from PIL import Image as PILImage
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .agent_node import to_rgb


class RecorderNode(Node):
    def __init__(self):
        super().__init__('selfdrive_recorder')
        self.scenario = self.declare_parameter('scenario', 'full_course').value
        root = Path(self.declare_parameter('output_dir', '~/.ros/selfdrive_episodes').value)
        self.cameras = self.declare_parameter('cameras', ['camera', 'front_camera']).value
        rate = self.declare_parameter('rate_hz', 5.0).value
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.dir = root.expanduser() / f'{self.scenario}_{stamp}'
        self.images, self.status, self.instruction = {}, {}, ''
        self.action = [0.0, 0.0, 0.0]
        self.frame, self.steps = 0, None
        for name in self.cameras:
            self.create_subscription(Image, f'/{name}/image_raw',
                                     lambda m, n=name: self.images.__setitem__(n, m),
                                     qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/selfdrive/instruction',
                                 lambda m: setattr(self, 'instruction', m.data), latched)
        self.create_subscription(String, '/selfdrive/status',
                                 lambda m: setattr(self, 'status', json.loads(m.data)), 10)
        self.create_subscription(String, '/selfdrive/result', self.on_result, latched)
        self.create_subscription(TwistStamped, '/cmd_vel_stamped', self.on_cmd, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.rate = rate

    def on_cmd(self, msg):
        t = msg.twist
        self.action = [t.linear.x, t.linear.y, t.angular.z]

    def tick(self):
        if not self.status.get('started') or self.status.get('finished') or not self.images:
            return
        if self.steps is None:
            self.dir.mkdir(parents=True, exist_ok=True)
            (self.dir / 'meta.json').write_text(json.dumps(dict(
                scenario=self.scenario, instruction=self.instruction, cameras=self.cameras,
                rate_hz=self.rate, action=['vx', 'vy', 'wz']), indent=1))
            self.steps = (self.dir / 'steps.jsonl').open('w')
            self.get_logger().info(f'recording to {self.dir}')
        for name, msg in list(self.images.items()):
            (self.dir / name).mkdir(exist_ok=True)
            PILImage.fromarray(to_rgb(msg)).save(self.dir / name / f'{self.frame:06d}.jpg',
                                                 quality=90)
        self.steps.write(json.dumps(dict(
            t=self.get_clock().now().nanoseconds * 1e-9, frame=self.frame, action=self.action,
            status={k: self.status.get(k) for k in ('elapsed', 'progress', 'step', 'stage',
                                                    'awaiting_answer', 'phase')})) + '\n')
        self.frame += 1

    def on_result(self, msg):
        if self.steps is not None and msg.data:
            self.steps.close()
            (self.dir / 'result.json').write_text(msg.data + '\n')
            self.get_logger().info(f'saved {self.frame} frames to {self.dir}')
            self.steps = None


def main(args=None):
    rclpy.init(args=args)
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
