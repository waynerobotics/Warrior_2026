"""Reference driver node: drives the scenario route from referee ground truth."""

import json

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .oracle import Oracle
from .referee import load_course


class OracleNode(Node):
    def __init__(self):
        super().__init__('selfdrive_oracle')
        scenario = self.declare_parameter('scenario', 'full_course').value
        course_file = self.declare_parameter('course_file', '').value
        speed = self.declare_parameter('speed', 0.9).value
        course = load_course(course_file or None)
        self.oracle = Oracle(course['scenarios'][scenario], speed=speed)
        self.truth, self.status = None, {}
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.answer = self.create_publisher(String, '/selfdrive/answer', 10)
        self.create_subscription(String, '/selfdrive/truth', self.on_truth, 10)
        self.create_subscription(String, '/selfdrive/status', self.on_status, 10)
        self.create_timer(0.05, self.tick)

    def on_truth(self, msg):
        self.truth = json.loads(msg.data)

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def tick(self):
        if self.truth is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        (vx, vy, wz), answer = self.oracle.command(t, self.truth, self.status)
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        self.cmd.publish(msg)
        if answer is not None:
            self.answer.publish(String(data=answer))


def main(args=None):
    rclpy.init(args=args)
    node = OracleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
