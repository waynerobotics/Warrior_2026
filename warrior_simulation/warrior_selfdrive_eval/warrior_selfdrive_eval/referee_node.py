"""ROS 2 referee for the IGVC 2027 Self Drive scenarios.

Interface for the system under test (e.g. a VLA/VLM agent):
  sub  /selfdrive/instruction  std_msgs/String  (latched) natural-language task
  sub  /selfdrive/status       std_msgs/String  JSON: elapsed, step, awaiting_answer, phase
  sub  /selfdrive/result       std_msgs/String  (latched) JSON score when finished
  pub  /cmd_vel                geometry_msgs/Twist  base_footprint velocity
  pub  /selfdrive/answer       std_msgs/String  answers for perception questions
Cameras: /camera/image_raw (RealSense, pitched down for lanes) and, with
front_camera:=true, /front_camera/image_raw (level, wide; sees signs).

The referee relays /cmd_vel to the swerve controller only while a run is in
progress, so the robot cannot move before the start or after the finish.
Evaluation-only: /selfdrive/truth (ground truth) must not be given to the agent.
"""

from datetime import datetime
import json
import math
from pathlib import Path

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .geometry import wrap
from .referee import Referee, load_course

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RefereeNode(Node):
    def __init__(self):
        super().__init__('selfdrive_referee')
        p = self.declare_parameter
        self.scenario = p('scenario', 'full_course').value
        sign = p('sign', 'random').value
        seed = p('seed', -1).value
        course_file = p('course_file', '').value
        self.auto_start = p('auto_start', True).value
        self.start_delay = p('start_delay', 5.0).value
        self.result_dir = Path(p('result_dir', '~/.ros/selfdrive_results').value).expanduser()
        self.shutdown_on_finish = p('shutdown_on_finish', False).value
        self.robot_name = p('robot_model', 'warrior').value
        cmd_in = p('cmd_in', '/cmd_vel').value
        cmd_out = p('cmd_out', '/cmd_vel_stamped').value
        odom_topic = p('odom_topic', '/odom_gt').value

        self.course = load_course(course_file or None)
        self.referee = Referee(self.course, self.scenario, sign=sign,
                               seed=None if seed < 0 else seed)
        self.sc = self.course['scenarios'][self.scenario]
        world = self.course['world_name']
        self.set_pose = self.create_client(SetEntityPose, f'/world/{world}/set_pose')

        self.cmd_pub = self.create_publisher(TwistStamped, cmd_out, 10)
        self.instruction_pub = self.create_publisher(String, '/selfdrive/instruction', LATCHED)
        self.result_pub = self.create_publisher(String, '/selfdrive/result', LATCHED)
        self.status_pub = self.create_publisher(String, '/selfdrive/status', 10)
        self.truth_pub = self.create_publisher(String, '/selfdrive/truth', 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.create_subscription(Twist, cmd_in, self.on_cmd, 10)
        self.create_subscription(String, '/selfdrive/answer', self.on_answer, 10)
        self.create_service(Trigger, '/selfdrive/start', self.on_start)
        self.create_service(Trigger, '/selfdrive/reset', self.on_reset)
        self.cmd_out = cmd_out

        self.odom = None
        self.offset = None          # odom -> world, if odom_gt is spawn-relative
        self.ready_since = None
        self.pending = []
        self.published_result = False
        self.pending += self.referee.reset()
        self.create_timer(0.05, self.tick)
        self.create_timer(0.2, self.publish_status)
        self.get_logger().info(
            f'Scenario {self.scenario}: {self.sc["title"]} ({self.sc["rules"]}). '
            f'{"Starts automatically." if self.auto_start else "Call /selfdrive/start."}')

    # ---- inputs -----------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        pose = [p.x, p.y, yaw_of(q)]
        if self.offset is None:
            # OdometryPublisher may report relative to the spawn pose: calibrate
            # once against the known spawn, then compose.
            sx, sy, _, syaw = self.sc['spawn']
            relative = math.dist(pose[:2], (sx, sy)) > 1.0
            self.offset = (sx, sy, syaw - pose[2]) if relative else (0.0, 0.0, 0.0)
            if relative:
                self.get_logger().info('odom_gt is spawn-relative; composing with the spawn pose')
        if self.offset != (0.0, 0.0, 0.0):
            ox, oy, oyaw = self.offset
            c, s = math.cos(oyaw), math.sin(oyaw)
            pose = [ox + c * pose[0] - s * pose[1], oy + s * pose[0] + c * pose[1],
                    wrap(pose[2] + oyaw)]
        self.odom = (pose, math.hypot(v.linear.x, v.linear.y), v.angular.z)

    def running(self):
        return self.referee.started and not self.referee.finished

    def on_cmd(self, msg):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_footprint'
        if self.running():
            out.twist = msg
        self.cmd_pub.publish(out)

    def on_answer(self, msg):
        if not self.running():
            return
        self.get_logger().info(f'answer: {msg.data!r}')
        self.pending += self.referee.answer(self.now(), msg.data)

    def on_start(self, request, response):
        if self.referee.started:
            response.success, response.message = False, 'already started; call reset first'
            return response
        self.begin()
        response.success, response.message = True, f'started {self.scenario}'
        return response

    def on_reset(self, request, response):
        self.pending += self.referee.reset()
        x, y, z, yaw = self.sc['spawn']
        self.pending.append(dict(name=self.robot_name, x=x, y=y, z=z, yaw=yaw))
        self.ready_since = None
        self.published_result = False
        self.instruction_pub.publish(String(data=''))
        response.success, response.message = True, 'reset; robot teleported to the spawn pose'
        return response

    def begin(self):
        self.pending += self.referee.start(self.now())
        self.instruction_pub.publish(String(data=self.sc['instruction']))
        self.get_logger().info(f'START {self.scenario}: {self.sc["instruction"]}')

    # ---- loop ---------------------------------------------------------------------
    def tick(self):
        t = self.now()
        if self.odom is not None:
            pose, speed, wz = self.odom
            self.pending += self.referee.update(t, pose, speed, wz)
        if not self.referee.started and self.auto_start and self.odom is not None and \
                self.count_subscribers(self.cmd_out) > 0:
            self.ready_since = self.ready_since or t
            if t - self.ready_since >= self.start_delay:
                self.begin()
        if not self.running():
            self.cmd_pub.publish(TwistStamped())   # hold still while gated
        self.flush_actions()
        if self.referee.pose is not None:
            self.truth_pub.publish(String(data=json.dumps(self.referee.truth())))
        if self.referee.finished and not self.published_result:
            self.finish()

    def flush_actions(self):
        if not self.pending:
            return
        if not self.set_pose.service_is_ready():
            self.get_logger().warn('waiting for the Gazebo set_pose bridge',
                                   throttle_duration_sec=5.0)
            return
        # Keep only the latest pose per entity.
        latest = {}
        for action in self.pending:
            latest[action['name']] = action
        self.pending = []
        for a in latest.values():
            req = SetEntityPose.Request()
            req.entity = Entity(name=a['name'], type=Entity.MODEL)
            req.pose.position.x, req.pose.position.y, req.pose.position.z = a['x'], a['y'], a['z']
            req.pose.orientation.z = math.sin(a['yaw'] / 2)
            req.pose.orientation.w = math.cos(a['yaw'] / 2)
            self.set_pose.call_async(req)

    def publish_status(self):
        status = self.referee.status()
        status['title'] = self.sc['title']
        status['instruction'] = self.sc['instruction'] if self.referee.started else ''
        self.status_pub.publish(String(data=json.dumps(status)))

    def finish(self):
        self.published_result = True
        result = self.referee.result()
        text = json.dumps(result, indent=1)
        self.result_pub.publish(String(data=text))
        self.result_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        path = self.result_dir / f'{self.scenario}_{stamp}.json'
        path.write_text(text + '\n')
        verdict = 'PASS' if result['passed'] else 'FAIL'
        self.get_logger().info(
            f'{verdict} {self.scenario} {result["score"]} in {result["time_s"]:.1f} s '
            f'({"; ".join(result["failures"]) or "no failures"}), '
            f'{result["penalties"]} penalties. Saved {path}')
        if self.shutdown_on_finish:
            raise SystemExit(0 if result['passed'] else 1)


def main(args=None):
    rclpy.init(args=args)
    node = RefereeNode()
    code = 0
    try:
        rclpy.spin(node)
    except SystemExit as stop:
        code = stop.code or 0
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
