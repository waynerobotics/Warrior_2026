"""
Republish the real Xsens MTi GNSS PVT using the simulator's MTi-680G topics.

Input:  /gnss/pvt       xsens_mti_ros2_driver/GnssPvt (4 Hz, antenna point)
Output: /gnss           sensor_msgs/NavSatFix, frame ``antenna_frame``
        /gnss/velocity  geometry_msgs/TwistWithCovarianceStamped, ENU, frame ``enu_frame``

Both outputs match warrior_mti680g_sim, so gps_sim.launch.py's navsat_transform
and gnss_velocity_to_body consume them unchanged. Velocity is published only
while the receiver reports a fix; the fix itself is always published so
navsat_transform sees the NO_FIX status and ignores it.
"""

from geometry_msgs.msg import TwistWithCovarianceStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from xsens_mti_ros2_driver.msg import GnssPvt

from warrior_localization.xsens_gnss import fix_status, has_fix, position, velocity_enu


class XsensGnssAdapter(Node):
    """Convert /gnss/pvt into /gnss and /gnss/velocity."""

    def __init__(self):
        super().__init__('xsens_gnss_adapter')
        self.declare_parameter('antenna_frame', 'gnss_antenna_frame')
        self.declare_parameter('enu_frame', 'gnss_enu')
        self._antenna = self.get_parameter('antenna_frame').value
        self._enu = self.get_parameter('enu_frame').value
        self._fix_pub = self.create_publisher(NavSatFix, '/gnss', qos_profile_sensor_data)
        self._velocity_pub = self.create_publisher(
            TwistWithCovarianceStamped, '/gnss/velocity', qos_profile_sensor_data)
        self.create_subscription(GnssPvt, '/gnss/pvt', self._pvt, qos_profile_sensor_data)
        self._had_fix = None

    def _pvt(self, pvt):
        fixed = has_fix(pvt.fix_type, pvt.flags)
        if fixed != self._had_fix:
            if fixed:
                self.get_logger().info(
                    f'GNSS fix acquired: type {pvt.fix_type}, {pvt.num_sv} satellites, '
                    f'h_acc {pvt.h_acc * 1e-3:.3f} m')
            else:
                self.get_logger().warning(
                    f'No GNSS fix (type {pvt.fix_type}, {pvt.num_sv} satellites)')
            self._had_fix = fixed

        fix = NavSatFix()
        fix.header.stamp = pvt.header.stamp
        fix.header.frame_id = self._antenna
        (fix.latitude, fix.longitude, fix.altitude,
         fix.position_covariance) = position(pvt.lat, pvt.lon, pvt.height, pvt.h_acc, pvt.v_acc)
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        fix.status.status = fix_status(pvt.fix_type, pvt.flags)
        fix.status.service = NavSatStatus.SERVICE_GPS
        self._fix_pub.publish(fix)

        if not fixed:
            return
        velocity = TwistWithCovarianceStamped()
        velocity.header.stamp = pvt.header.stamp
        velocity.header.frame_id = self._enu
        linear, covariance = velocity_enu(pvt.vel_n, pvt.vel_e, pvt.vel_d, pvt.s_acc)
        (velocity.twist.twist.linear.x, velocity.twist.twist.linear.y,
         velocity.twist.twist.linear.z) = linear
        velocity.twist.covariance = covariance
        self._velocity_pub.publish(velocity)


def main(args=None):
    rclpy.init(args=args)
    node = XsensGnssAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
