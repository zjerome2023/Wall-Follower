import csv
import dataclasses
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from wall_follower.controller import Params, ScanData, WallFollower

try:
    from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
except ImportError:
    HazardDetectionVector = None

try:
    from wall_follower.build_info import GIT_COMMIT
except ImportError:
    GIT_COMMIT = 'unknown'

CSV_COLUMNS = [
    't', 'x', 'y', 'yaw', 'state', 'front', 'side', 'wall_distance', 'wall_angle',
    'error', 'linear', 'angular', 'bump',
]


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def fmt(value):
    return '' if value is None else f'{value:.4f}'


class WallFollowerNode(Node):

    def __init__(self):
        super().__init__('wall_follower')
        for f in dataclasses.fields(Params):
            self.declare_parameter(f.name, f.default)
        self.declare_parameter('log_dir', '~/wall_follower_logs')
        self.declare_parameter('run_label', 'run')
        self.declare_parameter('scan_timeout', 0.5)

        params = Params(**{f.name: self.get_parameter(f.name).value
                           for f in dataclasses.fields(Params)})
        self.follower = WallFollower(params)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.x = self.y = 0.0
        self.yaw = None
        self.bumped = False
        self.last_scan_wall_time = None
        self.last_state = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'wall_follower/state', 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self._on_odom, qos_profile_sensor_data)
        if HazardDetectionVector is not None:
            self.create_subscription(HazardDetectionVector, 'hazard_detection',
                                     self._on_hazard, qos_profile_sensor_data)
        else:
            self.get_logger().warn('irobot_create_msgs not found; bumps will not be logged')
        self.create_timer(0.1, self._watchdog)

        self._open_log()
        self.get_logger().info(
            f'Following {params.wall_side} wall at {params.target_distance:.2f} m, '
            f'logging to {self.log_path} (commit {GIT_COMMIT})')

    def _open_log(self):
        log_dir = os.path.expanduser(self.get_parameter('log_dir').value)
        os.makedirs(log_dir, exist_ok=True)
        label = self.get_parameter('run_label').value
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.log_path = os.path.join(log_dir, f'{stamp}_{label}.csv')
        self.log_file = open(self.log_path, 'w', newline='', buffering=1)
        p = self.follower.params
        self.log_file.write(f'# commit={GIT_COMMIT}\n')
        self.log_file.write('# ' + ' '.join(
            f'{f.name}={getattr(p, f.name)}' for f in dataclasses.fields(Params)) + '\n')
        self.csv = csv.writer(self.log_file)
        self.csv.writerow(CSV_COLUMNS)

    def _on_set_parameters(self, changes):
        for change in changes:
            if hasattr(self.follower.params, change.name):
                setattr(self.follower.params, change.name, change.value)
                self.get_logger().info(f'{change.name} -> {change.value}')
        return SetParametersResult(successful=True)

    def _on_odom(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def _on_hazard(self, msg):
        if any(d.type == HazardDetection.BUMP for d in msg.detections):
            self.bumped = True

    def _on_scan(self, msg: LaserScan):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        scan = ScanData(msg.ranges, msg.angle_min, msg.angle_increment,
                        msg.range_min, msg.range_max)
        cmd = self.follower.update(scan, t, self.yaw)
        self.last_scan_wall_time = time.monotonic()

        twist = Twist()
        twist.linear.x = cmd.linear
        twist.angular.z = cmd.angular
        self.cmd_pub.publish(twist)

        if cmd.state != self.last_state:
            self.get_logger().info(f'State: {cmd.state}')
            self.state_pub.publish(String(data=cmd.state))
            self.last_state = cmd.state

        self.csv.writerow([
            f'{t:.3f}', fmt(self.x), fmt(self.y), fmt(self.yaw), cmd.state,
            fmt(cmd.front), fmt(cmd.side), fmt(cmd.wall_distance), fmt(cmd.wall_angle),
            fmt(cmd.error), fmt(cmd.linear), fmt(cmd.angular), int(self.bumped),
        ])
        self.bumped = False

    def _watchdog(self):
        timeout = self.get_parameter('scan_timeout').value
        if (self.last_scan_wall_time is not None
                and time.monotonic() - self.last_scan_wall_time > timeout):
            self.get_logger().warn('No scan received, stopping', throttle_duration_sec=2.0)
            self.cmd_pub.publish(Twist())

    def stop(self):
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass
        self.log_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = WallFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
