"""Prints lidar readings to help find lidar_yaw_offset_deg.

Place a box directly in front of the robot: the printed "nearest" scan angle is the offset.
Then confirm that front/left/right/back read the distances you expect.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from wall_follower.controller import ScanData, range_at


class LidarProbe(Node):

    def __init__(self):
        super().__init__('lidar_probe')
        self.declare_parameter('lidar_yaw_offset_deg', 0.0)
        self.scan = None
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_timer(1.0, self._report)

    def _on_scan(self, msg: LaserScan):
        self.scan = msg

    def _report(self):
        msg = self.scan
        if msg is None:
            self.get_logger().info('Waiting for /scan ...')
            return
        best_i, best_r = None, math.inf
        for i, r in enumerate(msg.ranges):
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max and r < best_r:
                best_i, best_r = i, r
        if best_i is None:
            self.get_logger().info('No valid readings')
            return
        nearest_deg = math.degrees(msg.angle_min + best_i * msg.angle_increment)

        offset = math.radians(self.get_parameter('lidar_yaw_offset_deg').value)
        scan = ScanData(msg.ranges, msg.angle_min, msg.angle_increment,
                        msg.range_min, msg.range_max)
        window = math.radians(4.0)
        readings = {name: range_at(scan, math.radians(deg), window, offset)
                    for name, deg in (('front', 0), ('left', 90), ('right', -90), ('back', 180))}
        text = '  '.join(f'{k}={v:.2f}' if v is not None else f'{k}=none'
                         for k, v in readings.items())
        self.get_logger().info(
            f'nearest: {best_r:.2f} m at scan angle {nearest_deg:.1f} deg | {text}')


def main(args=None):
    rclpy.init(args=args)
    node = LidarProbe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
