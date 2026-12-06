import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

MAX_LINEAR = 0.22
MAX_ANGULAR = 1.0
MAX_DURATION = 5.0
OBSTACLE_STOP_DIST = 0.35  # meters


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, float(val)))


class DirectMotionNode(Node):
    def __init__(self):
        super().__init__('direct_motion_node')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(String, '/voice/action_json', self._on_command, 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)

        self.linear_x = 0.0
        self.angular_z = 0.0
        self.end_time = 0.0
        self.is_moving = False
        self.min_front_dist = float('inf')

        # 10 Hz control loop
        self.create_timer(0.1, self._control_loop)
        self.get_logger().info('DirectMotionNode ready. Waiting for /voice/action_json...')

    def _on_scan(self, msg: LaserScan):
        front_ranges = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            # Normalize angle to [-pi, pi] so 0 rad is always straight ahead
            angle = math.atan2(
                math.sin(msg.angle_min + i * msg.angle_increment),
                math.cos(msg.angle_min + i * msg.angle_increment),
            )
            if abs(angle) <= math.radians(25.0):
                front_ranges.append(r)

        self.min_front_dist = min(front_ranges) if front_ranges else float('inf')

    def _on_command(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f'Invalid JSON received: {e}')
            return

        action = data.get('action', 'unknown')
        if action in ('stop', 'unknown'):
            self._stop_robot()
            self.get_logger().info(f'Action={action}: robot stopped.')
            return

        self.linear_x = clamp(data.get('linear_x', 0.0), -MAX_LINEAR, MAX_LINEAR)
        self.angular_z = clamp(data.get('angular_z', 0.0), -MAX_ANGULAR, MAX_ANGULAR)
        duration = clamp(data.get('duration_sec', 1.0), 0.0, MAX_DURATION)

        self.end_time = time.monotonic() + duration
        self.is_moving = True
        self.get_logger().info(
            f"Executing '{action}': vx={self.linear_x:.2f}, wz={self.angular_z:.2f}, t={duration:.1f}s"
        )

    def _publish_twist(self, vx: float, wz: float):
        twist = Twist()
        twist.linear.x = vx
        twist.angular.z = wz
        self.cmd_pub.publish(twist)

    def _stop_robot(self):
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.end_time = 0.0
        self.is_moving = False
        self._publish_twist(0.0, 0.0)

    def _control_loop(self):
        if not self.is_moving:
            return

        if time.monotonic() >= self.end_time:
            self._stop_robot()
            self.get_logger().info('Command finished. Robot stopped.')
            return

        if self.linear_x > 0.0 and self.min_front_dist < OBSTACLE_STOP_DIST:
            self._stop_robot()
            self.get_logger().warn(
                f'Obstacle at {self.min_front_dist:.2f}m! Stopping for safety.'
            )
            return

        self._publish_twist(self.linear_x, self.angular_z)


def main(args=None):
    rclpy.init(args=args)
    node = DirectMotionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()