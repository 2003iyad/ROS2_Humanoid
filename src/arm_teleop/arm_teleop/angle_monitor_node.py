"""
Subscribes to /joint_states and prints the latest angles to the
terminal once per second.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class AngleMonitorNode(Node):

    def __init__(self):
        super().__init__('angle_monitor')
        self._latest: JointState | None = None
        self.create_subscription(JointState, '/joint_states', self._cb, 10)
        self.create_timer(1.0, self._print)
        self.get_logger().info('angle_monitor ready — printing /joint_states at 1 Hz')

    def _cb(self, msg: JointState):
        self._latest = msg

    def _print(self):
        if self._latest is None:
            print('(waiting for /joint_states…)')
            return

        print('\n--- Servo Angles ---')
        for name, rad in zip(self._latest.name, self._latest.position):
            deg = math.degrees(rad)
            print(f'  {name:15s}  {deg:+8.2f} deg  ({rad:+.4f} rad)')


def main(args=None):
    rclpy.init(args=args)
    node = AngleMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
