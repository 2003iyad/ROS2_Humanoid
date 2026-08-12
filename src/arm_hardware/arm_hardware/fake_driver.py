"""
fake_driver — stand-in for arm_driver when no hardware is connected.

Subscribes /joint_commands and republishes it as /joint_states, i.e. pretends
the arm follows every command instantly and perfectly. Lets you run the whole
stack (commanders + RViz) with no servos. Same wiring as arm_driver, so nothing
else needs to change.

/set_torque and /set_velocity are accepted and ignored (no hardware to apply to).
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64

FULL_JOINTS = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6',
               'neck_joint1', 'neck_joint2']


class FakeDriver(Node):

    def __init__(self):
        super().__init__('fake_driver')
        self.declare_parameter('publish_rate', 20.0)
        rate = float(self.get_parameter('publish_rate').value)

        self._positions = {j: 0.0 for j in FULL_JOINTS}

        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(JointState, '/joint_commands', self._on_command, 10)
        # accept + ignore, so callers don't error
        self.create_subscription(Bool,    '/set_torque',   lambda m: None, 10)
        self.create_subscription(Float64, '/set_velocity', lambda m: None, 10)
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info('fake_driver ready — echoing /joint_commands → /joint_states.')

    def _on_command(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in self._positions:
                self._positions[name] = float(pos)

    def _tick(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = FULL_JOINTS
        msg.position = [self._positions[j] for j in FULL_JOINTS]
        self._js_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeDriver()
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
