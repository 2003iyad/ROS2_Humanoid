"""
FK debug node — publishes real end-effector position.

Subscribes to /joint_states (the driver's encoder feedback), runs forward
kinematics on the full 7-DOF vector, and
publishes the EE XYZ as a PointStamped on /fk_ee_pos.

Also logs x/y/z to the terminal at a throttled rate for quick visual checks.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped

from arm_ik.ik_solver import forward_kinematics, JOINTS

# joints that have physical servos (the driver reports these on /joint_states)
_HW_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']


class FKDebugNode(Node):

    def __init__(self):
        super().__init__('fk_debug_node')

        self.declare_parameter('log_rate', 2.0)   # Hz for terminal log

        self._pub = self.create_publisher(PointStamped, '/fk_ee_pos', 10)
        self.create_subscription(JointState, '/joint_states', self._on_feedback, 10)

        log_rate = float(self.get_parameter('log_rate').value)
        self._do_log = False
        self.create_timer(1.0 / log_rate, self._enable_log)

        self._last_point: PointStamped | None = None

        self.get_logger().info(
            f'fk_debug_node ready — publishing EE position on /fk_ee_pos '
            f'(log rate {log_rate:.1f} Hz)'
        )

    def _on_feedback(self, msg: JointState):
        pos_map = dict(zip(msg.name, msg.position))

        # Build full 7-DOF angle vector; joints without servos (torso, wrist) default to 0
        q = np.array([pos_map.get(j, 0.0) for j in
                      ['torso_joint', 'joint1', 'joint2', 'joint3',
                       'joint4', 'joint5', 'joint6']])

        T_ee = forward_kinematics(q)
        x, y, z = T_ee[:3, 3]

        pt = PointStamped()
        pt.header.stamp = msg.header.stamp
        pt.header.frame_id = 'world'
        pt.point.x = float(x)
        pt.point.y = float(y)
        pt.point.z = float(z)

        self._pub.publish(pt)
        self._last_point = pt

        if self._do_log:
            self._do_log = False
            self.get_logger().info(
                f'EE  x={x:+.4f}  y={y:+.4f}  z={z:+.4f}  m'
                f'   (joints: {", ".join(f"{pos_map.get(j,0.0):+.3f}" for j in _HW_JOINTS)})'
            )

    def _enable_log(self):
        self._do_log = True


def main(args=None):
    rclpy.init(args=args)
    node = FKDebugNode()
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
