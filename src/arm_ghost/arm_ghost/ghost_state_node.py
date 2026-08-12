"""
ghost_state_node — joint states for the ghost (commanded-pose) robot model.

Bridges the command side of the arm onto a display-only topic so a second
robot_state_publisher (frame_prefix 'ghost/') can render where the arm was
TOLD to go, overlaid on the real model showing where it actually IS.

  subscribes /joint_states         (sensor_msgs/JointState, rad) ← actual, from arm_driver
  subscribes /joint_commands       (sensor_msgs/JointState, rad) ← targets, from commanders
  subscribes /ghost/joint_commands (sensor_msgs/JointState, rad) ← ghost-only previews
                                   (e.g. traj_gui's ghost executor; the driver
                                    never sees these, so only the ghost moves)
  subscribes /ghost/reset          (std_msgs/Empty) ← snap ghost back to actual
  publishes  /ghost/joint_states   (sensor_msgs/JointState, rad)

Behaviour:
  * Nothing is published until the first /joint_states arrives — the ghost
    seeds from the real pose so it starts exactly on top of the robot
    instead of snapping to all-zeros.
  * A joint that has never been commanded keeps tracking the real arm; once
    a command names it, it shows the commanded target from then on.
  * Command messages may cover any subset of joints — they merge by name.
  * Publishes at 10 Hz so the ghost's TF never goes stale in RViz. This is a
    display topic downstream of /joint_commands, not a commander — the
    "commanders never publish on a timer" rule doesn't apply here.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty

FULL_JOINTS = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6',
               'neck_joint1', 'neck_joint2']

PUBLISH_RATE_HZ = 10.0


class GhostStateNode(Node):

    def __init__(self):
        super().__init__('ghost_state_node')

        self._pos = {j: 0.0 for j in FULL_JOINTS}
        self._seeded = False       # becomes True on first /joint_states
        self._commanded = set()    # joints pinned to their commanded target

        self._pub = self.create_publisher(JointState, '/ghost/joint_states', 10)
        self.create_subscription(JointState, '/joint_states', self._on_state, 10)
        self.create_subscription(JointState, '/joint_commands', self._on_command, 10)
        self.create_subscription(JointState, '/ghost/joint_commands', self._on_command, 10)
        self.create_subscription(Empty, '/ghost/reset', self._on_reset, 10)
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._publish)

        self.get_logger().info('Ghost waiting for first /joint_states to seed from …')

    def _on_state(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in self._pos and name not in self._commanded:
                self._pos[name] = pos
        if not self._seeded:
            self._seeded = True
            self.get_logger().info('Ghost seeded from /joint_states — overlay active.')

    def _on_command(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in self._pos:
                self._pos[name] = pos
                self._commanded.add(name)
        self._publish()  # reflect the new target immediately, not at the next tick

    def _on_reset(self, _msg: Empty):
        """Unpin all joints so the ghost tracks the real arm again."""
        self._commanded.clear()
        self.get_logger().info('Ghost reset — tracking actual pose again.')

    def _publish(self):
        if not self._seeded:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = FULL_JOINTS
        msg.position = [self._pos[j] for j in FULL_JOINTS]
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GhostStateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
