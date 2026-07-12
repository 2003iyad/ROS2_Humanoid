"""
Reads joint angles from the terminal and publishes them as JointState commands
on /joint_commands. The driver (arm_driver / fake_driver) executes them and
publishes the resulting /joint_states, which robot_state_publisher turns into TF
for RViz. After each update the node queries TF for the end-effector position.
"""

import time
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import tf2_ros


# Joint names must match the URDF exactly
JOINT_NAMES = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# Joint limits from the URDF (lower, upper) in radians
JOINT_LIMITS = {
    'torso_joint': (-1.57,  1.57),
    'joint1': (-3.14,  3.14),
    'joint2': (-1.57,  1.57),
    'joint3': (-3.14,  3.14),
    'joint4': (-1.57,  1.57),
    'joint5': (-3.14,  3.14),
    'joint6': (-3.14,  3.14),
}

BASE_LINK = 'world'
END_EFFECTOR_LINK = 'end_effector_link'


class JointInputNode(Node):

    def __init__(self):
        super().__init__('joint_input_node')
        self.publisher = self.create_publisher(JointState, '/joint_commands', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Start at all zeros
        self.joint_positions = [0.0] * len(JOINT_NAMES)

        # Publish only when the user enters a pose. A periodic republish here
        # would fight every other commander on /joint_commands (e.g. playback:
        # the arm got dragged back to this node's held pose 10× a second, so
        # replayed moves came out with much smaller angles). RViz doesn't need
        # it either — the driver publishes /joint_states on its own timer.

        # Run the interactive input loop in a background thread so it doesn't
        # block the ROS executor
        self.input_thread = threading.Thread(target=self.input_loop, daemon=True)
        self.input_thread.start()

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = self.joint_positions
        self.publisher.publish(msg)

    def lookup_cartesian(self):
        """Return (x, y, z) of the end-effector, or None if TF isn't ready."""
        try:
            tf = self.tf_buffer.lookup_transform(
                BASE_LINK,
                END_EFFECTOR_LINK,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
            t = tf.transform.translation
            return t.x, t.y, t.z
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None

    def input_loop(self):
        self.print_help()

        while rclpy.ok():
            try:
                raw = input('\nEnter joint values (or "h" for help, "q" to quit):\n> ')
            except EOFError:
                break

            raw = raw.strip()

            if raw == 'q':
                print('Shutting down.')
                rclpy.shutdown()
                break

            if raw == 'h':
                self.print_help()
                continue

            if raw == 'r':
                self.joint_positions = [0.0] * len(JOINT_NAMES)
                self.publish_joint_states()
                print('Reset to all zeros.')
                self._print_cartesian()
                continue

            parts = raw.split()

            if len(parts) != len(JOINT_NAMES):
                print(f'Expected {len(JOINT_NAMES)} values, got {len(parts)}. Try again.')
                continue

            try:
                values = [float(p) for p in parts]
            except ValueError:
                print('Could not parse values. Enter numbers separated by spaces.')
                continue

            # Clamp to joint limits
            clamped = []
            for i, (v, name) in enumerate(zip(values, JOINT_NAMES)):
                lo, hi = JOINT_LIMITS[name]
                if v < lo or v > hi:
                    print(f'  {name}: {v:.3f} out of range [{lo}, {hi}], clamping.')
                    v = max(lo, min(hi, v))
                clamped.append(v)

            self.joint_positions = clamped
            self.publish_joint_states()
            print('Updated:')
            for name, val in zip(JOINT_NAMES, self.joint_positions):
                print(f'  {name}: {val:.4f} rad')

            self._print_cartesian()

    def _print_cartesian(self):
        # Give robot_state_publisher one cycle to process the new joint state
        time.sleep(0.15)
        pos = self.lookup_cartesian()
        if pos is not None:
            x, y, z = pos
            print(f'End-effector position (m):  x={x:.4f}  y={y:.4f}  z={z:.4f}')
        else:
            print('(Cartesian position not available — is robot_state_publisher running?)')

    def print_help(self):
        print('\n--- Arm Joint Teleop ---')
        print(f'Enter {len(JOINT_NAMES)} space-separated joint angles in radians '
              '(first value = torso yaw).')
        print('Joint order and limits:')
        for i, name in enumerate(JOINT_NAMES):
            lo, hi = JOINT_LIMITS[name]
            print(f'  [{i+1}] {name}: [{lo}, {hi}] rad')
        print('\nCommands:')
        print('  h  — show this help')
        print('  r  — reset all joints to 0')
        print('  q  — quit')
        print('\nExample: 0.2 0.5 0.3 -0.2 0.0 1.0 -0.5')


def main(args=None):
    rclpy.init(args=args)
    node = JointInputNode()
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
