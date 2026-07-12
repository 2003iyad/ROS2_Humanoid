"""
Trajectory executor: subscribes to /arm_trajectory/waypoints (Float64MultiArray,
7 joint-angle values per waypoint: torso + 6 arm joints), and streams positions
to /joint_commands at 20 Hz
with a trapezoidal velocity profile:

  Segment 0        — acceleration  (vel ramps 10% → 100% of max_velocity)
  Segments 1..N-2  — cruise        (constant max_velocity)
  Segment N-1      — deceleration  (vel ramps 100% → 10% of max_velocity)

Switches to the next waypoint when the joint-space L2 error drops below
proximity_threshold. A new incoming trajectory immediately replaces any
trajectory in progress.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

JOINT_NAMES   = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
N_JOINTS      = len(JOINT_NAMES)
MIN_VEL_SCALE = 0.1   # floor so the arm always makes forward progress


class TrajExecNode(Node):

    def __init__(self):
        super().__init__('traj_exec')

        self.declare_parameter('max_velocity',        0.5)   # rad/s
        self.declare_parameter('proximity_threshold', 0.05)  # rad (L2 norm)
        self.declare_parameter('publish_rate',        20.0)  # Hz

        self._max_vel = self.get_parameter('max_velocity').value
        self._prox    = self.get_parameter('proximity_threshold').value
        rate          = self.get_parameter('publish_rate').value
        self._dt      = 1.0 / rate

        self._waypoints = []
        self._wp_idx    = 0
        self._q_current = np.zeros(N_JOINTS)
        self._active    = False

        self.create_subscription(
            Float64MultiArray, '/arm_trajectory/waypoints', self._waypoints_cb, 10)
        self._js_pub = self.create_publisher(JointState, '/joint_commands', 10)
        self.create_timer(self._dt, self._tick)

        self.get_logger().info('traj_exec ready.')

    # ── Incoming trajectory ───────────────────────────────────────────────────

    def _waypoints_cb(self, msg):
        data = np.array(msg.data, dtype=float)
        if len(data) % N_JOINTS != 0 or len(data) < 2 * N_JOINTS:
            self.get_logger().error(
                f'Invalid waypoints: expected multiple of {N_JOINTS} values '
                f'(≥{2 * N_JOINTS}), got {len(data)}'
            )
            return

        self._waypoints = [data[i:i + N_JOINTS] for i in range(0, len(data), N_JOINTS)]
        self._q_current = self._waypoints[0].copy()
        self._wp_idx    = 1
        self._active    = True
        self.get_logger().info(
            f'Executing {len(self._waypoints)}-waypoint trajectory '
            f'(max_vel={self._max_vel} rad/s).'
        )

    # ── Velocity profile ──────────────────────────────────────────────────────

    def _vel_scale(self, seg_idx: int, n_segs: int, q_target: np.ndarray) -> float:
        """Return velocity scale [MIN_VEL_SCALE, 1.0] for the current segment."""
        if n_segs <= 1:
            return 1.0

        if seg_idx == 0:  # accel — ramp up as we progress through segment
            seg_len = np.linalg.norm(self._waypoints[1] - self._waypoints[0])
            if seg_len < 1e-6:
                return 1.0
            progress = np.linalg.norm(self._q_current - self._waypoints[0]) / seg_len
            return max(float(progress), MIN_VEL_SCALE)

        if seg_idx == n_segs - 1:  # decel — ramp down as we approach end
            seg_len = np.linalg.norm(self._waypoints[-1] - self._waypoints[-2])
            if seg_len < 1e-6:
                return MIN_VEL_SCALE
            remaining = np.linalg.norm(q_target - self._q_current) / seg_len
            return max(float(remaining), MIN_VEL_SCALE)

        return 1.0  # cruise

    # ── Timer tick ────────────────────────────────────────────────────────────

    def _tick(self):
        if not self._active:
            return

        n_wps  = len(self._waypoints)
        n_segs = n_wps - 1

        if self._wp_idx >= n_wps:
            self._active = False
            self.get_logger().info('Trajectory complete.')
            return

        q_target = self._waypoints[self._wp_idx]
        seg_idx  = self._wp_idx - 1

        scale = self._vel_scale(seg_idx, n_segs, q_target)
        step  = self._max_vel * scale * self._dt
        diff  = q_target - self._q_current
        dist  = np.linalg.norm(diff)

        if dist <= self._prox or dist < step:
            self._q_current = q_target.copy()
            self._wp_idx   += 1
        else:
            self._q_current += (diff / dist) * step

        msg              = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name         = JOINT_NAMES
        msg.position     = self._q_current.tolist()
        self._js_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajExecNode()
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
