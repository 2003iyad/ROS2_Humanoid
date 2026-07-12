"""
Terminal node: type an x y z coordinate, the IK solver finds the joint angles,
and the arm moves there smoothly using cubic (smoothstep) interpolation.

Run this instead of (not alongside) joint_input_node — both publish commands to
/joint_commands. It subscribes to /joint_states (the driver's encoder feedback)
to seed IK from where the arm actually is.
"""

import threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np

from arm_ik.ik_solver   import solve_ik, forward_kinematics
from arm_ik.trajectory  import Trajectory


JOINT_NAMES  = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
DT           = 1.0 / 20.0   # 20 Hz
DEFAULT_TIME = 2.0           # seconds


class CoordInputNode(Node):

    def __init__(self):
        super().__init__('coord_input_node')

        self.publisher    = self.create_publisher(JointState, '/joint_commands', 10)
        self.subscription = self.create_subscription(
            JointState, '/joint_states', self._joint_state_cb, 10)

        self.current_joints = np.zeros(7)
        self.traj           = Trajectory()

        self.timer = self.create_timer(DT, self._tick)

        self.input_thread = threading.Thread(target=self._input_loop, daemon=True)
        self.input_thread.start()

    # ── ROS callbacks ────────────────────────────────────────────────────────

    def _joint_state_cb(self, msg):
        pos_map = dict(zip(msg.name, msg.position))
        for i, name in enumerate(JOINT_NAMES):
            if name in pos_map:
                self.current_joints[i] = pos_map[name]

    def _tick(self):
        if self.traj.active:
            self.traj.step(DT)
            self.current_joints = self.traj.position.copy()
        self._publish()

    def _publish(self):
        msg             = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name        = JOINT_NAMES
        msg.position    = self.current_joints.tolist()
        self.publisher.publish(msg)

    # ── Input loop (runs in its own thread) ──────────────────────────────────

    def _input_loop(self):
        print('\n--- Arm Coordinate Input ---')
        self._print_help()

        while rclpy.ok():
            try:
                raw = input('> ').strip()
            except EOFError:
                break

            if not raw:
                continue

            if raw == 'q':
                rclpy.shutdown()
                break

            if raw == 'h':
                self._print_help()
                continue

            if raw == 'p':
                T = forward_kinematics(self.current_joints)
                p = T[:3, 3]
                print(f'EE position: x={p[0]:.4f}  y={p[1]:.4f}  z={p[2]:.4f}')
                continue

            parts = raw.split()
            if len(parts) < 3:
                print('Need at least 3 values: x y z')
                continue

            try:
                x, y, z     = float(parts[0]), float(parts[1]), float(parts[2])
                wrist_angle = float(parts[3]) if len(parts) > 3 else 0.0
                elbow_opt   = int(parts[4])   if len(parts) > 4 else 0
                move_time   = float(parts[5]) if len(parts) > 5 else DEFAULT_TIME
            except (ValueError, IndexError):
                print('Could not parse. Format: x y z [wrist_angle_deg] [elbow] [time_s]')
                continue

            target = [x, y, z]
            print(f'Solving IK → pos={target}  wrist={wrist_angle}°  elbow={elbow_opt} ...',
                  end=' ', flush=True)

            q_sol, success, ik_msg = solve_ik(
                target,
                wrist_angle_deg=wrist_angle,
                elbow=elbow_opt,
                q_init=self.current_joints.copy(),
            )
            print(ik_msg)

            if success:
                self.traj.start(self.current_joints.copy(), q_sol, move_time)
                print(f'Moving over {move_time:.1f} s ...')
            else:
                print('Target may be out of reach. Arm position unchanged.')

    def _print_help(self):
        print('Format:  x y z [wrist_angle_deg] [elbow] [time_s]')
        print('  x y z          — target position in metres, world frame (required)')
        print('                   IK uses all 7 joints: torso yaw + 6 arm joints')
        print('  wrist_angle    — tilt of end-effector below horizontal in degrees')
        print('                   0 = horizontal (hold glass level)  90 = pointing down')
        print('                   default: 0')
        print('  elbow          — preferred elbow posture')
        print('                   0 = elbow down (default)   1 = elbow up')
        print('                   2 = elbow front            3 = elbow back')
        print('  time_s         — seconds for the arm to complete the move')
        print('                   default: 2.0')
        print('Commands: h=help  p=current position  q=quit')
        print('Example (above the table):  0.0 -0.55 0.45 45 0 3.0\n')


def main(args=None):
    rclpy.init(args=args)
    node = CoordInputNode()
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
