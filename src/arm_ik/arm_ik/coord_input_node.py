"""
Terminal node: type an x y z coordinate, the IK solver finds the joint angles,
and the arm moves there on a minimum-jerk (quintic) profile, at a duration
raised as needed to stay inside the joints' speed limits.

Run this instead of (not alongside) joint_input_node — both publish commands to
/joint_commands. It subscribes to /joint_states (the driver's encoder feedback)
to seed IK from where the arm actually is.

Command vs. actual are kept in SEPARATE variables on purpose:
  _command_joints — what we publish; driven only by the trajectory, then held
                    at the goal. The physical arm lags it, and that's fine.
  _actual_joints  — the arm's real position from /joint_states; used ONLY to
                    seed IK and to report position. Never published.
If the two ever share one variable, feedback leaks into the command the moment a
trajectory ends and the arm freezes short of the target. The `s` (sync) command
snaps _command_joints back onto _actual_joints when you want to re-align.
"""

import threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np

from arm_ik.ik_solver   import solve_ik, forward_kinematics
from arm_ik.trajectory  import Trajectory, min_duration


JOINT_NAMES  = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
DT           = 1.0 / 50.0   # 50 Hz
DEFAULT_TIME = 2.0           # seconds


class CoordInputNode(Node):

    def __init__(self):
        super().__init__('coord_input_node')

        self.publisher    = self.create_publisher(JointState, '/joint_commands', 10)
        self.subscription = self.create_subscription(
            JointState, '/joint_states', self._joint_state_cb, 10)

        # Two roles, two variables (see module docstring).
        self._actual_joints  = np.zeros(7)   # from /joint_states; IK seed only
        self._command_joints = np.zeros(7)   # what we publish; trajectory-driven
        self._have_feedback  = False         # seed command from actual on 1st read
        self.traj            = Trajectory()

        self.timer = self.create_timer(DT, self._tick)

        self.input_thread = threading.Thread(target=self._input_loop, daemon=True)
        self.input_thread.start()

    # ── ROS callbacks ────────────────────────────────────────────────────────

    def _joint_state_cb(self, msg):
        pos_map = dict(zip(msg.name, msg.position))
        for i, name in enumerate(JOINT_NAMES):
            if name in pos_map:
                self._actual_joints[i] = pos_map[name]
        if not self._have_feedback:
            # first real reading — align the command to reality so the timer's
            # first publish doesn't yank the arm from wherever it is to zero.
            self._command_joints = self._actual_joints.copy()
            self._have_feedback  = True

    def _tick(self):
        if not self._have_feedback:
            return                       # nothing sensible to command yet
        if self.traj.active:
            self.traj.step(DT)
            self._command_joints = self.traj.position.copy()
        # When idle, _command_joints simply holds the last goal and we keep
        # republishing it — feedback never touches it, so the arm is free to
        # keep closing the gap to the target.
        self._publish()

    def _sync_to_actual(self):
        """Snap the command onto the arm's real position and cancel any motion."""
        self.traj.stop()
        self._command_joints = self._actual_joints.copy()

    def _publish(self):
        msg             = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name        = JOINT_NAMES
        msg.position    = self._command_joints.tolist()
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

            if raw in ('s', 'sync'):
                self._sync_to_actual()
                print('Command synced to the arm\'s actual position.')
                continue

            if raw == 'p':
                T = forward_kinematics(self._actual_joints)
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
                q_init=self._actual_joints.copy(),
            )
            print(ik_msg)

            if success:
                # interpolate from where we're currently commanding (a settled
                # command == actual); use `s` first if you moved the arm by hand.
                q_now = self._command_joints.copy()
                # move_time is a request: raise it if the servos couldn't
                # actually deliver it (see trajectory.min_duration).
                need = min_duration(q_now, q_sol)
                if need > move_time:
                    print(f'Speed-limited: {move_time:.1f} s would exceed a '
                          f'joint\'s speed limit — stretched to {need:.1f} s.')
                    move_time = need
                self.traj.start(q_now, q_sol, move_time)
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
        print('Commands: h=help  p=current position  s=sync command to actual  q=quit')
        print('  s / sync       — cancel any motion and snap the command onto the')
        print('                   arm\'s real position (use after moving it by hand)')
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
