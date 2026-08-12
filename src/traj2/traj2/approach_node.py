"""
Top-down approach commander (traj2).

Same terminal workflow as arm_ik's coord_input, but instead of moving straight
to the target it goes there in two joint-space segments:

    start ─► midpoint (APPROACH_HEIGHT above the target) ─► target

so the final motion is a near-vertical descent onto the target — good for
setting a glass down without swiping sideways into it.

Both IK solutions are computed up front, before any motion:
  • midpoint : solve_ik([x, y, z + h])   seeded from the arm's ACTUAL position
  • endpoint : solve_ik([x, y, z])        seeded from the MIDPOINT solution
(so the descent stays a small, clean joint-space step). The two minimum-jerk
segments are then played back-to-back, over a duration raised as needed to
stay inside the joints' speed limits.

The last move that ran is kept, and 'r' replays it. Because the arm ends up
sitting on the target, a replay first retraces to the start THROUGH the midpoint
— lifting straight off the target rather than dragging sideways across the table.
With torque off only the RViz ghost follows, so 'r' doubles as a dry-run preview
of a path before committing the real arm to it.

Geometry (ik_solver) and the Trajectory class are reused from arm_ik — this
package deliberately does NOT fork them, so calibration stays single-source.

This node publishes /joint_commands ONLY while a move is running (plus a short
tail after it lands — see TAIL_FRAMES). At rest it is silent, so it can sit
launched alongside player_node / servo_debug without two setpoint streams
fighting over the arm. Still only drive ONE of them at a time.

Command/actual are kept in SEPARATE variables (see arm_ik's node for why):
  _command_joints — published; segment-driven, then held at the goal.
  _actual_joints  — real position from /joint_states; IK seed / reporting only.
"""

import threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np

from arm_ik.ik_solver  import solve_ik, _attempt, forward_kinematics
from arm_ik.trajectory import Trajectory, min_duration


JOINT_NAMES      = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
DT               = 1.0 / 50.0   # 50 Hz
DEFAULT_TIME     = 2.0          # seconds for the whole two-segment move
DEFAULT_APPROACH = 0.10         # metres above the target for the midpoint
DESCENT_TOL      = 0.01         # accept the descent solve within 1 cm (matches
                                # solve_ik's own relaxed acceptance)
TAIL_FRAMES      = 10           # extra publishes (~0.2 s) after a move lands, so
                                # a dropped final frame can't leave the driver on
                                # a stale goal. The servo latches each goal, so
                                # streaming past that would only crowd the topic.
REPLAY_START_TOL = 0.02         # rad — closer than this to the stored start and
                                # replay skips the retrace and just plays forward


class ApproachInputNode(Node):

    def __init__(self):
        super().__init__('traj2_node')

        self.declare_parameter('approach_height', DEFAULT_APPROACH)
        self._approach_height = float(self.get_parameter('approach_height').value)

        self.publisher    = self.create_publisher(JointState, '/joint_commands', 10)
        self.subscription = self.create_subscription(
            JointState, '/joint_states', self._joint_state_cb, 10)

        # Two roles, two variables (see module docstring).
        self._actual_joints  = np.zeros(7)   # from /joint_states; IK seed only
        self._command_joints = np.zeros(7)   # what we publish; segment-driven
        self._have_feedback  = False         # seed command from actual on 1st read

        self.traj      = Trajectory()
        self._segments = []   # queued (q_goal, duration) still to run after traj
        self._tail     = 0    # publishes left to send after motion stops (>0 only
                              # just after a move lands or a sync)
        self._last_plan = None  # (q_start, q_mid, q_end, t_app, t_des) of the last
                                # move that actually ran — replayed by 'r'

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
        """Publish only while something is actually moving.

        Idle silence is deliberate: the driver latches each goal, so a resting
        traj2 has nothing to say, and staying quiet lets player_node or
        servo_debug take the arm without two streams fighting over it.
        """
        if not self._have_feedback:
            return                       # nothing sensible to command yet

        if self.traj.active:
            self.traj.step(DT)
            self._command_joints = self.traj.position.copy()
            if not self.traj.active:
                self._start_next_segment()   # chain into the descent
                if not self.traj.active:
                    self._tail = TAIL_FRAMES  # queue empty — the move is done
            self._publish()
            return

        if self._tail > 0:
            self._tail -= 1
            self._publish()

    def _start_next_segment(self):
        """Begin the next queued segment from wherever the command now is."""
        if self._segments:
            q_goal, duration = self._segments.pop(0)
            self.traj.start(self._command_joints.copy(), q_goal, duration)

    def _run_segments(self, segs):
        """Queue a list of (q_goal, duration) and start the first immediately.
        Replaces anything already running."""
        q_goal, duration = segs[0]
        self._segments   = list(segs[1:])
        self.traj.start(self._command_joints.copy(), q_goal, duration)

    def _sync_to_actual(self):
        """Snap the command onto the arm's real position; cancel all motion."""
        self.traj.stop()
        self._segments = []
        self._command_joints = self._actual_joints.copy()
        # Publish the synced pose: after hand-guiding, the driver is still
        # latched on the goal we left it at, and it would snap back there the
        # moment torque returns. This overwrites that stale goal with reality.
        self._tail = TAIL_FRAMES

    def _publish(self):
        msg              = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name         = JOINT_NAMES
        msg.position     = self._command_joints.tolist()
        self.publisher.publish(msg)

    # ── Two-segment planning ──────────────────────────────────────────────────

    def _plan_and_start(self, target, wrist_angle, elbow_opt, move_time):
        """Solve midpoint + endpoint IK up front and queue both segments.
        Returns True if the move was started."""
        x, y, z   = target
        mid_target = [x, y, z + self._approach_height]

        # Midpoint: seeded from where the arm actually is.
        q_mid, ok_mid, msg_mid = solve_ik(
            mid_target, wrist_angle_deg=wrist_angle, elbow=elbow_opt,
            q_init=self._actual_joints.copy())
        print(f'  midpoint (z+{self._approach_height:.2f} m): {msg_mid}')
        if not ok_mid:
            print('  Midpoint above target is unreachable — aborting move.')
            return False

        # Endpoint: refine LOCALLY from the midpoint solution with _attempt (a
        # single Newton descent, no random restarts). solve_ik would re-run 12
        # random restarts and pick by elbow preference, ignoring the seed — that
        # can land the endpoint on a different IK branch and turn the "descent"
        # into a mid-air wrist flip. Local refinement keeps it on-branch, so the
        # descent stays a small, near-vertical joint-space step.
        q_end, _conv, end_err = _attempt(
            np.array(target, dtype=float), np.radians(wrist_angle), q_mid,
            max_iter=200, tol=1e-3, damping=0.05, step=0.5)
        print(f'  endpoint (local from midpoint): pos_err={end_err:.4f} m')
        if end_err > DESCENT_TOL:
            print(f'  Target not reachable within {DESCENT_TOL*100:.0f} cm '
                  f'from the approach posture — aborting move.')
            return False

        # Split the total time between the two segments by joint-space distance,
        # so joint speed stays roughly constant across the whole move.
        q_now = self._command_joints.copy()
        d_app = float(np.linalg.norm(q_mid - q_now))   # approach distance
        d_des = float(np.linalg.norm(q_end - q_mid))   # descent distance
        total = d_app + d_des
        if total < 1e-6:
            t_app = t_des = move_time / 2.0
        else:
            t_app = move_time * d_app / total
            t_des = move_time * d_des / total

        # move_time is a REQUEST, not a promise: a duration the servos can't
        # deliver just means the setpoint stream runs away from the arm, which
        # tracks as lag and then a snap. Each segment is its own quintic, so
        # each has its own floor; scale the whole move by whichever segment is
        # the more overdriven, which slows it the minimum needed and preserves
        # the constant-speed split above.
        need_app = min_duration(q_now, q_mid)
        need_des = min_duration(q_mid, q_end)
        scale = max(1.0,
                    need_app / t_app if t_app > 1e-6 else 1.0,
                    need_des / t_des if t_des > 1e-6 else 1.0)
        if scale > 1.0:
            t_app *= scale
            t_des *= scale
            print(f'  Speed-limited: {move_time:.1f} s would exceed a joint\'s '
                  f'speed limit — stretched to {t_app + t_des:.1f} s.')

        # Remember the path so 'r' can replay it. Stored AFTER clamping, so a
        # replay reuses durations already known to be inside the speed limits.
        self._last_plan = (q_now.copy(), q_mid.copy(), q_end.copy(), t_app, t_des)

        self._run_segments([(q_mid, t_app), (q_end, t_des)])
        print(f'  Moving: approach {t_app:.1f} s → descent {t_des:.1f} s '
              f'(total {t_app + t_des:.1f} s)')
        return True

    def _replay(self):
        """Re-run the last move. Returns True if a replay was started."""
        if self._last_plan is None:
            print('Nothing to replay yet — run a move first.')
            return False

        q_start, q_mid, q_end, t_app, t_des = self._last_plan
        q_now = self._command_joints.copy()
        segs  = []

        if float(np.linalg.norm(q_now - q_start)) > REPLAY_START_TOL:
            # Retrace to the start the SAME way we came: up to the midpoint
            # first, then back. A straight joint-space line from the target to
            # the start would drag the gripper sideways across the table —
            # exactly the swipe this node exists to avoid. Re-clamp both legs:
            # we may be starting from somewhere the original plan never saw.
            segs.append((q_mid,   max(t_des, min_duration(q_now, q_mid))))
            segs.append((q_start, max(t_app, min_duration(q_mid, q_start))))
            print(f'  Retracing to the start ({segs[0][1] + segs[1][1]:.1f} s), '
                  f'then replaying.')

        # The forward pass reuses the stored durations unchanged — same joint
        # deltas as the original, so they are still within the speed limits.
        segs.append((q_mid, t_app))
        segs.append((q_end, t_des))

        self._run_segments(segs)
        total = sum(d for _, d in segs)
        print(f'  Replaying: approach {t_app:.1f} s → descent {t_des:.1f} s '
              f'(total {total:.1f} s)')
        return True

    # ── Input loop (runs in its own thread) ──────────────────────────────────

    def _input_loop(self):
        print('\n--- traj2: Top-Down Approach Input ---')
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

            if raw in ('r', 'replay'):
                self._replay()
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
            print(f'Planning top-down approach → pos={target}  wrist={wrist_angle}°  '
                  f'elbow={elbow_opt} ...')
            self._plan_and_start(target, wrist_angle, elbow_opt, move_time)

    def _print_help(self):
        print('Format:  x y z [wrist_angle_deg] [elbow] [time_s]')
        print('  x y z          — target position in metres, world frame (required)')
        print('                   the arm goes to a point APPROACH_HEIGHT above this,')
        print(f'                   then descends straight down onto it '
              f'(approach_height={self._approach_height:.2f} m)')
        print('  wrist_angle    — tilt of end-effector below horizontal in degrees')
        print('                   0 = horizontal  90 = pointing down   default: 0')
        print('  elbow          — 0 down (default)  1 up  2 front  3 back')
        print('  time_s         — total seconds for approach + descent   default: 2.0')
        print('                   a REQUEST — raised automatically if it would')
        print('                   exceed a joint\'s speed limit')
        print('Commands: h=help  p=position  r=replay  s=sync  q=quit')
        print('  r / replay     — run the last move again. If the arm isn\'t at')
        print('                   that move\'s start it first retraces there via')
        print('                   the midpoint (lifts off the target, never')
        print('                   sideways across the table).')
        print('                   Torque OFF → only the RViz ghost moves, so you')
        print('                   can preview the path; torque ON → the arm runs')
        print('                   it. Torque is set elsewhere (servo_debug/GUI).')
        print('  s / sync       — cancel any motion and snap the command onto the')
        print('                   arm\'s real position (use after moving it by hand)')
        print('approach_height is a ROS param:  --ros-args -p approach_height:=0.15')
        print('Example (above the table):  0.0 -0.55 0.30 90 0 3.0\n')


def main(args=None):
    rclpy.init(args=args)
    node = ApproachInputNode()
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
