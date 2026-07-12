"""
Trajectory generator — three input modes (all 7 joints: torso + 6 arm joints,
Cartesian coordinates in the fixed world frame):

  cc  x1 y1 z1  x2 y2 z2  [wrist] [elbow] [n_mid] [lift]
        Cartesian start → Cartesian end.
        IK solved for both endpoints and all midpoints.

  jc  q1..q7  x2 y2 z2  [wrist] [elbow] [n_mid] [lift]
        Joint start → Cartesian end.
        q_start used directly (no IK); FK gives start XYZ for the arc.
        IK solved for midpoints and end.

  jj  q1..q7  q1..q7  [wrist] [n_mid] [lift]
        Joint start → Joint end.
        Both endpoints used directly (no IK); FK gives XYZ bounds for the arc.
        IK solved only for midpoints, seeded from q_start.

Path shape (all modes):
  lift=0  → straight Cartesian line
  lift>0  → parabolic arc peaking lift metres above the straight midpoint
             z(t) += lift * 4t(1-t)

Before executing any plan, the node reads /joint_states to get the
current arm configuration and prepends a joint-space interpolated approach
from the current position to q_start, so the arm moves smoothly to the
start of the plan before executing it.
"""

import sys
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

from arm_ik.ik_solver import solve_ik, forward_kinematics, _attempt


N_JOINTS = 7   # torso_joint + joint1..joint6

# Maps /joint_states names → joint array index
SERVO_TO_IDX = {
    'torso_joint': 0,
    'joint1': 1,
    'joint2': 2,
    'joint3': 3,
    'joint4': 4,
    'joint5': 5,
    'joint6': 6,
}


class TrajGenNode(Node):

    def __init__(self):
        super().__init__('traj_gen')

        self.declare_parameter('n_midpoints',     5)
        self.declare_parameter('elbow',           0)
        self.declare_parameter('wrist_angle_deg', 0.0)
        self.declare_parameter('lift',            0.0)
        self.declare_parameter('approach_n_mid',  4)

        self._n_mid     = self.get_parameter('n_midpoints').value
        self._elbow     = self.get_parameter('elbow').value
        self._wrist     = self.get_parameter('wrist_angle_deg').value
        self._lift      = self.get_parameter('lift').value
        self._app_n_mid = self.get_parameter('approach_n_mid').value

        self._wp_pub    = self.create_publisher(Float64MultiArray, '/arm_trajectory/waypoints', 10)
        self._current_q = None

        self.create_subscription(JointState, '/joint_states', self._servo_cb, 10)

        try:
            self._tty_r = open('/dev/tty', 'r')
            self._tty_w = open('/dev/tty', 'w')
        except OSError:
            self._tty_r = sys.stdin
            self._tty_w = sys.stderr

        threading.Thread(target=self._input_loop, daemon=True).start()

    # ── Current arm position ──────────────────────────────────────────────────

    def _servo_cb(self, msg: JointState):
        q = np.zeros(N_JOINTS)
        for name, pos in zip(msg.name, msg.position):
            idx = SERVO_TO_IDX.get(name)
            if idx is not None:
                q[idx] = pos
        self._current_q = q

    # ── Input loop ────────────────────────────────────────────────────────────

    def _input_loop(self):
        w = self._tty_w
        w.write('\n--- Arm Trajectory Generator (7 joints: torso + arm) ---\n')
        w.write('  cc  x1 y1 z1  x2 y2 z2  [wrist] [elbow] [n_mid] [lift]\n')
        w.write('  jc  q1..q7    x2 y2 z2  [wrist] [elbow] [n_mid] [lift]\n')
        w.write('  jj  q1..q7    q1..q7    [wrist] [n_mid] [lift]\n')
        w.write('  xyz in world frame; q1 = torso yaw\n')
        w.write('  elbow: 0=down 1=up 2=front 3=back\n')
        w.write('  lift:  Z arc height in metres (0=straight line)\n')
        w.write('Commands: q=quit\n\n')
        w.flush()

        while rclpy.ok():
            try:
                w.write('> ')
                w.flush()
                raw = self._tty_r.readline()
                if not raw:
                    break
                raw = raw.strip()
            except EOFError:
                break

            if not raw:
                continue
            if raw == 'q':
                rclpy.shutdown()
                break

            parts = raw.split()
            mode  = parts[0].lower() if parts else ''
            args  = parts[1:]

            try:
                if mode == 'cc':
                    self._handle_cc(args)
                elif mode == 'jc':
                    self._handle_jc(args)
                elif mode == 'jj':
                    self._handle_jj(args)
                else:
                    w.write('Unknown mode — use cc, jc, or jj\n')
                    w.flush()
            except (ValueError, IndexError) as e:
                w.write(f'Parse error: {e}\n')
                w.flush()

    # ── Mode handlers ─────────────────────────────────────────────────────────

    def _handle_cc(self, args):
        if len(args) < 6:
            print('cc needs at least 6 values: x1 y1 z1  x2 y2 z2')
            return
        start = [float(args[0]), float(args[1]), float(args[2])]
        end   = [float(args[3]), float(args[4]), float(args[5])]
        wrist = float(args[6]) if len(args) > 6 else self._wrist
        elbow = int(args[7])   if len(args) > 7 else self._elbow
        n_mid = int(args[8])   if len(args) > 8 else self._n_mid
        lift  = float(args[9]) if len(args) > 9 else self._lift
        self._generate(start, end, wrist, elbow, n_mid, lift)

    def _handle_jc(self, args):
        if len(args) < N_JOINTS + 3:
            print(f'jc needs at least {N_JOINTS + 3} values: q1..q{N_JOINTS}  x2 y2 z2')
            return
        q_start = np.array([float(args[i]) for i in range(N_JOINTS)])
        end     = [float(args[N_JOINTS]), float(args[N_JOINTS + 1]), float(args[N_JOINTS + 2])]
        wrist   = float(args[N_JOINTS + 3]) if len(args) > N_JOINTS + 3 else self._wrist
        elbow   = int(args[N_JOINTS + 4])   if len(args) > N_JOINTS + 4 else self._elbow
        n_mid   = int(args[N_JOINTS + 5])   if len(args) > N_JOINTS + 5 else self._n_mid
        lift    = float(args[N_JOINTS + 6]) if len(args) > N_JOINTS + 6 else self._lift
        start   = forward_kinematics(q_start)[:3, 3].tolist()
        self._generate(start, end, wrist, elbow, n_mid, lift, q_start=q_start)

    def _handle_jj(self, args):
        if len(args) < 2 * N_JOINTS:
            print(f'jj needs at least {2 * N_JOINTS} values: q1..q{N_JOINTS}  q1..q{N_JOINTS}')
            return
        q_start = np.array([float(args[i]) for i in range(N_JOINTS)])
        q_end   = np.array([float(args[i]) for i in range(N_JOINTS, 2 * N_JOINTS)])
        wrist   = float(args[2 * N_JOINTS])     if len(args) > 2 * N_JOINTS     else self._wrist
        n_mid   = int(args[2 * N_JOINTS + 1])   if len(args) > 2 * N_JOINTS + 1 else self._n_mid
        lift    = float(args[2 * N_JOINTS + 2]) if len(args) > 2 * N_JOINTS + 2 else self._lift
        start   = forward_kinematics(q_start)[:3, 3].tolist()
        end     = forward_kinematics(q_end)[:3, 3].tolist()
        self._generate(start, end, wrist, self._elbow, n_mid, lift,
                       q_start=q_start, q_end=q_end)

    # ── Approach planner ──────────────────────────────────────────────────────

    def _plan_approach(self, q_current, q_start):
        """
        Joint-space interpolation from current position to q_start.
        Returns waypoints NOT including q_start — it will be the first
        waypoint of the main trajectory. Returns empty list if already close.
        """
        if np.linalg.norm(q_current - q_start) < 0.05:
            print('Approach: already at start position, skipping.')
            return []

        ts = np.linspace(0, 1, self._app_n_mid + 2)
        wps = [q_current + t * (q_start - q_current) for t in ts[:-1]]
        print(f'Approach: {len(wps)}-waypoint joint-space path to start position.')
        return wps

    # ── Core planner ──────────────────────────────────────────────────────────

    def _generate(self, start_xyz, end_xyz, wrist_deg, elbow, n_mid, lift=0.0,
                  q_start=None, q_end=None):
        start   = np.array(start_xyz)
        end     = np.array(end_xyz)
        n_total = n_mid + 2

        ts = np.linspace(0, 1, n_total)
        cart_wps = [
            start + t * (end - start) + np.array([0.0, 0.0, lift * 4 * t * (1 - t)])
            for t in ts
        ]

        shape = 'parabolic' if lift != 0.0 else 'straight'
        print(f'Planning {n_total}-waypoint {shape} trajectory '
              f'(wrist={wrist_deg}° elbow={elbow} n_mid={n_mid} lift={lift}m)')
        print('Cartesian waypoints:')
        for i, xyz in enumerate(cart_wps):
            label = 'start' if i == 0 else ('end' if i == n_total - 1 else f'mid {i}')
            print(f'  [{i}] {label:6s}  x={xyz[0]:.4f}  y={xyz[1]:.4f}  z={xyz[2]:.4f}')
        print('Solving IK ...', flush=True)

        # ── Start waypoint ────────────────────────────────────────────────────
        if q_start is not None:
            joint_wps = [q_start]
            print(f'  [0] using given q_start directly')
        else:
            q, ok, msg = solve_ik(start_xyz, wrist_angle_deg=wrist_deg, elbow=elbow)
            if not ok:
                print(f'  [0] IK failed: {msg}')
                return
            print(f'  [0] {msg}')
            joint_wps = [q]

        # ── Midpoints: seeded from previous solution ───────────────────────────
        for i, xyz in enumerate(cart_wps[1:-1], start=1):
            q, ok, err = _attempt(xyz, np.radians(wrist_deg), joint_wps[-1],
                                   max_iter=200, tol=1e-3, damping=0.05, step=0.5)
            if not ok:
                print(f'  [{i}] IK failed (pos_err={err:.4f} m) — aborting.')
                return
            print(f'  [{i}] ok  pos_err={err:.4f} m')
            joint_wps.append(q)

        # ── End waypoint ──────────────────────────────────────────────────────
        if q_end is not None:
            joint_wps.append(q_end)
            print(f'  [{n_total - 1}] using given q_end directly')
        else:
            q, ok, msg = solve_ik(end_xyz, wrist_angle_deg=wrist_deg, elbow=elbow,
                                   q_init=joint_wps[-1])
            if not ok:
                print(f'  [{n_total - 1}] IK failed: {msg}')
                return
            print(f'  [{n_total - 1}] {msg}')
            joint_wps.append(q)

        # ── Prepend approach from current arm position ─────────────────────────
        if self._current_q is not None:
            approach = self._plan_approach(self._current_q, joint_wps[0])
            if approach:
                joint_wps = approach + joint_wps
                print(f'Combined: {len(joint_wps)} total waypoints '
                      f'({len(approach)} approach + {n_total} planned).')
        # if /joint_states is not available (e.g. simulation), skip approach silently

        out = Float64MultiArray()
        out.data = [float(v) for wp in joint_wps for v in wp]
        self._wp_pub.publish(out)
        print(f'Published {len(joint_wps)} waypoints → /arm_trajectory/waypoints\n')


def main(args=None):
    rclpy.init(args=args)
    node = TrajGenNode()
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
