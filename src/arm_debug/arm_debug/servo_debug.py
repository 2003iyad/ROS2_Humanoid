"""
servo_debug — interactive terminal controller for the arm.

In the new architecture servo_debug is just another commander: it never touches
USB. It publishes commands and reads back the arm's actual state, exactly like
joint_input, so it can run alongside everything else with no port contention.

  publishes /joint_commands (sensor_msgs/JointState, rad)  ← move / moveall / home
  publishes /set_torque     (std_msgs/Bool)                ← torque on/off
  publishes /set_velocity   (std_msgs/Float64, deg/s)      ← velocity limit
  subscribes /joint_states  (sensor_msgs/JointState, rad)  ← read (actual angles)

The driver (arm_driver on real hardware, or fake_driver in sim) is what actually
executes these. Angles here are in DEGREES at the prompt for convenience; they go
out as radians on the wire.

Run:  ros2 run arm_debug servo_debug
"""

import math
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64

# Joints we let you drive (the ones with servos). joint5/joint6 exist in the
# model but have no servo, so we always command them to 0.
JOINTS = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4']
FULL_JOINTS = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

HELP = """
Commands (angles in DEGREES; <> required, [] optional):

  read | r                    show the arm's actual angles (from /joint_states)

  torque on  | t on           enable torque  (whole arm)
  torque off | t off          disable torque (lets you move it by hand)

  move <joint> <deg> | m      command one joint    e.g.  move joint2 30   (or  m 2 30,  m torso 20)
  moveall <d0 d1 d2 d3 d4>    command torso + joint1..joint4 together
  home                        command every joint to 0 deg

  vel <deg/s> | v <deg/s>     set the driver's velocity limit

  help | h                    show this help
  quit | q                    exit
"""


def _resolve_joint(token: str):
    """Accept 'joint2', bare '2', or 'torso'."""
    token = token.lower()
    if token in JOINTS:
        return token
    if token == 'torso':
        return 'torso_joint'
    if token.isdigit() and f'joint{token}' in JOINTS:
        return f'joint{token}'
    return None


class ServoDebugConsole(Node):

    def __init__(self):
        super().__init__('servo_debug')

        self._cmd_pub = self.create_publisher(JointState, '/joint_commands', 10)
        self._torque_pub = self.create_publisher(Bool, '/set_torque', 10)
        self._vel_pub = self.create_publisher(Float64, '/set_velocity', 10)
        self.create_subscription(JointState, '/joint_states', self._on_state, 10)

        # Explicit targets (deg) only — a joint you HAVEN'T commanded is held at
        # its actual angle, so `m 4 40` never disturbs the others.
        self._cmd_deg = {}
        self._latest_state = None  # last /joint_states msg

    # ── ROS ─────────────────────────────────────────────────────────────────────
    def _on_state(self, msg: JointState):
        self._latest_state = msg

    def _actual_rad(self):
        """Latest actual angles (rad) keyed by joint name, or {} if none yet."""
        if self._latest_state is None:
            return {}
        return dict(zip(self._latest_state.name, self._latest_state.position))

    def _publish_command(self):
        """Publish a full command: explicitly-set joints go to their target,
        every other joint holds its actual angle (never yanked to 0)."""
        actual = self._actual_rad()
        out = {}
        for j in JOINTS:
            if j in self._cmd_deg:
                out[j] = math.radians(self._cmd_deg[j])
            else:
                out[j] = actual.get(j, 0.0)   # hold where it really is

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = FULL_JOINTS
        msg.position = [out.get(j, 0.0) for j in FULL_JOINTS]  # j5/j6 → 0
        self._cmd_pub.publish(msg)

    # ── commands ────────────────────────────────────────────────────────────────
    def cmd_read(self):
        st = self._latest_state
        if st is None:
            print('  (no /joint_states yet — is a driver running?)')
            return
        pos = dict(zip(st.name, st.position))
        print('\n  joint     angle')
        print('  ────────  ──────────────')
        for j in JOINTS:
            if j in pos:
                deg = math.degrees(pos[j])
                print(f'  {j:<8}  {deg:+8.2f}° {pos[j]:+7.3f}r')
            else:
                print(f'  {j:<8}  (not reported)')
        print()

    def cmd_torque(self, args):
        if not args or args[0].lower() not in ('on', 'off'):
            print('  usage: torque on|off')
            return
        enable = args[0].lower() == 'on'
        self._torque_pub.publish(Bool(data=enable))
        print(f'  torque {"ON" if enable else "off"} (sent to driver)')

    def cmd_move(self, args):
        if len(args) != 2:
            print('  usage: move <joint> <deg>   e.g. move joint2 30  or  m 2 30')
            return
        joint = _resolve_joint(args[0])
        if joint is None:
            print(f'  unknown joint {args[0]!r}. Known: {", ".join(JOINTS)}')
            return
        try:
            deg = float(args[1])
        except ValueError:
            print(f'  not a number: {args[1]!r}')
            return
        self._cmd_deg[joint] = deg
        self._publish_command()
        print(f'  {joint} → {deg:+.2f}°  (commanded)')

    def cmd_moveall(self, args):
        if len(args) != len(JOINTS):
            print(f'  usage: moveall <deg x{len(JOINTS)}>  (order: {" ".join(JOINTS)})')
            return
        try:
            degs = [float(a) for a in args]
        except ValueError:
            print('  all arguments must be numbers')
            return
        for j, d in zip(JOINTS, degs):
            self._cmd_deg[j] = d
        self._publish_command()
        print('  commanded: ' + '  '.join(f'{j}={d:+.1f}°' for j, d in zip(JOINTS, degs)))

    def cmd_home(self):
        for j in JOINTS:
            self._cmd_deg[j] = 0.0
        self._publish_command()
        print('  all joints → 0° (commanded)')

    def cmd_vel(self, args):
        if not args:
            print('  usage: vel <deg/s>')
            return
        try:
            degps = float(args[0])
        except ValueError:
            print(f'  not a number: {args[0]!r}')
            return
        self._vel_pub.publish(Float64(data=degps))
        print(f'  velocity limit → {degps:.1f} deg/s (sent to driver)')

    # ── REPL ────────────────────────────────────────────────────────────────────
    def _wait_for_driver(self, timeout=8.0):
        """Block until the driver is discovered, so the first command isn't lost
        to pub/sub discovery (which takes a second or two) and `read` has data."""
        print('Waiting for a driver on /joint_commands + /joint_states ...')
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._cmd_pub.get_subscription_count() > 0 and self._latest_state is not None:
                print('Driver connected.')
                return
            time.sleep(0.1)
        # Don't hard-fail — just warn; the driver may still appear.
        if self._cmd_pub.get_subscription_count() == 0:
            print('  WARNING: nothing is subscribed to /joint_commands — is a driver '
                  '(arm_driver / fake_driver) running? Commands may be dropped.')
        elif self._latest_state is None:
            print('  WARNING: no /joint_states received yet — `read` will be empty '
                  'until the driver publishes.')

    def run(self):
        self._wait_for_driver()
        print(HELP)
        while True:
            try:
                line = input('servo> ').strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                continue
            parts = line.split()
            cmd, args = parts[0].lower(), parts[1:]

            if cmd in ('quit', 'q', 'exit'):
                break
            elif cmd in ('help', 'h', '?'):
                print(HELP)
            elif cmd in ('read', 'r'):
                self.cmd_read()
            elif cmd in ('torque', 't'):
                self.cmd_torque(args)
            elif cmd in ('move', 'm'):
                self.cmd_move(args)
            elif cmd == 'moveall':
                self.cmd_moveall(args)
            elif cmd == 'home':
                self.cmd_home()
            elif cmd in ('vel', 'v'):
                self.cmd_vel(args)
            else:
                print(f"  unknown command {cmd!r} — type `help`")


def main(args=None):
    rclpy.init(args=args)
    node = ServoDebugConsole()

    # Spin in the background so the /joint_states subscription stays live while
    # the blocking REPL runs on the main thread.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.run()
    finally:
        # Stop the executor and let the spin thread exit before tearing down the
        # context, otherwise rclpy aborts ("terminate called ...") on shutdown.
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
