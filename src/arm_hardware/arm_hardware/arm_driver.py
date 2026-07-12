"""
arm_driver — the single owner of the Dynamixel bus.

This is the ONLY node that touches the USB port. Everything else talks ROS:

  subscribes /joint_commands (sensor_msgs/JointState, rad)  → writes servo goals
  subscribes /set_torque     (std_msgs/Bool)                → torque on/off (all servos)
  subscribes /set_velocity   (std_msgs/Float64, deg/s)      → profile velocity limit
  publishes  /joint_states   (sensor_msgs/JointState, rad)  → encoder feedback (truth)

/joint_states is what the arm ACTUALLY is (read from encoders), so RViz and the
recorder always see reality. /joint_commands is what someone WANTS — the two are
separate on purpose.

Servo mapping (Protocol 2.0):
  ID 1 — joint1       upper_shoulder  (XH540-W270)
  ID 2 — joint2       mid_shoulder    (XH540-W270, neutral 6900 — beyond one rev)
  ID 3 — joint3       lower_shoulder  (MX-64AR, sign-inverted)
  ID 4 — joint4       elbow           (MX-64AR)
  ID 5 — torso_joint  torso yaw (5:1 gear — 5 servo revs per torso rev)
All servos run in Extended Position mode (enforced at startup): plain position
mode confines goals to ticks 0–4095, and joint3's off-center neutral put that
wall at +175° — goals past it were silently rejected by the servo. The torso's
gearing also demands it: ±90° of torso is ±1.25 servo revolutions.
joint5, joint6 have no servo → always published as 0.

With no dynamixel_sdk / no hardware, the driver runs in dry-run: it echoes the
last command back onto /joint_states so the sim still works (same as fake_driver).
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64

try:
    from dynamixel_sdk import (
        PortHandler, PacketHandler, GroupSyncWrite, GroupSyncRead, COMM_SUCCESS,
    )
    _SDK_AVAILABLE = True
except ImportError:
    _SDK_AVAILABLE = False


# Protocol 2.0 control table (XH540-W270 / MX-64AR)
ADDR_OPERATING_MODE = 11    # 1 byte, EEPROM — writable only with torque off
ADDR_TORQUE_ENABLE = 64     # 1 byte
ADDR_PROFILE_VEL   = 112    # 4 bytes — 0 = unlimited
ADDR_GOAL_POSITION = 116    # 4 bytes, signed
ADDR_PRESENT_POS   = 132    # 4 bytes, signed
TORQUE_ENABLE      = 1
TORQUE_DISABLE     = 0
EXTENDED_POSITION_MODE = 4  # multi-turn: goal ticks not confined to 0–4095
PROTOCOL_VERSION   = 2.0
TICKS_PER_REV      = 4096
PROFILE_VEL_UNIT_RPM = 0.229   # profile-velocity LSB for these servos

# Consecutive SyncRead misses before the driver stops trying it and uses
# per-servo reads for the rest of the session.
SYNC_FAIL_LIMIT = 5

SERVOS = [
    {'id': 1, 'joint': 'joint1', 'neutral': 3352, 'invert': False},
    {'id': 2, 'joint': 'joint2', 'neutral': 6900, 'invert': False},  # neutral beyond one rev
    {'id': 3, 'joint': 'joint3', 'neutral': 1993, 'invert': True},
    # joint4: servo is mounted 180° from the model zero and counts opposite to
    # the URDF axis, so the flip lives here (neutral = old 2082 + 2048 half-rev)
    {'id': 4, 'joint': 'joint4', 'neutral': 4130, 'invert': True},
    # TODO CALIBRATE: neutral is a placeholder (single-turn center). Read the
    # real ticks with servo_monitor at the 0° pose (torso facing straight
    # ahead), then verify a small +deg command turns CCW about Z as in RViz
    # (set invert True if not). Don't command the torso before doing this.
    # ratio: joint is geared 5:1 — servo turns 5× per torso turn, so one
    # torso rev is 5*4096 ticks (and joint-space error is 5× finer).
    {'id': 5, 'joint': 'torso_joint', 'neutral': 2048, 'invert': True, 'ratio': 5},
]

FULL_JOINTS = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']


def _to_signed32(val: int) -> int:
    val &= 0xFFFFFFFF
    if val >= 0x80000000:
        val -= 0x100000000
    return val


def rad_to_ticks(rad: float, neutral: int, invert: bool, ratio: int = 1) -> int:
    """ratio = servo revs per joint rev (gear reduction between servo and joint)."""
    direction = -1 if invert else 1
    return neutral + round(direction * rad * ratio * TICKS_PER_REV / (2.0 * math.pi))


def ticks_to_rad(ticks: int, neutral: int, invert: bool, ratio: int = 1) -> float:
    direction = -1 if invert else 1
    return direction * (ticks - neutral) * 2.0 * math.pi / (TICKS_PER_REV * ratio)


def _int32_to_bytes(value: int) -> bytes:
    u = value & 0xFFFFFFFF
    return bytes([u & 0xFF, (u >> 8) & 0xFF, (u >> 16) & 0xFF, (u >> 24) & 0xFF])


def degps_to_profile_raw(deg_per_s: float) -> int:
    rev_per_min = deg_per_s * 60.0 / 360.0
    return max(0, round(rev_per_min / PROFILE_VEL_UNIT_RPM))


class ArmDriver(Node):

    def __init__(self):
        super().__init__('arm_driver')

        self.declare_parameter('port',              '/dev/ttyUSB0')
        self.declare_parameter('baudrate',          57600)
        self.declare_parameter('profile_vel_degps', 0.0)   # gentle default; 0 = unlimited
        self.declare_parameter('feedback_rate',     25.0)
        self.declare_parameter('torque_on_start',   True)

        port            = self.get_parameter('port').value
        baudrate        = self.get_parameter('baudrate').value
        self._profile_raw = degps_to_profile_raw(
            float(self.get_parameter('profile_vel_degps').value))
        feedback_rate   = float(self.get_parameter('feedback_rate').value)
        torque_on_start = bool(self.get_parameter('torque_on_start').value)

        self._connected = False
        self._dry_cmd = {}   # last command, for dry-run echo
        self._last_rad = {s['joint']: 0.0 for s in SERVOS}  # last good read per joint

        # Feedback read strategy. GroupSyncRead is one bus round trip for all
        # servos (fast), but it is timing-sensitive and often fails wholesale
        # over WSL2/usbipd even when per-servo reads succeed. Prefer it, but
        # fall back to per-servo reads and give up on it after repeated misses.
        self._use_sync   = True
        self._sync_fails = 0

        if not _SDK_AVAILABLE:
            self.get_logger().warn(
                'dynamixel_sdk not installed — DRY-RUN: echoing /joint_commands '
                '→ /joint_states (no real angles).')
        else:
            self._port = PortHandler(port)
            self._pkt  = PacketHandler(PROTOCOL_VERSION)
            self._sw   = GroupSyncWrite(self._port, self._pkt, ADDR_GOAL_POSITION, 4)
            # One SyncRead transaction fetches all servo positions in a single
            # bus round trip — per-servo reads each pay the USB latency and
            # capped the feedback loop at ~12 Hz.
            self._sr   = GroupSyncRead(self._port, self._pkt, ADDR_PRESENT_POS, 4)
            for s in SERVOS:
                self._sr.addParam(s['id'])

            # openPort() raises (rather than returning False) if the device
            # node doesn't exist — treat both the same: fall back to dry-run.
            try:
                port_ok = self._port.openPort()
            except Exception:
                port_ok = False
            if not port_ok:
                self.get_logger().error(
                    f'Failed to open port {port!r} — is it the right device and is '
                    'anything else (servo_monitor, an old node) holding it? '
                    'Running DRY-RUN (no real angles).')
            elif not self._port.setBaudRate(baudrate):
                self.get_logger().error(f'Failed to set baudrate {baudrate} — DRY-RUN.')
            else:
                self._connected = True
                self.get_logger().info(f'Connected on {port} at {baudrate} baud.')
                # FTDI adapters buffer replies for 16 ms by default, adding that
                # much latency to every bus round trip. Low-latency mode drops it
                # to 1 ms. Set on every open — the sysfs value resets on replug.
                try:
                    self._port.ser.set_low_latency_mode(True)
                    self.get_logger().info('Serial low-latency mode enabled.')
                except Exception as e:
                    self.get_logger().warn(
                        f'Could not enable low-latency mode ({e}) — '
                        'feedback rate may be bus-limited.')
                self._ping_all()
                self._ensure_extended_mode()
                if torque_on_start:
                    self._set_torque(True)
                self._apply_profile_velocity()

        # ROS interface — the whole point of this node
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(JointState, '/joint_commands', self._on_command, 10)
        self.create_subscription(Bool,       '/set_torque',     self._on_set_torque, 10)
        self.create_subscription(Float64,    '/set_velocity',   self._on_set_velocity, 10)
        self.create_timer(1.0 / feedback_rate, self._feedback_tick)

        self.get_logger().info('arm_driver ready.')

    # ── Dynamixel helpers ──────────────────────────────────────────────────────

    def _ping_all(self):
        """Ping each servo on startup so a missing/mis-ID'd/wrong-baud servo is
        obvious instead of silently producing no feedback."""
        for s in SERVOS:
            model, result, error = self._pkt.ping(self._port, s['id'])
            if result == COMM_SUCCESS and error == 0:
                self.get_logger().info(f'  ID {s["id"]} ({s["joint"]}) reachable — model {model}')
            else:
                self.get_logger().warn(
                    f'  ID {s["id"]} ({s["joint"]}) NOT reachable '
                    f'(comm={self._pkt.getTxRxResult(result)}, err={error})')

    def _ensure_extended_mode(self):
        """Put every servo in Extended Position mode. Operating Mode is EEPROM,
        so only write on mismatch, and torque must be off for the write to
        take."""
        for s in SERVOS:
            mode, result, error = self._pkt.read1ByteTxRx(
                self._port, s['id'], ADDR_OPERATING_MODE)
            if result != COMM_SUCCESS or error != 0:
                self.get_logger().warn(
                    f'Could not read operating mode of ID {s["id"]} '
                    f'({s["joint"]}): {self._pkt.getTxRxResult(result)} '
                    f'err={error} — leaving it as-is.')
                continue
            if mode == EXTENDED_POSITION_MODE:
                continue
            self._pkt.write1ByteTxRx(
                self._port, s['id'], ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
            result, error = self._pkt.write1ByteTxRx(
                self._port, s['id'], ADDR_OPERATING_MODE, EXTENDED_POSITION_MODE)
            if result == COMM_SUCCESS and error == 0:
                self.get_logger().info(
                    f'  ID {s["id"]} ({s["joint"]}) switched to Extended '
                    f'Position mode (was mode {mode}).')
            else:
                self.get_logger().warn(
                    f'Failed to set Extended Position mode on ID {s["id"]} '
                    f'({s["joint"]}): {self._pkt.getTxRxResult(result)} '
                    f'err={error}')

    def _set_torque(self, enable: bool):
        for s in SERVOS:
            self._pkt.write1ByteTxRx(
                self._port, s['id'], ADDR_TORQUE_ENABLE,
                TORQUE_ENABLE if enable else TORQUE_DISABLE)
        self.get_logger().info(f'Torque {"enabled" if enable else "disabled"}.')

    def _apply_profile_velocity(self):
        # profile velocity is servo-shaft speed, so a geared joint needs
        # ratio× the raw value to move at the same joint-space deg/s
        # (0 = unlimited stays 0 for everyone)
        for s in SERVOS:
            self._pkt.write4ByteTxRx(self._port, s['id'], ADDR_PROFILE_VEL,
                                     self._profile_raw * s.get('ratio', 1))

    def _send_positions(self, ticks_by_id: dict):
        self._sw.clearParam()
        for s in SERVOS:
            if not self._sw.addParam(s['id'], _int32_to_bytes(ticks_by_id[s['id']])):
                self.get_logger().warn(f'addParam failed for servo ID {s["id"]}')
        result = self._sw.txPacket()
        if result != COMM_SUCCESS:
            self.get_logger().warn(f'SyncWrite error: {self._pkt.getTxRxResult(result)}')

    # ── ROS callbacks ──────────────────────────────────────────────────────────

    def _on_command(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if not self._connected:
            self._dry_cmd = pos   # remember for echo
            return
        ticks_by_id = {}
        for s in SERVOS:
            if s['joint'] not in pos:
                return  # incomplete — skip
            ticks_by_id[s['id']] = rad_to_ticks(
                pos[s['joint']], s['neutral'], s['invert'], s.get('ratio', 1))
        self._send_positions(ticks_by_id)

    def _on_set_torque(self, msg: Bool):
        if self._connected:
            self._set_torque(bool(msg.data))
        else:
            self.get_logger().info(f'(dry-run) set_torque {bool(msg.data)}')

    def _on_set_velocity(self, msg: Float64):
        self._profile_raw = degps_to_profile_raw(float(msg.data))
        if self._connected:
            self._apply_profile_velocity()
        self.get_logger().info(
            f'Velocity limit set to {float(msg.data):.1f} deg/s '
            f'(profile_vel={self._profile_raw}).')

    def _feedback_tick(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = FULL_JOINTS

        if not self._connected:
            # dry-run: echo the last command so the sim tracks it
            msg.position = [float(self._dry_cmd.get(j, 0.0)) for j in FULL_JOINTS]
            self._js_pub.publish(msg)
            return

        if self._use_sync:
            n_ok = self._read_sync()
            if n_ok == len(SERVOS):
                self._sync_fails = 0
            else:
                # SyncRead came back short — fall back to per-servo reads this
                # tick so feedback keeps flowing, and count toward giving up.
                self._sync_fails += 1
                if self._sync_fails >= SYNC_FAIL_LIMIT:
                    self._use_sync = False
                    self.get_logger().warn(
                        'GroupSyncRead unreliable on this port — switching to '
                        'per-servo reads for the rest of the session '
                        '(slower feedback, but robust).')
                n_ok = self._read_individual()
        else:
            n_ok = self._read_individual()

        if n_ok == 0:
            self.get_logger().error(
                'No servos responding — check power, cabling, IDs/baud, and that '
                'nothing else holds the port.', throttle_duration_sec=5.0)

        msg.position = [self._last_rad.get(j, 0.0) for j in FULL_JOINTS]
        self._js_pub.publish(msg)

    def _read_sync(self) -> int:
        """One GroupSyncRead transaction for all servos. Returns how many
        servos returned valid data (0 if the transaction itself failed)."""
        if self._sr.txRxPacket() != COMM_SUCCESS:
            return 0
        n_ok = 0
        for s in SERVOS:
            if not self._sr.isAvailable(s['id'], ADDR_PRESENT_POS, 4):
                continue
            ticks = self._sr.getData(s['id'], ADDR_PRESENT_POS, 4)
            self._last_rad[s['joint']] = ticks_to_rad(
                _to_signed32(ticks), s['neutral'], s['invert'], s.get('ratio', 1))
            n_ok += 1
        return n_ok

    def _read_individual(self) -> int:
        """One read4ByteTxRx per servo — slower (a bus round trip each) but
        far more tolerant of USB latency than SyncRead. Returns servos read."""
        n_ok = 0
        for s in SERVOS:
            ticks, result, error = self._pkt.read4ByteTxRx(
                self._port, s['id'], ADDR_PRESENT_POS)
            if result != COMM_SUCCESS or error != 0:
                # keep this joint's last good value; don't block the others
                self.get_logger().warn(
                    f'Read failed for {s["joint"]} (ID {s["id"]}): '
                    f'{self._pkt.getTxRxResult(result)} err={error}',
                    throttle_duration_sec=2.0)
                continue
            self._last_rad[s['joint']] = ticks_to_rad(
                _to_signed32(ticks), s['neutral'], s['invert'], s.get('ratio', 1))
            n_ok += 1
        return n_ok

    # ── Shutdown ───────────────────────────────────────────────────────────────

    def destroy_node(self):
        if self._connected:
            self._set_torque(False)
            self._port.closePort()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArmDriver()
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
