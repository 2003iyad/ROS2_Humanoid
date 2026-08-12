"""
arm_driver — the single owner of the Dynamixel bus.

This is the ONLY node that touches the USB port. Everything else talks ROS:

  subscribes /joint_commands (sensor_msgs/JointState, rad)  → writes servo goals
  subscribes /set_torque     (std_msgs/Bool)                → torque on/off (all servos)
  subscribes /set_velocity   (std_msgs/Float64, deg/s)      → profile velocity limit
  publishes  /joint_states   (sensor_msgs/JointState)       → servo feedback (truth)

/joint_states is what the arm ACTUALLY is (read from the servos), so RViz and
the recorder always see reality. /joint_commands is what someone WANTS — the two
are separate on purpose. All three JointState fields are populated:

  position  rad, joint frame
  velocity  rad/s, joint frame
  effort    MILLIAMPS of servo current, NOT the newton-metres the message type
            nominally wants. Converting to torque needs a per-model torque
            constant nobody here has measured, and inventing one would make the
            number look authoritative when it isn't. Consumers that care (the
            arm_diagnostics plots, collision detection) want current anyway.

position/velocity are converted into the joint frame — sign flipped for inverted
servos, divided by the gear ratio. effort is sign-flipped to match but is NOT
scaled by ratio: it stays the servo's own electrical current. So the torso's
current maps to roughly 5× as much joint torque as the same reading on a
direct-drive joint.

Servo mapping (Protocol 2.0):
  ID 1 — joint1       upper_shoulder  (XH540-W270)
  ID 2 — joint2       mid_shoulder    (XH540-W270, neutral near a rev boundary)
  ID 3 — joint3       lower_shoulder  (MX-64AR, sign-inverted)
  ID 4 — joint4       elbow           (MX-64AR, neutral near a rev boundary)
  ID 5 — torso_joint  torso yaw (5:1 gear — 5 servo revs per torso rev)
All servos run in Extended Position mode (enforced at startup): plain position
mode confines goals to ticks 0–4095, and joint3's off-center neutral put that
wall at +175° — goals past it were silently rejected by the servo. The torso's
gearing also demands it: ±90° of torso is ±1.25 servo revolutions.
Extended mode's multi-turn counter can come back a whole revolution off after a
power-cycle, so joint2/joint4 re-base their neutral against a live encoder read
at startup — see _resolve_rev_offsets.
joint5, joint6 and the two neck joints have no servo → always published as 0
(robot_state_publisher still needs them by name, or their links get no TF).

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
ADDR_POS_D_GAIN    = 80     # 2 bytes, RAM — resets to EEPROM default on power-cycle
ADDR_POS_I_GAIN    = 82     # 2 bytes, RAM
ADDR_POS_P_GAIN    = 84     # 2 bytes, RAM
ADDR_PROFILE_ACCEL = 108    # 4 bytes — 0 = unlimited (infinite accel)
ADDR_PROFILE_VEL   = 112    # 4 bytes — 0 = unlimited
ADDR_GOAL_POSITION = 116    # 4 bytes, signed
# Present Current / Velocity / Position are contiguous at 126..135, so one
# 10-byte read gets all three for the price of the position read alone.
ADDR_PRESENT_CUR   = 126    # 2 bytes, signed
ADDR_PRESENT_VEL   = 128    # 4 bytes, signed
ADDR_PRESENT_POS   = 132    # 4 bytes, signed
ADDR_FEEDBACK_BLOCK = ADDR_PRESENT_CUR
LEN_FEEDBACK_BLOCK  = 10
TORQUE_ENABLE      = 1
TORQUE_DISABLE     = 0
EXTENDED_POSITION_MODE = 4  # multi-turn: goal ticks not confined to 0–4095
PROTOCOL_VERSION   = 2.0
TICKS_PER_REV      = 4096
PROFILE_VEL_UNIT_RPM = 0.229   # profile-velocity LSB for these servos
PRESENT_VEL_UNIT_RPM = 0.229   # present-velocity LSB — same scale as the above

# Present Current LSB in mA, by model number (as reported by ping). These
# differ per family: the X-series and the MX-64 do not share a scale. Verify
# against each model's e-Manual before trusting absolute values — a wrong entry
# here changes only the scale of the reading, so it will look plausible.
#   1100 = XH540-W270 (joint1, joint2)   311 = MX-64AR (joint3, joint4)
CURRENT_MA_PER_LSB = {
    1100: 2.69,
    311:  3.36,
}
DEFAULT_CURRENT_MA_PER_LSB = 2.69

# Consecutive SyncRead misses before the driver stops trying it and uses
# per-servo reads for the rest of the session.
SYNC_FAIL_LIMIT = 5

# rev_wrap: this joint's mechanical travel is comfortably inside ±180° (the
# URDF limits both at ±90°), so a whole-revolution shift in the multi-turn
# counter is recoverable from a single encoder read — see _resolve_rev_offsets.
# joint1/joint3 swing the full ±180° and so can't be disambiguated that way,
# and the geared torso legitimately spans more than one servo rev; both leave
# it off and rely on their neutral being right as written.
SERVOS = [
    {'id': 1, 'joint': 'joint1', 'neutral': 3352, 'invert': False},
    # 6900 is the raw tick count read at the 0° pose, but which revolution the
    # counter reports it in changes across power-cycles (it has come back as
    # both 6900 and 2804). rev_wrap re-bases this at startup, so the value here
    # only has to be correct modulo a revolution.
    {'id': 2, 'joint': 'joint2', 'neutral': 2804, 'invert': False, 'rev_wrap': True},
    {'id': 3, 'joint': 'joint3', 'neutral': 1993, 'invert': True},
    # joint4: servo is mounted 180° from the model zero and counts opposite to
    # the URDF axis, so the flip lives here (neutral = old 2082 + 2048 half-rev)
    {'id': 4, 'joint': 'joint4', 'neutral': 4130, 'invert': True, 'rev_wrap': True},
    # TODO CALIBRATE: neutral is a placeholder (single-turn center). Read the
    # real ticks with servo_monitor at the 0° pose (torso facing straight
    # ahead), then verify a small +deg command turns CCW about Z as in RViz
    # (set invert True if not). Don't command the torso before doing this.
    # ratio: joint is geared 5:1 — servo turns 5× per torso turn, so one
    # torso rev is 5*4096 ticks (and joint-space error is 5× finer).
    # gains: softened because of that same 5:1 — see _apply_position_gains.
    {'id': 5, 'joint': 'torso_joint', 'neutral': 2048, 'invert': True, 'ratio': 5,
     'gains': {'p': 160, 'i': 0, 'd': 400}},
]

FULL_JOINTS = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6',
               'neck_joint1', 'neck_joint2']


def _to_signed32(val: int) -> int:
    val &= 0xFFFFFFFF
    if val >= 0x80000000:
        val -= 0x100000000
    return val


def _to_signed16(val: int) -> int:
    val &= 0xFFFF
    if val >= 0x8000:
        val -= 0x10000
    return val


def raw_to_rad_per_s(raw: int, invert: bool, ratio: int = 1) -> float:
    """Present Velocity (servo LSB) → joint rad/s. Same ratio/sign handling as
    position: a geared joint turns ratio× slower than its servo."""
    direction = -1 if invert else 1
    rev_per_min = raw * PRESENT_VEL_UNIT_RPM
    return direction * rev_per_min * 2.0 * math.pi / (60.0 * ratio)


def raw_to_milliamps(raw: int, invert: bool, ma_per_lsb: float) -> float:
    """Present Current (servo LSB) → mA, signed in the JOINT's direction.

    The sign the servo reports follows its own rotation, so an inverted servo
    reports negative current for what is positive joint torque. Flipping it here
    keeps effort readable next to position and velocity — otherwise the traces
    for joint3, joint4 and the torso all run backwards against the other two.
    No ratio scaling: this is the servo's current, not the joint's torque.
    """
    direction = -1 if invert else 1
    return direction * raw * ma_per_lsb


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
        # 1 Mbps since 2026-07-31 (servo EEPROM addr 8 rewritten). At 57600 a
        # 5-servo read+write cycle was ~30 ms of wire time — a ~33 Hz hard
        # ceiling, which is what actually capped feedback and made SyncRead
        # look flaky. Servos and this default must agree or nothing answers.
        self.declare_parameter('baudrate',          1000000)
        self.declare_parameter('profile_vel_degps', 0.0)   # gentle default; 0 = unlimited
        # 100 Hz is the point of the 1 Mbps move: it matches player_node's
        # playback rate 1:1, so a measurement lines up with each setpoint
        # instead of being interpolated, and it makes onset current transients
        # several samples wide instead of one.
        self.declare_parameter('feedback_rate',     100.0)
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
        self._last_vel = {s['joint']: 0.0 for s in SERVOS}  # rad/s
        self._last_cur = {s['joint']: 0.0 for s in SERVOS}  # mA
        # mA-per-LSB per servo, filled in from the model number at ping time
        self._ma_per_lsb = {s['id']: DEFAULT_CURRENT_MA_PER_LSB for s in SERVOS}
        # whole-revolution correction on each servo's neutral, resolved from a
        # live encoder read at startup (0 for servos that don't rev_wrap)
        self._rev_offset = {s['id']: 0 for s in SERVOS}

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
            self._sr   = GroupSyncRead(self._port, self._pkt,
                                       ADDR_FEEDBACK_BLOCK, LEN_FEEDBACK_BLOCK)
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
                # must run before torque goes on: it decides which revolution
                # goals are written into
                self._resolve_rev_offsets()
                self._apply_position_gains()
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
                # the model decides the current scale — see CURRENT_MA_PER_LSB
                if model in CURRENT_MA_PER_LSB:
                    self._ma_per_lsb[s['id']] = CURRENT_MA_PER_LSB[model]
                    scale_txt = f'{self._ma_per_lsb[s["id"]]} mA/LSB'
                else:
                    scale_txt = (f'UNKNOWN model — current scaled at the '
                                 f'{DEFAULT_CURRENT_MA_PER_LSB} mA/LSB default, '
                                 f'add {model} to CURRENT_MA_PER_LSB')
                self.get_logger().info(
                    f'  ID {s["id"]} ({s["joint"]}) reachable — model {model}, {scale_txt}')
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

    def _read_position(self, servo_id: int, attempts: int = 3):
        """Present position in signed ticks, or None if the servo won't answer."""
        for _ in range(attempts):
            ticks, result, error = self._pkt.read4ByteTxRx(
                self._port, servo_id, ADDR_PRESENT_POS)
            if result == COMM_SUCCESS and error == 0:
                return _to_signed32(ticks)
        return None

    def _resolve_rev_offsets(self):
        """Snap each rev_wrap servo's neutral onto the revolution its encoder
        is actually counting in.

        Extended Position mode reports a multi-turn count, and that count can
        come back a whole revolution off after a power-cycle: the joint sits in
        exactly the same place but every angle is 360° out. joint2 and joint4
        have neutrals near a revolution boundary and have both been bitten by
        it (joint2 read 6900 one session, 2804 the next). Hardcoding either
        value is wrong half the time, so resolve it instead — a joint that can
        only travel ±90° is unambiguous: its true neutral is the one within
        half a revolution of what the encoder reports, so round the difference
        to whole revolutions.

        The offset applies to goals as well as feedback, so commands land in
        the revolution the servo is already in — re-basing the neutral never
        makes it spin a full turn to reach a goal it is already at.
        """
        for s in SERVOS:
            if not s.get('rev_wrap'):
                continue
            ticks = self._read_position(s['id'])
            if ticks is None:
                self.get_logger().error(
                    f'Could not read ID {s["id"]} ({s["joint"]}) to resolve its '
                    'revolution — its angles may be a whole turn off.')
                continue
            revs = round((ticks - s['neutral']) / TICKS_PER_REV)
            self._rev_offset[s['id']] = revs * TICKS_PER_REV
            if revs:
                self.get_logger().info(
                    f'  ID {s["id"]} ({s["joint"]}) encoder reads {ticks}, '
                    f'{revs:+d} rev from the stored neutral {s["neutral"]} — '
                    f'using {self._neutral(s)} this session.')

    def _neutral(self, s: dict) -> int:
        """Calibrated neutral, moved into the revolution the servo's multi-turn
        counter is reporting in this session."""
        return s['neutral'] + self._rev_offset[s['id']]

    def _set_torque(self, enable: bool):
        for s in SERVOS:
            self._pkt.write1ByteTxRx(
                self._port, s['id'], ADDR_TORQUE_ENABLE,
                TORQUE_ENABLE if enable else TORQUE_DISABLE)
        self.get_logger().info(f'Torque {"enabled" if enable else "disabled"}.')

    def _apply_position_gains(self):
        """Write the per-servo position-PID overrides (RAM — they revert to the
        EEPROM defaults on every power-cycle, so this must run each startup).

        Why the torso needs one: a 5:1 reduction multiplies the servo's
        stiffness as felt at the JOINT by 5 — one degree of joint error shows
        up as five degrees of servo error, and the loop pushes back that much
        harder. Stock gains that are well damped on a direct-drive joint become
        aggressive through the gearbox, and with backlash in the train the
        result is a limit cycle: the servo drives across the deadband,
        overshoots, reverses, repeats. That is the torso's jitter, and it is
        also why velocity mode looks smooth — velocity mode has no position
        loop to hunt with.

        So: divide P by the ratio (undoing the reflected stiffness) and add D
        (which is 0 by default on these servos) to damp what backlash is left.
        Only servos with a 'gains' entry are touched; the direct-drive arm
        joints keep their stock tuning.
        """
        for s in SERVOS:
            gains = s.get('gains')
            if not gains:
                continue
            stock, result, error = self._pkt.read2ByteTxRx(
                self._port, s['id'], ADDR_POS_P_GAIN)
            stock_txt = f'{stock}' if result == COMM_SUCCESS and error == 0 else '?'
            ok = True
            for addr, key in ((ADDR_POS_P_GAIN, 'p'),
                              (ADDR_POS_I_GAIN, 'i'),
                              (ADDR_POS_D_GAIN, 'd')):
                if key not in gains:
                    continue
                result, error = self._pkt.write2ByteTxRx(
                    self._port, s['id'], addr, int(gains[key]))
                if result != COMM_SUCCESS or error != 0:
                    ok = False
                    self.get_logger().warn(
                        f'Failed to set position {key.upper()} gain on ID '
                        f'{s["id"]} ({s["joint"]}): '
                        f'{self._pkt.getTxRxResult(result)} err={error}')
            if ok:
                self.get_logger().info(
                    f'  ID {s["id"]} ({s["joint"]}) position gains set to '
                    f'P={gains.get("p")} I={gains.get("i")} D={gains.get("d")} '
                    f'(stock P was {stock_txt}).')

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
                pos[s['joint']], self._neutral(s), s['invert'], s.get('ratio', 1))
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
            # dry-run: echo the last command so the sim tracks it. velocity and
            # effort stay empty rather than zero-filled — no servo means no
            # measurement, and zeros would read as "measured, and it was zero".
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

        # joint5/joint6 and neck_joint1/2 have no servo — they stay 0 across
        # all three fields
        msg.position = [self._last_rad.get(j, 0.0) for j in FULL_JOINTS]
        msg.velocity = [self._last_vel.get(j, 0.0) for j in FULL_JOINTS]
        msg.effort   = [self._last_cur.get(j, 0.0) for j in FULL_JOINTS]
        self._js_pub.publish(msg)

    def _store_feedback(self, s: dict, cur_raw: int, vel_raw: int, pos_raw: int):
        """Convert one servo's raw feedback block into the joint frame."""
        ratio = s.get('ratio', 1)
        self._last_rad[s['joint']] = ticks_to_rad(
            pos_raw, self._neutral(s), s['invert'], ratio)
        self._last_vel[s['joint']] = raw_to_rad_per_s(vel_raw, s['invert'], ratio)
        self._last_cur[s['joint']] = raw_to_milliamps(
            cur_raw, s['invert'], self._ma_per_lsb[s['id']])

    def _read_sync(self) -> int:
        """One GroupSyncRead transaction for all servos. Returns how many
        servos returned valid data (0 if the transaction itself failed)."""
        if self._sr.txRxPacket() != COMM_SUCCESS:
            return 0
        n_ok = 0
        for s in SERVOS:
            if not self._sr.isAvailable(s['id'], ADDR_FEEDBACK_BLOCK, LEN_FEEDBACK_BLOCK):
                continue
            self._store_feedback(
                s,
                _to_signed16(self._sr.getData(s['id'], ADDR_PRESENT_CUR, 2)),
                _to_signed32(self._sr.getData(s['id'], ADDR_PRESENT_VEL, 4)),
                _to_signed32(self._sr.getData(s['id'], ADDR_PRESENT_POS, 4)))
            n_ok += 1
        return n_ok

    def _read_individual(self) -> int:
        """One readTxRx of the whole 10-byte feedback block per servo — a bus
        round trip each, so slower than SyncRead, but far more tolerant of USB
        latency. Still one round trip per servo, not three: reading current,
        velocity and position separately would triple the cost of the fallback
        path that exists precisely because the bus is struggling. Returns how
        many servos were read."""
        n_ok = 0
        for s in SERVOS:
            data, result, error = self._pkt.readTxRx(
                self._port, s['id'], ADDR_FEEDBACK_BLOCK, LEN_FEEDBACK_BLOCK)
            if result != COMM_SUCCESS or error != 0:
                # keep this joint's last good value; don't block the others
                self.get_logger().warn(
                    f'Read failed for {s["joint"]} (ID {s["id"]}): '
                    f'{self._pkt.getTxRxResult(result)} err={error}',
                    throttle_duration_sec=2.0)
                continue
            self._store_feedback(
                s,
                _to_signed16(data[0] | (data[1] << 8)),
                _to_signed32(data[2] | (data[3] << 8) | (data[4] << 16) | (data[5] << 24)),
                _to_signed32(data[6] | (data[7] << 8) | (data[8] << 16) | (data[9] << 24)))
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
