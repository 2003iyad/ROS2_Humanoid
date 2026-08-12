"""
Reads present position from 5 servos every second and prints to terminal.
All servos use Protocol 2.0 firmware.

  ID 1 — upper_shoulder  (XH540-W270)
  ID 2 — mid_shoulder    (XH540-W270)
  ID 3 — lower_shoulder  (MX-64AR)
  ID 4 — elbow           (MX-64AR)
  ID 5 — torso           (torso yaw, 5:1 gear — printed angle is joint angle)

Angles are offsets from each joint's calibrated neutral, so the 0° pose prints
as 0. The calibration itself is imported from arm_driver rather than copied —
this file's private copy had drifted out of sync with the driver's (a stale
joint4), which makes the monitor lie about exactly the thing it exists to check.
"""

import math
import rclpy
from rclpy.node import Node

from arm_hardware.arm_driver import SERVOS, TICKS_PER_REV

try:
    from dynamixel_sdk import (
        PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS
    )
    _SDK_AVAILABLE = True
except ImportError:
    _SDK_AVAILABLE = False


LINK_NAMES = {
    'joint1': 'upper_shoulder',
    'joint2': 'mid_shoulder',
    'joint3': 'lower_shoulder',
    'joint4': 'elbow',
    'torso_joint': 'torso',
}

PROTOCOL_VERSION   = 2.0
ADDR_PRESENT_POS   = 132
LEN_PRESENT_POS    = 4


def to_signed32(val: int) -> int:
    """The SDK returns 4-byte position as unsigned; cast to signed so values
    near 0 ticks don't wrap to ~4 billion."""
    val &= 0xFFFFFFFF
    if val >= 0x80000000:
        val -= 0x100000000
    return val


def ticks_to_deg(ticks: int, s: dict) -> float:
    """Degrees from neutral for one servo entry of arm_driver's SERVOS table.

    rev_wrap joints travel well under ±180°, and their multi-turn counter can
    come back a whole revolution off after a power-cycle, so fold the reading
    into the revolution nearest the neutral — same rule the driver applies at
    startup, so the printed angle matches what /joint_states will say.
    """
    delta = ticks - s['neutral']
    if s.get('rev_wrap'):
        delta -= round(delta / TICKS_PER_REV) * TICKS_PER_REV
    direction = -1 if s['invert'] else 1
    return direction * delta * 360.0 / (TICKS_PER_REV * s.get('ratio', 1))


class ServoMonitor(Node):

    def __init__(self):
        super().__init__('servo_monitor')

        self.declare_parameter('port',     '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 1000000)   # must match arm_driver

        port     = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value

        self._connected = False
        self._port_handler = None
        self._pkt = None
        self._gsr = None

        if not _SDK_AVAILABLE:
            self.get_logger().error('dynamixel_sdk not installed.')
            return

        self._port_handler = PortHandler(port)
        self._pkt = PacketHandler(PROTOCOL_VERSION)

        if not self._port_handler.openPort():
            self.get_logger().error(f'Failed to open port {port!r}.')
            return
        if not self._port_handler.setBaudRate(baudrate):
            self.get_logger().error(f'Failed to set baudrate {baudrate}.')
            return

        self.get_logger().info(f'Connected on {port} at {baudrate} baud.')
        self._ping_all()

        # GroupSyncRead reads all servos in one bus transaction
        self._gsr = GroupSyncRead(
            self._port_handler, self._pkt, ADDR_PRESENT_POS, LEN_PRESENT_POS
        )
        for s in SERVOS:
            self._gsr.addParam(s['id'])

        self._connected = True
        self.create_timer(1.0, self._read_and_print)
        self.get_logger().info('servo_monitor ready.')

    def _ping_all(self):
        """Ping each servo on startup so missing ones are obvious."""
        for s in SERVOS:
            try:
                model, result, error = self._pkt.ping(self._port_handler, s['id'])
                if result == COMM_SUCCESS and error == 0:
                    self.get_logger().info(f"  ID {s['id']} ({LINK_NAMES[s['joint']]}) reachable — model {model}")
                else:
                    self.get_logger().warn(f"  ID {s['id']} ({LINK_NAMES[s['joint']]}) NOT reachable (comm={result}, err={error})")
            except Exception as e:
                self.get_logger().warn(f"  ID {s['id']} ({LINK_NAMES[s['joint']]}) ping failed: {e}")

    def _read_and_print(self):
        if not self._connected:
            return

        result = self._gsr.txRxPacket()
        print('\n--- Servo Angles ---')

        if result != COMM_SUCCESS:
            print(f'  SyncRead failed: {self._pkt.getTxRxResult(result)}')
            return

        for s in SERVOS:
            sid = s['id']
            if not self._gsr.isAvailable(sid, ADDR_PRESENT_POS, LEN_PRESENT_POS):
                print(f'  [{sid}] {LINK_NAMES[s["joint"]]:15s}  READ ERROR')
                continue

            ticks = to_signed32(self._gsr.getData(sid, ADDR_PRESENT_POS, LEN_PRESENT_POS))
            deg   = ticks_to_deg(ticks, s)
            rad   = math.radians(deg)
            print(f'  [{sid}] {LINK_NAMES[s["joint"]]:15s}  {deg:+8.2f} deg  ({rad:+.4f} rad)  [ticks: {ticks}]')

    def destroy_node(self):
        if self._port_handler:
            self._port_handler.closePort()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ServoMonitor()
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
