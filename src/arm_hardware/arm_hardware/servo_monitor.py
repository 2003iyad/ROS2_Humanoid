"""
Reads present position from 5 servos every second and prints to terminal.
All servos use Protocol 2.0 firmware.

  ID 1 — upper_shoulder  (XH540-W270)
  ID 2 — mid_shoulder    (XH540-W270)
  ID 3 — lower_shoulder  (MX-64AR)
  ID 4 — elbow           (MX-64AR)
  ID 5 — torso           (torso yaw, 5:1 gear — printed angle is joint angle)

Angles are shown as offset from centre (2048 ticks = 0°), so neutral = 0.
"""

import math
import rclpy
from rclpy.node import Node

try:
    from dynamixel_sdk import (
        PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS
    )
    _SDK_AVAILABLE = True
except ImportError:
    _SDK_AVAILABLE = False


SERVOS = [
    {'id': 1, 'name': 'upper_shoulder', 'neutral': 3352, 'invert': False},
    {'id': 2, 'name': 'mid_shoulder',   'neutral': 6900, 'invert': False},  # multi-turn: raw ticks read at 0° pose
    {'id': 3, 'name': 'lower_shoulder', 'neutral': 1993, 'invert': True},
    {'id': 4, 'name': 'elbow',          'neutral': 2082, 'invert': False},
    # TODO CALIBRATE: placeholder neutral — read [ticks: ...] at the 0° pose
    # and copy the value here and into arm_driver's SERVOS table.
    # ratio: 5:1 gear — servo turns 5× per torso turn (4096*5 ticks/joint rev).
    {'id': 5, 'name': 'torso',          'neutral': 2048, 'invert': True, 'ratio': 5},
]

PROTOCOL_VERSION   = 2.0
ADDR_PRESENT_POS   = 132
LEN_PRESENT_POS    = 4
TICKS_PER_REV      = 4096


def to_signed32(val: int) -> int:
    """The SDK returns 4-byte position as unsigned; cast to signed so values
    near 0 ticks don't wrap to ~4 billion."""
    val &= 0xFFFFFFFF
    if val >= 0x80000000:
        val -= 0x100000000
    return val


def ticks_to_deg(ticks: int, neutral: int, invert: bool, ratio: int = 1) -> float:
    """ratio = servo revs per joint rev (gear reduction between servo and joint)."""
    direction = -1 if invert else 1
    return direction * (ticks - neutral) * 360.0 / (TICKS_PER_REV * ratio)


class ServoMonitor(Node):

    def __init__(self):
        super().__init__('servo_monitor')

        self.declare_parameter('port',     '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 57600)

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
                    self.get_logger().info(f"  ID {s['id']} ({s['name']}) reachable — model {model}")
                else:
                    self.get_logger().warn(f"  ID {s['id']} ({s['name']}) NOT reachable (comm={result}, err={error})")
            except Exception as e:
                self.get_logger().warn(f"  ID {s['id']} ({s['name']}) ping failed: {e}")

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
                print(f'  [{sid}] {s["name"]:15s}  READ ERROR')
                continue

            ticks = to_signed32(self._gsr.getData(sid, ADDR_PRESENT_POS, LEN_PRESENT_POS))
            deg   = ticks_to_deg(ticks, s['neutral'], s['invert'], s.get('ratio', 1))
            rad   = math.radians(deg)
            print(f'  [{sid}] {s["name"]:15s}  {deg:+8.2f} deg  ({rad:+.4f} rad)  [ticks: {ticks}]')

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
