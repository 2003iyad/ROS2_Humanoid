"""
Recorder node — samples /joint_states (up to record_hz) and saves named moves
to JSON.

A frame is stored only when a NEW /joint_states message arrived since the last
stored frame — if driver feedback runs slower than record_hz, the recording
simply contains fewer, honestly-timed frames instead of duplicated stale ones
(which made playback splines wobble).

Each move is stored as  ~/arm_recordings/<name>.json  (path is configurable).

Services
--------
/recordings/start   (StartRecording)   start recording a named move
/recordings/stop    (Trigger)          stop and persist the current recording
/recordings/list    (Trigger)          list saved moves (JSON array in response.message)
/recordings/delete  (DeleteRecording)  remove a saved move from disk

Workflow
--------
  ros2 service call /recordings/start recordings_interfaces/srv/StartRecording "{move_name: wave}"
  ros2 service call /recordings/stop  std_srvs/srv/Trigger
  ros2 service call /recordings/list  std_srvs/srv/Trigger
"""

import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from recordings_interfaces.srv import DeleteRecording, StartRecording

JOINT_NAMES = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# /joint_states already uses joint names; map is a harmless identity fallback
SERVO_NAME_MAP = {}


class RecorderNode(Node):

    def __init__(self):
        super().__init__('recorder_node')

        self.declare_parameter('save_dir',  str(Path.home() / 'arm_recordings'))
        self.declare_parameter('record_hz', 20.0)

        save_dir  = self.get_parameter('save_dir').value
        record_hz = float(self.get_parameter('record_hz').value)

        self._save_dir = Path(save_dir).expanduser()
        self._save_dir.mkdir(parents=True, exist_ok=True)

        # Latest joint values from /joint_states (initialised to zero)
        self._latest: dict[str, float] = {j: 0.0 for j in JOINT_NAMES}
        self._feedback_received = False
        self._fresh = False   # new /joint_states since the last stored frame?

        # Recording state
        self._recording   = False
        self._move_name   = ''
        self._frames: list = []
        self._rec_start_t = 0.0

        # Subscribe to the arm's actual state (driver → /joint_states)
        self.create_subscription(JointState, '/joint_states', self._feedback_cb, 10)

        # Sampling timer — fires at record_hz but only stores when _recording is True
        self.create_timer(1.0 / record_hz, self._sample_tick)

        # Services
        self.create_service(StartRecording,  '/recordings/start',  self._svc_start)
        self.create_service(Trigger,         '/recordings/stop',   self._svc_stop)
        self.create_service(Trigger,         '/recordings/list',   self._svc_list)
        self.create_service(DeleteRecording, '/recordings/delete', self._svc_delete)

        self.get_logger().info(
            f'recorder_node ready  save_dir={self._save_dir}  rate={record_hz} Hz'
        )

    # ── /joint_states subscriber ──────────────────────────────────────────────

    def _feedback_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            joint = SERVO_NAME_MAP.get(name, name)  # remap servo name → joint name
            if joint in self._latest:
                self._latest[joint] = pos
        self._feedback_received = True
        self._fresh = True

    # ── Sampling timer ────────────────────────────────────────────────────────

    def _sample_tick(self):
        if not self._recording or not self._fresh:
            return
        self._fresh = False
        t = time.monotonic() - self._rec_start_t
        q = [self._latest[j] for j in JOINT_NAMES]
        self._frames.append({'t': round(t, 4), 'q': [round(v, 6) for v in q]})

    # ── Service: /recordings/start ────────────────────────────────────────────

    def _svc_start(self, request, response):
        name = request.move_name.strip()

        if not name:
            response.success = False
            response.message = 'move_name must not be empty.'
            return response

        if self._recording:
            response.success = False
            response.message = (
                f'Already recording "{self._move_name}". '
                'Call /recordings/stop first.'
            )
            return response

        if not self._feedback_received:
            response.success = False
            response.message = (
                'No data on /joint_states yet. '
                'Is a driver (arm_driver / fake_driver) running?'
            )
            return response

        self._move_name   = name
        self._frames      = []
        self._rec_start_t = time.monotonic()
        self._recording   = True

        self.get_logger().info(f'Recording started: "{name}"')
        response.success = True
        response.message = f'Recording "{name}" …'
        return response

    # ── Service: /recordings/stop ─────────────────────────────────────────────

    def _svc_stop(self, request, response):
        if not self._recording:
            response.success = False
            response.message = 'Not currently recording.'
            return response

        self._recording = False

        n = len(self._frames)
        if n < 2:
            response.success = False
            response.message = (
                f'Only {n} frame(s) captured — recording discarded '
                '(need at least 2).'
            )
            return response

        data = {
            'name':        self._move_name,
            'recorded_hz': self.get_parameter('record_hz').value,
            'joints':      JOINT_NAMES,
            'frames':      self._frames,
        }
        path = self._save_dir / f'{self._move_name}.json'
        path.write_text(json.dumps(data, indent=2))

        self.get_logger().info(
            f'Saved "{self._move_name}" — {n} frames → {path}'
        )
        response.success = True
        response.message = f'Saved {n} frames to "{path}".'
        return response

    # ── Service: /recordings/list ─────────────────────────────────────────────

    def _svc_list(self, request, response):
        names = sorted(p.stem for p in self._save_dir.glob('*.json'))
        response.success = True
        response.message = json.dumps(names)   # e.g. '["pick", "place", "wave"]'
        return response

    # ── Service: /recordings/delete ───────────────────────────────────────────

    def _svc_delete(self, request, response):
        name = request.move_name.strip()
        path = self._save_dir / f'{name}.json'

        if not path.exists():
            response.success = False
            response.message = f'Recording "{name}" not found.'
            return response

        path.unlink()
        self.get_logger().info(f'Deleted recording "{name}".')
        response.success = True
        response.message = f'Deleted "{name}".'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
