"""
Player node — loads a saved recording and replays it on /joint_commands using
shape-preserving (PCHIP) interpolation for smooth, natural motion.

Playback is time-indexed: each timer tick evaluates the interpolant at the
actual elapsed time (like streaming against absolute deadlines), so timer
jitter or a missed tick never accumulates into trajectory lag. Runs of
identical frames closer together than STALE_WINDOW_S are collapsed before
fitting — they are stale feedback reads, not real holds — so old staircase
recordings play smoothly too.

PCHIP (monotone cubic Hermite) is used instead of a global cubic spline
because it is shape-preserving: it never overshoots beyond the recorded
values. A global spline overshoots wildly across any large gap in the
recording (e.g. a feedback dropout), swinging joints far past their real
range mid-motion.

Services
--------
/recordings/play      (PlayRecording)  play a named move (optional speed multiplier)
/recordings/stop_play (Trigger)        abort playback mid-motion

Workflow
--------
  ros2 service call /recordings/play recordings_interfaces/srv/PlayRecording \
      "{move_name: wave, speed: 1.0}"
  ros2 service call /recordings/stop_play std_srvs/srv/Trigger
"""

import json
import time
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from recordings_interfaces.srv import PlayRecording

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# Identical consecutive frames closer together than this are stale feedback
# reads (recorder ticked faster than the driver could poll the bus); repeats
# further apart are a genuine hold and are kept.
STALE_WINDOW_S = 0.25


class PlayerNode(Node):

    def __init__(self):
        super().__init__('player_node')

        self.declare_parameter('save_dir',    str(Path.home() / 'arm_recordings'))
        self.declare_parameter('playback_hz', 50.0)
        # >0: published to /set_velocity (deg/s) when playback starts, so the
        # servos' profile velocity caps how hard they chase each target.
        # 0 = don't touch the current limit.
        self.declare_parameter('vel_limit_degps', 0.0)

        save_dir    = self.get_parameter('save_dir').value
        playback_hz = float(self.get_parameter('playback_hz').value)

        self._save_dir    = Path(save_dir).expanduser()
        self._playback_hz = playback_hz
        self._dt          = 1.0 / playback_hz
        self._vel_limit   = float(self.get_parameter('vel_limit_degps').value)

        # Playback state — one spline per joint, evaluated at elapsed time
        self._splines: list[CubicSpline] = []
        self._t_end    = 0.0
        self._q_end: np.ndarray | None = None
        self._play_t0  = 0.0
        self._playing  = False

        self._js_pub  = self.create_publisher(JointState, '/joint_commands', 10)
        self._vel_pub = self.create_publisher(Float64, '/set_velocity', 10)

        # Single persistent timer — fires at playback_hz; only does work when
        # _playing is True, avoiding create/destroy timer churn.
        self.create_timer(self._dt, self._playback_tick)

        self.create_service(PlayRecording, '/recordings/play',      self._svc_play)
        self.create_service(Trigger,       '/recordings/stop_play', self._svc_stop_play)

        self.get_logger().info(
            f'player_node ready  save_dir={self._save_dir}  '
            f'playback={playback_hz} Hz'
        )

    # ── Service: /recordings/play ─────────────────────────────────────────────

    def _svc_play(self, request, response):
        name  = request.move_name.strip()
        speed = float(request.speed) if request.speed > 0.0 else 1.0

        path = self._save_dir / f'{name}.json'
        if not path.exists():
            response.success = False
            response.message = f'Recording "{name}" not found in {self._save_dir}.'
            return response

        data = json.loads(path.read_text())
        raw_frames = data['frames']

        # ── Collapse stale duplicates ─────────────────────────────────────────
        # A frame identical to the previous kept one within STALE_WINDOW_S is a
        # stale feedback read, not a real hold — splining through those
        # staircases is what made playback wobble.
        frames = []
        for f in raw_frames:
            if (frames and f['q'] == frames[-1]['q']
                    and f['t'] - frames[-1]['t'] < STALE_WINDOW_S):
                continue
            frames.append(f)

        if len(frames) < 2:
            response.success = False
            response.message = (
                f'Recording "{name}" has only {len(frames)} usable frame(s) — '
                'need at least 2 to interpolate.'
            )
            return response

        # ── Build raw time + joint arrays ─────────────────────────────────────
        t_raw = np.array([f['t'] for f in frames], dtype=float)
        q_raw = np.array([f['q'] for f in frames], dtype=float)  # (N, 6)

        t_raw -= t_raw[0]   # start at t=0

        # Ensure time is strictly monotonically increasing (guard against
        # duplicate timestamps from clock jitter)
        eps = 1e-6
        for i in range(1, len(t_raw)):
            if t_raw[i] <= t_raw[i - 1]:
                t_raw[i] = t_raw[i - 1] + eps

        # Apply speed multiplier (compress time axis → faster motion)
        t_raw = t_raw / speed

        # ── Fit one shape-preserving PCHIP interpolant per joint ──────────────
        # PCHIP never overshoots the recorded values, so a large gap in the
        # recording glides between the two known poses instead of blowing up.
        # Evaluation happens per-tick at actual elapsed time, so playback never
        # lags behind wall time even if the timer jitters or drops a tick.
        splines = [PchipInterpolator(t_raw, q_raw[:, j])
                   for j in range(6)]

        # ── Load into playback state ───────────────────────────────────────────
        # Stop any in-progress playback before swapping in the new trajectory.
        self._playing = False
        self._splines = splines
        self._t_end   = float(t_raw[-1])
        self._q_end   = q_raw[-1].copy()
        self._play_t0 = time.monotonic()
        self._playing = True

        if self._vel_limit > 0.0:
            self._vel_pub.publish(Float64(data=self._vel_limit))

        n_dropped = len(raw_frames) - len(frames)
        self.get_logger().info(
            f'Playing "{name}" — {len(frames)} frames ({n_dropped} stale dropped), '
            f'{self._t_end:.1f}s @ {self._playback_hz} Hz  (speed ×{speed:.2f})'
        )
        response.success = True
        response.message = (
            f'Playing "{name}": {self._t_end:.1f}s at {self._playback_hz} Hz '
            f'(speed ×{speed:.2f}).'
        )
        return response

    # ── Service: /recordings/stop_play ───────────────────────────────────────

    def _svc_stop_play(self, request, response):
        if not self._playing:
            response.success = False
            response.message = 'Not currently playing.'
            return response

        self._playing = False
        self._splines = []

        self.get_logger().info('Playback aborted by service call.')
        response.success = True
        response.message = 'Playback stopped.'
        return response

    # ── Playback timer (persistent, time-indexed) ────────────────────────────

    def _playback_tick(self):
        if not self._playing:
            return

        t = time.monotonic() - self._play_t0
        if t >= self._t_end:
            # Reached the end — land exactly on the final recorded pose
            self._publish_q(self._q_end.tolist())
            self._playing = False
            self._splines = []
            self.get_logger().info('Playback complete.')
            return

        self._publish_q([float(cs(t)) for cs in self._splines])

    def _publish_q(self, q: list):
        msg              = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        # recordings store the 6 arm joints; pad torso_joint so RViz gets a full TF tree
        msg.name         = ['torso_joint'] + JOINT_NAMES
        msg.position     = [0.0] + q
        self._js_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PlayerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
