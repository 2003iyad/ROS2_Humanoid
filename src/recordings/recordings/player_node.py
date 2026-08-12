"""
Player node — loads a saved recording and replays it on /joint_commands using
shape-preserving (PCHIP) interpolation for smooth, natural motion.

Playback is time-indexed: each timer tick evaluates the interpolant at the
actual elapsed time (like streaming against absolute deadlines), so timer
jitter or a missed tick never accumulates into trajectory lag.

Loading and fitting live in recordings.trajectory_fit, shared with the plotter
(`ros2 run recordings plotter <name>`) so the drawn curve is the same one this
node executes.

Run capture
-----------
A playback asked for with `capture: true` also logs what happened, to
<save_dir>/<name>.run.json:

  command  what this node published on /joint_commands (the setpoint stream)
  actual   what came back on /joint_states — position AND current (mA)

It is OFF by default, and that default is load-bearing rather than timid. The
capture adds a 100 Hz subscription and its callbacks to this node's
single-threaded executor, where they interleave with the playback timer. The
servos receive exactly the same bytes either way — nothing extra goes on the
wire — but the setpoints leave here at less even intervals, and with the servos'
profile acceleration unlimited, uneven spacing is uneven commanded velocity.
That is felt as jitter. So capture when you want to look at a run, not always.

Nothing is rounded or copied in the hot path for the same reason: both streams
just keep a reference to the message's own array, and all formatting happens
once in _write_run.

Draw it with `ros2 run recordings runplot <name>` or the GUI's Output Plot
button. Command and actual on one time axis is the tracking error, which is the
thing that says whether a trajectory is actually deliverable: the two diverging
means the setpoints are outrunning the arm, and current rippling at the
recording's knot rate means the interpolant's acceleration steps are reaching
the motor.

The two streams are stored as SEPARATE series with their own timestamps rather
than zipped into rows. Commands land on timer ticks and feedback arrives
asynchronously, so pairing them would mean interpolating one onto the other —
work that buys nothing when both just get drawn against time anyway.

The file is overwritten on each play of that move. It is a debug artifact, not
an archive; to keep one, copy it. Capture continues for RUN_TAIL_S after the
last setpoint so the arm's settle onto the final pose is included — that tail is
where overshoot and ringing show up.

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
from datetime import datetime
from pathlib import Path

import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from recordings_interfaces.srv import PlayRecording

from recordings.trajectory_fit import (
    LEGACY_JOINT_NAMES,
    RecordingError,
    load_and_fit,
    resolve_path,
)

# Seconds of /joint_states kept after the last setpoint. The arm is still
# arriving when the command stream stops, so cutting the capture at t_end hides
# exactly the overshoot/ringing the plot exists to show.
RUN_TAIL_S = 0.75


class PlayerNode(Node):

    def __init__(self):
        super().__init__('player_node')

        self.declare_parameter('save_dir',    str(Path.home() / 'arm_recordings'))
        self.declare_parameter('playback_hz', 100.0)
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

        # Playback state — one PCHIP interpolant per joint, evaluated at
        # elapsed time so jitter never accumulates into trajectory lag.
        self._splines: list = []
        self._joint_names: list[str] = LEGACY_JOINT_NAMES
        self._t_end    = 0.0
        self._q_end: np.ndarray | None = None
        self._play_t0  = 0.0
        self._playing  = False

        # Run capture — see the module docstring. _run_deadline is non-zero only
        # during the settle tail, i.e. after the last setpoint but before the
        # file is written, which is also what keeps the feedback callback
        # recording past the end of the command stream.
        self._capture = False   # set per-play from the service request
        self._run_name: str = ''
        self._run_speed = 1.0
        self._run_cmd: list = []
        self._run_act: list = []
        self._run_cmd_joints: list[str] = []
        self._run_act_joints: list[str] = []
        self._run_deadline = 0.0

        self._js_pub  = self.create_publisher(JointState, '/joint_commands', 10)
        self._vel_pub = self.create_publisher(Float64, '/set_velocity', 10)
        # Created only for the duration of a capturing playback, not at startup.
        # A subscription that exists still costs a callback per message even if
        # it returns immediately, and at 100 Hz that is 100 executor wake-ups a
        # second competing with the setpoint timer. Not subscribing at all is
        # the only way a plain Play is byte-for-byte what it was before the
        # capture existed.
        self._js_sub = None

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
        name = request.move_name.strip()

        try:
            fit = load_and_fit(resolve_path(self._save_dir, name), request.speed)
        except RecordingError as exc:
            response.success = False
            response.message = str(exc)
            return response

        # ── Load into playback state ──────────────────────────────────────────
        # Stop any in-progress playback before swapping in the new trajectory.
        # Any pending run capture is dropped rather than written: it belongs to
        # a playback that never finished, and the new one owns the file now.
        self._playing = False
        self._run_deadline = 0.0
        self._splines = fit.splines
        self._joint_names = fit.joint_names
        self._t_end   = fit.t_end
        self._q_end   = fit.q_raw[fit.kept][-1].copy()

        self._capture   = bool(request.capture)
        self._set_feedback_sub(self._capture)
        self._run_name  = name
        self._run_speed = fit.speed
        self._run_cmd   = []
        self._run_act   = []
        self._run_cmd_joints = []
        self._run_act_joints = []

        self._play_t0 = time.monotonic()
        self._playing = True

        if self._vel_limit > 0.0:
            self._vel_pub.publish(Float64(data=self._vel_limit))

        n_kept = int(fit.kept.sum())
        cap_txt = ' +capture' if self._capture else ''
        self.get_logger().info(
            f'Playing "{name}" — {n_kept} frames ({fit.n_dropped} stale dropped), '
            f'{self._t_end:.1f}s @ {self._playback_hz} Hz  '
            f'(speed ×{fit.speed:.2f}){cap_txt}'
        )
        response.success = True
        response.message = (
            f'Playing "{name}": {self._t_end:.1f}s at {self._playback_hz} Hz '
            f'(speed ×{fit.speed:.2f}){cap_txt}.'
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
        # An aborted run is still worth keeping — you usually stopped it because
        # something looked wrong, and that is exactly what the plot should show.
        self._arm_run_tail()

        self.get_logger().info('Playback aborted by service call.')
        response.success = True
        response.message = 'Playback stopped.'
        return response

    # ── Playback timer (persistent, time-indexed) ────────────────────────────

    def _playback_tick(self):
        if self._playing:
            t = time.monotonic() - self._play_t0
            if t >= self._t_end:
                # Reached the end — land exactly on the final recorded pose
                self._publish_q(self._q_end.tolist())
                self._playing = False
                self._splines = []
                self._arm_run_tail()
                self.get_logger().info('Playback complete.')
                return

            self._publish_q([float(cs(t)) for cs in self._splines])
            return

        # Idle: close out a run capture once the settle tail has elapsed.
        if self._run_deadline and time.monotonic() >= self._run_deadline:
            self._run_deadline = 0.0
            self._write_run()
            # Nothing left to capture until the next capturing play asks for it.
            self._set_feedback_sub(False)

    def _arm_run_tail(self):
        """Keep capturing feedback for RUN_TAIL_S, then write the file."""
        if self._capture:
            self._run_deadline = time.monotonic() + RUN_TAIL_S

    def _set_feedback_sub(self, want: bool):
        """Subscribe to /joint_states only while a capture needs it.

        Depth 10, not 50: a deep queue doesn't make the capture more complete,
        it just lets a backlog build and then starve the playback timer while
        the executor drains it in one burst.
        """
        if want and self._js_sub is None:
            self._js_sub = self.create_subscription(
                JointState, '/joint_states', self._on_feedback, 10)
        elif not want and self._js_sub is not None:
            self.destroy_subscription(self._js_sub)
            self._js_sub = None

    def _publish_q(self, q: list):
        msg              = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        if 'torso_joint' in self._joint_names:
            msg.name     = self._joint_names
            msg.position = q
        else:
            # legacy 6-joint recording: pad torso so RViz gets a full TF tree
            msg.name     = ['torso_joint'] + self._joint_names
            msg.position = [0.0] + q
        self._js_pub.publish(msg)

        if self._capture:
            # Logged here rather than at the call sites so the final
            # land-on-q_end publish is captured like every other setpoint.
            # msg is local and freshly built, so keeping its list costs one
            # reference — no copy, no rounding. Formatting waits for _write_run.
            self._run_cmd.append((time.monotonic() - self._play_t0, msg.position))
            if not self._run_cmd_joints:
                self._run_cmd_joints = list(msg.name)

    # ── Run capture ──────────────────────────────────────────────────────────

    def _on_feedback(self, msg: JointState):
        """Log /joint_states while a playback (or its settle tail) is running.

        Timestamped on the same monotonic clock as the command stream, so the
        two series share one origin without any alignment step.
        """
        if not self._capture or not (self._playing or self._run_deadline):
            return
        # Each callback gets its own message object, so holding its arrays is
        # safe and costs one tuple. effort is milliamps, not the newton-metres
        # the message type nominally wants — see arm_driver. Empty in dry-run.
        self._run_act.append(
            (time.monotonic() - self._play_t0, msg.position, msg.effort))
        if not self._run_act_joints:
            self._run_act_joints = list(msg.name)

    def _write_run(self):
        if not self._capture or not self._run_cmd:
            return
        # All rounding happens here, once, off the setpoint path. The arrays are
        # array.array('d') from the message, so list() is needed for json too.
        command = [{'t': round(t, 4), 'q': [round(v, 6) for v in q]}
                   for t, q in self._run_cmd]
        actual  = [{'t': round(t, 4), 'q': [round(v, 6) for v in q],
                    'i': [round(v, 3) for v in i]}
                   for t, q, i in self._run_act]
        data = {
            'move':          self._run_name,
            'speed':         self._run_speed,
            'played_at':     datetime.now().isoformat(timespec='seconds'),
            'playback_hz':   self._playback_hz,
            'units':         {'q': 'rad', 'i': 'mA'},
            # The two streams carry their own joint lists: the command pads a
            # torso onto legacy 6-joint moves, and /joint_states always reports
            # all seven. The plotter matches them up by name.
            'command_joints': self._run_cmd_joints,
            'actual_joints':  self._run_act_joints,
            'command':        command,
            'actual':         actual,
        }
        path = self._save_dir / f'{self._run_name}.run.json'
        try:
            self._save_dir.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(data))
        except OSError as exc:
            # A debug artifact failing to save must never look like a playback
            # failure — the move itself already ran fine.
            self.get_logger().warn(f'Could not write run capture {path}: {exc}')
            return

        self.get_logger().info(
            f'Run captured: {len(self._run_cmd)} setpoints, '
            f'{len(self._run_act)} feedback frames → {path}')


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
