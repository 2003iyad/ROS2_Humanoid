"""
episode_recorder — captures one JSON "episode" per arm motion: position,
velocity and current for every joint, for as long as the arm is moving.

This is diagnostic capture, deliberately separate from the `recordings`
package. recordings' JSON is a PLAYBACK artifact that player_node executes to
drive the arm; widening that schema would put diagnostic data in the path of
the thing that moves the hardware, and auto-saving every motion would bury the
GUI's move list in junk. Different purpose, different directory, different
lifecycle.

  subscribes /joint_states (sensor_msgs/JointState)
  services   /diagnostics/start, /diagnostics/stop  (std_srvs/Trigger)
  writes     <save_dir>/<prefix>_<timestamp>.json

Triggering
----------
Episodes are gated on the arm both MOVING and being DRIVEN: some joint's speed
above start_vel, and some joint drawing at least min_current_ma. Recording ends
after quiet_s during which neither holds.

The current half of that gate is what keeps hand-moved data out. With torque
off the output stage is dead, so the servos read ~0 mA however hard you push
the arm around — motion alone would happily open an episode of large velocity
paired with no current. That is precisely the signature a collision detector
looks for ("more/less current than this motion should need"), so those episodes
would either poison a normal-behaviour model or fire as false positives forever.
Gating on measured current rather than on the /set_torque topic also catches
the cases the topic lies about: a servo that shut its own output down on
overload or overheat still leaves the last commanded torque state saying "on".

Two more details that matter more than they look:

  Pre-trigger buffer. The current spike that starts a motion happens BEFORE
  velocity has risen enough to trip the trigger — the servo is pushing against
  a stationary arm, which is exactly the peak-current moment. A naive trigger
  clips it off. So samples are held in a ring buffer and the last pre_trigger_s
  of them are prepended when an episode opens.

  Hysteresis. start_vel is higher than stop_vel on purpose. A single threshold
  chatters: a joint hovering at the boundary opens and closes episodes over and
  over.

Episode time is relative to the TRIGGER, so t=0 is the instant motion was
detected and the pre-trigger frames carry negative timestamps. That is the
useful origin: it lines episodes up with each other at the moment the arm
started moving, rather than at whenever the buffer happened to begin.

The Trigger services override the gate for manual capture (holding a pose under
load, say, where nothing is moving and the gate would never fire).

Sampling
--------
One frame per message, sampled in the subscription callback rather than on a
timer. A timer that ticks faster than the driver publishes duplicates frames —
identical rows that look like data but carry no information, and that then need
un-picking downstream (see recordings' STALE_WINDOW_S, which exists to clean up
exactly that). Event-driven means every frame is a distinct real measurement,
and the episode's sample rate is whatever the driver actually achieved.
"""

import json
from collections import deque
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


class EpisodeRecorder(Node):

    def __init__(self):
        super().__init__('episode_recorder')

        self.declare_parameter('save_dir',      str(Path.home() / 'arm_diagnostics'))
        self.declare_parameter('prefix',        'episode')
        # rad/s. start > stop is the hysteresis band described above.
        self.declare_parameter('start_vel',     0.05)
        self.declare_parameter('stop_vel',      0.02)
        # mA. Floor separating "a servo is driving" from "torque is off and the
        # arm is being pushed by hand". Torque-off reads ~0; a driven joint even
        # at rest holds against gravity. Set to 0 to disable the gate and
        # capture backdriving too (useful for friction work, not for collision).
        self.declare_parameter('min_current_ma', 25.0)
        self.declare_parameter('quiet_s',       0.5)   # stillness before closing
        self.declare_parameter('pre_trigger_s', 0.5)   # replayed from the ring buffer
        self.declare_parameter('min_episode_s', 0.3)   # shorter than this is a twitch
        self.declare_parameter('max_episode_s', 60.0)  # runaway guard
        self.declare_parameter('auto',          True)  # motion-gating on/off

        self._save_dir = Path(self.get_parameter('save_dir').value).expanduser()
        self._save_dir.mkdir(parents=True, exist_ok=True)
        self._prefix        = str(self.get_parameter('prefix').value)
        self._start_vel     = float(self.get_parameter('start_vel').value)
        self._stop_vel      = float(self.get_parameter('stop_vel').value)
        self._min_current   = float(self.get_parameter('min_current_ma').value)
        self._quiet_s       = float(self.get_parameter('quiet_s').value)
        self._pre_trigger_s = float(self.get_parameter('pre_trigger_s').value)
        self._min_episode_s = float(self.get_parameter('min_episode_s').value)
        self._max_episode_s = float(self.get_parameter('max_episode_s').value)
        self._auto          = bool(self.get_parameter('auto').value)

        self._joints   = []       # locked in when an episode opens
        self._frames   = []
        self._recording = False
        self._manual    = False   # started by service → the gate must not close it
        self._t0        = None
        self._last_moving_t = None
        self._pending_name  = None
        # generously sized: pre_trigger_s of samples at a rate we don't know yet
        self._buffer = deque(maxlen=2000)

        self.create_subscription(JointState, '/joint_states', self._on_state, 50)
        self.create_service(Trigger, '/diagnostics/start', self._srv_start)
        self.create_service(Trigger, '/diagnostics/stop',  self._srv_stop)

        self.get_logger().info(
            f'episode_recorder ready  save_dir={self._save_dir}  '
            f'auto={"on" if self._auto else "off"}  '
            f'gate={self._start_vel}/{self._stop_vel} rad/s, '
            f'>={self._min_current:.0f} mA')

    # ── sampling ───────────────────────────────────────────────────────────────

    def _on_state(self, msg: JointState):
        # effort is what this node exists to capture. Without it the driver is
        # either in dry-run or predates the current-reading change, and an
        # episode full of nulls would look like a hardware fault later.
        if not msg.effort:
            self.get_logger().warn(
                '/joint_states carries no effort — nothing to diagnose. Is the '
                'driver in dry-run, or running an older build?',
                throttle_duration_sec=10.0)
            return

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        frame = {
            'name': list(msg.name),
            't':    t,
            'q':    list(msg.position),
            'v':    list(msg.velocity) if msg.velocity else [0.0] * len(msg.name),
            'i':    list(msg.effort),
        }
        self._buffer.append(frame)

        speed   = max((abs(v) for v in frame['v']), default=0.0)
        amps    = max((abs(i) for i in frame['i']), default=0.0)
        driving = amps >= self._min_current

        if self._recording:
            self._append(frame)
            # "still going" needs BOTH: torque cut mid-episode leaves the arm
            # coasting or falling, which is not motion worth keeping either.
            if speed > self._stop_vel and driving:
                self._last_moving_t = t
            elif (not self._manual
                  and self._last_moving_t is not None
                  and t - self._last_moving_t >= self._quiet_s):
                self._finish('arm came to rest' if driving
                             else 'servos stopped driving (torque off?)')
            elif t - self._t0 >= self._max_episode_s:
                self._finish(f'hit the {self._max_episode_s}s cap')
        elif self._auto and speed > self._start_vel:
            if driving:
                self._open(t, name=None)
            else:
                self.get_logger().info(
                    f'Ignoring motion at {speed:.2f} rad/s — peak current is '
                    f'{amps:.0f} mA, under the {self._min_current:.0f} mA floor. '
                    'Torque off? Nothing is driving, so there is nothing to '
                    'diagnose.', throttle_duration_sec=5.0)

    def _open(self, t: float, name):
        """Start an episode, seeding it with the pre-trigger window."""
        self._recording     = True
        self._t0            = t
        self._last_moving_t = t
        self._frames        = []
        self._joints        = list(self._buffer[-1]['name'])
        self._pending_name  = name

        cutoff = t - self._pre_trigger_s
        seeded = 0
        for frame in self._buffer:
            if frame['t'] >= cutoff:
                self._append(frame)
                seeded += 1
        self.get_logger().info(
            f'Episode started ({seeded} pre-trigger frames).')

    def _append(self, frame):
        """Store a frame, rebased to episode-relative time.

        Joint order is pinned to whatever the first frame had. If a later
        message arrives with a different name list the columns would silently
        shift under us, so drop it rather than corrupt the episode.
        """
        if frame['name'] != self._joints:
            self.get_logger().warn(
                'joint name list changed mid-episode — dropping the frame.',
                throttle_duration_sec=5.0)
            return
        # the pre-trigger seed can contain a frame already appended
        rel = round(frame['t'] - self._t0, 5)
        if self._frames and rel <= self._frames[-1]['t']:
            return
        self._frames.append({
            't': rel,
            'q': [round(v, 6) for v in frame['q']],
            'v': [round(v, 6) for v in frame['v']],
            'i': [round(v, 3) for v in frame['i']],
        })

    def _finish(self, why: str) -> str:
        self._recording = False
        self._manual    = False
        frames, self._frames = self._frames, []

        if not frames:
            self.get_logger().info(f'Episode discarded ({why}): no frames.')
            return ''

        duration = frames[-1]['t'] - frames[0]['t']
        if duration < self._min_episode_s:
            self.get_logger().info(
                f'Episode discarded ({why}): {duration:.2f}s is under the '
                f'{self._min_episode_s}s minimum.')
            return ''

        stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
        name  = self._pending_name or f'{self._prefix}_{stamp}'
        # measured, not assumed — this is the driver's real achieved rate
        hz = (len(frames) - 1) / duration if duration > 0 else 0.0
        # peak current makes a junk episode obvious at a glance in the JSON,
        # without having to plot it: a near-zero peak means nothing was driving
        peak_ma = max((abs(i) for f in frames for i in f['i']), default=0.0)
        data = {
            'name':         name,
            'recorded_at':  datetime.now().isoformat(timespec='seconds'),
            'ended_because': why,
            'joints':       self._joints,
            'duration_s':   round(duration, 4),
            'sample_hz':    round(hz, 2),
            'peak_current_ma': round(peak_ma, 1),
            'units':        {'q': 'rad', 'v': 'rad/s', 'i': 'mA'},
            'frames':       frames,
        }
        path = self._save_dir / f'{name}.json'
        path.write_text(json.dumps(data, indent=2))
        self.get_logger().info(
            f'Episode saved: {path}  ({len(frames)} frames, {duration:.2f}s, '
            f'{hz:.1f} Hz) — {why}')
        return str(path)

    # ── services ───────────────────────────────────────────────────────────────

    def _srv_start(self, request, response):
        if self._recording:
            response.success = False
            response.message = 'Already recording.'
            return response
        if not self._buffer:
            response.success = False
            response.message = 'No /joint_states received yet.'
            return response
        self._open(self._buffer[-1]['t'], name=None)
        self._manual = True
        response.success = True
        response.message = 'Recording (manual — call /diagnostics/stop to end).'
        return response

    def _srv_stop(self, request, response):
        if not self._recording:
            response.success = False
            response.message = 'Not recording.'
            return response
        path = self._finish('stopped by service call')
        response.success = bool(path)
        response.message = f'Saved {path}' if path else 'Episode discarded (too short).'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = EpisodeRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._recording:
            node._finish('node shut down')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
