"""
Shared recording → trajectory pipeline.

Both player_node (which executes the trajectory) and plot_node (which draws it)
go through here, so the plot always shows exactly what playback will do. If
this logic ever gets duplicated, the plot starts lying.

No ROS imports — this is plain numpy/scipy so the plotter can run standalone.

Pipeline
--------
  load JSON → collapse stale duplicate frames → normalise time to t=0
            → force strictly-increasing time → apply speed → fit PCHIP per joint

PCHIP (monotone cubic Hermite) is used instead of a global cubic spline because
it is shape-preserving: it never overshoots beyond the recorded values. A global
spline overshoots wildly across any large gap in the recording (e.g. a feedback
dropout), swinging joints far past their real range mid-motion.
"""

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator

# Joint list for legacy recordings whose JSON predates the 'joints' field /
# the torso servo. New recordings carry their own joint list.
LEGACY_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# Identical consecutive frames closer together than this are stale feedback
# reads (recorder ticked faster than the driver could poll the bus); repeats
# further apart are a genuine hold and are kept.
STALE_WINDOW_S = 0.25


class RecordingError(Exception):
    """Recording is missing, too short, or malformed. Message is user-facing."""


@dataclass
class FittedTrajectory:
    """A recording plus the interpolant fitted through it.

    ``t_raw`` / ``q_raw`` hold *every* recorded frame (so a plot can show the
    true sample timing, dropouts included); ``kept`` marks which of them
    survived the stale-duplicate collapse and therefore anchor the splines.
    All times are already normalised to t=0 and divided by ``speed``, so the
    raw samples and the splines share one playback-time axis.
    """

    name: str
    joint_names: list           # length J
    t_raw: np.ndarray           # (N,)   every recorded frame, playback time
    q_raw: np.ndarray           # (N, J) radians
    kept: np.ndarray            # (N,)   bool — frame anchors the interpolant
    splines: list               # length J, each callable on [0, t_end]
    t_end: float
    speed: float
    recorded_hz: float

    @property
    def n_dropped(self) -> int:
        return int((~self.kept).sum())


def resolve_path(save_dir, name: str) -> Path:
    return Path(save_dir).expanduser() / f'{name.strip()}.json'


def load_and_fit(path, speed: float = 1.0) -> FittedTrajectory:
    """Load a recording JSON and fit one PCHIP interpolant per joint.

    Raises RecordingError with a user-facing message on any bad input.
    """
    path = Path(path).expanduser()
    if not path.exists():
        raise RecordingError(f'Recording "{path.stem}" not found in {path.parent}.')

    speed = float(speed) if speed > 0.0 else 1.0

    try:
        data = json.loads(path.read_text())
        raw_frames = data['frames']
    except (json.JSONDecodeError, KeyError, TypeError) as exc:
        raise RecordingError(f'Recording "{path.stem}" is not readable: {exc}') from exc

    # Old recordings predate the torso servo and store 6 arm joints;
    # new ones store 7 (torso_joint first) and say so in 'joints'.
    joint_names = data.get('joints', LEGACY_JOINT_NAMES)
    n_joints = len(joint_names)

    if not raw_frames:
        raise RecordingError(f'Recording "{path.stem}" contains no frames.')

    bad = [i for i, f in enumerate(raw_frames) if len(f['q']) != n_joints]
    if bad:
        raise RecordingError(
            f'Recording "{path.stem}" frame {bad[0]} has {len(raw_frames[bad[0]]["q"])} '
            f'values but the file lists {n_joints} joints — file is corrupt.'
        )

    t_raw = np.array([f['t'] for f in raw_frames], dtype=float)
    q_raw = np.array([f['q'] for f in raw_frames], dtype=float)   # (N, J)

    # ── Mark stale duplicates ─────────────────────────────────────────────────
    # A frame identical to the previous kept one within STALE_WINDOW_S is a
    # stale feedback read, not a real hold — splining through those staircases
    # is what made playback wobble. The first frame is always kept.
    #
    # This runs on the *unshifted* timestamps deliberately. A 20 Hz recording
    # lands exactly on the 0.25 s window during any hold, and subtracting t[0]
    # first moves the difference by one ULP — enough to flip < 0.25 and keep a
    # different frame of the run. Compare the numbers as recorded.
    kept = np.zeros(len(raw_frames), dtype=bool)
    kept[0] = True
    last = 0
    for i in range(1, len(raw_frames)):
        if (np.array_equal(q_raw[i], q_raw[last])
                and t_raw[i] - t_raw[last] < STALE_WINDOW_S):
            continue
        kept[i] = True
        last = i

    t_raw -= t_raw[0]   # start at t=0

    if int(kept.sum()) < 2:
        raise RecordingError(
            f'Recording "{path.stem}" has only {int(kept.sum())} usable frame(s) '
            f'after dropping stale duplicates — need at least 2 to interpolate.'
        )

    # ── Strictly-increasing time (guards against clock-jitter duplicates) ─────
    eps = 1e-6
    for i in range(1, len(t_raw)):
        if t_raw[i] <= t_raw[i - 1]:
            t_raw[i] = t_raw[i - 1] + eps

    # Compress the time axis → faster motion. Applied to the raw samples too,
    # so plots and playback share one axis.
    t_raw /= speed

    t_fit = t_raw[kept]
    q_fit = q_raw[kept]
    splines = [PchipInterpolator(t_fit, q_fit[:, j]) for j in range(n_joints)]

    return FittedTrajectory(
        name=data.get('name', path.stem),
        joint_names=joint_names,
        t_raw=t_raw,
        q_raw=q_raw,
        kept=kept,
        splines=splines,
        t_end=float(t_fit[-1]),
        speed=speed,
        recorded_hz=float(data.get('recorded_hz', 0.0)),
    )
