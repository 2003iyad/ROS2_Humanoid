"""
Simple trajectory planner using smoothstep interpolation.

    s(t) = 3t² - 2t³   (t normalised to [0, 1])

This is the cubic Hermite basis with zero velocity at both endpoints,
giving a gentle acceleration at the start and a symmetric deceleration
at the end — with the absolute minimum of maths.
"""

import numpy as np


def _smoothstep(t: float) -> float:
    """Map t in [0, 1] → s in [0, 1] with zero-velocity at both ends."""
    t = float(np.clip(t, 0.0, 1.0))
    return t * t * (3.0 - 2.0 * t)


class Trajectory:
    """
    Interpolates joint angles from q_start to q_goal over a given duration.

    Usage:
        traj = Trajectory()
        traj.start(q_start, q_goal, duration_seconds)

        # each timer tick:
        traj.step(dt)
        publish(traj.position)
    """

    def __init__(self, n_joints: int = 7):
        self._q_start  = np.zeros(n_joints)
        self._q_goal   = np.zeros(n_joints)
        self._duration = 1.0
        self._elapsed  = 0.0
        self._active   = False
        self.position  = np.zeros(n_joints)   # current interpolated joint angles

    @property
    def active(self) -> bool:
        return self._active

    def start(self, q_start: np.ndarray, q_goal: np.ndarray, duration: float):
        """Begin a new trajectory, discarding any in-progress motion."""
        self._q_start  = np.array(q_start, dtype=float)
        self._q_goal   = np.array(q_goal,  dtype=float)
        self._duration = max(float(duration), 0.1)   # floor at 100 ms
        self._elapsed  = 0.0
        self._active   = True
        self.position  = self._q_start.copy()

    def step(self, dt: float):
        """Advance the trajectory by dt seconds and update self.position."""
        if not self._active:
            return

        self._elapsed += dt
        s = _smoothstep(self._elapsed / self._duration)
        self.position = self._q_start + s * (self._q_goal - self._q_start)

        if self._elapsed >= self._duration:
            self.position = self._q_goal.copy()
            self._active  = False
