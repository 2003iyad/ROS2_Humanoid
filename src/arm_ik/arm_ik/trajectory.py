"""
Trajectory planner using the minimum-jerk (quintic) profile.

    s(t) = 10t³ - 15t⁴ + 6t⁵   (t normalised to [0, 1])

Zero velocity AND zero acceleration at both endpoints, which is what
distinguishes it from the cubic smoothstep (3t² - 2t³) this used to use.
Smoothstep starts with acceleration already at its peak — 6Δq/T² applied
instantaneously — so every move began and ended with a torque step into the
servo. That step is infinite jerk, and it is what makes motion read as
"robotic": an audible clunk on start, a small shudder on arrival.

The quintic is strictly gentler on the hardware: peak acceleration actually
drops (5.77 vs 6.00 Δq/T²) and jerk becomes finite. The one cost is a 25%
higher peak velocity (1.875 vs 1.500 Δq/T) — hence PEAK_VEL_FACTOR and
min_duration() below, which exist so a caller can size a move's duration to
keep that peak inside what the servos can actually deliver.

It is also, not coincidentally, the standard model of human point-to-point
reaching (Flash & Hogan 1985) — a bell-shaped velocity profile.

Nothing here is specific to one commander: arm_ik's coord_input and traj2 both
use it, so the arm feels the same whoever is driving.
"""

import numpy as np


# Peak velocity of the profile below, in units of Δq/T (exactly 15/8).
# min_duration() depends on this matching _min_jerk — change one, change both.
PEAK_VEL_FACTOR = 1.875

# Per-joint speed ceilings (rad/s), ordered like the command vector:
#   torso_joint, joint1 .. joint6
#
# CONSERVATIVE STARTING POINTS, NOT MEASURED — roughly half of each servo's
# no-load spec, to leave headroom for the arm carrying its own weight. Raise
# them once you have measured real sustained speed under load.
#   joint1/2  XH540-W270 — high gear ratio, slow, carries the most load
#   joint3/4  MX-64AR    — noticeably faster
#   torso     geared 5:1 and swings the entire arm's inertia; its neutral is
#             also still uncalibrated (see arm_driver), so keep it slow
#   joint5/6  no servo exists — the driver publishes them as 0. Left
#             unlimited so a joint that isn't there can never stretch a move.
JOINT_VEL_LIMITS = np.array([
    np.radians(60.0),    # torso_joint
    np.radians(90.0),    # joint1
    np.radians(90.0),    # joint2
    np.radians(150.0),   # joint3
    np.radians(150.0),   # joint4
    np.inf,              # joint5 — unactuated
    np.inf,              # joint6 — unactuated
])


def min_duration(q_start, q_goal, vel_limits=None) -> float:
    """
    Shortest duration for this move that keeps every joint's PEAK velocity
    within its limit.

    The profile's peak is PEAK_VEL_FACTOR·Δq/T, so requiring
    PEAK_VEL_FACTOR·Δq_j/T ≤ v_max_j for every joint gives
    T ≥ max_j (PEAK_VEL_FACTOR·Δq_j / v_max_j).

    Returns 0.0 for a null move (or one that only touches unlimited joints).
    """
    limits = JOINT_VEL_LIMITS if vel_limits is None else np.asarray(vel_limits, dtype=float)
    dq = np.abs(np.asarray(q_goal, dtype=float) - np.asarray(q_start, dtype=float))
    with np.errstate(divide='ignore', invalid='ignore'):
        t = PEAK_VEL_FACTOR * dq / limits
    t = np.nan_to_num(t, nan=0.0, posinf=np.inf)   # 0/inf → 0; dq/0 stays inf
    return float(np.max(t)) if t.size else 0.0


def _min_jerk(t: float) -> float:
    """Map t in [0, 1] → s in [0, 1] with zero velocity AND zero acceleration
    at both ends."""
    t = float(np.clip(t, 0.0, 1.0))
    return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)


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

    def stop(self):
        """Cancel any in-progress motion (position is left where it is)."""
        self._active = False

    def step(self, dt: float):
        """Advance the trajectory by dt seconds and update self.position."""
        if not self._active:
            return

        self._elapsed += dt
        s = _min_jerk(self._elapsed / self._duration)
        self.position = self._q_start + s * (self._q_goal - self._q_start)

        if self._elapsed >= self._duration:
            self.position = self._q_goal.copy()
            self._active  = False
