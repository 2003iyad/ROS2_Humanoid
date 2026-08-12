"""
Numerical Inverse Kinematics for the 7-DOF robot: torso yaw + 6-DOF right arm.

All positions are expressed in the fixed `world` frame (the root of the URDF,
at the bottom of the torso). The torso yaw joint rotates the whole arm about Z.

Solves for:
  - End-effector position (x, y, z)
  - Wrist tilt angle relative to horizontal (0° = flat, 90° = pointing straight down)

With 4 constraints and 7 joints there are still 3 redundant DOF.
Multiple solutions are collected and the best one is chosen based on elbow preference.

Elbow options:
  0 / 'down'    — elbow lowest in Z  (default)
  1 / 'up'      — elbow highest in Z
  2 / 'front'   — elbow furthest from base (workspace side, world -Y)
  3 / 'back'    — elbow closest to base (world +Y)
"""

import numpy as np


# ── Robot geometry (directly from URDF) ──────────────────────────────────────
# Each entry: optional 'pre' fixed transform (xyz, rpy) applied before the
# joint's own origin, then the joint origin and rotation axis.
# Joint order: torso_joint, joint1 .. joint6.

JOINTS = [
    # torso yaw: world → torso_link
    {'xyz': [0,           0,          0        ], 'rpy': [0,         0,          0        ], 'axis': [0,  0, 1]},
    # joint1 — 'pre' is the fixed torso_to_arm mount (torso_link → base_link)
    {'pre': ([0.03, -0.09, 0.45], [0, 0, np.pi]),
     'xyz': [0.03375,     0.0514,    0.02075 ], 'rpy': [np.pi,     0,          0        ], 'axis': [0, -1, 0]},
    {'xyz': [0,          -0.02975,   0        ], 'rpy': [0,        -np.pi/2,    0        ], 'axis': [0,  0, 1]},
    {'xyz': [-0.0001004, -0.09175,  -2.443e-5 ], 'rpy': [-np.pi/2, -np.pi/2,   0        ], 'axis': [0,  0, 1]},
    {'xyz': [0,          -1.7141e-5, -0.17325 ], 'rpy': [0,         0,          np.pi/2 ], 'axis': [0,  1, 0]},
    {'xyz': [0,           0,         -0.2     ], 'rpy': [0,         0,          0        ], 'axis': [0,  0, 1]},
    {'xyz': [0,           0,         -0.05    ], 'rpy': [0,         0,          0        ], 'axis': [0,  1, 0]},
]

N_JOINTS = len(JOINTS)

EE_OFFSET = {'xyz': [0, 0, -0.05], 'rpy': [0, 0, 0]}

JOINT_LIMITS = np.array([
    [-1.57,  1.57],   # torso_joint
    [-2.0,   2.0],    # joint1
    [-1.57,  1.57],   # joint2
    [ 0.0,   3.14],   # joint3
    [ 0.0,   1.57],   # joint4
    [-3.14,  3.14],   # joint5
    [np.radians(-70), np.radians(70)],   # joint6 (final wrist): ±70° side-to-side from 0
])

ELBOW_OPTIONS = {
    0: 'down',  1: 'up',  2: 'front',  3: 'back',
    'down': 'down', 'up': 'up', 'front': 'front', 'back': 'back',
}


# ── Math helpers ──────────────────────────────────────────────────────────────

def _make_T(xyz, rpy):
    r, p, y = rpy
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r),  np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3]  = xyz
    return T


def _rot_axis(axis, angle):
    a = np.array(axis, dtype=float)
    a /= np.linalg.norm(a)
    c, s, t = np.cos(angle), np.sin(angle), 1 - np.cos(angle)
    x, y, z = a
    T = np.eye(4)
    T[:3, :3] = [
        [t*x*x + c,   t*x*y - s*z, t*x*z + s*y],
        [t*x*y + s*z, t*y*y + c,   t*y*z - s*x],
        [t*x*z - s*y, t*y*z + s*x, t*z*z + c  ],
    ]
    return T


# ── Core FK ───────────────────────────────────────────────────────────────────

def _forward_pass(q):
    """
    Walk the kinematic chain once.
    Returns joint origins and axes (before each joint's rotation) in world frame,
    plus the end-effector position and full transform.
    """
    T = np.eye(4)
    origins = []
    axes    = []
    for i, joint in enumerate(JOINTS):
        if 'pre' in joint:
            T = T @ _make_T(*joint['pre'])
        T = T @ _make_T(joint['xyz'], joint['rpy'])
        origins.append(T[:3, 3].copy())
        axes.append(T[:3, :3] @ np.array(joint['axis'], dtype=float))
        T = T @ _rot_axis(joint['axis'], q[i])
    T_ee = T @ _make_T(EE_OFFSET['xyz'], EE_OFFSET['rpy'])
    return origins, axes, T_ee[:3, 3].copy(), T_ee


def forward_kinematics(q):
    """Return the 4x4 end-effector transform for joint angles q."""
    _, _, _, T_ee = _forward_pass(q)
    return T_ee


def elbow_position(q):
    """World-frame XYZ of the elbow (joint4 origin)."""
    origins, _, _, _ = _forward_pass(q)
    return origins[4]


# ── IK solver ─────────────────────────────────────────────────────────────────

def _build_jacobian(origins, axes, p_ee, approach_dir):
    """
    Build the 4×6 Jacobian combining:
      rows 0-2: position Jacobian  — J_pos[:, i] = axis_i × (p_ee - origin_i)
      row  3  : wrist tilt row     — J_wrist[i]  = (axis_i × approach_dir)[2]
                (how much joint i changes the Z-component of the approach direction)
    """
    J = np.zeros((4, N_JOINTS))
    for i in range(N_JOINTS):
        J[:3, i] = np.cross(axes[i], p_ee - origins[i])
        J[3,  i] = np.cross(axes[i], approach_dir)[2]
    return J


def _attempt(target_pos, target_tilt_rad, q_start, max_iter, tol, damping, step):
    """
    Single IK attempt.
    target_tilt_rad: desired tilt angle of EE approach direction below horizontal (radians).
                     0 = horizontal, pi/2 = pointing straight down.
    Returns (q, success, position_error).
    """
    q = q_start.copy()

    for _ in range(max_iter):
        origins, axes, p_ee, T_ee = _forward_pass(q)
        approach_dir = T_ee[:3, :3][:, 2]

        pos_err = target_pos - p_ee

        # Angle-based tilt error (radians).
        # Using angle directly avoids the singularity near 90° where sin barely changes.
        actual_tilt_rad = -np.arcsin(np.clip(approach_dir[2], -1.0, 1.0))
        tilt_err_rad    = target_tilt_rad - actual_tilt_rad

        # Jacobian row for d(tilt_angle)/dq_i.
        # d(arcsin(-z))/dz = -1/sqrt(1-z²), and dz/dq_i = (axis_i × approach_dir)[2]
        cos_tilt = np.sqrt(max(1.0 - approach_dir[2] ** 2, 1e-6))

        # Weight: 1 radian of tilt error ≈ 0.2m of position error in importance
        TILT_WEIGHT = 0.2
        error = np.concatenate([pos_err, [tilt_err_rad * TILT_WEIGHT]])

        if np.linalg.norm(pos_err) < tol and abs(tilt_err_rad) < np.radians(3):
            return q, True, np.linalg.norm(pos_err)

        J = _build_jacobian(origins, axes, p_ee, approach_dir)
        # Overwrite the wrist row with the angle-based Jacobian
        for i in range(N_JOINTS):
            raw = np.cross(axes[i], approach_dir)[2]
            J[3, i] = (-raw / cos_tilt) * TILT_WEIGHT

        dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(4), error)
        q  = np.clip(q + step * dq, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])

    _, _, p_ee, _ = _forward_pass(q)
    return q, False, np.linalg.norm(target_pos - p_ee)


def _elbow_score(q, mode):
    """Return a scalar to minimise for the given elbow mode."""
    ep = elbow_position(q)
    if mode == 'down':  return  ep[2]   # minimise Z
    if mode == 'up':    return -ep[2]   # maximise Z
    if mode == 'front': return  ep[1]   # minimise Y (workspace side, away from base)
    if mode == 'back':  return -ep[1]   # maximise Y (close to base)
    return ep[2]


def solve_ik(target_xyz, wrist_angle_deg=0.0, elbow=0,
             q_init=None, max_iter=200, tol=1e-3, damping=0.05, step=0.5, n_restarts=12):
    """
    Solve IK for a target position with optional wrist tilt and elbow preference.

    Args:
        target_xyz      : [x, y, z] in metres, in the fixed world frame
        wrist_angle_deg : tilt of end-effector approach direction below horizontal.
                          0  = horizontal (hold a glass level)
                          90 = pointing straight down
        elbow           : elbow posture preference.
                          0 / 'down'  = elbow lowest  (default)
                          1 / 'up'    = elbow highest
                          2 / 'front' = elbow furthest from base
                          3 / 'back'  = elbow closest to base
        q_init          : starting joint angles (defaults to zeros)

    Returns: (q, success, message)
    """
    target          = np.array(target_xyz, dtype=float)
    target_tilt_rad = np.radians(wrist_angle_deg)
    elbow_mode      = ELBOW_OPTIONS.get(elbow, 'down')
    q_start         = np.zeros(N_JOINTS) if q_init is None else np.array(q_init, dtype=float)

    solutions = []  # list of (score, q)

    def _run(q0):
        q, ok, err = _attempt(target, target_tilt_rad, q0, max_iter, tol, damping, step)
        if ok:
            solutions.append((_elbow_score(q, elbow_mode), q))

    _run(q_start)

    rng = np.random.default_rng()
    best_fallback_q, best_fallback_err = None, np.inf
    for _ in range(n_restarts):
        q_rand = rng.uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
        q_r, ok, err = _attempt(target, target_tilt_rad, q_rand, max_iter, tol, damping, step)
        if ok:
            solutions.append((_elbow_score(q_r, elbow_mode), q_r))
        elif err < best_fallback_err:
            best_fallback_q, best_fallback_err = q_r, err

    if solutions:
        solutions.sort(key=lambda s: s[0])
        _, q_best = solutions[0]
        pos_err = np.linalg.norm(target - forward_kinematics(q_best)[:3, 3])
        _, _, _, T_ee = _forward_pass(q_best)
        actual_tilt = -np.degrees(np.arcsin(np.clip(T_ee[:3, :3][2, 2], -1, 1)))
        return q_best, True, (f'Found {len(solutions)} solutions, elbow={elbow_mode}, '
                               f'pos_err={pos_err:.4f} m, '
                               f'wrist_tilt={actual_tilt:.1f}°')

    if best_fallback_err < 0.01:
        return best_fallback_q, True, f'Converged (relaxed, pos_err={best_fallback_err:.4f} m)'
    return best_fallback_q, False, (f'Did not converge (pos_err={best_fallback_err:.4f} m). '
                                     f'Target may be out of reach.')


# ── Standalone test ───────────────────────────────────────────────────────────

if __name__ == '__main__':
    import time

    print('=== FK at zero joints ===')
    T0 = forward_kinematics(np.zeros(N_JOINTS))
    print(f'EE position : {np.round(T0[:3, 3], 4).tolist()}\n')

    # world-frame target above the table (table top at z=0.25, centred at y=-0.55)
    target = [0.0, -0.55, 0.45]

    for wrist_deg, elbow in [(0, 0), (45, 0), (90, 0), (0, 1), (0, 2)]:
        t0 = time.perf_counter()
        q, ok, msg = solve_ik(target, wrist_angle_deg=wrist_deg, elbow=elbow)
        ms = (time.perf_counter() - t0) * 1000
        _, _, _, T_ee = _forward_pass(q)
        approach = T_ee[:3, :3][:, 2]
        print(f'wrist={wrist_deg}° elbow={elbow} | {msg} | time={ms:.0f}ms')
        print(f'  approach_dir={np.round(approach,3).tolist()}  elbow_z={elbow_position(q)[2]:.3f}\n')
