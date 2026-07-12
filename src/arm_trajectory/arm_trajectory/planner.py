"""
Trajectory planning core — the cc/jc/jj logic from traj_gen_node as a plain
function, so the terminal node and the GUI share one implementation without
either depending on the other's I/O.

Endpoints may be given in Cartesian (xyz, world frame) or joint space (q, 7
values); joint-space endpoints are used directly (no IK) with FK providing the
Cartesian bounds for the arc, exactly like the jc/jj modes of traj_gen.
"""

import numpy as np

from arm_ik.ik_solver import solve_ik, forward_kinematics, _attempt

N_JOINTS = 7   # torso_joint + joint1..joint6


def plan_approach(q_current, q_start, n_mid=4, log=print):
    """Joint-space interpolation from the current position to q_start.
    Excludes q_start itself (it is the first waypoint of the main plan).
    Returns [] if already close."""
    if np.linalg.norm(q_current - q_start) < 0.05:
        log('Approach: already at start position, skipping.')
        return []
    ts = np.linspace(0, 1, n_mid + 2)
    wps = [q_current + t * (q_start - q_current) for t in ts[:-1]]
    log(f'Approach: {len(wps)}-waypoint joint-space path to start position.')
    return wps


def plan_trajectory(start_xyz=None, end_xyz=None, q_start=None, q_end=None,
                    wrist_deg=0.0, elbow=0, n_mid=5, lift=0.0,
                    q_current=None, approach_n_mid=4, log=print):
    """
    Plan a full joint-space trajectory. Give each endpoint either as xyz
    (IK-solved) or as q (used directly). If q_current is provided, a
    joint-space approach from it to the first waypoint is prepended.

    Returns a list of np.ndarray(7) waypoints, or None on IK failure.
    """
    if q_start is not None:
        q_start = np.asarray(q_start, dtype=float)
        start_xyz = forward_kinematics(q_start)[:3, 3].tolist()
    if q_end is not None:
        q_end = np.asarray(q_end, dtype=float)
        end_xyz = forward_kinematics(q_end)[:3, 3].tolist()
    if start_xyz is None or end_xyz is None:
        log('Planner error: both endpoints must be given (xyz or q).')
        return None

    start   = np.array(start_xyz, dtype=float)
    end     = np.array(end_xyz, dtype=float)
    n_total = n_mid + 2

    ts = np.linspace(0, 1, n_total)
    cart_wps = [
        start + t * (end - start) + np.array([0.0, 0.0, lift * 4 * t * (1 - t)])
        for t in ts
    ]

    shape = 'parabolic' if lift != 0.0 else 'straight'
    log(f'Planning {n_total}-waypoint {shape} trajectory '
        f'(wrist={wrist_deg}° elbow={elbow} n_mid={n_mid} lift={lift}m)')
    log('Cartesian waypoints:')
    for i, xyz in enumerate(cart_wps):
        label = 'start' if i == 0 else ('end' if i == n_total - 1 else f'mid {i}')
        log(f'  [{i}] {label:6s}  x={xyz[0]:.4f}  y={xyz[1]:.4f}  z={xyz[2]:.4f}')
    log('Solving IK ...')

    # ── Start waypoint ────────────────────────────────────────────────────────
    if q_start is not None:
        joint_wps = [q_start]
        log('  [0] using given q_start directly')
    else:
        q, ok, msg = solve_ik(start_xyz, wrist_angle_deg=wrist_deg, elbow=elbow)
        if not ok:
            log(f'  [0] IK failed: {msg}')
            return None
        log(f'  [0] {msg}')
        joint_wps = [q]

    # ── Midpoints: seeded from previous solution ──────────────────────────────
    for i, xyz in enumerate(cart_wps[1:-1], start=1):
        q, ok, err = _attempt(xyz, np.radians(wrist_deg), joint_wps[-1],
                              max_iter=200, tol=1e-3, damping=0.05, step=0.5)
        if not ok:
            log(f'  [{i}] IK failed (pos_err={err:.4f} m) — aborting.')
            return None
        log(f'  [{i}] ok  pos_err={err:.4f} m')
        joint_wps.append(q)

    # ── End waypoint ──────────────────────────────────────────────────────────
    if q_end is not None:
        joint_wps.append(q_end)
        log(f'  [{n_total - 1}] using given q_end directly')
    else:
        q, ok, msg = solve_ik(end_xyz, wrist_angle_deg=wrist_deg, elbow=elbow,
                              q_init=joint_wps[-1])
        if not ok:
            log(f'  [{n_total - 1}] IK failed: {msg}')
            return None
        log(f'  [{n_total - 1}] {msg}')
        joint_wps.append(q)

    # ── Prepend approach from current arm position ────────────────────────────
    if q_current is not None:
        approach = plan_approach(np.asarray(q_current, dtype=float),
                                 joint_wps[0], approach_n_mid, log)
        if approach:
            joint_wps = approach + joint_wps
            log(f'Combined: {len(joint_wps)} total waypoints '
                f'({len(approach)} approach + {n_total} planned).')

    return joint_wps
