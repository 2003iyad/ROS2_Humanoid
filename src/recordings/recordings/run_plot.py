"""
Output plotter — draws what actually happened during the last playback of a
move, from the <name>.run.json that player_node writes on every play.

Three traces per joint, two axes:

  ── solid, left axis    commanded position — the setpoint stream this node
                         published on /joint_commands
  ┄┄ dashed, left axis   actual position — what came back on /joint_states
  ── solid, right axis   servo current (mA), filled, sitting behind both

Reading it
----------
Command vs actual IS the tracking error, and it is the thing that says whether
a trajectory is deliverable rather than merely smooth on paper:

  the two diverging        the setpoints are outrunning the arm — a move asked
                           for more joint speed than the servo can produce, and
                           what follows is lag and then a snap
  actual ringing around
  command                  position gains too stiff for that joint
  current ripple at the
  recording's knot rate    the interpolant's acceleration steps are reaching
                           the motor (a 20 Hz recording has a knot every 50 ms,
                           so look for ~20 Hz ripple)

Contrast with `ros2 run recordings plotter <name>`, which draws the recording
and the curve fitted through it — the PLAN. This one draws the outcome.

Usage
-----
  ros2 run recordings runplot wave
  ros2 run recordings runplot wave --save wave_run.png
  ros2 run recordings runplot wave --joints joint2,joint3
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

DEFAULT_SAVE_DIR = '~/arm_recordings'

# Shared with plot_node so the two figures read the same way.
C_COMMAND = '#d62728'   # the setpoint stream (same colour as the fitted curve)
C_ACTUAL  = '#1f77b4'   # measured position (same colour as recorded samples)
C_CURRENT = '#bbbbbb'   # current, drawn behind as fill


class RunError(Exception):
    """Run capture is missing or malformed. Message is user-facing."""


def resolve_run_path(save_dir, name: str) -> Path:
    return Path(save_dir).expanduser() / f'{name.strip()}.run.json'


def load_run(path) -> dict:
    path = Path(path).expanduser()
    if not path.exists():
        raise RunError(
            f'No run capture for "{path.stem.replace(".run", "")}" in '
            f'{path.parent}.\nPlay the move once — player_node writes this file '
            f'on every playback.')
    try:
        data = json.loads(path.read_text())
    except json.JSONDecodeError as exc:
        raise RunError(f'{path.name} is not readable: {exc}') from exc
    if not data.get('command'):
        raise RunError(f'{path.name} contains no commanded setpoints.')
    return data


def _series(frames: list, joints: list, joint: str, key: str):
    """(t, values) for one joint's column, or None if it isn't in this stream.

    Frames are indexed by the joint's position in ``joints``; a frame whose row
    is short (a dry-run /joint_states carries no effort at all) contributes
    nothing rather than raising.
    """
    if joint not in joints:
        return None
    idx = joints.index(joint)
    t, v = [], []
    for f in frames:
        row = f.get(key)
        if row is None or idx >= len(row):
            continue
        t.append(f['t'])
        v.append(row[idx])
    return (np.array(t), np.array(v)) if t else None


def active_joints(data: dict) -> list:
    """Joints worth a row: those that were commanded to move, or drew current.

    joint5/joint6 have no servo and are published as a constant 0, so they drop
    out on their own — no name needs hardcoding.
    """
    names = list(dict.fromkeys(
        list(data.get('command_joints', [])) + list(data.get('actual_joints', []))))
    out = []
    for joint in names:
        moved = False
        for frames, joints, key in (
                (data['command'], data.get('command_joints', []), 'q'),
                (data['actual'],  data.get('actual_joints', []),  'q'),
                (data['actual'],  data.get('actual_joints', []),  'i')):
            s = _series(frames, joints, joint, key)
            if s is not None and s[1].size and np.ptp(s[1]) > 1e-9:
                moved = True
                break
        if moved:
            out.append(joint)
    return out


def build_run_figure(data: dict, joints: list, fig=None):
    """Draw a loaded run capture into `fig` (a new bare Figure if None).

    Takes a caller-supplied figure so the GUI can embed it via
    FigureCanvasTkAgg while the CLI hands in a pyplot-managed one.
    """
    if fig is None:
        from matplotlib.figure import Figure
        fig = Figure(figsize=(9.0, 1.5 * len(joints) + 1.6))

    axes = fig.subplots(len(joints), 1, sharex=True, squeeze=False)[:, 0]
    drew_current = False

    for ax, joint in zip(axes, joints):
        ax_i = ax.twinx()

        cur = _series(data['actual'], data.get('actual_joints', []), joint, 'i')
        if cur is not None and cur[1].size:
            # Filled and drawn first: current is context for the position
            # traces, not the subject, so it must never obscure them.
            ax_i.fill_between(cur[0], cur[1], 0.0, color=C_CURRENT, alpha=0.55,
                              linewidth=0.0)
            ax_i.set_ylabel('mA', fontsize=7)
            ax_i.tick_params(labelsize=6)
            drew_current = True
        else:
            # No servo on this joint, or a dry-run driver. An empty axis still
            # draws a 0–1 scale, which reads as "current was measured and it was
            # tiny" rather than "not measured at all".
            ax_i.set_yticks([])

        cmd = _series(data['command'], data.get('command_joints', []), joint, 'q')
        if cmd is not None and cmd[1].size:
            ax.plot(cmd[0], np.degrees(cmd[1]), linewidth=1.2, color=C_COMMAND,
                    label='commanded', zorder=3)

        act = _series(data['actual'], data.get('actual_joints', []), joint, 'q')
        if act is not None and act[1].size:
            ax.plot(act[0], np.degrees(act[1]), linewidth=1.1, linestyle='--',
                    color=C_ACTUAL, alpha=0.9, label='actual', zorder=4)

        ax.set_ylabel(joint, fontsize=8, rotation=0, ha='right', va='center')
        ax.tick_params(labelsize=7)
        ax.grid(True, alpha=0.25, linewidth=0.5)
        ax.margins(x=0.01, y=0.15)
        # Position is the subject, so it draws over the current fill. Hiding the
        # patch is what stops the upper axes' opaque background covering it.
        ax.set_zorder(ax_i.get_zorder() + 1)
        ax.patch.set_visible(False)

    axes[-1].set_xlabel('time since playback start [s]', fontsize=8)

    hz = data.get('playback_hz') or 0.0
    subtitle = (
        f'{len(data["command"])} setpoints @ {hz:g} Hz  ·  '
        f'{len(data["actual"])} feedback frames  ·  speed ×{data.get("speed", 1.0):.2f}'
    )
    if not drew_current:
        subtitle += '  ·  no current (dry-run?)'
    fig.suptitle(f'{data.get("move", "?")} — playback output\n{subtitle}', fontsize=10)

    handles = [
        _key(C_COMMAND, '-', 'commanded (/joint_commands)'),
        _key(C_ACTUAL, '--', 'actual (/joint_states)'),
    ]
    if drew_current:
        handles.append(_key(C_CURRENT, '-', 'servo current [mA, right axis]'))
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(0.5, 0.004),
               ncol=len(handles), fontsize=8, frameon=False)

    h = fig.get_figheight()
    fig.subplots_adjust(top=1.0 - 0.85 / h, bottom=0.95 / h,
                        left=0.13, right=0.90, hspace=0.18)
    return fig


def _key(color, style, label):
    from matplotlib.lines import Line2D
    return Line2D([], [], color=color, label=label, linestyle=style, linewidth=1.6)


def main(argv=None):
    p = argparse.ArgumentParser(
        prog='ros2 run recordings runplot',
        description='Plot the last playback of a move: commanded vs actual '
                    'joint position, with servo current behind them.')
    p.add_argument('move_name', help='move whose last run to plot (without .json)')
    p.add_argument('--save-dir', default=DEFAULT_SAVE_DIR,
                   help=f'where recordings live (default: {DEFAULT_SAVE_DIR})')
    p.add_argument('--joints', default=None,
                   help='comma-separated subset, e.g. joint2,joint3')
    p.add_argument('--save', metavar='PNG',
                   help='write the figure to a file instead of showing it')
    args = p.parse_args(argv if argv is not None else sys.argv[1:])

    try:
        data = load_run(resolve_run_path(args.save_dir, args.move_name))
    except RunError as exc:
        p.exit(1, f'{exc}\n')

    if args.joints:
        wanted = [j.strip() for j in args.joints.split(',') if j.strip()]
        known = set(data.get('command_joints', [])) | set(data.get('actual_joints', []))
        missing = [j for j in wanted if j not in known]
        if missing:
            p.exit(1, f'error: no such joint(s): {", ".join(missing)}\n'
                      f'       available: {", ".join(sorted(known))}\n')
        joints = wanted
    else:
        joints = active_joints(data)

    if not joints:
        p.exit(1, 'error: nothing to plot — every joint is flat in this run.\n')

    import matplotlib
    if args.save:
        matplotlib.use('Agg')   # no display needed when writing to disk
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(9.0, 1.5 * len(joints) + 1.6))
    build_run_figure(data, joints, fig=fig)

    if args.save:
        out = Path(args.save).expanduser()
        fig.savefig(out, dpi=140)
        print(f'Wrote {out}')
    else:
        plt.show()
    return 0


if __name__ == '__main__':
    sys.exit(main())
