"""
Plotter — draws a saved recording as angular position vs time, one small
stacked subplot per joint, with the playback interpolant laid over the raw
samples.

Purely offline: everything comes from the recording JSON, and the curve is
fitted by recordings.trajectory_fit — the same code player_node executes — so
what you see is what the arm will do.

Three layers per joint:
  ·  recorded samples   markers only, no connecting line. Gaps between dots
                        ARE the feedback dropouts; flat runs are holds.
  ×  stale duplicates   frames dropped by the STALE_WINDOW_S collapse. If real
                        motion is being greyed out, the window is too wide.
  —  playback curve     the PCHIP evaluated densely, i.e. the setpoint stream.

Usage
-----
  ros2 run recordings plotter wave
  ros2 run recordings plotter wave --speed 2.0 --save wave.png
  ros2 run recordings plotter wave --save-dir ~/other_recordings
"""

import argparse
import sys
from pathlib import Path

import numpy as np

from recordings.trajectory_fit import RecordingError, load_and_fit, resolve_path

# Layers share these across the GUI and the CLI so both plots read the same.
C_KEPT    = '#1f77b4'   # recorded sample that anchors the interpolant
C_DROPPED = '#bbbbbb'   # sample collapsed as a stale feedback read
C_CURVE   = '#d62728'   # the fitted playback curve

DEFAULT_SAVE_DIR = '~/arm_recordings'


def build_figure(fit, fig=None):
    """Draw a FittedTrajectory into `fig` (a new bare Figure if None).

    Takes a caller-supplied figure so the GUI can embed it via
    FigureCanvasTkAgg while the CLI hands in a pyplot-managed one.
    """
    n = len(fit.joint_names)

    if fig is None:
        from matplotlib.figure import Figure
        fig = Figure(figsize=(8.0, 1.15 * n + 1.4))

    # Dense enough that the curve reads as smooth even when zoomed a little.
    n_pts = int(np.clip(fit.t_end * 200.0, 400, 4000))
    t_dense = np.linspace(0.0, fit.t_end, n_pts)

    axes = fig.subplots(n, 1, sharex=True, squeeze=False)[:, 0]

    for j, (ax, joint) in enumerate(zip(axes, fit.joint_names)):
        q_deg = np.degrees(fit.q_raw[:, j])

        ax.plot(fit.t_raw[fit.kept], q_deg[fit.kept],
                linestyle='none', marker='.', markersize=4.0,
                color=C_KEPT, zorder=2)

        ax.plot(t_dense, np.degrees(fit.splines[j](t_dense)),
                linewidth=1.1, color=C_CURVE, alpha=0.85, zorder=3)

        # Drawn last: a dropped sample sits at the same angle as the kept frame
        # it duplicates, so underneath the dot layer it would be invisible —
        # and seeing where the collapse fired is the whole point.
        if fit.n_dropped:
            ax.plot(fit.t_raw[~fit.kept], q_deg[~fit.kept],
                    linestyle='none', marker='x', markersize=3.5,
                    markeredgewidth=0.9, color=C_DROPPED, zorder=4)

        ax.set_ylabel(joint, fontsize=8, rotation=0, ha='right', va='center')
        ax.tick_params(labelsize=7)
        ax.grid(True, alpha=0.25, linewidth=0.5)
        ax.margins(x=0.01, y=0.15)

    axes[-1].set_xlabel('playback time [s]', fontsize=8)
    axes[-1].set_xlim(0.0, fit.t_end)

    n_kept = int(fit.kept.sum())
    subtitle = (
        f'{len(fit.t_raw)} frames @ {fit.recorded_hz:g} Hz  ·  '
        f'{n_kept} kept, {fit.n_dropped} stale dropped  ·  '
        f'{fit.t_end:.2f} s'
    )
    if fit.speed != 1.0:
        subtitle += f'  ·  speed ×{fit.speed:.2f}'
    fig.suptitle(f'{fit.name}   [degrees]\n{subtitle}', fontsize=10)

    # One shared legend rather than seven — vertical space is the scarce thing.
    handles = [
        _key(C_KEPT, '.', 'recorded sample'),
        _key(C_CURVE, None, 'playback curve (PCHIP)'),
    ]
    if fit.n_dropped:
        handles.insert(1, _key(C_DROPPED, 'x', 'dropped as stale'))
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(0.5, 0.004),
               ncol=len(handles), fontsize=8, frameon=False)

    # Reserve absolute inches for the two-line suptitle and for the x-label +
    # legend footer, so the margins hold as the subplot count changes.
    h = fig.get_figheight()
    fig.subplots_adjust(top=1.0 - 0.85 / h, bottom=0.95 / h,
                        left=0.13, right=0.98, hspace=0.18)
    return fig


def _key(color, marker, label):
    from matplotlib.lines import Line2D
    return Line2D([], [], color=color, label=label,
                  linestyle='none' if marker else '-',
                  marker=marker, markersize=5, linewidth=1.4)


def main(argv=None):
    p = argparse.ArgumentParser(
        prog='ros2 run recordings plotter',
        description='Plot a saved arm recording: joint angles vs time, '
                    'with the playback interpolant over the raw samples.')
    p.add_argument('move_name', help='recording to plot (without .json)')
    p.add_argument('--save-dir', default=DEFAULT_SAVE_DIR,
                   help=f'where recordings live (default: {DEFAULT_SAVE_DIR})')
    p.add_argument('--speed', type=float, default=1.0,
                   help='speed multiplier, as passed to /recordings/play')
    p.add_argument('--save', metavar='PNG',
                   help='write the figure to a file instead of showing it')
    args = p.parse_args(argv if argv is not None else sys.argv[1:])

    import matplotlib
    if args.save:
        matplotlib.use('Agg')   # no display needed when writing to disk
    import matplotlib.pyplot as plt

    try:
        fit = load_and_fit(resolve_path(args.save_dir, args.move_name), args.speed)
    except RecordingError as exc:
        p.exit(1, f'{exc}\n')

    fig = plt.figure(figsize=(8.0, 1.15 * len(fit.joint_names) + 1.4))
    build_figure(fit, fig=fig)

    if args.save:
        out = Path(args.save).expanduser()
        fig.savefig(out, dpi=140)
        print(f'Wrote {out}')
    else:
        plt.show()


if __name__ == '__main__':
    main()
