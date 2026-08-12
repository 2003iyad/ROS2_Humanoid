"""
episode_plot — draws episodes captured by episode_recorder: servo current
against time, with the joint's motion laid over it on a second axis.

One stacked subplot per joint, shaped like recordings' plotter so the two read
the same way. Per row:

  ── solid, right axis   current (mA), the thing being diagnosed
  ┄┄ dashed, left axis   motion — velocity by default, position with
                         --against position

Pass several episodes and they overlay, one colour each. That is the point of
the tool: a single current trace tells you very little, but five runs of the
same move superimposed show you the spread, and the spread is what a collision
threshold has to clear.

Usage
-----
  ros2 run arm_diagnostics episode_plot episode_20260731-184210
  ros2 run arm_diagnostics episode_plot ep1 ep2 ep3 --save spread.png
  ros2 run arm_diagnostics episode_plot ep1 --against position
  ros2 run arm_diagnostics episode_plot ep1 --joints joint2,joint3
"""

import argparse
import json
import sys
from pathlib import Path

DEFAULT_SAVE_DIR = '~/arm_diagnostics'

C_CURRENT = '#d62728'   # single-episode colours; overlays cycle instead
C_MOTION  = '#1f77b4'
CYCLE = ['#1f77b4', '#d62728', '#2ca02c', '#9467bd', '#ff7f0e',
         '#8c564b', '#17becf', '#e377c2']


class EpisodeError(Exception):
    pass


def resolve_path(name: str, save_dir: str = DEFAULT_SAVE_DIR) -> Path:
    """Accept a bare episode name, a relative path, or a full path."""
    p = Path(name).expanduser()
    if p.suffix != '.json':
        p = p.with_suffix('.json')
    if not p.is_absolute() and not p.exists():
        p = Path(save_dir).expanduser() / p.name
    if not p.exists():
        raise EpisodeError(f'No such episode: {p}')
    return p


def load(path: Path) -> dict:
    try:
        data = json.loads(path.read_text())
    except json.JSONDecodeError as e:
        raise EpisodeError(f'{path.name} is not valid JSON: {e}') from e
    for key in ('joints', 'frames'):
        if key not in data:
            raise EpisodeError(f'{path.name} has no "{key}" — not an episode file?')
    if not data['frames']:
        raise EpisodeError(f'{path.name} contains no frames.')
    return data


def series(data: dict, joint: str, key: str):
    """(times, values) for one joint's q/v/i column."""
    idx = data['joints'].index(joint)
    ts  = [f['t'] for f in data['frames']]
    return ts, [f[key][idx] for f in data['frames']]


def active_joints(episodes: list) -> list:
    """Joints worth drawing: those that actually moved or drew current in at
    least one episode. joint5/joint6 have no servo and are published as a
    constant 0, so they drop out on their own — no name needs hardcoding."""
    ordered, seen = [], set()
    for data in episodes:
        for joint in data['joints']:
            if joint in seen:
                continue
            seen.add(joint)
            moved = any(
                any(abs(v) > 1e-9 for v in series(d, joint, key)[1])
                for d in episodes if joint in d['joints']
                for key in ('v', 'i'))
            if moved:
                ordered.append(joint)
    return ordered


def build_figure(episodes: list, joints: list, against: str):
    import matplotlib.pyplot as plt

    motion_key   = 'v' if against == 'velocity' else 'q'
    motion_label = 'vel (rad/s)' if against == 'velocity' else 'pos (rad)'
    overlay = len(episodes) > 1

    fig, axes = plt.subplots(len(joints), 1, sharex=True,
                             figsize=(11, 1.9 * len(joints) + 1.2))
    if len(joints) == 1:
        axes = [axes]

    handles, labels = [], []
    for ax, joint in zip(axes, joints):
        ax_i = ax.twinx()
        for n, data in enumerate(episodes):
            if joint not in data['joints']:
                continue
            ts, motion = series(data, joint, motion_key)
            _,  amps   = series(data, joint, 'i')
            # On an overlay, colour distinguishes EPISODES — so it can only
            # encode one quantity. Current gets it (that's the subject) and the
            # motion traces all go neutral grey; colouring both turns three
            # near-identical dashed curves into one muddy blend.
            ax.plot(ts, motion, linestyle='--', linewidth=1.0,
                    alpha=0.35 if overlay else 0.55,
                    color='#888888' if overlay else C_MOTION)
            line, = ax_i.plot(ts, amps, linestyle='-', linewidth=1.3,
                              color=CYCLE[n % len(CYCLE)] if overlay else C_CURRENT)
            if overlay and ax is axes[0]:
                handles.append(line)
                labels.append(data.get('name', f'episode {n + 1}'))

        ax.set_ylabel(f'{joint}\n{motion_label}', fontsize=8)
        ax_i.set_ylabel('mA', fontsize=8)
        ax.tick_params(labelsize=7)
        ax_i.tick_params(labelsize=7)
        ax.axhline(0.0, color='#cccccc', linewidth=0.6, zorder=0)
        ax.grid(True, alpha=0.2)
        # current is the subject, so it draws on top of the motion trace
        ax.set_zorder(ax_i.get_zorder() - 1)
        ax.patch.set_visible(False)

    axes[-1].set_xlabel('time (s)')
    if overlay:
        fig.legend(handles, labels, loc='upper right', fontsize=7, framealpha=0.9)
        title = (f'{len(episodes)} episodes — current (solid, per-episode colour) '
                 f'vs {against} (dashed grey)')
    else:
        d = episodes[0]
        title = (f'{d.get("name", "episode")} — current (solid) vs {against} '
                 f'(dashed)   {d.get("duration_s", "?")}s @ '
                 f'{d.get("sample_hz", "?")} Hz')
    fig.suptitle(title, fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    return fig


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Plot servo current and motion from recorded episodes.')
    parser.add_argument('episodes', nargs='+',
                        help='episode name(s) or path(s); several overlay')
    parser.add_argument('--against', choices=('velocity', 'position'),
                        default='velocity',
                        help='motion quantity on the left axis (default velocity)')
    parser.add_argument('--joints', default=None,
                        help='comma-separated subset, e.g. joint2,joint3')
    parser.add_argument('--save', default=None, help='write a PNG instead of showing')
    parser.add_argument('--save-dir', default=DEFAULT_SAVE_DIR,
                        help=f'where bare names resolve (default {DEFAULT_SAVE_DIR})')
    args = parser.parse_args(argv if argv is not None else sys.argv[1:])

    try:
        episodes = [load(resolve_path(n, args.save_dir)) for n in args.episodes]
    except EpisodeError as e:
        print(f'error: {e}', file=sys.stderr)
        return 1

    if args.joints:
        wanted = [j.strip() for j in args.joints.split(',') if j.strip()]
        known  = {j for d in episodes for j in d['joints']}
        missing = [j for j in wanted if j not in known]
        if missing:
            print(f'error: no such joint(s): {", ".join(missing)}\n'
                  f'       available: {", ".join(sorted(known))}', file=sys.stderr)
            return 1
        joints = wanted
    else:
        joints = active_joints(episodes)

    if not joints:
        print('error: nothing to plot — every joint is flat in these episodes.',
              file=sys.stderr)
        return 1

    import matplotlib
    if args.save:
        matplotlib.use('Agg')   # headless: no display needed to write a PNG
    import matplotlib.pyplot as plt

    fig = build_figure(episodes, joints, args.against)
    if args.save:
        out = Path(args.save).expanduser()
        fig.savefig(out, dpi=140)
        print(f'Saved {out}')
    else:
        plt.show()
    return 0


if __name__ == '__main__':
    sys.exit(main())
