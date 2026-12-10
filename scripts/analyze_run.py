#!/usr/bin/env python3
"""Compute wall-following metrics from wall_follower CSV logs and plot each run.

    .venv/bin/python scripts/analyze_run.py /Volumes/<DRIVE>/wall_follower_logs/*.csv

Metrics (matching the proposal):
  - mean absolute distance error while following, excluding a settling period after
    each entry into FOLLOW_WALL so corners and start-up don't count as tracking error
  - corner success rate: a turn succeeds if the robot returns to FOLLOW_WALL and gets
    within --recover-tol of the target within --recover-window seconds, with no bump
  - collisions: number of distinct bump events
"""

import argparse
import csv
import math
import os
import sys

FOLLOW = 'FOLLOW_WALL'
TURN = 'TURN_CORNER'
NUMERIC = ['t', 'x', 'y', 'yaw', 'front', 'side', 'wall_distance', 'wall_angle',
           'error', 'linear', 'angular', 'bump']


def load(path):
    with open(path, newline='') as f:
        lines = [line for line in f if not line.startswith('#')]
    rows = []
    for raw in csv.DictReader(lines):
        row = {'state': raw['state']}
        for key in NUMERIC:
            value = raw.get(key, '')
            row[key] = float(value) if value not in ('', None) else None
        rows.append(row)
    if rows:
        t0 = rows[0]['t']
        for row in rows:
            row['t'] -= t0
    return rows


def tracking_errors(rows, settle):
    errors = []
    follow_start = None
    for row in rows:
        if row['state'] != FOLLOW:
            follow_start = None
            continue
        if follow_start is None:
            follow_start = row['t']
        if row['t'] - follow_start >= settle and row['error'] is not None:
            errors.append(row['error'])
    return errors


def turn_episodes(rows):
    """(start_index, end_index) for each TURN_CORNER episode; end is the first non-turn row."""
    episodes = []
    start = None
    for i, row in enumerate(rows):
        if row['state'] == TURN and start is None:
            start = i
        elif row['state'] != TURN and start is not None:
            episodes.append((start, i))
            start = None
    if start is not None:
        episodes.append((start, None))
    return episodes


def corner_results(rows, recover_window, recover_tol):
    """List of True/False per completed corner attempt (turns cut off by the log end are skipped)."""
    results = []
    for start, end in turn_episodes(rows):
        if end is None:
            continue
        deadline = rows[end]['t'] + recover_window
        recovered = False
        bumped = any(rows[i]['bump'] for i in range(start, end))
        for row in rows[end:]:
            if row['t'] > deadline:
                break
            bumped = bumped or bool(row['bump'])
            if (row['state'] == FOLLOW and row['error'] is not None
                    and abs(row['error']) <= recover_tol):
                recovered = True
                break
        results.append(recovered and not bumped)
    return results


def count_collisions(rows):
    count = 0
    prev = 0
    for row in rows:
        b = 1 if row['bump'] else 0
        if b and not prev:
            count += 1
        prev = b
    return count


def plot(rows, path, target, tol):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    colors = {FOLLOW: 'tab:blue', TURN: 'tab:orange', 'FIND_WALL': 'tab:gray'}
    fig, (ax_path, ax_err) = plt.subplots(1, 2, figsize=(13, 5))

    for state, color in colors.items():
        pts = [(r['x'], r['y']) for r in rows if r['state'] == state and r['x'] is not None]
        if pts:
            xs, ys = zip(*pts)
            ax_path.scatter(xs, ys, s=3, c=color, label=state)
    bumps = [(r['x'], r['y']) for r in rows if r['bump'] and r['x'] is not None]
    if bumps:
        xs, ys = zip(*bumps)
        ax_path.scatter(xs, ys, s=60, c='red', marker='x', label='bump')
    ax_path.set_aspect('equal', adjustable='datalim')
    ax_path.set_xlabel('x (m)')
    ax_path.set_ylabel('y (m)')
    ax_path.set_title('Odometry path')
    ax_path.legend(markerscale=3)

    ts = [r['t'] for r in rows]
    errs = [r['error'] * 100 if r['error'] is not None else math.nan for r in rows]
    ax_err.plot(ts, errs, lw=1, color='tab:blue')
    ax_err.axhspan(-tol * 100, tol * 100, color='tab:green', alpha=0.15, label=f'±{tol*100:.0f} cm')
    for start, end in turn_episodes(rows):
        t_end = rows[end]['t'] if end is not None else ts[-1]
        ax_err.axvspan(rows[start]['t'], t_end, color='tab:orange', alpha=0.25)
    ax_err.axhline(0, color='k', lw=0.5)
    ax_err.set_xlabel('time (s)')
    ax_err.set_ylabel(f'error = {target} m - distance (cm)')
    ax_err.set_title('Distance error (orange = corner turns)')
    ax_err.legend()

    fig.suptitle(os.path.basename(path))
    fig.tight_layout()
    out = os.path.splitext(path)[0] + '.png'
    fig.savefig(out, dpi=120)
    plt.close(fig)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv_files', nargs='+')
    parser.add_argument('--target', type=float, default=0.5)
    parser.add_argument('--settle', type=float, default=4.0,
                        help='seconds after entering FOLLOW_WALL to ignore (default 4)')
    parser.add_argument('--recover-window', type=float, default=10.0)
    parser.add_argument('--recover-tol', type=float, default=0.15)
    parser.add_argument('--goal-error', type=float, default=0.05)
    parser.add_argument('--no-plot', action='store_true')
    args = parser.parse_args()

    header = (f'{"run":<40} {"time s":>7} {"mean|e| cm":>10} {"rms cm":>7} {"max|e| cm":>9} '
              f'{"corners":>8} {"bumps":>5}')
    print(header)
    print('-' * len(header))

    all_errors, all_corners, all_bumps = [], [], 0
    for path in args.csv_files:
        rows = load(path)
        if not rows:
            print(f'{os.path.basename(path):<40} (empty)')
            continue
        errors = tracking_errors(rows, args.settle)
        corners = corner_results(rows, args.recover_window, args.recover_tol)
        bumps = count_collisions(rows)
        all_errors += errors
        all_corners += corners
        all_bumps += bumps

        if errors:
            abs_e = [abs(e) for e in errors]
            stats = (f'{100 * sum(abs_e) / len(abs_e):>10.2f} '
                     f'{100 * math.sqrt(sum(e * e for e in errors) / len(errors)):>7.2f} '
                     f'{100 * max(abs_e):>9.2f}')
        else:
            stats = f'{"-":>10} {"-":>7} {"-":>9}'
        print(f'{os.path.basename(path):<40} {rows[-1]["t"]:>7.1f} {stats} '
              f'{sum(corners):>3}/{len(corners):<4} {bumps:>5}')
        if not args.no_plot:
            plot(rows, path, args.target, args.goal_error)

    if len(args.csv_files) > 1:
        print('-' * len(header))
    print()
    if all_errors:
        mean_abs = sum(abs(e) for e in all_errors) / len(all_errors)
        verdict = 'PASS' if mean_abs < args.goal_error else 'FAIL'
        print(f'Mean |error|: {mean_abs * 100:.2f} cm (goal < {args.goal_error * 100:.0f} cm) {verdict}')
    if all_corners:
        rate = sum(all_corners) / len(all_corners)
        verdict = 'PASS' if rate >= 0.9 else 'FAIL'
        print(f'Corner success: {sum(all_corners)}/{len(all_corners)} = {rate:.0%} (goal >= 90%) {verdict}')
    print(f'Collisions: {all_bumps} (goal 0) {"PASS" if all_bumps == 0 else "FAIL"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
