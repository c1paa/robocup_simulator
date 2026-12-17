"""Recompute SC9 from sc9/video.csv and ten gameNN.csv files. Requires NumPy."""
import argparse
import csv
from itertools import permutations
import json
from pathlib import Path

import numpy as np

DEFAULT = Path(__file__).resolve().parents[1] / 'docs/personal-project/evidence/sc9'
ORDERS = np.array(list(permutations(range(4))))
LABELS = ['motion_m_s', 'nearest_m', 'lateral_m']


def metrics(points):
    """Half-second sampling. No assumptions about robot IDs across frames."""
    # The cheapest of all 24 bijections is a lower bound on travel.
    pairs = points[1:, ORDERS] - points[:-1, None]
    travel = np.linalg.norm(pairs, axis=-1).mean(axis=-1).min(axis=1)
    distances = np.linalg.norm(points[:, :, None] - points[:, None], axis=-1)
    nearest = (distances + 10 * np.eye(4)).min(axis=-1).mean(axis=-1)
    lateral = np.abs(points[:, :, 1]).mean(axis=1)
    return np.column_stack((np.r_[np.nan, travel * 2], nearest, lateral))


def sample_game(path):
    raw = np.loadtxt(path, delimiter=',', skiprows=1)
    t = raw[:, 0]
    if t[-1] < 60 or t[0] > .05 or np.any(np.diff(t) <= 0):
        raise ValueError(f'Incomplete or unordered timestamps in {path}')
    grid = np.arange(121) / 2
    index = np.abs(grid[:, None] - t).argmin(axis=1)
    if np.max(abs(t[index] - grid)) > .05:
        raise ValueError(f'Missing samples in {path}')
    return t[index], raw[index, 3:].reshape(-1, 4, 2)


def compare(folder):
    video = np.loadtxt(folder / 'video.csv', delimiter=',', skiprows=1)
    games = sorted(folder.glob('game[0-9][0-9].csv'))
    if len(games) != 10 or len(np.unique(video[:, 0])) != 3:
        raise ValueError('Expected ten matches and three video fragments')
    samples = []
    for clip in np.unique(video[:, 0]):
        rows = video[video[:, 0] == clip]
        times = rows[:, 1]
        if times[-1] - times[0] < 30 or not np.allclose(np.diff(times), .5):
            raise ValueError('Invalid video interval')
        samples.append((f'clip{int(clip)}', times, rows[:, 2:].reshape(-1, 4, 2)))
    samples.extend((path.stem, *sample_game(path)) for path in games)

    means = []
    with (folder / 'samples.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['source', 'seconds'] + [f'{a}{i}' for i in range(4)
                         for a in ('x', 'z')] + LABELS)
        for name, times, points in samples:
            if not np.isfinite(points).all():
                raise ValueError(name)
            values = metrics(points)
            means.append(np.nanmean(values, axis=0))
            for t, frame, row in zip(times, points, values):
                writer.writerow([name, t, *frame.flat, *row])
    with (folder / 'means.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['source', 'frames', *LABELS])
        for (name, times, _), row in zip(samples, means):
            writer.writerow([name, len(times), *row])

    real, sim = np.mean(means[:3], axis=0), np.mean(means[3:], axis=0)
    if (real <= 0).any():
        raise ValueError('Undefined relative difference')
    delta = (sim - real) / real * 100
    hits = abs(delta) <= 25
    status = ['not met', 'not met', 'partially met', 'met'][int(hits.sum())]
    result = dict(status=status, metrics=LABELS, video=real.tolist(),
                  simulator=sim.tolist(), deviation_pct=delta.tolist(),
                  within_25=hits.tolist(), video_sd=np.std(means[:3], axis=0, ddof=1).tolist(),
                  simulator_sd=np.std(means[3:], axis=0, ddof=1).tolist())
    output = json.dumps(result, indent=2, allow_nan=False)
    (folder / 'comparison.json').write_text(output + '\n')
    print(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, nargs='?', default=DEFAULT)
    compare(parser.parse_args().folder)
