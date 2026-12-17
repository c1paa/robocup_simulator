"""Reproduce the Open comparison for both versions from saved local evidence."""
import argparse
import csv
import json
from pathlib import Path
import shutil

import cv2 as cv
import numpy as np

from check_sc9 import audit
from measure_match_feel import compare, sample_game
from track_sc9 import detect, extract

DEFAULT = Path(__file__).resolve().parents[1] / 'docs/personal-project/evidence/sc9_v2'
MOVIE = 'SC9_Open_2024.mp4'
OFFSET = 6600
STARTS = [458, 532, 1341]  # reviewed half-second indices relative to the source file


def visibility(folder):
    """Rank 30-second windows by separation of the fourth and fifth detections."""
    cap = cv.VideoCapture(str(folder / MOVIE))
    first, end = 240, 1460
    cap.set(cv.CAP_PROP_POS_FRAMES, first * 15)
    gaps = []
    with (folder / 'visibility.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['youtube_seconds', 'fourth_peak', 'fifth_peak', 'gap'])
        for i in range(first, end):
            ok, frame = cap.read()
            if not ok:
                raise ValueError(f'Missing frame {i * 15}')
            _, peaks = detect(frame)
            fourth, fifth = peaks[3:, 2]
            gaps.append(fourth - fifth)
            writer.writerow([OFFSET + i / 2, fourth, fifth, gaps[-1]])
            for _ in range(14):
                cap.grab()
    cap.release()
    sums = np.convolve(gaps, np.ones(61), 'valid')
    with (folder / 'windows.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['half_second', 'youtube_seconds', 'sum_gap', 'reviewed_selection'])
        for i in np.argsort(-sums):
            writer.writerow([first + i, OFFSET + (first + i) / 2, sums[i], first + i in STARTS])


def run(folder, scan):
    if scan:
        visibility(folder)
    extract(folder / MOVIE, folder, starts=STARTS, offset=OFFSET)
    summary = {}
    for version in ('baseline', 'corrected'):
        dest = folder / version
        shutil.copyfile(folder / 'video.csv', dest / 'video.csv')
        compare(dest)
        result = json.loads((dest / 'comparison.json').read_text())
        timing = []
        for game in sorted(dest.glob('game[0-9][0-9].csv')):
            t, _ = sample_game(game)
            timing.append(float(np.max(abs(t - np.arange(121) / 2))))
        result['max_grid_error_s'] = max(timing)
        summary[version] = result
    audit(folder, starts=STARTS, offset=OFFSET, movie=MOVIE, games=folder / 'corrected')
    (folder / 'results.json').write_text(json.dumps(summary, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, nargs='?', default=DEFAULT)
    parser.add_argument('--scan', action='store_true', help='Rebuild the visibility ranking')
    args = parser.parse_args()
    run(args.folder, args.scan)
