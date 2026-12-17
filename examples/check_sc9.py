"""Audit centre picking, time sampling and sensitivity to a one-frame shift."""
import argparse
import csv
import json
from pathlib import Path

from measure_match_feel import DEFAULT, ORDERS, metrics, sample_game
from track_sc9 import OFFSET, ORIGIN, SCALE, STARTS, detect
import cv2 as cv
import numpy as np


def audit(folder, *, starts=STARTS, offset=OFFSET, movie='Edge-UGAMM_01h10-01h19.mp4',
          games=None):
    manual = np.loadtxt(folder / 'manual.csv', delimiter=',', skiprows=1)
    raw = np.loadtxt(folder / 'peaks.csv', delimiter=',', skiprows=1)
    errors = []
    with (folder / 'centre_check.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['youtube_seconds', 'visual_x_px', 'visual_z_px',
                         'detected_x_px', 'detected_z_px', 'error_m'])
        for row in manual:
            seen = row[1:].reshape(4, 2)
            points = raw[raw[:, 0] == row[0], 2:4][:4]
            diffs = np.linalg.norm(seen - points[ORDERS], axis=2) / SCALE
            k = diffs.sum(axis=1).argmin()
            for a, b, d in zip(seen, points[ORDERS[k]], diffs[k]):
                writer.writerow([offset + row[0] / 2, *a, *b, d])
                errors.append(d)

    cap = cv.VideoCapture(str(folder / movie))
    clips = []
    for start in starts:
        cap.set(cv.CAP_PROP_POS_FRAMES, start * 15 - 1)
        frames = []
        for i in range(61):
            triple = []
            for shift in (-1, 0, 1):
                ok, img = cap.read()
                if not ok:
                    raise ValueError('Missing source frame')
                _, peaks = detect(img)
                triple.append((peaks[:4, :2] - ORIGIN) / SCALE)
            frames.append(triple)
            for _ in range(12):
                cap.grab()
        clips.append([np.nanmean(metrics(series), axis=0)
                      for series in np.array(frames).transpose(1, 0, 2, 3)])
    cap.release()
    video = np.loadtxt(folder / 'video.csv', delimiter=',', skiprows=1)
    means = np.mean(clips, axis=0)
    np.testing.assert_allclose(means[1], np.mean([
        np.nanmean(metrics(rows[:, 2:].reshape(-1, 4, 2)), axis=0)
        for rows in np.split(video, 3)], axis=0))
    timing = []
    for path in sorted((games or folder).glob('game[0-9][0-9].csv')):
        t, _ = sample_game(path)
        timing.append(float(np.max(abs(t - np.arange(121) / 2))))
    results = dict(n=len(errors), mean_error_m=float(np.mean(errors)),
                   max_error_m=float(max(errors)), early=means[0].tolist(),
                   late=means[2].tolist(), max_grid_error_s=max(timing))
    output = json.dumps(results, indent=2)
    (folder / 'audit.json').write_text(output + '\n')
    print(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, nargs='?', default=DEFAULT)
    audit(parser.parse_args().folder)
