"""Extract the three audited SC9 clips from the 720p source excerpt (OpenCV + NumPy)."""
import argparse
import csv
from pathlib import Path

import cv2 as cv
import numpy as np

# Outer corners of the painted rectangle, top left clockwise, in the 1280x720 feed.
CORNERS = np.float32([[199, 8], [1055, 88], [1049, 672], [162, 704]])
METRES = np.float32([[-1.095, -.79], [1.095, -.79], [1.095, .79], [-1.095, .79]])
ORIGIN = np.array([243, 182])
SCALE = 200
GRID = cv.getPerspectiveTransform(CORNERS, (METRES + [1.215, .91]).astype('f') * SCALE)
DISK = cv.getStructuringElement(cv.MORPH_ELLIPSE, (41, 41)).astype('f')
DISK /= DISK.sum()
STARTS = [401, 615, 737]  # half-second indices from 01:10:00
OFFSET = 4200


def detect(img):
    """Look for textured, non-grass disks. Fifth peak helps flag intrusions."""
    warp = cv.warpPerspective(img, GRID, (486, 364))
    b, g, r = cv.split(warp.astype('f'))
    gray = cv.cvtColor(warp, cv.COLOR_BGR2GRAY)
    texture = cv.absdiff(gray, cv.GaussianBlur(gray, (9, 9), 2))
    weight = ((g - np.maximum(b, r) < 30) | (g < 85)).astype('f')
    weight *= .52 + .48 * np.minimum(1, texture / 20)
    score = cv.filter2D(weight, -1, DISK, borderType=cv.BORDER_CONSTANT)
    score[:15] = score[-15:] = score[:, :15] = score[:, -15:] = 0
    points = []
    for _ in range(5):
        _, val, _, (x, y) = cv.minMaxLoc(score)
        points.append((x, y, val))
        cv.circle(score, (x, y), 33, 0, -1)
    return warp, np.array(points)


def select(cap, out):
    """Rank visibility only, before comparing the video and the simulator."""
    good = []
    with (out / 'visibility.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['youtube_seconds', 'fourth_peak', 'fifth_peak', 'clear'])
        for i in range(1080):
            ok, frame = cap.read()
            if not ok:
                raise ValueError(f'Missing frame at {i / 2}s')
            _, peaks = detect(frame)
            fourth, fifth = peaks[3:, 2]
            good.append(int(fourth > .65 and fifth < .57))
            writer.writerow([OFFSET + i / 2, fourth, fifth, good[-1]])
            for _ in range(14):
                cap.grab()
    scores = np.convolve(good, np.ones(61), 'valid')
    chosen = []
    for _ in range(3):
        start = int(scores.argmax())
        chosen.append(start)
        scores[max(0, start - 60):start + 61] = -1
    if sorted(chosen) != STARTS:
        raise ValueError(f'Visibility selection changed, review {chosen}')


def extract(path, out, scan=False, *, starts=STARTS, offset=OFFSET):
    cap = cv.VideoCapture(str(path))
    if not cap.isOpened() or cap.get(cv.CAP_PROP_FPS) != 30:
        raise ValueError('Expected the 30 fps SC9 excerpt')
    out.mkdir(exist_ok=True, parents=True)
    if scan:
        select(cap, out)
    with (out / 'video.csv').open('w', newline='') as stream, \
            (out / 'peaks.csv').open('w', newline='') as raw:
        writer = csv.writer(stream)
        writer.writerow(['clip', 'youtube_seconds'] + [f'{a}{i}' for i in range(4)
                         for a in ('x', 'z')])
        peaks = csv.writer(raw)
        peaks.writerow(['half_second', 'rank', 'grid_x', 'grid_z', 'score'])
        for clip, start in enumerate(starts, 1):
            cap.set(cv.CAP_PROP_POS_FRAMES, start * 15)
            for i in range(start, start + 61):
                ok, img = cap.read()
                if not ok or img.shape[:2] != (720, 1280):
                    raise ValueError(f'Bad frame {i * 15}')
                warp, candidates = detect(img)
                for rank, candidate in enumerate(candidates, 1):
                    peaks.writerow([i, rank, *candidate])
                points = candidates[:4, :2].copy()
                writer.writerow([clip, offset + i / 2, *((points - ORIGIN) / SCALE).flat])
                if i - start in (0, 30, 60):
                    for x, y in points.astype(int):
                        cv.circle(warp, (x, y), 21, (0, 0, 255), 2)
                        cv.drawMarker(warp, (x, y), (0, 255, 255), markerSize=10)
                    cv.imwrite(str(out / f'clip{clip}_{i}.jpg'), warp)
                for _ in range(14):
                    cap.grab()
    cap.release()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('video', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--scan', action='store_true', help='Repeat the nine-minute visibility scan')
    args = parser.parse_args()
    extract(args.video, args.out, args.scan)
