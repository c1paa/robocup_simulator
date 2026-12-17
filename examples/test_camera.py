"""SC6 camera test: does the mirror camera find the ball, and how accurate is the ball distance?

Start the simulator (./run_simulator.sh), then:  python test_camera.py [out.json]

One robot visits 140 poses (grid of positions x 5 headings) while the ball rests on the field. At each
pose one camera frame is grabbed and the orange ball is searched with a plain colour threshold. The
ground truth (get_pose / get_ball_position) gives the true ball distance and bearing.
 * detection: ball found in the frame (>= 90 of 100 test frames required by SC6)
 * distance: the mirror maps ground distance to the radius r (pixels) from the mirror centre; a
   polynomial d(r) is fitted on 40 CALIBRATION frames and its error is reported on 100 separate TEST frames
   (SC6: <= 10 % mean relative error)
 * bearing: angle of the blob around the mirror centre vs the true bearing relative to the robot (info)
"""
import json
import math
import sys
import time

import numpy as np

from robot_hal import Simulator

W, H = 1536, 864
CX, CY = 768.0, 432.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def find_ball(f):
    r, g, b = f[..., 0].astype(int), f[..., 1].astype(int), f[..., 2].astype(int)
    m = (r > 180) & (g > 60) & (g < 170) & (b < 70) & (r - g > 60)
    n = int(m.sum())
    if n < 3:
        return None
    ys, xs = np.nonzero(m)
    return xs.mean(), ys.mean(), n


def goto(h, tx, tz, tyaw, timeout=8):
    t0 = time.time()
    while time.time() - t0 < timeout:
        p = h.get_pose()
        ex, ez, ey = tx - p[0], tz - p[2], wrap(tyaw - p[3])
        c, s = math.cos(p[3]), math.sin(p[3])
        # world error -> body frame (x forward = +x at yaw 0, +vy = +z)
        bx, bz = ex * c + ez * s, -ex * s + ez * c
        if math.hypot(ex, ez) < 0.04 and abs(ey) < 0.05:
            break
        h.send_velocity(max(-0.8, min(0.8, 2 * bx)), max(-0.8, min(0.8, 2 * bz)), max(-3, min(3, 3 * ey)))
        time.sleep(0.02)
    h.send_velocity(0, 0, 0)
    time.sleep(0.4)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "camera_stats.json"
    sim = Simulator.connect()
    h = sim.join("yellow_1")
    sim.start_game()
    time.sleep(1.5)
    poses = []
    for x in (-0.9, -0.6, -0.3, 0.3, 0.6, 0.9, 1.1):
        for z in (-0.6, -0.3, 0.0, 0.3, 0.6):
            if math.hypot(x, z) > 0.4:
                for yaw in (0.0, 1.3, 2.6, -1.3, -2.6):
                    poses.append((x, z, yaw))
    poses = poses[:140]
    rows = []
    for i, (x, z, yaw) in enumerate(poses):
        goto(h, x, z, yaw)
        f = h.get_camera_frame()
        p = h.get_pose()
        b = h.get_ball_position()
        if f is None or b is None:
            continue
        if abs(b[0]) > 1.0 or abs(b[2]) > 0.75:
            print(i, "ball near wall/goal, pose skipped", [round(v, 2) for v in b], flush=True)
            time.sleep(6.0)  # simulator returns an untouched ball to the centre after 5 s
            continue
        dist = math.hypot(b[0] - p[0], b[2] - p[2])
        bearing = wrap(math.atan2(b[2] - p[2], b[0] - p[0]) - p[3])
        det = find_ball(f)
        row = {"i": i, "dist": dist, "bearing": bearing, "found": det is not None}
        if det:
            dx, dy = det[0] - CX, det[1] - CY
            row.update(r=math.hypot(dx, dy), ang=math.atan2(dy, dx), n=det[2])
        rows.append(row)
        print(i, f"robot ({p[0]:.2f},{p[2]:.2f}) ball ({b[0]:.2f},{b[2]:.2f}) dist {dist:.2f} found {row['found']}" + (f" r={row['r']:.0f}px n={row['n']}" if det else ""), flush=True)
    h.close()
    json.dump(rows, open(out, "w"), indent=1)
    cal = [r for r in rows if r["found"]][:40]
    test = rows[40:140]
    found = [r for r in test if r["found"]]
    print(f"calibration frames with ball: {len(cal)}; test frames: {len(test)}, ball found in {len(found)}")
    if len(cal) >= 5 and found:
        co = np.polyfit([r["r"] for r in cal], [r["dist"] for r in cal], 2)
        err = [abs(np.polyval(co, r["r"]) - r["dist"]) / r["dist"] for r in found]
        print(f"distance error on test frames: mean {np.mean(err) * 100:.1f} %, median {np.median(err) * 100:.1f} %, "
              f"max {np.max(err) * 100:.1f} %; within 10 %: {sum(e <= 0.1 for e in err)}/{len(err)}")
        print("fit d(r) coefficients", co.tolist())


if __name__ == "__main__":
    main()
