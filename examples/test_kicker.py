"""SC4 kicker test: repeatability of the kick (ball speed, roll distance) at two charge levels.

Start the simulator (./run_simulator.sh), then:  python test_kicker.py [trials] [out.json]

One robot (yellow_1), ground-truth ball position. Each trial: the ball is in the dribbler (else the robot gets behind it, dribbler on, charges the
capacitor to the target voltage, closes the charge switch, fires the kicker for 50 ms and the script
records the peak ball speed (0.05 s window, 0.8 s after the kick). Roll distance is not measured:
the ball reaches the goal back wall (x = +-1.2 m) and bounces back within 1 s. This shows STABILITY (mean, spread) of the simulated kick.
There is no reference measurement of a real kicker, so it says nothing about accuracy.
"""
import json
import math
import statistics as st
import sys
import time

from robot_hal import Simulator


def pose(h):
    p = h.get_pose()
    return p[0], p[2], p[3]


def ball(h):
    b = h.get_ball_position()
    return b[0], b[2]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def approach(h, volts):
    """Get behind the ball facing +x, drive onto it with the dribbler, charge. Returns True if ball captured."""
    h.dribble(1.0)
    h.open_capacitor()
    t0 = time.time()
    stage = 0
    x, z, yaw = pose(h)
    if math.hypot(ball(h)[0] - x, ball(h)[1] - z) < 0.125 and abs(wrap(yaw)) < 0.1:
        stage = 2  # ball already held in the dribbler, facing +x: do not move (reversing would carry the ball away)
    while time.time() - t0 < 25:
        x, z, yaw = pose(h)
        bx, bz = ball(h)
        if stage == 2:
            break
        if stage == 0:
            tx, tz = bx - 0.35, bz
            ex, ez = tx - x, tz - z
            h.send_velocity(max(-0.6, min(0.6, 2 * ex)), max(-0.6, min(0.6, 2 * ez)), 2.5 * wrap(0 - yaw))
            if math.hypot(ex, ez) < 0.03 and abs(wrap(yaw)) < 0.05:
                stage = 1
        else:
            h.send_velocity(0.35, max(-0.3, min(0.3, 2 * (bz - z))), 2.5 * wrap(0 - yaw))
            if math.hypot(bx - x, bz - z) < 0.115:
                h.send_velocity(0, 0, 0)
                time.sleep(0.4)
                if math.hypot(ball(h)[0] - pose(h)[0], ball(h)[1] - pose(h)[1]) < 0.125:
                    break
                stage = 0
        if h.get_capacitor_voltage() is not None and h.get_capacitor_voltage() >= volts:
            h.close_capacitor()
        time.sleep(0.02)
    else:
        return False
    while h.get_capacitor_voltage() < volts and time.time() - t0 < 40:
        time.sleep(0.05)
    h.close_capacitor()
    return True


def kick(h):
    x0, z0, _ = pose(h)
    b0 = ball(h)
    v_ok = h.get_capacitor_voltage()
    gap = math.hypot(b0[0] - x0, b0[1] - z0)
    h.open_kicker()
    t0 = time.time()
    time.sleep(0.05)
    h.close_kicker()
    hist = []
    while time.time() - t0 < 0.8:
        hist.append((time.time() - t0, *ball(h)))
        time.sleep(0.01)
    peak = 0.0
    for i in range(len(hist)):
        j = i + 1
        while j < len(hist) and hist[j][0] - hist[i][0] < 0.05:
            j += 1
        if j < len(hist):
            peak = max(peak, math.hypot(hist[j][1] - hist[i][1], hist[j][2] - hist[i][2]) / (hist[j][0] - hist[i][0]))
    return v_ok, peak, gap


def main():
    trials = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    out = sys.argv[2] if len(sys.argv) > 2 else "kicker_stats.json"
    sim = Simulator.connect()
    h = sim.join("yellow_1")
    sim.start_game()
    time.sleep(1.0)
    res = {}
    for volts in (48.0, 24.0):
        rows = []
        for i in range(trials):
            h.send_velocity(0, 0, 0)
            time.sleep(2.0)
            if not approach(h, volts):
                print(f"{volts:.0f} V trial {i + 1}: could not capture the ball, skipped")
                continue
            v, peak, gap = kick(h)
            print(f"{volts:.0f} V trial {i + 1}: charged {v:.1f} V, peak ball speed {peak:.2f} m/s (ball-robot centre distance at kick {gap * 1000:.0f} mm)")
            rows.append({"volts": v, "peak": peak, "gap_mm": gap * 1000})
        if rows:
            pk = [r["peak"] for r in rows]
            print(f"== {volts:.0f} V: n={len(rows)} speed mean {st.mean(pk):.2f} sd {st.pstdev(pk):.2f} "
                  f"(cv {st.pstdev(pk) / st.mean(pk) * 100:.1f} %), min {min(pk):.2f} max {max(pk):.2f}")
        res[str(volts)] = rows
    json.dump(res, open(out, "w"), indent=2)
    h.dribble(0)
    h.close()


if __name__ == "__main__":
    main()
