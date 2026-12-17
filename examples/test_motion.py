"""SC3 motion test: commanded vs measured speed of one robot (ground-truth pose).

Start the simulator (./run_simulator.sh), then:  python test_motion.py

For each commanded forward speed, the robot drives 0.8 s starting 0.3 m before the centre (alternating +x / -x), speed is measured from ground-truth pose between 0.3 s and 0.8 s (steady state), 5
repeats. Same for rotation (omega) and lateral speed (vy). Also the 63 % rise time of vx.
Reference ("expected") value: the command itself (units m/s, rad/s) and the motor limit
max_linear_speed = 1.885 m/s from robot.json (750 rpm, a store-listing value, no maker datasheet).
This checks the simulator against its own configuration, not against a real robot.
"""
import json
import math
import statistics as st
import sys
import time

from robot_hal import Simulator

REPEATS = 5


def pose(h):
    p = h.get_pose()
    return p[0], p[2], p[3]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def goto(h, tx, tz):
    """Drive back to (tx, tz) at low speed (yaw is kept near 0 by the linear/lateral runs)."""
    for _ in range(300):
        x, z, yaw = pose(h)
        ex, ez = tx - x, tz - z
        if math.hypot(ex, ez) < 0.03:
            break
        h.send_velocity(max(-0.4, min(0.4, 2 * ex)), max(-0.4, min(0.4, 2 * ez)), 2.0 * wrap(0 - yaw))
        time.sleep(0.02)
    h.send_velocity(0, 0, 0)
    time.sleep(0.5)


def run(h, vx, vy, om, direction):
    """One 0.8 s run started from the far side so the robot stays on the field.
    Returns (speed_xy, omega_meas, t63). Speed is measured 0.3-0.8 s (steady state)."""
    if om:
        h.send_velocity(0, 0, 0)
        time.sleep(0.6)
    else:
        goto(h, -0.5 * direction * (vx / max(vx, vy, 1e-9)) * (0.6 if vx or vy else 0),
             -0.5 * direction * (vy / max(vx, vy, 1e-9)) * (0.6 if vx or vy else 0))
    h.send_velocity(direction * vx, direction * vy, direction * om)
    t0 = time.time()
    samples = []
    yaw_acc, last_yaw = 0.0, pose(h)[2]
    while time.time() - t0 < 0.8:
        x, z, yaw = pose(h)
        yaw_acc += wrap(yaw - last_yaw)
        last_yaw = yaw
        samples.append((time.time() - t0, x, z, yaw_acc))
        time.sleep(0.01)
    h.send_velocity(0, 0, 0)
    a = [q for q in samples if q[0] >= 0.3]
    dt = a[-1][0] - a[0][0]
    sp = math.hypot(a[-1][1] - a[0][1], a[-1][2] - a[0][2]) / dt
    omg = (a[-1][3] - a[0][3]) / dt
    t63 = None
    if vx and not vy:
        for i in range(5, len(samples)):
            d = math.hypot(samples[i][1] - samples[i - 5][1], samples[i][2] - samples[i - 5][2])
            if d / (samples[i][0] - samples[i - 5][0]) >= 0.63 * sp:
                t63 = samples[i][0]
                break
    return sp, omg, t63


def main():
    sim = Simulator.connect()
    h = sim.join("yellow_1")
    sim.start_game()
    time.sleep(1.0)
    out = {"linear": [], "lateral": [], "angular": []}
    print("--- forward speed (m/s)")
    for cmd in (0.3, 0.6, 1.0, 1.5):
        m = [run(h, cmd, 0, 0, 1 if i % 2 == 0 else -1)[0] for i in range(REPEATS)]
        mean, sd = st.mean(m), st.pstdev(m)
        err = (mean - cmd) / cmd * 100
        print(f"cmd {cmd:4.2f}  measured {mean:.3f} +- {sd:.3f}  error {err:+.1f} %")
        out["linear"].append({"cmd": cmd, "mean": mean, "sd": sd, "err_pct": err})
    print("--- lateral speed (m/s)")
    for cmd in (0.5, 1.0):
        m = [run(h, 0, cmd, 0, 1 if i % 2 == 0 else -1)[0] for i in range(REPEATS)]
        mean, sd = st.mean(m), st.pstdev(m)
        err = (mean - cmd) / cmd * 100
        print(f"cmd {cmd:4.2f}  measured {mean:.3f} +- {sd:.3f}  error {err:+.1f} %")
        out["lateral"].append({"cmd": cmd, "mean": mean, "sd": sd, "err_pct": err})
    print("--- yaw rate (rad/s)")
    for cmd in (2.0, 5.0, 10.0):
        m = [abs(run(h, 0, 0, cmd, 1 if i % 2 == 0 else -1)[1]) for i in range(REPEATS)]
        mean, sd = st.mean(m), st.pstdev(m)
        err = (mean - cmd) / cmd * 100
        print(f"cmd {cmd:4.1f}  measured {mean:.3f} +- {sd:.3f}  error {err:+.1f} %")
        out["angular"].append({"cmd": cmd, "mean": mean, "sd": sd, "err_pct": err})
    t = [run(h, 1.0, 0, 0, 1 if i % 2 == 0 else -1)[2] for i in range(REPEATS)]
    t = [x for x in t if x]
    if t:
        print(f"--- rise time to 63 % of 1.0 m/s: {st.mean(t)*1000:.0f} ms (config time_constant 50 ms)")
        out["t63_ms"] = st.mean(t) * 1000
    json.dump(out, open(sys.argv[1] if len(sys.argv) > 1 else "motion_stats.json", "w"), indent=2)
    h.send_velocity(0, 0, 0)
    h.close()


if __name__ == "__main__":
    main()
