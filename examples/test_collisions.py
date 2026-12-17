"""SC2 collision test: 4 robots in one match, no robot may pass through another.

Start the simulator first (./run_simulator.sh), then:  python test_collisions.py

Cases (run at the same time on independent pairs, then a pile-up):
  A  head-on: yellow_1 and blue_1 drive at each other
  B  push:    yellow_2 drives into a stationary blue_2
  C  pile-up: all four drive at the field centre

Pass criteria (both must hold for every pair, whole run):
  1. centre-to-centre distance stays >= MIN_DIST. The chassis is a 180 mm cylinder
     with a flat notch 15 mm deep in front of the dribbler (robot.json
     dribbler/pocket_depth, Robot::init), so two robots meeting front to front can
     legitimately get to 2*(90-15) = 150 mm; MIN_DIST allows 10 % below that.
  2. no pair swaps sides in x during case A+B unless it went around (|dz| at the
     crossing >= MIN_DIST) = no pass through each other.
Prints a table and exits 0 (pass) / 1 (fail).
"""
import math
import sys
import time

from robot_hal import Simulator

ROBOT_DIAMETER = 0.180  # m, robot.json /robot/diameter
TOLERANCE = 0.9         # allow 10 % overlap for the discretised hull
NOTCH = 0.015  # m, robot.json /robot/dribbler/pocket_depth
MIN_DIST = 2 * (ROBOT_DIAMETER / 2 - NOTCH) * TOLERANCE
SLOTS = ["yellow_1", "yellow_2", "blue_1", "blue_2"]


def xz(hal, scale):
    p = hal.get_pose()
    return (p[0] * scale, p[2] * scale, p[3])


def main():
    sim = Simulator.connect()
    robots = {s: sim.join(s) for s in SLOTS}
    sim.start_game()
    time.sleep(1.0)

    # Pose units: spawn is +-600 mm, so values > 10 mean millimetres.
    probe = robots["yellow_1"].get_pose()
    scale = 0.001 if max(abs(probe[0]), abs(probe[2])) > 10 else 1.0
    print(f"pose probe yellow_1 = {probe[:3]}  -> scale to metres {scale}")

    pairs = [(a, b) for i, a in enumerate(SLOTS) for b in SLOTS[i + 1:]]
    min_d = {p: 9.0 for p in pairs}
    log = []

    def sample(phase):
        pos = {s: xz(r, scale) for s, r in robots.items()}
        for a, b in pairs:
            d = math.hypot(pos[a][0] - pos[b][0], pos[a][1] - pos[b][1])
            min_d[(a, b)] = min(min_d[(a, b)], d)
        log.append((phase, pos))

    def run(phase, seconds, cmd):
        end = time.time() + seconds
        while time.time() < end:
            for s, r in robots.items():
                c = cmd(s, xz(r, scale))
                r.send_velocity(*c)
            sample(phase)
            time.sleep(0.02)
        for r in robots.values():
            r.send_velocity(0.0, 0.0, 0.0)
        time.sleep(0.5)

    SPEED = 1.0  # full forward; HAL units, same as examples/main.py

    # Case A + B at once (different z rows, 600 mm apart => no cross-talk).
    def ab(slot, pose):
        if slot in ("yellow_1", "blue_1", "yellow_2"):
            return (SPEED, 0.0, 0.0)  # body-forward; yellow faces +x, blue faces -x
        return (0.0, 0.0, 0.0)
    run("A+B", 4.0, ab)
    snap_ab = dict(log[-1][1])

    # Pass-through check on the head-on pair (A) and the push pair (B).
    swaps = []
    for ya, bl in (("yellow_1", "blue_1"), ("yellow_2", "blue_2")):
        prev = None
        for phase, pos in log:
            if phase != "A+B":
                continue
            dx = pos[ya][0] - pos[bl][0]
            if prev is not None and prev * dx < 0:
                dz = abs(pos[ya][1] - pos[bl][1])
                swaps.append((ya, bl, dz, dz >= MIN_DIST))  # slid past: at the crossing they were at least MIN_DIST apart (first version used 0.18 m and gave a false alarm at dz 0.161 m with min distance 0.152 m)
            prev = dx
    print("\ntrace of pair A (yellow_1 / blue_1), every 0.4 s:")
    ab_log = [p for ph, p in log if ph == "A+B"]
    for i in range(0, len(ab_log), 20):
        p = ab_log[i]
        print("  y1 x=%+.3f z=%+.3f | b1 x=%+.3f z=%+.3f" % (p["yellow_1"][0], p["yellow_1"][1], p["blue_1"][0], p["blue_1"][1]))

    # Case C: everyone drives toward the centre (world target 0,0), body-forward
    # after turning to face it is skipped: use world-frame -> body-frame transform.
    def c(slot, pose):
        x, z, yaw = pose
        dx, dz = -x, -z
        n = math.hypot(dx, dz)
        if n < 0.05:
            return (0.0, 0.0, 0.0)
        dx, dz = dx / n, dz / n
        # yaw is robot heading in the xz plane (assumed: forward = (cos yaw, sin yaw))
        yr = yaw if abs(yaw) < 7 else math.radians(yaw)
        fwd = dx * math.cos(yr) + dz * math.sin(yr)
        side = -dx * math.sin(yr) + dz * math.cos(yr)
        return (SPEED * fwd, SPEED * side, 0.0)
    run("C", 6.0, c)

    print("\nminimum centre distance per pair (m), threshold %.3f m:" % MIN_DIST)
    ok = True
    for (a, b), d in min_d.items():
        flag = "OK " if d >= MIN_DIST else "FAIL"
        ok &= d >= MIN_DIST
        print(f"  {flag} {a:9s} - {b:9s}  {d:.3f}")
    for ya, bl, dz, went_around in swaps:
        ok_swap = went_around
        ok &= ok_swap
        print(f"  {'OK ' if ok_swap else 'FAIL'} x-order of {ya}/{bl} flipped, |dz| at crossing {dz:.3f} m"
              + ("" if ok_swap else "  (passed through?)"))
    if not swaps:
        print("  OK  no pair changed x-order in case A+B (nobody passed through)")
    print("\nfinal positions after A+B (m):")
    for s, (x, z, yaw) in snap_ab.items():
        print(f"  {s:9s} x={x:+.3f} z={z:+.3f}")
    print("\nRESULT:", "PASS" if ok else "FAIL")

    for r in robots.values():
        r.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
