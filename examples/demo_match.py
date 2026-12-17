"""Demo match: 4 simple scripted robots play 2 v 2 and the script collects match statistics.

Start the simulator first, with the game started automatically once all 4 robots joined:
    ROBOCUP_AUTOSTART=1 ./run_simulator.sh
then:   python demo_match.py [seconds] [stats.json]

The bot is deliberately primitive and uses GROUND-TRUTH ball and robot positions from the simulator
(not the camera): every robot drives to a point behind the ball and then pushes it toward the
opponent goal with the dribbler on. It exists to exercise the simulator and produce statistics, not
as the SC8 game algorithm.

Statistics (printed and saved as JSON): goals seen (ball crossing a goal line), distance driven per
robot, share of time each robot is near the ball ("possession" proxy: centre distance < 115 mm),
ball speed (mean/max), robot-robot contacts (centre distance < 170 mm), minimum robot-robot distance.
"""
import json
import math
import sys
import time

from robot_hal import Simulator

SLOTS = ["yellow_1", "yellow_2", "blue_1", "blue_2"]
TEAM = {"yellow_1": "yellow", "yellow_2": "yellow", "blue_1": "blue", "blue_2": "blue"}
GOAL_X = {"yellow": +1.215, "blue": -1.215}  # yellow attacks +x, blue attacks -x
GOAL_LINE = 1.095       # m, goal line = edge of the playing area (field 2430 - 2 * 120 mm, half)
GOAL_HALF_WIDTH = 0.30  # m
SPEED = 0.8             # HAL velocity units, like examples/main.py
NEAR = 0.115            # m, robot centre to ball centre: ball is in the dribbler
CONTACT = 0.170         # m, robot centre to robot centre


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    out = sys.argv[2] if len(sys.argv) > 2 else "match_stats.json"

    sim = Simulator.connect()
    robots = {s: sim.join(s) for s in SLOTS}
    for r in robots.values():
        r.wait_for_start()

    # Learn the yaw convention: drive body-forward briefly and compare the motion with the reported yaw.
    p0 = {s: robots[s].get_pose() for s in SLOTS}
    for s in SLOTS:
        robots[s].send_velocity(0.5, 0.0, 0.0)
    time.sleep(0.5)
    sign = {}
    for s in SLOTS:
        p1 = robots[s].get_pose()
        ang = math.atan2(p1[2] - p0[s][2], p1[0] - p0[s][0])
        yaw = p1[3] if abs(p1[3]) < 7 else math.radians(p1[3])
        sign[s] = 1.0 if abs(wrap(ang - yaw)) <= abs(wrap(ang + yaw)) else -1.0
    # ...and the sign of the lateral command vy (is +vy along (-sin yaw, cos yaw) in the xz plane?)
    for s in SLOTS:
        robots[s].send_velocity(0.0, 0.0, 0.0)
    time.sleep(0.3)
    p0 = {s: robots[s].get_pose() for s in SLOTS}
    for s in SLOTS:
        robots[s].send_velocity(0.0, 0.5, 0.0)
    time.sleep(0.5)
    side_sign = {}
    for s in SLOTS:
        p1 = robots[s].get_pose()
        yaw = sign[s] * (p1[3] if abs(p1[3]) < 7 else math.radians(p1[3]))
        mx, mz = p1[0] - p0[s][0], p1[2] - p0[s][2]
        side_sign[s] = 1.0 if (-mx * math.sin(yaw) + mz * math.cos(yaw)) >= 0 else -1.0
    print("yaw sign per robot:", sign, " vy sign:", side_sign)

    stats = {
        "seconds": seconds, "goals": {"yellow": 0, "blue": 0}, "goal_events": [],
        "distance_m": {s: 0.0 for s in SLOTS}, "near_ball_s": {s: 0.0 for s in SLOTS},
        "contact_s": 0.0, "min_robot_dist_m": 9.0, "ball_speeds": [], "samples": 0,
    }
    last = {s: robots[s].get_pose() for s in SLOTS}
    last_ball = robots["yellow_1"].get_ball_position()
    in_goal = False
    t_start = time.time()
    t_prev = t_start
    while time.time() - t_start < seconds:
        now = time.time()
        dt = now - t_prev
        t_prev = now
        ball = robots["yellow_1"].get_ball_position()
        bx, bz = ball[0], ball[2]
        poses = {s: robots[s].get_pose() for s in SLOTS}

        for s in SLOTS:
            x, z = poses[s][0], poses[s][2]
            yaw = sign[s] * (poses[s][3] if abs(poses[s][3]) < 7 else math.radians(poses[s][3]))
            gx = GOAL_X[TEAM[s]]
            ux, uz = gx - bx, 0.0 - bz
            n = math.hypot(ux, uz) or 1.0
            ux, uz = ux / n, uz / n
            # target: staging point behind the ball, or the ball itself when already behind it
            rx, rz = bx - x, bz - z
            along = rx * ux + rz * uz
            lateral = abs(-rx * uz + rz * ux)
            if along > 0.02 and lateral < 0.08:
                tx, tz = bx + ux * 0.15, bz + uz * 0.15
            else:
                tx, tz = bx - ux * 0.25, bz - uz * 0.25
            dx, dz = tx - x, tz - z
            d = math.hypot(dx, dz) or 1.0
            dx, dz = dx / d, dz / d
            fwd = dx * math.cos(yaw) + dz * math.sin(yaw)
            side = -dx * math.sin(yaw) + dz * math.cos(yaw)
            face = math.atan2(bz - z, bx - x)
            omega = max(-2.0, min(2.0, 3.0 * wrap(face - yaw)))
            k = min(1.0, d / 0.3)
            robots[s].send_velocity(SPEED * k * fwd, SPEED * k * side * side_sign[s], omega)
            robots[s].dribble(1.0)

            stats["distance_m"][s] += math.hypot(x - last[s][0], z - last[s][2])
            if math.hypot(bx - x, bz - z) < NEAR:
                stats["near_ball_s"][s] += dt
        last = poses

        for i, a in enumerate(SLOTS):
            for b in SLOTS[i + 1:]:
                dd = math.hypot(poses[a][0] - poses[b][0], poses[a][2] - poses[b][2])
                stats["min_robot_dist_m"] = min(stats["min_robot_dist_m"], dd)
                if dd < CONTACT:
                    stats["contact_s"] += dt

        if last_ball is not None and dt > 0:
            jump = math.hypot(bx - last_ball[0], bz - last_ball[2])
            if jump < 0.4:  # a larger jump in one sample is the simulator moving the ball (reset after 5 s), not motion
                stats["ball_speeds"].append(jump / dt)
            else:
                stats["ball_teleports"] = stats.get("ball_teleports", 0) + 1
        last_ball = ball

        crossed = abs(bx) > GOAL_LINE and abs(bz) < GOAL_HALF_WIDTH
        if crossed and not in_goal:
            scorer = "yellow" if bx > 0 else "blue"
            stats["goals"][scorer] += 1
            stats["goal_events"].append({"t": round(now - t_start, 1), "team": scorer})
        in_goal = crossed
        stats["samples"] += 1
        time.sleep(0.02)

    for r in robots.values():
        r.send_velocity(0.0, 0.0, 0.0)
        r.dribble(0.0)
    sp = stats.pop("ball_speeds")
    stats["ball_speed_mean_ms"] = sum(sp) / len(sp) if sp else 0.0
    stats["ball_speed_max_ms"] = max(sp) if sp else 0.0
    stats["loop_hz"] = stats["samples"] / seconds
    json.dump(stats, open(out, "w"), indent=2)
    print(json.dumps(stats, indent=2))
    for r in robots.values():
        r.close()


if __name__ == "__main__":
    main()
