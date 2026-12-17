"""SC8 match: a game algorithm (yellow) against a simple bot (blue), everything through SimRobotHAL.

Start the simulator first with the game started automatically:
    ROBOCUP_AUTOSTART=1 ./run_simulator.sh
then:   python play_match.py [seconds]
The simulator prints "[Score] ..." lines to its stdout; run_matches.sh collects them over 10 matches.

Yellow (algorithm), attacks +x:
  yellow_1  attacker: goes behind the ball on the line ball -> opponent goal, faces the goal, pushes the
            ball with the dribbler, fires the kicker (capacitor charged, 50 ms) when it is in the opponent
            half, roughly aligned with the goal and holds the ball.
  yellow_2  goalkeeper: stands in front of its own goal following the ball's z; if the ball comes within
            0.45 m of the goal line it goes and clears it.
Blue (simple bot), attacks -x: both robots drive straight at the ball with the dribbler on, no kicker.

Inputs: ground-truth pose and ball position from SimRobotHAL (get_pose, get_ball_position), the same HAL
a real robot would implement with its own sensors; the camera is not used here.
"""
import math
import sys
import time

from robot_hal import Simulator

SLOTS = ["yellow_1", "yellow_2", "blue_1", "blue_2"]
OPP_GOAL_X = {"yellow": +1.10, "blue": -1.10}
OWN_GOAL_X = {"yellow": -1.10, "blue": +1.10}
NEAR = 0.115


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def drive(h, pose, tx, tz, tyaw, vmax=0.8, k=2.0):
    x, z, yaw = pose[0], pose[2], pose[3]
    ex, ez = tx - x, tz - z
    c, s = math.cos(yaw), math.sin(yaw)
    # Positive yaw turns body +X toward world -Z. Invert this rotation.
    bx, bz = ex * c - ez * s, ex * s + ez * c
    d = math.hypot(bx, bz)
    sc = min(1.0, vmax / (k * d)) if d > 1e-6 else 1.0
    h.send_velocity(k * bx * sc, k * bz * sc, max(-3.0, min(3.0, 3.0 * wrap(tyaw - yaw))))


class Attacker:
    def __init__(self, h, team):
        self.h, self.team = h, team
        self.last_kick = -9.0
        self.kicking_until = 0.0
        h.open_capacitor()

    def step(self, pose, ball, now):
        h = self.h
        x, z, yaw = pose[0], pose[2], pose[3]
        bx, bz = ball[0], ball[2]
        gx = OPP_GOAL_X[self.team]
        ux, uz = gx - bx, 0.0 - bz
        n = math.hypot(ux, uz) or 1.0
        ux, uz = ux / n, uz / n
        goal_yaw = -math.atan2(uz, ux)
        h.dribble(1.0)
        v = h.get_capacitor_voltage() or 0.0
        if now < self.kicking_until:
            return
        h.close_kicker()
        if v >= 47.0:
            h.close_capacitor()
        elif now - self.last_kick > 0.5:
            h.open_capacitor()
        held = math.hypot(bx - x, bz - z) < NEAR + 0.01
        if held:
            # carry the ball straight at the goal, shoot from the opponent half
            side = 1.0 if self.team == "yellow" else -1.0
            aligned = abs(wrap(-math.atan2(0.0 - z, gx - x) - yaw)) < 0.25
            if side * x > 0.45 and abs(z) < 0.5 and aligned and v >= 45.0:
                h.open_kicker()
                self.kicking_until = now + 0.06
                self.last_kick = now
                return
            drive(h, pose, gx, 0.0, -math.atan2(0.0 - z, gx - x), vmax=0.7)
            return
        # not held: stage behind the ball on the ball->goal line, then run onto it
        sx, sz = bx - ux * 0.22, bz - uz * 0.22
        along = (bx - x) * ux + (bz - z) * uz
        lateral = abs(-(bx - x) * uz + (bz - z) * ux)
        if along > 0.0 and lateral < 0.07 and along < 0.5:
            drive(h, pose, bx + ux * 0.1, bz + uz * 0.1, goal_yaw, vmax=0.6)
        else:
            drive(h, pose, sx, sz, goal_yaw, vmax=0.9)


class Keeper:
    def __init__(self, h, team):
        self.h, self.team = h, team

    def step(self, pose, ball, now):
        h = self.h
        x, z = pose[0], pose[2]
        bx, bz = ball[0], ball[2]
        ox = OWN_GOAL_X[self.team]
        side = 1.0 if self.team == "yellow" else -1.0
        h.dribble(1.0)
        if abs(bx - ox) < 0.45 and abs(bz) < 0.5:
            drive(h, pose, bx, bz, -math.atan2(bz - z, bx - x), vmax=0.8)
        else:
            drive(h, pose, ox + side * 0.25, max(-0.25, min(0.25, bz * 0.5)), 0.0 if side > 0 else math.pi, vmax=0.8)


class SimpleBot:
    def __init__(self, h):
        self.h = h

    def step(self, pose, ball, now):
        self.h.dribble(1.0)
        drive(self.h, pose, ball[0], ball[2], -math.atan2(ball[2] - pose[2], ball[0] - pose[0]), vmax=0.8)


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    sim = Simulator.connect()
    hals = {}
    for s in SLOTS:
        hals[s] = sim.join(s)
        time.sleep(3.0)
    for h in hals.values():
        h.wait_for_start()
    bots = {
        "yellow_1": Attacker(hals["yellow_1"], "yellow"),
        "yellow_2": Keeper(hals["yellow_2"], "yellow"),
        "blue_1": SimpleBot(hals["blue_1"]),
        "blue_2": SimpleBot(hals["blue_2"]),
    }
    t0 = time.time()
    while time.time() - t0 < seconds:
        now = time.time() - t0
        ball = hals["yellow_1"].get_ball_position()
        if ball is None:
            continue
        for s in SLOTS:
            p = hals[s].get_pose()
            if p is not None:
                bots[s].step(p, ball, now)
        time.sleep(0.01)
    for h in hals.values():
        h.send_velocity(0, 0, 0)
        h.dribble(0)
        h.close()
    print("MATCH_DONE")


if __name__ == "__main__":
    main()
