"""Run caffeinate -di python3 examples/record_sc9.py OUT to record ten SC8 games."""
import argparse
import csv
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def record(path):
    sys.path.insert(0, str(ROOT / 'python'))
    from play_match import Simulator, SLOTS, Attacker, Keeper, SimpleBot
    sim = Simulator.connect()
    robots = []
    for slot in SLOTS:
        robots.append(sim.join(slot))
        time.sleep(3)
    for robot in robots:
        if not robot.wait_for_start(timeout=15):
            raise RuntimeError('Match did not start')
    bots = [Attacker(robots[0], 'yellow'), Keeper(robots[1], 'yellow'),
            SimpleBot(robots[2]), SimpleBot(robots[3])]
    with path.open('x') as stream:
        writer = csv.writer(stream)
        writer.writerow(['seconds'] + [s+'_'+a for s in ['ball', *SLOTS] for a in 'xz'])
        start = time.monotonic()
        while True:
            t = time.monotonic() - start
            ball = robots[0].get_ball_position()
            poses = [robot.get_pose() for robot in robots]
            if ball is not None and None not in poses:
                writer.writerow([t] + [v[i] for v in [ball, *poses] for i in (0, 2)])
                if t >= 60:
                    break
                for bot, pose in zip(bots, poses):
                    bot.step(pose, ball, t)
            time.sleep(.01)
    for robot in robots:
        robot.send_velocity(0, 0, 0)
        robot.dribble(0)
        robot.close()


def run(out, first=1, count=10):
    out.mkdir(exist_ok=True, parents=True)
    for i in range(first, first + count):
        path = out / f'game{i:02}.csv'
        if path.exists():
            raise FileExistsError(path)
        with socket.socket() as sock:
            if sock.connect_ex(('127.0.0.1', 50051)) == 0:
                raise RuntimeError('Simulator already running')
        with path.with_suffix('.log').open('x') as log:
            proc = subprocess.Popen(['./run_simulator.sh'], cwd=ROOT, stdout=log,
                                    stderr=subprocess.STDOUT, env=dict(os.environ,
                                    ROBOCUP_HEADLESS='1', ROBOCUP_AUTOSTART='1', ROBOCUP_PERF='1'))
            try:
                time.sleep(4)
                if proc.poll() is not None:
                    raise RuntimeError('Simulator exited, check log')
                subprocess.run([sys.executable, '-B', __file__, str(path), '--child'],
                               check=True, timeout=130)
                print('Finished', path, flush=True)
            finally:
                proc.terminate()
                try:
                    proc.wait(5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--first', type=int, default=1)
    parser.add_argument('--count', type=int, default=10)
    parser.add_argument('--child', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.child:
        record(args.out)
    else:
        run(args.out, args.first, args.count)
