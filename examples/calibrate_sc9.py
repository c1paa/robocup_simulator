"""Measure the body axes and drive() target error at non-axial headings."""
import csv
import math
from pathlib import Path
import socket
import subprocess
import sys
import os
import time

from record_sc9 import ROOT

sys.path.insert(0, str(ROOT / 'python'))
from play_match import Simulator, SLOTS, drive, wrap


def measure(path):
    sim = Simulator.connect()
    bots = []
    for slot in SLOTS:
        bots.append(sim.join(slot))
        time.sleep(1)
    for bot in bots:
        if not bot.wait_for_start(timeout=10):
            raise RuntimeError('No autostart')

    def poses():
        return [(p[0], p[2], p[3]) for p in (b.get_pose() for b in bots)]

    def stop():
        for bot in bots:
            bot.send_velocity(0, 0, 0)
        time.sleep(.65)

    with path.open('x') as f:
        writer = csv.writer(f)
        writer.writerow(['trial', 'slot', 'x0', 'z0', 'yaw0', 'x1', 'z1', 'yaw1',
                         'dx', 'dz', 'error_plus_rad', 'error_minus_rad',
                         'target_before_m', 'target_after_m'])
        for name, cmd, duration in [('turn', (0, 0, 1.65), .72),
                                    ('forward', (.32, 0, 0), .37),
                                    ('side', (0, .32, 0), .37),
                                    ('drive', None, .45)]:
            start = poses()
            targets = [(x - math.copysign(.28, x), z, yaw) for x, z, yaw in start]
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                for bot, target in zip(bots, targets):
                    if cmd:
                        bot.send_velocity(*cmd)
                    else:
                        drive(bot, bot.get_pose(), *target)
                time.sleep(.01)
            stop()
            for slot, p, q, target in zip(SLOTS, start, poses(), targets):
                dx, dz = q[0] - p[0], q[1] - p[1]
                extra = ['', '', '', '']
                angle = math.atan2(dz, dx)
                if name == 'forward':
                    extra[:2] = [abs(wrap(angle - p[2])), abs(wrap(angle + p[2]))]
                elif name == 'side':
                    # Compare the two lateral signs under the measured yaw convention.
                    expected = math.pi / 2 - p[2]
                    extra[:2] = [abs(wrap(angle - expected)), abs(wrap(angle - expected - math.pi))]
                elif name == 'drive':
                    extra[2:] = [math.dist(r[:2], target[:2]) for r in (p, q)]
                writer.writerow([name, slot, *p, *q, dx, dz, *extra])
    for bot in bots:
        bot.close()


if __name__ == '__main__':
    path = Path(sys.argv[1])
    if '--client' in sys.argv:
        measure(path)
    else:
        with socket.socket() as sock:
            if sock.connect_ex(('127.0.0.1', 50051)) == 0:
                raise RuntimeError('Port already occupied')
        with path.with_suffix('.log').open('x') as log:
            proc = subprocess.Popen(['./run_simulator.sh'], cwd=ROOT, stdout=log,
                                    stderr=subprocess.STDOUT, env=dict(os.environ,
                                    ROBOCUP_HEADLESS='1', ROBOCUP_AUTOSTART='1'))
            try:
                time.sleep(3)
                if proc.poll() is not None:
                    raise RuntimeError('Simulator exited')
                subprocess.run([sys.executable, '-B', __file__, path, '--client'],
                               timeout=55, check=True)
            finally:
                proc.terminate()
                proc.wait(timeout=8)
