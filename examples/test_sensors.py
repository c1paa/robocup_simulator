"""SC5 sensor test: IMU and lidar of a stationary robot compared with the configured datasheet values.

Start the simulator (./run_simulator.sh), then:  python test_sensors.py [out.json]

Reference numbers (docs/tasks/imu-sensor.md, lidar-sensor.md and robot.json): BNO055 fusion rate up to
100 Hz, roll/pitch ~1 deg, heading ~2.5 deg, gyro noise 0.3 deg/s (an estimate, not a datasheet value),
accel noise 0.03 m/s^2 (an estimate); LD06 10 Hz scan, ~450 points per scan, +-15 mm, 12 m max range,
1 % dropout in the model. Measures what a Python client actually receives, 15 s, robot stationary.
Also reports the rate at which NEW values arrive (the client side of the gRPC stream), which can be lower
than the sensor's own rate.
"""
import json
import math
import statistics as st
import sys
import time

import numpy as np

from robot_hal import Simulator


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "sensors_stats.json"
    sim = Simulator.connect()
    h = sim.join("yellow_1")
    sim.start_game()
    time.sleep(2.0)
    imu, scans = [], []
    last_i, last_s = None, None
    n_imu = n_scan = 0
    t0 = time.time()
    while time.time() - t0 < 15.0:
        o, g, a = h.get_imu_orientation(), h.get_imu_angular_velocity(), h.get_imu_acceleration()
        key = (o, g, a)
        if o is not None and key != last_i:
            imu.append((time.time() - t0, *o, *g, *a))
            last_i = key
        s = h.get_lidar_scan()
        if s is not None and (last_s is None or not np.array_equal(s, last_s)):
            scans.append((time.time() - t0, s))
            last_s = s
        time.sleep(0.002)
    T = 15.0
    res = {}
    I = np.array([r[1:] for r in imu])
    res["imu_new_values_per_s"] = len(imu) / T
    res["roll_std_deg"], res["pitch_std_deg"], res["yaw_std_deg"] = [float(np.degrees(np.std(I[:, k]))) for k in range(3)]
    res["gyro_std_deg_s"] = [float(np.degrees(np.std(I[:, 3 + k]))) for k in range(3)]
    res["accel_std_ms2"] = [float(np.std(I[:, 6 + k])) for k in range(3)]
    res["accel_mean_ms2"] = [float(np.mean(I[:, 6 + k])) for k in range(3)]
    res["lidar_scans_per_s"] = len(scans) / T
    pts = [len(s) for _, s in scans]
    res["lidar_points_per_scan_mean"] = float(np.mean(pts))
    n = min(pts)
    D = np.array([s[:n, 1] for _, s in scans])
    ang = scans[0][1][:n, 0]
    unit = 1.0 if np.nanmedian(D[D > 0]) < 30 else 0.001  # metres or millimetres
    D = D * unit
    valid = (D > 0.02) & (D < 12.0) & np.isfinite(D)
    res["lidar_dropout_fraction"] = float(1 - valid.mean())
    beam_std = [float(np.std(D[valid[:, k], k])) for k in range(n) if valid[:, k].sum() > 20]
    res["lidar_beam_std_mm_mean"] = float(np.mean(beam_std) * 1000)
    res["lidar_beam_std_mm_median"] = float(np.median(beam_std) * 1000)
    res["lidar_range_min_m"] = float(D[valid].min())
    res["lidar_range_max_m"] = float(D[valid].max())
    # opposite beams: the robot is stationary, front + back = distance between two walls
    k0 = int(np.argmin(np.abs(ang - 0.0)))
    k1 = int(np.argmin(np.abs(np.abs(ang) - math.pi)))
    res["lidar_front_back_sum_m"] = float(np.nanmean(D[:, k0][valid[:, k0]]) + np.nanmean(D[:, k1][valid[:, k1]]))
    res["lidar_angle_step_deg"] = float(np.degrees(np.median(np.diff(ang))))
    for k, v in res.items():
        print(k, v)
    json.dump(res, open(out, "w"), indent=1)
    h.close()


if __name__ == "__main__":
    main()
