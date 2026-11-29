#!/usr/bin/env python3
"""C++ SpeedEstimator와 Python 원본(vehicle_dynamics_monitor.dynamics_estimator)을 같은 사건열로 비교한다.

  python3 test/compare_estimator.py <vesc_can_odometry_host_test 경로> [<vehicle_dynamics_monitor 소스 폴더>]
"""
import importlib.util
import math
import os
import random
import subprocess
import sys


def load_python_estimator(source_dir):
    path = os.path.join(source_dir, 'vehicle_dynamics_monitor', 'dynamics_estimator.py')
    spec = importlib.util.spec_from_file_location('dynamics_estimator', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules['dynamics_estimator'] = module
    spec.loader.exec_module(module)
    return module


def events(seed=7, count=6000):
    rng = random.Random(seed)
    t, erpm, out = 100.0, 0.0, []
    for i in range(count):
        # ERPM 간격: 대부분 5~25 ms, 가끔 0.1 s 넘게 끊김, 가끔 같은 시각
        gap = rng.choice([0.005, 0.01, 0.0125, 0.02, 0.025]) if rng.random() > .02 else rng.uniform(.11, .4)
        if rng.random() < .01:
            gap = 0.0
        t += gap
        if i % 900 < 120:
            erpm = 0                                         # 정지 구간
        else:
            erpm = max(-30000, min(30000, erpm + rng.gauss(0, 400)))
        out.append(('erpm', int(round(erpm)), t))
        if rng.random() < .9:                                # IMU (가끔 끊김)
            out.append(('imu', rng.gauss(0, 1.5), t + rng.uniform(-0.004, 0.004)))
        out.append(('sample', None, t + rng.choice([0.0, 0.003, 0.05, 0.2])))
    return out


def main():
    binary = sys.argv[1]
    source = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(__file__), '..', '..', 'vehicle_dynamics_monitor')
    module = load_python_estimator(source)
    estimator = module.VehicleDynamicsEstimator()
    lines, expected = [], []
    for kind, value, t in events():
        if kind == 'erpm':
            estimator.update_erpm(value, t)
            lines.append('erpm %d %.17g' % (value, t))
        elif kind == 'imu':
            estimator.update_imu_yaw_rate(value, t)
            lines.append('imu %.17g %.17g' % (value, t))
        else:
            s = estimator.sample(t, 'imu')
            expected.append((int(s.valid), s.measured_erpm, s.raw_speed_mps, s.speed_mps, s.longitudinal_acceleration_mps2,
                             s.yaw_rate_radps, s.lateral_acceleration_mps2, s.motor_rpm, s.wheel_rpm))
            lines.append('sample %.17g' % t)
    result = subprocess.run([binary, 'replay'], input='\n'.join(lines) + '\n', capture_output=True, text=True, check=True)
    got = [tuple(float(v) for v in line.split()) for line in result.stdout.splitlines()]
    assert len(got) == len(expected), (len(got), len(expected))
    names = ('valid', 'erpm', 'raw_speed', 'speed', 'long_acc', 'yaw', 'lat_acc', 'motor_rpm', 'wheel_rpm')
    worst = [0.0] * len(names)
    for g, e in zip(got, expected):
        for i, (a, b) in enumerate(zip(g, e)):
            worst[i] = max(worst[i], abs(a - b))
    print('samples %d, max |C++ - Python|: %s' % (len(got), ', '.join('%s %.3g' % kv for kv in zip(names, worst))))
    ok = worst[0] == 0 and worst[1] == 0 and all(w <= 1e-9 for w in worst[2:])
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
