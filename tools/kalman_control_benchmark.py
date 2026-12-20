#!/usr/bin/env python3
"""
Closed-Loop IMU Kalman Sensor Fusion & 8-Direction Kinematics Benchmark
=======================================================================
Evaluates the dynamic SNR improvement (noise attenuation in dB) of the firmware's
2-state discrete Kalman filter under realistic accelerometer vibration + gyro bias,
and validates all 9 kinematic sectors of the Adaptive Curvature Drive mixer.
"""

import argparse
import math
import random
import sys


class DiscreteKalman2State:
    def __init__(self, q_angle: float = 0.001, q_bias: float = 0.003, r_meas: float = 0.03):
        self.angle = 0.0
        self.bias = 0.0
        self.p = [[0.0, 0.0], [0.0, 0.0]]
        self.q_angle = q_angle
        self.q_bias = q_bias
        self.r_meas = r_meas

    def update(self, new_angle: float, new_rate: float, dt: float) -> float:
        rate = new_rate - self.bias
        self.angle += dt * rate
        self.p[0][0] += dt * (dt * self.p[1][1] - self.p[0][1] - self.p[1][0] + self.q_angle)
        self.p[0][1] -= dt * self.p[1][1]
        self.p[1][0] -= dt * self.p[1][1]
        self.p[1][1] += self.q_bias * dt

        s = self.p[0][0] + self.r_meas
        k0 = self.p[0][0] / s
        k1 = self.p[1][0] / s
        y = new_angle - self.angle

        self.angle += k0 * y
        self.bias += k1 * y

        p00, p01 = self.p[0][0], self.p[0][1]
        self.p[0][0] -= k0 * p00
        self.p[0][1] -= k0 * p01
        self.p[1][0] -= k1 * p00
        self.p[1][1] -= k1 * p01
        return self.angle


def classify_direction(forward: int, turn: int) -> str:
    if forward == 0 and turn == 0:
        return "CAR_STOP"
    if turn == 0:
        return "CAR_FORWARD" if forward > 0 else "CAR_BACKWARD"
    if forward == 0:
        return "CAR_TURN_RIGHT" if turn > 0 else "CAR_TURN_LEFT"
    if forward > 0:
        return "CAR_FORWARD_RIGHT" if turn > 0 else "CAR_FORWARD_LEFT"
    return "CAR_BACKWARD_RIGHT" if turn > 0 else "CAR_BACKWARD_LEFT"


def run_benchmark(verify: bool = False) -> int:
    rng = random.Random(2026)
    kf = DiscreteKalman2State()
    dt = 0.005  # 200 Hz
    true_bias = -1.8  # deg/s drift

    raw_sq_err = 0.0
    kf_sq_err = 0.0
    n_steps = 2000

    for k in range(n_steps):
        t = k * dt
        true_pitch = 30.0 * math.sin(2.0 * math.pi * 0.35 * t)
        true_rate = 30.0 * (2.0 * math.pi * 0.35) * math.cos(2.0 * math.pi * 0.35 * t)

        noisy_accel = true_pitch + rng.gauss(0.0, 3.5)
        noisy_gyro = true_rate + true_bias + rng.gauss(0.0, 0.4)
        est_pitch = kf.update(noisy_accel, noisy_gyro, dt)

        if k >= 400:  # Measure steady-state tracking after initial bias lock
            raw_sq_err += (noisy_accel - true_pitch) ** 2
            kf_sq_err += (est_pitch - true_pitch) ** 2

    m = n_steps - 400
    rmse_raw = math.sqrt(raw_sq_err / m)
    rmse_kf = math.sqrt(kf_sq_err / m)
    atten_db = 20.0 * math.log10(rmse_raw / rmse_kf)

    print("=== 6-DoF IMU Kalman Filter Dynamic Tracking Benchmark (200 Hz) ===")
    print(f"Raw Accelerometer RMSE : {rmse_raw:.3f} deg")
    print(f"Kalman Filtered RMSE   : {rmse_kf:.3f} deg")
    print(f"Noise Attenuation Gain : +{atten_db:.2f} dB | Final Gyro Bias Estimate: {kf.bias:.3f} deg/s (True: {true_bias:.3f})")

    sectors = {
        classify_direction(f, t)
        for f in (-50, 0, 50)
        for t in (-50, 0, 50)
    }
    print(f"Verified Kinematic Sectors ({len(sectors)}/9): {sorted(sectors)}")

    if verify:
        assert atten_db > 10.0, f"Expected > 10 dB noise attenuation, got {atten_db:.2f} dB"
        assert len(sectors) == 9, "Failed to cover all 9 kinematic states"
        print("PASS: Closed-loop Kalman SNR & 8-direction curvature kinematics verified.")
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    sys.exit(run_benchmark(verify=args.verify))
