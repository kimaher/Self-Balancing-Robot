"""
Discrete LQR on the linearised plant, mapped to cascaded PID gains (needs scipy).

With target speed 0 the cascade is full-state feedback:
    duty = angle_kp*theta + angle_kd*theta_rate
           + angle_kp*speed_kp * v + angle_kp*speed_ki * x
so angle_kp = kth, angle_kd = kw, speed_kp = kv/kth, speed_ki = kx/kth.
Ignores the slower outer loop, the speed filter and the motor delay, so this is only
a starting point: the gains in config.h were tuned further.
"""

import math
from dataclasses import replace

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from physics import RobotParams, RobotPhysics

DT = 0.005  # control period (must match config::DT)


def linearise(physics):
    """Numerically linearise  d/dt [x, v, theta, theta_rate] = A s + B duty
    around standing still and upright. Leaves out friction, which has no
    straight-line version (it flips direction at standstill), and the extra push at
    small duties, which would make b look almost twice as big as it is for larger moves."""
    physics = RobotPhysics(replace(physics.p, dry_friction=0.0, rolling_resistance=0.0,
                                   small_duty_boost=0.0))

    def f(s, duty):
        _x, v, th, thd = s
        acc, th_acc = physics.accelerations(v, th, thd, duty, 0.0)
        return np.array([v, acc, thd, th_acc])

    eps, s0 = 1e-6, np.zeros(4)
    A = np.column_stack([(f(s0 + eps * e, 0) - f(s0 - eps * e, 0)) / (2 * eps)
                         for e in np.eye(4)])
    B = ((f(s0, eps) - f(s0, -eps)) / (2 * eps)).reshape(4, 1)
    return A, B


def main():
    A, B = linearise(RobotPhysics(RobotParams()))
    print("Open-loop poles:", np.round(np.linalg.eigvals(A), 2),
          "\n  (one positive pole = unstable: it falls over by itself)\n")

    # Discretise for the 200 Hz loop (zero-order hold).
    M = expm(np.block([[A, B], [np.zeros((1, 5))]]) * DT)
    Ad, Bd = M[:4, :4], M[:4, 4:]

    # Weights: position, speed, angle, angle rate | motor effort
    Q = np.diag([5.0, 1.0, 800.0, 0.0])
    R = np.array([[5.0]])
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = -np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad).ravel()
    kx, kv, kth, kw = K
    deg = math.pi / 180  # gains per radian -> per degree

    print("Cascaded PID equivalent:")
    print(f"  angle kp = {kth * deg:.3f}  duty/deg")
    print(f"  angle kd = {kw * deg:.4f} duty/(deg/s)")
    print(f"  speed kp = {kv / (kth * deg):.1f}  deg/(m/s)")
    print(f"  speed ki = {kx / (kth * deg):.1f}  deg/m")


if __name__ == "__main__":
    main()
