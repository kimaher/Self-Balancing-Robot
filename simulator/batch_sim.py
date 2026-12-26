"""
Fast batched rollouts (firmware/sim/batch_sim.cpp) plus the plant helpers the
gain-network scripts share: payloads, (a, b), and the LQR design.
"""

import ctypes
import math
import os
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace

import numpy as np
from scipy.linalg import expm, solve_discrete_are

import build
from lqr_design import DT, linearise
from physics import NoiseParams, RobotParams, RobotPhysics

# Field orders mirror the structs in batch_sim.cpp.
PLANT_FIELDS = ("body_mass", "wheel_mass", "wheel_radius", "com_height", "body_inertia",
                "wheel_inertia", "rotor_inertia", "stall_torque", "no_load_speed", "friction", "imu_height",
                "push_height", "imu_mount_offset_deg", "accel_noise_g", "gyro_noise_dps",
                "gyro_bias_max_dps", "gyro_bias_walk_dps", "delay_fraction", "coulomb_torque",
                "motor_lag", "imu_lag")
SCENARIO_FIELDS = ("seed", "initial_tilt_deg", "push1_time", "push1_force", "push2_time",
                   "push2_force", "push_duration", "duration", "target_speed")
GAIN_FIELDS = ("angle_kp", "angle_kd", "speed_kp", "speed_ki")
RESULT_FIELDS = ("x2", "v2", "theta2", "duty2", "fell", "max_tilt_deg", "quiet_tilt_rms_deg",
                 "chatter", "final_x", "final_v", "survived")

_lib = None
_pool = ThreadPoolExecutor(os.cpu_count())
_dp = ctypes.POINTER(ctypes.c_double)


def _library():
    global _lib
    if _lib is None:
        if build.needs_rebuild("batch_sim"):
            build.build("batch_sim")
        _lib = ctypes.CDLL(str(build.library_path("batch_sim")))
        _lib.batch_run.argtypes = [ctypes.c_int32, ctypes.c_int32, _dp, _dp, _dp, _dp]
        _lib.batch_trace.argtypes = [_dp, _dp, _dp, _dp, _dp, ctypes.c_int32]
        _lib.batch_run.restype = None
        _lib.batch_trace.restype = None
    return _lib


def _as_rows(array, width):
    array = np.ascontiguousarray(array, dtype=np.float64)
    assert array.ndim == 2 and array.shape[1] == width, array.shape
    return array


def _pointer(array):
    """Where the array's numbers are in memory, which is what C++ needs."""
    return array.ctypes.data_as(_dp)


def run(plants, scenarios, gains):
    """One rollout per row; returns {field: array}."""
    lib = _library()
    plants = _as_rows(plants, len(PLANT_FIELDS))
    scenarios = _as_rows(scenarios, len(SCENARIO_FIELDS))
    gains = _as_rows(gains, len(GAIN_FIELDS))
    n = len(plants)
    assert len(scenarios) == n and len(gains) == n
    results = np.zeros((n, len(RESULT_FIELDS)))      # C++ fills this in

    # Split the rows into chunks and give each to a worker thread. Python can
    # run other threads while C++ is working, so this uses every CPU core.
    cores = os.cpu_count() or 1
    chunk = max(1, math.ceil(n / (8 * cores)))
    jobs = []
    for begin in range(0, n, chunk):
        end = min(begin + chunk, n)
        jobs.append(_pool.submit(lib.batch_run, begin, end, _pointer(plants), _pointer(scenarios),
                                 _pointer(gains), _pointer(results)))
    for job in jobs:
        job.result()   # wait until it is finished

    columns = {}
    for i, name in enumerate(RESULT_FIELDS):
        columns[name] = results[:, i]
    return columns


def trace(plant, scenario, gains):
    """Per-tick [x, v, theta, theta_rate, duty] of one rollout."""
    lib = _library()
    plant = np.ascontiguousarray(plant, dtype=np.float64)
    scenario = np.ascontiguousarray(scenario, dtype=np.float64)
    gains = np.ascontiguousarray(gains, dtype=np.float64)

    duration = scenario[SCENARIO_FIELDS.index("duration")]
    ticks = int(round(duration / DT))
    rows = np.full((ticks, 5), np.nan)       # C++ fills these in
    result = np.zeros(len(RESULT_FIELDS))
    lib.batch_trace(_pointer(plant), _pointer(scenario), _pointer(gains),
                    _pointer(result), _pointer(rows), ticks)
    return rows


# ---- Plants ----------------------------------------------------------------

def add_payload(params: RobotParams, mass, height):
    """Robot with a payload of `mass` [kg] and `height` [m] standing on top
    (uniform, so its CoM is height/2 above the deck)."""
    body_mass = params.body_mass
    body_com = params.com_height
    payload_com = params.body_height + height / 2

    # Combined centre of mass: average of the two, weighted by mass.
    total_mass = body_mass + mass
    total_com = (body_mass * body_com + mass * payload_com) / total_mass

    # Combined inertia: each part's own, plus mass * (distance to new CoM)^2.
    body_inertia = params.body_inertia + body_mass * (total_com - body_com) ** 2
    payload_inertia = mass * height ** 2 / 12 + mass * (payload_com - total_com) ** 2

    return replace(params, body_mass=total_mass, com_height=total_com,
                   body_inertia=body_inertia + payload_inertia)


def plant_row(params: RobotParams, noise: NoiseParams = NoiseParams(), **extras):
    """All settings of one robot as a list, in PLANT_FIELDS order for C++.
    extras: effects physics.py leaves out (last fields of PLANT_FIELDS), default 0."""
    for name in extras:
        assert name in PLANT_FIELDS, f"unknown setting: {name}"

    row = []
    for name in PLANT_FIELDS:
        if name in extras:
            row.append(extras[name])
        elif hasattr(params, name):      # a robot setting, e.g. body_mass
            row.append(getattr(params, name))
        elif hasattr(noise, name):       # a sensor setting, e.g. gyro_noise_dps
            row.append(getattr(noise, name))
        else:                            # an extra that wasn't given: switched off
            row.append(0.0)
    return row


def plant_ab(params: RobotParams):
    """(a, b) of  theta_ddot ~= a*theta + b*duty  at standstill, SI units
    (rad/s^2 per rad, rad/s^2 per unit duty; b < 0)."""
    A, B = linearise(RobotPhysics(params))
    return A[3, 2], B[3, 0] # (change in theta_ddot per rad of tilt, change in theta_ddot per unit duty)


# ---- LQR -------------------------------------------------------------------

LQR_WEIGHTS = (5.0, 1.0, 800.0, 0.0, 5.0)  # x, v, theta, theta_rate | duty: lqr_design.py


def lqr_gains(params: RobotParams, weights=LQR_WEIGHTS):
    """lqr_design.py for any plant: the four cascade gains (GAIN_FIELDS)."""
    A, B = linearise(RobotPhysics(params))

    # Convert to 5 ms steps: put A and B in one 5x5 matrix, then expm().
    combined = np.zeros((5, 5))
    combined[:4, :4] = A
    combined[:4, 4:] = B
    discrete = expm(combined * DT)
    Ad = discrete[:4, :4]
    Bd = discrete[:4, 4:]

    # Solve for the feedback that minimises the weighted cost.
    Q = np.diag(weights[:4])           # x, v, theta, theta_rate
    R = np.array([[weights[4]]])       # duty
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = -np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    k_x, k_v, k_theta, k_rate = K[0]

    # Rewrite as cascaded PID gains, per degree instead of per radian.
    rad_per_deg = math.pi / 180
    angle_kp = k_theta * rad_per_deg
    angle_kd = k_rate * rad_per_deg
    speed_kp = k_v / angle_kp
    speed_ki = k_x / angle_kp
    return np.array([angle_kp, angle_kd, speed_kp, speed_ki])
