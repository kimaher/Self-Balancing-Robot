"""
Tests of the gain network and the fast simulator it was trained in.

    python tests/test_gain_network.py          (or: python -m pytest tests/test_gain_network.py)

The full comparison against LQR is eval_gain_network.py.
"""

import math
import sys
from pathlib import Path

import numpy as np

# The simulator's own files are one folder up.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import batch_sim
import gain_network as gn
from batch_sim import add_payload, lqr_gains, plant_ab, plant_row
from gain_tasks import (VALIDATION, lqr_table, make_tasks, payload_costs, rng_for,
                        sample_payloads, simulate)
from physics import NoiseParams, RobotParams, RobotPhysics
from robot_lib import RobotController
from simulation import Simulation

PHONE = (0.2, 0.15)  # kg, m: a phone standing upright
BOTTLE = (1.55, 0.30)  # a full 30 cm water bottle


def use_network_gains(sim, params):
    angle, speed = sim.controller.network_gains(*plant_ab(params))
    sim.controller.set_angle_gains(angle.kp, angle.ki, angle.kd)
    sim.controller.set_speed_gains(speed.kp, speed.ki, speed.kd)


def released_sim(payload, seed=1):
    sim = Simulation(seed=seed)
    params = add_payload(RobotParams(), *payload)
    sim.params, sim.physics = params, RobotPhysics(params)
    use_network_gains(sim, params)
    sim.reset()
    while sim.held:
        sim.tick()
    return sim


def test_batch_sim_matches_physics_py():
    """Noise-free, both simulators must follow the same path through a push."""
    params = add_payload(RobotParams(), *PHONE)
    g = lqr_gains(RobotParams())
    sim = Simulation(initial_tilt_deg=2.0)
    sim.physics, sim.sensors.enabled = RobotPhysics(params), False
    sim.controller.set_angle_gains(g[0], 0.0, g[1])
    sim.controller.set_speed_gains(g[2], g[3], 0.0)
    sim.reset()
    rows = []
    while len(rows) < 600:
        if len(rows) == 200:
            sim.push(3.0, 0.0975)  # 20 ticks
        sim.tick()
        if not sim.held:
            p = sim.physics
            rows.append([p.x, p.x_dot, p.theta, p.theta_dot, sim.duty])
    fast = batch_sim.trace(plant_row(params, NoiseParams(0, 0, 0, 0, 0)),
                           [1, 2.0, 1.0, 3.0, 9.0, 0.0, 0.1, 3.0, 0.0], g)
    worst = np.abs(np.array(rows) - fast).max(axis=0)
    assert (worst < [1e-3, 2e-3, 5e-4, 2e-2, 1e-2]).all(), worst


def settled_run(payload, gains, seed, push=0.0):
    """How a run looks once it has settled, over the last 12 s of 30 s: distance rolled
    back and forth [cm], tilt swing [deg], fast shaking [deg]. None if it fell.
    push: optional shove after 12 s [N]."""
    plant = plant_row(add_payload(RobotParams(), *payload))
    scenario = [seed, 2.0, 12.0, push, 99.0, 0.0, 0.1, 30.0, 0.0]   # released at 2 deg
    rows = batch_sim.trace(plant, scenario, gains)
    if np.isnan(rows).any():
        return None
    x = 100 * rows[-2400:, 0]
    tilt = np.degrees(rows[-2400:, 2])

    # Fast shaking: the part of the tilt that a 0.1 s average doesn't follow.
    slow = np.convolve(tilt, np.ones(21) / 21, mode="same")
    fast = (tilt - slow)[100:-100]
    return x.max() - x.min(), tilt.max() - tilt.min(), fast.max() - fast.min()


def turns_before_falling(gains, seed):
    """How often the bare robot changes direction before it falls, counting only
    moves of more than 3 cm. None if it doesn't fall within 30 s."""
    scenario = [seed, 2.0, 99.0, 0.0, 99.0, 0.0, 0.1, 30.0, 0.0]
    rows = batch_sim.trace(plant_row(RobotParams()), scenario, gains)
    x = rows[~np.isnan(rows[:, 0]), 0]
    if len(x) == len(rows):
        return None

    turns = 0
    direction = 0      # 1 = forward, -1 = backward, 0 = not known yet
    furthest = x[0]    # furthest point reached in this direction
    for position in x:
        if direction >= 0 and position > furthest:
            direction = 1
            furthest = position
        elif direction <= 0 and position < furthest:
            direction = -1
            furthest = position
        elif abs(position - furthest) > 0.03:
            turns += 1
            direction = -direction
            furthest = position
    return turns


NOTHING = (0.0, 0.01)
ANY = (0, 1000)
FALLS = None

# Everything the real robot did, 2026-12-27 and 2026-12-29, judged by eye.
# Gains are angle Kp, angle Kd, speed Kp, speed Ki.
# Limits are (smallest, biggest): roll [cm], tilt swing [deg], fast shaking [deg].
# Every run rolls about 4 cm because the gyro slowly drifts, so 5 cm means "stays put".
REAL_ROBOT = [
    # nothing on top                                                 roll        swing      shaking
    ("usual gains: still",         NOTHING, (0.178, 0.0042, 15.8, 4.3), (0, 5),     (0, 0.6),  (0, 0.4)),
    ("Kp 0.25: small wiggle",      NOTHING, (0.25, 0.007, 15.8, 4.3),   (0, 5),     ANY,       (0.5, 1.6)),
    ("Kp 0.35 Kd 0.010: violent",  NOTHING, (0.35, 0.010, 15.8, 4.3),   (0, 6),     ANY,       (2, 6)),
    ("Kd 0: violent, stays up",    NOTHING, (0.178, 0.0, 15.8, 4.3),    (15, 35),   (10, 40),  ANY),
    ("Kp 0.35: vibrates",          NOTHING, (0.35, 0.0042, 15.8, 4.3),  (0, 5),     ANY,       (0.7, 2.5)),
    ("Kp 0.5: shakes on the spot", NOTHING, (0.5, 0.0042, 15.8, 4.3),   (0, 10),    ANY,       (5, 12)),
    ("Kd 0.0015: no jitter",       NOTHING, (0.178, 0.0015, 15.8, 4.3), (0, 5),     ANY,       (0, 0.6)),
    ("Kd 0.016: rolls far",        NOTHING, (0.178, 0.016, 15.8, 4.3),  (120, 280), ANY,       ANY),
    ("speed Kp 8: settles",        NOTHING, (0.178, 0.0042, 8.0, 4.3),  (0, 8),     ANY,       (0, 0.4)),
    ("Kp 0.10: nearly still",      NOTHING, (0.10, 0.0042, 15.8, 4.3),  (0, 5),     (0, 0.6),  (0, 0.4)),
    ("bottle gains",               NOTHING, (0.481, 0.0218, 18.6, 16.9), (0, 7),    ANY,       (0, 5)),
    ("Kp 0.07: always falls",      NOTHING, (0.07, 0.0042, 15.8, 4.3),  FALLS,      FALLS,     FALLS),
    ("speed Kp 5: always falls",   NOTHING, (0.178, 0.0042, 5.0, 4.3),  FALLS,      FALLS,     FALLS),
    ("Kd 0.011: buzzes",           NOTHING, (0.178, 0.011, 15.8, 4.3),  (0, 40),    ANY,       (1.5, 5)),
    ("Kp 0.10 Kd 0: settles",      NOTHING, (0.10, 0.0, 15.8, 4.3),     (0, 6),     (0, 1.0),  (0, 0.4)),
    ("speed 8 / 10: settles",      NOTHING, (0.178, 0.0042, 8.0, 10.0), (0, 6),     (0, 1.0),  (0, 0.4)),
    ("speed Ki 20: still",         NOTHING, (0.178, 0.0042, 15.8, 20.0), (0, 5),    (0, 0.8),  (0, 0.4)),
    ("speed Kp 25: still",         NOTHING, (0.178, 0.0042, 25.0, 4.3), (0, 5),     (0, 0.6),  (0, 0.4)),
    # a phone, then the full bottle
    ("phone: no difference",       PHONE,   (0.178, 0.0042, 15.8, 4.3), (0, 5),     (0, 0.7),  (0, 0.4)),
    ("Kp 0.10: falls",             BOTTLE,  (0.10, 0.0042, 15.8, 4.3),  FALLS,      FALLS,     FALLS),
    ("usual gains: 10 cm sway",    BOTTLE,  (0.178, 0.0042, 15.8, 4.3), (7, 13),    ANY,       ANY),
    ("Kp 0.25: 5 cm sway",         BOTTLE,  (0.25, 0.007, 15.8, 4.3),   (4, 8),     ANY,       ANY),
    ("Kp 0.35: smaller sway",      BOTTLE,  (0.35, 0.010, 15.8, 4.3),   (0, 6),     ANY,       (0, 0.4)),
    ("bottle gains: smallest",     BOTTLE,  (0.481, 0.0218, 18.6, 16.9), (0, 2.5),  ANY,       (0, 0.4)),
    ("Kd 0: sways, no shaking",    BOTTLE,  (0.178, 0.0, 15.8, 4.3),    (7, 13),    ANY,       (0, 0.4)),
    ("speed Ki 20: 8 cm sway",     BOTTLE,  (0.178, 0.0042, 15.8, 20.0), (6, 11),   ANY,       (0, 0.4)),
    ("speed Kp 25: rocks hard",    BOTTLE,  (0.178, 0.0042, 25.0, 4.3), (8, 15),    (11, 20),  ANY),
]


def test_moves_like_the_real_robot():
    """Run this after any change to physics.py. If one line fails, don't loosen it or
    fix it by breaking another: it means the model is missing something."""
    wrong = []
    for name, payload, gains, roll_limits, swing_limits, shake_limits in REAL_ROBOT:
        runs = []
        for seed in range(1, 6):
            runs.append(settled_run(payload, gains, seed))

        fell = runs.count(None)
        if roll_limits is FALLS:
            if fell < len(runs):
                wrong.append(f"{name}: only fell in {fell} of {len(runs)} runs")
            continue
        if fell > 0:
            wrong.append(f"{name}: fell in {fell} of {len(runs)} runs")
            continue

        # The middle run of the five, so one unlucky run doesn't decide it.
        roll, swing, shake = np.median(runs, axis=0)
        for what, value, limits in (("roll", roll, roll_limits), ("swing", swing, swing_limits),
                                    ("shaking", shake, shake_limits)):
            if not limits[0] <= value <= limits[1]:
                wrong.append(f"{name}: {what} {value:.2f}, should be {limits}")

    # Without Kd the real robot also survives a small push.
    for seed in range(1, 6):
        if settled_run(NOTHING, (0.178, 0.0, 15.8, 4.3), seed, push=0.5) is None:
            wrong.append(f"Kd 0 with a small push: fell (seed {seed})")

    # With Kp 0.07 it sways a few times, further each time, then falls.
    for seed in range(1, 6):
        turns = turns_before_falling((0.07, 0.0042, 15.8, 4.3), seed)
        if turns is None or turns < 3:
            wrong.append(f"Kp 0.07: turned {turns} times before falling, should be 3 or more")

    # A push in either direction, looking from 6 s after it.
    for push in (1.0, -1.0):
        for seed in range(1, 6):
            run = settled_run(NOTHING, (0.10, 0.0, 15.8, 4.3), seed, push)
            if run is None or run[2] > 0.4:
                wrong.append(f"Kp 0.10 Kd 0: still rocking after a {push} N push: {run}")
            run = settled_run(NOTHING, (0.178, 0.0042, 8.0, 10.0), seed, push)
            if run is None or run[0] > 6:
                wrong.append(f"speed 8 / 10: still swaying after a {push} N push: {run}")
    assert not wrong, "\n      ".join([""] + wrong)


def test_firmware_network_matches_python():
    network, _ = gn.load()
    controller = RobotController()
    # Includes points outside the trained range, which must be clamped.
    for a in np.linspace(40, 600, 15):
        for b in np.linspace(-2500, -50, 15):
            angle, speed = controller.network_gains(a, b)
            cpp = np.array([angle.kp, angle.kd, speed.kp, speed.ki])
            assert np.allclose(cpp, network([[a, b]])[0], rtol=1e-4), (a, b)
            assert (cpp >= gn.GAIN_LOW * 0.999).all() and (cpp <= gn.GAIN_HIGH * 1.001).all()
            assert angle.ki == 0 and speed.kd == 0


def test_firmware_network_rejects_bad_estimates():
    controller = RobotController()
    for a, b in ((math.nan, -800), (200, math.nan), (-5, -800), (200, 30), (0, 0)):
        assert controller.network_gains(a, b) is None, (a, b)


def test_beats_lqr_table_on_validation_payloads():
    rng = rng_for(VALIDATION, 50)
    tasks = make_tasks(rng, VALIDATION, sample_payloads(rng, 60), 32)
    network, _ = gn.load()
    ours = payload_costs(simulate(tasks, network(tasks.ab)), 32)
    lqr = payload_costs(simulate(tasks, lqr_table()(tasks.ab)), 32)
    assert np.exp(np.log(ours / lqr).mean()) < 0.9


def test_payload_added_while_balancing():
    """Phone placed on top mid-run; the gains switch 0.5 s later."""
    sim = released_sim((0.0, 0.01))
    for tick in range(2400):
        if tick == 800:
            heavier = add_payload(RobotParams(), *PHONE)
            sim.physics.p = heavier
        if tick == 900:
            use_network_gains(sim, heavier)
        sim.tick()
        assert not sim.physics.fallen, tick
    assert abs(math.degrees(sim.physics.theta)) < 3.0


def test_drives_at_target_speed_with_payloads():
    """Trained only on standing still, so check driving separately."""
    for payload in ((0.0, 0.01), PHONE, (0.6, 0.2)):
        sim = released_sim(payload)
        for _ in range(600):
            sim.tick()
        sim.controller.set_target_speed(0.3)
        speeds = []
        for tick in range(1600):
            sim.tick()
            if tick >= 1000:
                speeds.append(sim.physics.x_dot)
        assert not sim.physics.fallen, payload
        assert abs(np.mean(speeds) - 0.3) < 0.05, (payload, np.mean(speeds))


if __name__ == "__main__":
    tests = [(name, fn) for name, fn in sorted(globals().items())
             if name.startswith("test_") and callable(fn)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS  {name}")
        except AssertionError as err:
            failed += 1
            print(f"FAIL  {name}: {err}")
    print(f"\n{len(tests) - failed}/{len(tests)} passed")
    raise SystemExit(1 if failed else 0)
