"""
Tests of the gain network and the fast simulator it was trained in.

    python test_gain_network.py          (or: python -m pytest test_gain_network.py)

The full comparison against LQR is eval_gain_network.py.
"""

import math

import numpy as np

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


def standing_still(payload, angle_kp, angle_kd, push=0.0):
    """[x, v, theta, theta_rate, duty] over the last 10 s of a 20 s run (nan if it fell).
    push: optional shove after 8 s [N]."""
    plant = plant_row(add_payload(RobotParams(), *payload))
    scenario = [5, 0.5, 8.0, push, 99.0, 0.0, 0.1, 20.0, 0.0]
    rows = batch_sim.trace(plant, scenario, [angle_kp, angle_kd, 15.8, 4.3])
    return rows[2000:]


def tilt_swing_deg(payload, angle_kp, angle_kd, push=0.0):
    """Biggest minus smallest tilt."""
    tilt = np.degrees(standing_still(payload, angle_kp, angle_kd, push)[:, 2])
    return tilt.max() - tilt.min()


def test_shakes_like_the_real_robot():
    """What the real robot did, 2026-12-27. motor_delay was tuned to match this."""
    nothing = (0.0, 0.01)
    # The usual gains are calm.
    assert tilt_swing_deg(nothing, 0.178, 0.0042) < 1.0
    # Strong gains shake it with nothing on top, but are calm with the bottle.
    assert tilt_swing_deg(nothing, 0.35, 0.010) > 2.0
    assert tilt_swing_deg(BOTTLE, 0.35, 0.010) < 1.0
    # Without Kd it shakes violently but doesn't fall, even with a small push.
    # (If it falls the swing is nan, which fails too.)
    assert tilt_swing_deg(nothing, 0.178, 0.0) > 10.0
    assert tilt_swing_deg(nothing, 0.178, 0.0, push=0.5) > 10.0
    # Meanwhile it rolls back and forth 20-30 cm, but doesn't drive away.
    x = standing_still(nothing, 0.178, 0.0)[:, 0]
    assert x.max() - x.min() < 0.5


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
