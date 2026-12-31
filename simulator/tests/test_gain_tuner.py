"""
Does the robot find good gains by itself (firmware/core/gain_tuner.cpp)? Each test
starts with the robot not knowing what is standing on it.

Run: python tests/test_gain_tuner.py
"""

import re
import sys
from pathlib import Path

import numpy as np

# The simulator's own files are one folder up.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import build
from batch_sim import add_payload, plant_ab
from gain_tasks import TEST, randomised_plant, rng_for
from physics import NoiseParams, RobotParams
from simulation import Simulation

# kg, m
LOADS = {
    "bare": (0.0, 0.01),
    "phone": (0.2, 0.15),
    "0.7 kg": (0.7, 0.2),
    "bottle": (1.55, 0.30),
}
CALM = 1.0  # shake [deg/s per tick], the same limit as in gain_tuner.cpp


def start(robot, noise=NoiseParams(), seed=1):
    """A robot that has just started balancing and tuning."""
    sim = Simulation(seed=seed, initial_tilt_deg=1.0)
    sim.params = robot
    sim.physics.p = robot
    sim.noise = noise
    sim.sensors.noise = noise
    sim.controller.start_tuning()
    while sim.held:
        sim.tick()
    return sim


def run(sim, seconds, push_every=0.0, push_newtons=0.0):
    """Returns b at the end, seconds spent shaking, and how far it swayed in the
    last 5 s [cm]."""
    ticks = round(seconds * 200)
    push_ticks = round(push_every * 200)
    shaking_ticks = 0
    positions = []
    for tick in range(1, ticks + 1):
        if push_ticks > 0 and tick % push_ticks == 0:
            sim.push(push_newtons)
            push_newtons = -push_newtons
        sim.tick()
        assert not sim.physics.fallen, f"fell after {tick / 200:.1f} s"
        if sim.controller.tuner()[1] > CALM:
            shaking_ticks += 1
        if tick > ticks - 1000:
            positions.append(sim.physics.x)
    b = sim.controller.tuner()[0]
    return b, shaking_ticks / 200, 100 * (max(positions) - min(positions))


def check(name, sim, robot, result):
    """Calm, standing still, and about the Kp that the true (a, b) would give."""
    b, shaking_seconds, sway_cm = result
    true_b = plant_ab(robot)[1]
    _, shake, settled = sim.controller.tuner()
    kp = sim.controller.angle_gains().kp
    best_kp = sim.controller.network_gains(*plant_ab(robot))[0].kp
    print(f"    {name:26} b {b:5.0f} (true {true_b:5.0f})  Kp {kp:.3f} (best {best_kp:.3f})  "
          f"shook for {shaking_seconds:3.1f} s  sway at the end {sway_cm:4.1f} cm")
    assert settled, f"{name}: still changing its gains"
    assert shake < CALM, f"{name}: still shaking"
    assert sway_cm < 15, f"{name}: sways {sway_cm:.0f} cm"
    assert abs(kp / best_kp - 1) < 0.3, f"{name}: Kp is {kp:.3f}, should be {best_kp:.3f}"


def test_finds_gains_for_every_load():
    for name, load in LOADS.items():
        robot = add_payload(RobotParams(), *load)
        sim = start(robot)
        check(name, sim, robot, run(sim, 20))


def test_works_when_the_robot_is_not_like_the_sim():
    rng = rng_for(TEST, 120)
    for name, load in LOADS.items():
        for i in range(8):
            robot, noise = randomised_plant(rng, *load)
            sim = start(robot, noise, seed=i)
            check(f"{name}, robot {i}", sim, robot, run(sim, 20))


def test_pushes_do_not_confuse_it():
    for name, load in LOADS.items():
        robot = add_payload(RobotParams(), *load)
        for push_every in (1.7, 3.0):
            sim = start(robot)
            run(sim, 15, push_every, push_newtons=1.0)
            check(f"{name}, push every {push_every} s", sim, robot, run(sim, 10))


def test_load_taken_off():
    """The strong gains make the lighter robot shake, so it measures again."""
    for before, after in (("bottle", "bare"), ("bottle", "phone"), ("phone", "bare")):
        sim = start(add_payload(RobotParams(), *LOADS[before]))
        run(sim, 15)
        robot = add_payload(RobotParams(), *LOADS[after])
        sim.physics.p = robot
        check(f"{before} -> {after}", sim, robot, run(sim, 15))


def test_load_put_on():
    """It doesn't notice this yet: nothing shakes. It must at least stay up."""
    for before, after in (("bare", "phone"), ("bare", "bottle"), ("phone", "bottle")):
        sim = start(add_payload(RobotParams(), *LOADS[before]))
        run(sim, 15)
        sim.physics.p = add_payload(RobotParams(), *LOADS[after])
        b, _, sway_cm = run(sim, 20)
        print(f"    {before} -> {after}: b {b:.0f}, sways {sway_cm:.1f} cm")


def test_motor_numbers_match_the_sim():
    """load_estimator.cpp has its own copy of these three numbers."""
    text = (build.CORE_DIR / "load_estimator.cpp").read_text()
    robot = RobotParams()
    for name, expected in (("MOTOR_DELAY_TICKS", robot.motor_delay),
                           ("SMALL_DUTY_BOOST", robot.small_duty_boost),
                           ("BOOST_RANGE", robot.boost_range)):
        value = float(re.search(name + r" = ([0-9.]+)f", text).group(1))
        assert abs(value - expected) < 1e-6, f"{name} is {value}, physics.py has {expected}"


if __name__ == "__main__":
    tests = [(name, fn) for name, fn in sorted(globals().items())
             if name.startswith("test_") and callable(fn)]
    failed = 0
    for name, fn in tests:
        print(name)
        try:
            fn()
            print("  PASS")
        except AssertionError as err:
            failed += 1
            print(f"  FAIL  {err}")
    print(f"\n{len(tests) - failed}/{len(tests)} passed")
    raise SystemExit(1 if failed else 0)
