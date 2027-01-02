"""
Does the robot find good gains by itself (firmware/core/gain_tuner.cpp)? It should
wiggle and measure when it is restless, and leave the gains alone when it isn't.

Run: python tests/test_gain_tuner.py
"""

import sys
from pathlib import Path

# The simulator's own files are one folder up.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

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
CALM = 1.5  # shake [deg/s per tick], a bit stricter than TOO_MUCH_SHAKE in gain_tuner.cpp


def start(robot, noise=NoiseParams(), seed=1):
    """A robot that has just started balancing, with the gains for a bare robot."""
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
    """Returns how often it started to wiggle, and how far it swayed in the last
    5 s [cm]."""
    ticks = round(seconds * 200)
    push_ticks = round(push_every * 200)
    wiggles = 0
    was_wiggling = sim.controller.tuner()[2]
    positions = []
    for tick in range(1, ticks + 1):
        if push_ticks > 0 and tick % push_ticks == 0:
            sim.push(push_newtons)
            push_newtons = -push_newtons
        sim.tick()
        assert not sim.physics.fallen, f"fell after {tick / 200:.1f} s"
        wiggling = sim.controller.tuner()[2]
        if wiggling and not was_wiggling:
            wiggles += 1
        was_wiggling = wiggling
        if tick > ticks - 1000:
            positions.append(sim.physics.x)
    return wiggles, 100 * (max(positions) - min(positions))


def show(name, sim, robot, wiggles, sway_cm):
    b, shake, _ = sim.controller.tuner()
    print(f"    {name:26} wiggled {wiggles}x  b {b:5.0f} (true {plant_ab(robot)[1]:5.0f})  "
          f"shake {shake:4.1f}  sway {sway_cm:4.1f} cm")


def test_calm_with_every_load():
    for name, load in LOADS.items():
        robot = add_payload(RobotParams(), *load)
        sim = start(robot)
        wiggles, sway_cm = run(sim, 40)
        show(name, sim, robot, wiggles, sway_cm)
        assert sim.controller.tuner()[1] < CALM, f"{name}: still shaking"
        assert sway_cm < 12, f"{name}: sways {sway_cm:.0f} cm"


def test_shaking_is_fixed_by_one_wiggle():
    """Gains for a heavy load, and then the load is taken off."""
    for name in ("bare", "phone"):
        robot = add_payload(RobotParams(), *LOADS[name])
        sim = start(add_payload(RobotParams(), *LOADS["bottle"]))
        angle, speed = sim.controller.network_gains(*plant_ab(sim.params))
        sim.controller.set_angle_gains(angle.kp, angle.ki, angle.kd)
        sim.controller.set_speed_gains(speed.kp, speed.ki, speed.kd)
        run(sim, 2)
        sim.physics.p = robot
        wiggles, sway_cm = run(sim, 20)
        show(f"bottle -> {name}", sim, robot, wiggles, sway_cm)
        assert wiggles == 1, f"{name}: wiggled {wiggles} times"
        assert abs(sim.controller.tuner()[0] / plant_ab(robot)[1] - 1) < 0.15, name
        assert sim.controller.tuner()[1] < CALM, f"{name}: still shaking"


def test_swaying_is_fixed_by_one_wiggle():
    """Gains that are far too weak for the load."""
    for name in ("0.7 kg", "bottle"):
        robot = add_payload(RobotParams(), *LOADS[name])
        sim = start(robot)
        angle, speed = sim.controller.network_gains(76, -250)
        sim.controller.set_angle_gains(angle.kp, angle.ki, angle.kd)
        sim.controller.set_speed_gains(speed.kp, speed.ki, speed.kd)
        wiggles, sway_cm = run(sim, 30)
        show(f"{name}, weak gains", sim, robot, wiggles, sway_cm)
        assert wiggles == 1, f"{name}: wiggled {wiggles} times"
        assert abs(sim.controller.tuner()[0] / plant_ab(robot)[1] - 1) < 0.15, name
        assert sway_cm < 5, f"{name}: still sways {sway_cm:.0f} cm"


def test_works_when_the_robot_is_not_like_the_sim():
    """It may keep the first gains if it stands still with them."""
    rng = rng_for(TEST, 120)
    for name, load in LOADS.items():
        for i in range(8):
            robot, noise = randomised_plant(rng, *load)
            sim = start(robot, noise, seed=i)
            wiggles, sway_cm = run(sim, 40)
            show(f"{name}, robot {i}", sim, robot, wiggles, sway_cm)
            if wiggles > 0:
                b = sim.controller.tuner()[0]
                assert abs(b / plant_ab(robot)[1] - 1) < 0.15, f"{name}, robot {i}: wrong b"


def test_pushes_do_not_spoil_the_gains():
    """A light push must not start a wiggle. After a hard one the robot can sway long
    enough to measure again, but it must find the right b. The heavy loads may still
    have the bare robot's gains when the pushes start: then a wiggle is a good thing."""
    for name, load in LOADS.items():
        robot = add_payload(RobotParams(), *load)
        for newtons in (0.7, 2.0):
            sim = start(robot)
            run(sim, 20)
            b_before = sim.controller.tuner()[0]
            had_right_b = abs(b_before / plant_ab(robot)[1] - 1) < 0.15
            wiggles, sway_cm = run(sim, 40, push_every=12.0, push_newtons=newtons)
            show(f"{name}, {newtons} N pushes", sim, robot, wiggles, sway_cm)
            b = sim.controller.tuner()[0]
            if newtons < 1 and had_right_b:
                assert wiggles == 0, f"{name}: a {newtons} N push made it wiggle"
            if wiggles == 0:
                assert b == b_before, f"{name}: b changed without a wiggle"
            else:
                assert abs(b / plant_ab(robot)[1] - 1) < 0.15, f"{name}: wrong b"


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
