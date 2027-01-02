"""
Does the robot find the right b, and are the gains it then picks as good as with
the true (a, b)? Uses the firmware's own estimator (firmware/core/load_estimator.cpp).

Run: python tests/test_load_estimator.py
"""

import re
import sys
from pathlib import Path

import numpy as np

# The simulator's own files are one folder up.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import batch_sim
import build
from batch_sim import add_payload, plant_ab, plant_row
from gain_tasks import TEST, randomised_plant, rng_for, run_costs, sample_scenarios
from physics import RobotParams
from simulation import Simulation

# kg, m
LOADS = {
    "bare": (0.0, 0.01),
    "phone": (0.2, 0.15),
    "0.7 kg": (0.7, 0.2),
    "bottle": (1.55, 0.30),
}

# Used while measuring: the phone's, which balance every load here.
# test_works_with_the_wrong_gains tries others.
START_GAINS = (0.2715, 0.0073, 17.5, 9.8)


def typical_a(b):
    """Same line as typicalA() in firmware/core/gain_tuner.cpp."""
    return min(23.0 - 0.5 * b, 76.0)


def measure(robot, noise=None, seed=1, gains=START_GAINS, push=0.0):
    """Let this robot balance, wiggle and estimate. Returns b or None, and how
    far it moved while measuring [cm]."""
    sim = Simulation(seed=seed, initial_tilt_deg=1.0)
    sim.params = robot
    sim.physics.p = robot
    if noise is not None:
        sim.noise = noise
        sim.sensors.noise = noise
    angle_kp, angle_kd, speed_kp, speed_ki = gains
    sim.controller.set_angle_gains(angle_kp, 0.0, angle_kd)
    sim.controller.set_speed_gains(speed_kp, speed_ki, 0.0)

    sim.controller.start_measuring()
    positions = []
    balancing_ticks = 0
    while sim.controller.is_measuring():
        sim.tick()
        assert not sim.physics.fallen, "fell while measuring"
        assert sim.time < 20.0, "never finished measuring"
        if not sim.held:
            balancing_ticks += 1
            if push != 0.0 and balancing_ticks == 600:
                sim.push(push)
            if balancing_ticks > 300:
                positions.append(sim.physics.x)
    travel_cm = 100 * (max(positions) - min(positions))
    return sim.controller.estimate_load(), travel_cm


def measure_until_usable(robot, noise, seed):
    """The estimator rejects impossible answers. Then measure again, like the robot would."""
    for attempt in range(3):
        estimate, _ = measure(robot, noise, seed + 100 * attempt)
        if estimate is not None:
            return estimate
    return None


def check_estimate(name, estimate, robot, limit):
    """The limit is a fraction, e.g. 0.2 = at most 20% off."""
    assert estimate is not None, f"{name}: no estimate"
    true_b = plant_ab(robot)[1]
    print(f"    {name:32} b {estimate:7.1f} (true {true_b:6.1f})")
    assert abs(estimate / true_b - 1) < limit, \
        f"{name}: b is {estimate:.1f}, should be {true_b:.1f}"


def test_finds_every_load():
    for name, load in LOADS.items():
        robot = add_payload(RobotParams(), *load)
        for seed in (1, 2, 3):
            estimate, travel_cm = measure(robot, seed=seed)
            check_estimate(name, estimate, robot, 0.2)
            assert travel_cm < 20, f"{name}: moved {travel_cm:.0f} cm"


def test_works_with_the_wrong_gains():
    """Somebody may put a bottle on while the bare gains are still in use."""
    bare = (0.1735, 0.0041, 20.7, 4.9)
    bottle = (0.352, 0.0157, 18.6, 19.2)
    for name, load in LOADS.items():
        robot = add_payload(RobotParams(), *load)
        for gains_name, gains in (("bare", bare), ("bottle", bottle)):
            estimate, _ = measure(robot, gains=gains)
            check_estimate(f"{name} with {gains_name} gains", estimate, robot, 0.2)


def test_works_when_the_robot_is_not_like_the_sim():
    """Motors, friction, delay and IMU angle all somewhat different from physics.py."""
    rng = rng_for(TEST, 77)
    for name, load in LOADS.items():
        for seed in range(8):
            robot, noise = randomised_plant(rng, *load)
            estimate = measure_until_usable(robot, noise, seed)
            check_estimate(f"{name}, robot {seed}", estimate, robot, 0.25)


def test_push_while_measuring():
    """A push must give a decent answer or none at all, never a wrong one."""
    for name, load in LOADS.items():
        robot = add_payload(RobotParams(), *load)
        for push in (-2.0, -1.0, -0.5, 0.5, 1.0, 2.0):
            estimate, _ = measure(robot, push=push)
            if estimate is None:
                print(f"    {name}, {push:+.1f} N push: rejected")
            else:
                check_estimate(f"{name}, {push:+.1f} N push", estimate, robot, 0.25)


def test_gains_are_as_good_as_with_the_true_a_b():
    """What matters in the end: balance with the gains picked from the estimate."""
    controller = Simulation().controller
    rng = rng_for(TEST, 78)
    for name, load in LOADS.items():
        plants = []
        gains_from_estimate = []
        gains_from_truth = []
        for seed in range(10):
            robot, noise = randomised_plant(rng, *load)
            estimate = measure_until_usable(robot, noise, seed)
            assert estimate is not None, f"{name}, robot {seed}: no estimate"
            for ab, gains in (((typical_a(estimate), estimate), gains_from_estimate),
                              (plant_ab(robot), gains_from_truth)):
                angle, speed = controller.network_gains(*ab)
                gains.append([angle.kp, angle.kd, speed.kp, speed.ki])
            plants.append(plant_row(robot, noise))

        scenarios = sample_scenarios(rng, TEST, len(plants))
        estimated = batch_sim.run(plants, scenarios, gains_from_estimate)
        true = batch_sim.run(plants, scenarios, gains_from_truth)
        estimated_cost = np.mean(run_costs(estimated))
        true_cost = np.mean(run_costs(true))
        print(f"    {name:8} cost {estimated_cost:.3f} (true a, b: {true_cost:.3f})   "
              f"falls {int(sum(estimated['fell']))} ({int(sum(true['fell']))})   "
              f"shake {np.mean(estimated['shake']):.2f} ({np.mean(true['shake']):.2f})")
        assert sum(estimated["fell"]) <= sum(true["fell"]), f"{name}: falls more often"
        assert estimated_cost < 1.25 * true_cost, f"{name}: balances worse"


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
