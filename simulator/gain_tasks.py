"""
What "balances well" means: payloads, test scenarios and the score, plus the
gain schedules being compared. Shared by training and evaluation.

Score of a run = the cost lqr_design.py minimises, measured in the full sim:
    J = mean(5 x^2 + 1 v^2 + 800 theta^2 + 5 duty^2)
so LQR is judged on its own objective. A fall scores FALL_COST. Payloads are
combined with a geometric mean, so each one counts equally.
"""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import LinearNDInterpolator, NearestNDInterpolator

import batch_sim
from batch_sim import LQR_WEIGHTS, add_payload, lqr_gains, plant_ab, plant_row
from physics import NoiseParams, RobotParams

FALL_COST = 30.0
MAX_PAYLOAD_KG = 1.6
PAYLOAD_HEIGHT_M = (0.005, 0.32)
# Much stronger pushes knock the bare robot over whatever the gains, so there is
# nothing to learn from them.
PUSH_N = (0.5, 3.0)

# Disjoint random streams. TEST is only used by eval_gain_network.py.
TRAIN = 1
VALIDATION = 2
TEST = 3


def rng_for(split, *key):
    """A repeatable random number generator. Different split or key = different numbers."""
    seed = [split]
    for number in key:
        seed.append(number)
    return np.random.default_rng(seed)


def sample_payloads(rng, n):
    """n random payloads, one per row: [mass [kg], height [m]]."""
    shortest, tallest = PAYLOAD_HEIGHT_M
    masses = rng.uniform(0.0, MAX_PAYLOAD_KG, n)
    heights = rng.uniform(shortest, tallest, n)

    payloads = []
    for i in range(n):
        payloads.append([masses[i], heights[i]])
    return np.array(payloads)


def sample_scenarios(rng, split, n):
    """Release tilted, then two shoves; 10 s. One row per run, columns as in
    SCENARIO_FIELDS (batch_sim.py)."""
    weakest, strongest = PUSH_N
    # Keep these draws in this order: changing it changes every scenario.
    seeds = split * 1e9 + rng.integers(0, int(9e8), n)
    tilts = rng.uniform(-2.5, 2.5, n)                  # [deg]
    push1_times = rng.uniform(2.5, 4.0, n)             # [s]
    push1_directions = rng.choice([-1.0, 1.0], n)      # backward or forward
    push1_sizes = rng.uniform(weakest, strongest, n)   # [N]
    push2_times = rng.uniform(5.5, 7.0, n)
    push2_directions = rng.choice([-1.0, 1.0], n)
    push2_sizes = rng.uniform(weakest, strongest, n)

    push_duration = 0.1   # [s]
    run_duration = 10.0   # [s]
    target_speed = 0.0    # stay put

    scenarios = []
    for i in range(n):
        push1_force = push1_directions[i] * push1_sizes[i]
        push2_force = push2_directions[i] * push2_sizes[i]
        scenarios.append([seeds[i], tilts[i],
                          push1_times[i], push1_force,
                          push2_times[i], push2_force,
                          push_duration, run_duration, target_speed])
    return np.array(scenarios)


def randomised_plant(rng, mass, height, **fixed):
    """The same payload on a robot that differs from physics.py's guesses.
    Returns (RobotParams, NoiseParams, extras for plant_row)."""

    def vary(fraction):
        """A random multiplier, e.g. vary(0.15) is between 0.85 and 1.15."""
        return rng.uniform(1 - fraction, 1 + fraction)

    robot = RobotParams()
    robot.com_height *= vary(0.15)
    robot.body_inertia *= vary(0.15)
    robot.wheel_mass *= vary(0.2)
    robot.stall_torque *= vary(0.4)   # an estimate, not measured
    robot.no_load_speed *= vary(0.15)
    robot.friction *= vary(0.5)
    robot.rotor_inertia *= vary(0.4)
    robot.motor_delay = rng.uniform(0.010, 0.015)

    noise = NoiseParams()
    noise.accel_noise_g *= vary(0.5)
    noise.gyro_noise_dps *= vary(0.5)
    noise.imu_mount_offset_deg = rng.uniform(-2.0, 2.0)
    noise.imu_lag = rng.uniform(0.0, 0.003)

    extras = {}
    # Dry friction grows with the load. On the real robot a 1.55 kg bottle sways
    # slowly, as friction would cause, but the bare robot stands perfectly still.
    extras["coulomb_torque"] = rng.uniform(0.0, 0.03) * mass
    # Values the caller fixed replace the random ones.
    for name, value in fixed.items():
        extras[name] = value

    return add_payload(robot, mass, height), noise, extras


@dataclass
class Tasks:
    """runs_per_payload consecutive rows per payload."""
    plants: np.ndarray
    scenarios: np.ndarray
    ab: np.ndarray          # what the robot's estimator reports, per run
    robots: list            # RobotParams per run (for the oracle LQR)
    runs_per_payload: int


def make_tasks(rng, split, payloads, runs, random_fraction=0.0, ab_error=0.0,
               noise=NoiseParams(), **extras):
    """random_fraction of each payload's runs use a randomised robot, the rest
    are exactly physics.py. ab_error: relative std of the (a, b) estimate."""
    plants = []
    robots = []
    true_ab = []
    n_random = int(round(runs * random_fraction))
    n_nominal = runs - n_random

    for mass, height in payloads:
        nominal = add_payload(RobotParams(), mass, height) # the new mass, center of mass height, and intertia of the robot.
        nominal_ab = plant_ab(nominal)
        nominal_row = plant_row(nominal, noise, **extras)

        for i in range(n_nominal):
            robots.append(nominal)
            true_ab.append(nominal_ab)
            plants.append(nominal_row)

        for i in range(n_random):
            robot, robot_noise, robot_extras = randomised_plant(rng, mass, height, **extras)
            robots.append(robot)
            true_ab.append(plant_ab(robot))
            plants.append(plant_row(robot, robot_noise, **robot_extras))

    # The robot only has an estimate of (a, b), so make each value slightly wrong.
    n = len(true_ab)
    errors = ab_error * rng.standard_normal((n, 2))
    estimated_ab = []
    for i in range(n):
        a, b = true_ab[i]
        a_error, b_error = errors[i]
        estimated_ab.append([a * np.exp(a_error), b * np.exp(b_error)])

    scenarios = sample_scenarios(rng, split, n)
    return Tasks(np.array(plants), scenarios, np.array(estimated_ab), robots, runs)


def run_costs(result):
    """J of each run."""
    x_weight, v_weight, theta_weight, _, duty_weight = LQR_WEIGHTS
    costs = []
    for i in range(len(result["fell"])):
        assert result["survived"][i] > 0, "a run never started balancing"
        if result["fell"][i] > 0:
            costs.append(FALL_COST)
            continue
        cost = (x_weight * result["x2"][i]
                + v_weight * result["v2"][i]
                + theta_weight * result["theta2"][i]
                + duty_weight * result["duty2"][i])
        costs.append(min(cost, FALL_COST))
    return np.array(costs)


def average_per_payload(values, runs_per_payload):
    """Average each payload's runs, which sit next to each other in `values`."""
    averages = []
    for first in range(0, len(values), runs_per_payload):
        this_payload = values[first:first + runs_per_payload]
        averages.append(np.mean(this_payload))
    return np.array(averages)


def payload_costs(result, runs_per_payload):
    """Average J of each payload."""
    return average_per_payload(run_costs(result), runs_per_payload)


def geometric_mean(costs):
    """Average in percentage terms: halving any one cost counts the same."""
    return np.exp(np.mean(np.log(costs))) # used so learning doesn't just optimize for the hardest payloads.


# ---- Gain schedules: (n, 2) array of (a, b) -> (n, 4) gains ------------------

def table_payloads():
    """Grid the lookup tables are computed on (91 payloads)."""
    shortest, tallest = PAYLOAD_HEIGHT_M
    masses = np.linspace(0.0, MAX_PAYLOAD_KG, 11)
    heights = np.linspace(shortest, tallest, 9)

    # With no mass the height makes no difference, so one entry is enough.
    payloads = [[0.0, shortest]]
    for mass in masses[1:]:
        for height in heights:
            payloads.append([mass, height])
    return np.array(payloads)


class FixedGains:
    """The same 4 gains whatever (a, b) is. If this does as well as the network,
    the network isn't needed."""

    def __init__(self, gains):
        self.gains = np.array(gains, float)

    def __call__(self, ab):
        rows = []
        for _ in range(len(ab)):
            rows.append(self.gains)
        return np.array(rows)


class GainTable:
    """Linear interpolation over (a, b); nearest entry outside the table."""

    def __init__(self, ab, gains):
        # b covers a much wider range than a, so divide each by its own range.
        a_values = ab[:, 0]
        b_values = ab[:, 1]
        self.a_range = a_values.max() - a_values.min()
        self.b_range = b_values.max() - b_values.min()

        points = []
        for a, b in ab:
            points.append([a / self.a_range, b / self.b_range])
        self.linear = LinearNDInterpolator(points, gains)
        self.nearest = NearestNDInterpolator(points, gains)

    def __call__(self, ab):
        """Runs when the table is used like a function: table(ab)."""
        all_gains = []
        for a, b in ab:
            point = [[a / self.a_range, b / self.b_range]]
            gains = self.linear(point)[0]
            if np.isnan(gains).any():               # outside the table
                gains = self.nearest(point)[0]
            all_gains.append(gains)
        return np.array(all_gains)


# The robot and its (a, b) for every table entry, worked out once.
_TABLE_ROBOTS = []
_TABLE_AB = []
for _mass, _height in table_payloads():
    _robot = add_payload(RobotParams(), _mass, _height)
    _TABLE_ROBOTS.append(_robot)
    _TABLE_AB.append(plant_ab(_robot))
_TABLE_AB = np.array(_TABLE_AB)


def lqr_table(weights=LQR_WEIGHTS):
    """Lookup table holding the LQR gains of every payload in table_payloads()."""
    gains = []
    for robot in _TABLE_ROBOTS:
        gains.append(lqr_gains(robot, weights))
    return GainTable(_TABLE_AB, np.array(gains))


def simulate(tasks, gains):
    return batch_sim.run(tasks.plants, tasks.scenarios, gains)
