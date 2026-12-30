"""
Final exam for the gain network, on payloads and noise seeds never used in
training or tuning.

    python eval_gain_network.py

Every schedule faces the same payloads, pushes and noise. J is the LQR's own
cost measured in the full sim (gain_tasks.py), lower is better. The brackets
are a 95% bootstrap interval over payloads.
"""

import multiprocessing
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import gain_network as gn
from gain_tasks import (PAYLOAD_HEIGHT_M, TEST, FixedGains, GainTable, geometric_mean, lqr_table,
                        make_tasks, payload_costs, rng_for, sample_payloads, sample_scenarios,
                        simulate)
from batch_sim import add_payload, lqr_gains, plant_ab
from physics import NoiseParams, RobotParams, RobotPhysics
from robot_lib import STATE_BALANCING, RobotController

PAYLOADS = 200
RUNS = 64   # per payload


def heavy_payloads(rng, n):
    """Like sample_payloads, but heavier than anything in training."""
    shortest, tallest = PAYLOAD_HEIGHT_M
    masses = rng.uniform(1.6, 2.0, n)
    heights = rng.uniform(shortest, tallest, n)

    payloads = []
    for i in range(n):
        payloads.append([masses[i], heights[i]])
    return np.array(payloads)


# name -> (payload sampler, make_tasks options)
CONDITIONS = {
    "physics.py exactly (headline)": (sample_payloads, {}),
    "10% error in (a, b)": (sample_payloads, dict(ab_error=0.10)),
    "randomised robots, 5% (a, b) error": (sample_payloads, dict(random_fraction=1.0, ab_error=0.05)),
    "IMU mounted perfectly straight": (sample_payloads, dict(noise=NoiseParams(imu_mount_offset_deg=0.0))),
    "heavier than trained (1.6-2.0 kg)": (heavy_payloads, {}),
}


def schedule_gains(tasks, saved):
    """The gains each schedule picks for every run: {name: one row of 4 per run}."""
    controller = RobotController()       # starts with the gains in config.h
    angle = controller.angle_gains()
    speed = controller.speed_gains()
    config_gains = FixedGains([angle.kp, angle.kd, speed.kp, speed.ki])
    best_gains = FixedGains(saved["fixed_gains"])

    # LQR designed for each run's true robot. Neighbouring runs often share the
    # same robot, so only redo the design when it changes.
    exact = []
    previous_robot = None
    for robot in tasks.robots:
        if robot is not previous_robot:
            robot_gains = lqr_gains(robot)
            previous_robot = robot
        exact.append(robot_gains)

    stock_table = lqr_table()
    tuned_table = lqr_table(saved["lqr_weights"])
    searched_table = GainTable(saved["search_ab"], saved["search_gains"])
    network = gn.GainNetwork(saved["network"])

    gains = {}
    gains["fixed gains (config.h)"] = config_gains(tasks.ab)
    gains["best single set"] = best_gains(tasks.ab)
    gains["LQR table"] = stock_table(tasks.ab)
    gains["LQR, exact plant known"] = np.array(exact)
    gains["LQR table, tuned Q/R"] = tuned_table(tasks.ab)
    gains["table of searched gains"] = searched_table(tasks.ab)
    gains["NETWORK"] = network(tasks.ab)
    return gains


def ratio_interval(cost, reference, rng):
    """How many times the reference's cost, as (ratio, low, high). low..high is
    a 95% interval: how much the ratio could change with other payloads."""
    log_ratios = np.log(cost / reference)
    n = len(log_ratios)

    # Bootstrap: redo the average 4000 times on payloads re-drawn with repeats.
    averages = []
    for picks in rng.integers(0, n, (4000, n)):
        averages.append(np.mean(log_ratios[picks]))

    ratio = np.exp(np.mean(log_ratios))
    low = np.exp(np.percentile(averages, 2.5))
    high = np.exp(np.percentile(averages, 97.5))
    return ratio, low, high


def evaluate(name, index, saved):
    """Run every schedule through one of the CONDITIONS and print a table."""
    sampler, options = CONDITIONS[name]
    rng = rng_for(TEST, index)
    payloads = sampler(rng, PAYLOADS)
    tasks = make_tasks(rng, TEST, payloads, RUNS, **options)

    results = {}
    costs = {}
    for player, gains in schedule_gains(tasks, saved).items():
        results[player] = simulate(tasks, gains)
        costs[player] = payload_costs(results[player], RUNS)

    print(f"\n{name}  ({PAYLOADS} payloads x {RUNS} runs)")
    print(f"  {'':26}{'J':>6} {'vs LQR table':>22} {'payloads won':>13} "
          f"{'falls':>7} {'tilt rms':>9} {'drift rms':>10} {'shake':>8}")
    for player, result in results.items():
        score = geometric_mean(costs[player])
        ratio, low, high = ratio_interval(costs[player], costs["LQR table"], rng)
        versus_lqr = f"{ratio:.3f} [{low:.3f}, {high:.3f}]"
        won = np.mean(costs[player] < costs["LQR table"])
        falls = np.mean(result["fell"])
        shake = np.mean(result["shake"])   # body jitter [deg/s per tick]

        # Typical tilt and drift, leaving out the runs that fell.
        stayed_up = result["fell"] == 0
        tilt_deg = np.degrees(np.sqrt(np.median(result["theta2"][stayed_up])))
        drift_m = np.sqrt(np.median(result["x2"][stayed_up]))

        print(f"  {player:26}{score:6.3f} {versus_lqr:>22} {won:12.0%} {falls:8.2%} "
              f"{tilt_deg:7.2f} deg {drift_m:7.3f} m {shake:8.2f}")

    network_costs = costs["NETWORK"]
    for rival in ["LQR table, tuned Q/R", "best single set"]:
        ratio, low, high = ratio_interval(network_costs, costs[rival], rng)
        won = np.mean(network_costs < costs[rival])
        print(f"  network vs {rival}: {ratio:.3f} [{low:.3f}, {high:.3f}], better on {won:.0%} of payloads")


# ---- Cross-check in the original Python simulator -----------------------------

def python_run(job):
    """One run through physics.py + robot_core (no batch_sim code involved).
    gains=None means: ask the firmware's C++ network."""
    from simulation import Simulation
    mass, height, scenario, gains = job
    seed, tilt, push1_time, push1_force, push2_time, push2_force, push_duration, duration, _ = scenario

    sim = Simulation(seed=int(seed), initial_tilt_deg=tilt)
    sim.params = add_payload(RobotParams(), mass, height)
    sim.physics = RobotPhysics(sim.params)

    if gains is None:
        a, b = plant_ab(sim.params)
        angle, speed = sim.controller.network_gains(a, b)
        gains = [angle.kp, angle.kd, speed.kp, speed.ki]
    angle_kp, angle_kd, speed_kp, speed_ki = gains
    sim.controller.set_angle_gains(angle_kp, 0.0, angle_kd)
    sim.controller.set_speed_gains(speed_kp, speed_ki, 0.0)

    sim.reset()
    while sim.held:                 # the releasing tick is already the first free one
        sim.tick()

    dt = 0.005
    push1_tick = int(np.ceil(push1_time / dt))
    push2_tick = int(np.ceil(push2_time / dt))
    total_ticks = int(round(duration / dt))
    push_seconds = push_duration - dt / 2   # exactly 20 ticks despite float dt

    x2 = v2 = theta2 = duty2 = 0.0
    tick = 1
    fell = False
    while tick < total_ticks and not fell:
        if tick == push1_tick:
            sim.push(push1_force, push_seconds)
        if tick == push2_tick:
            sim.push(push2_force, push_seconds)
        telemetry = sim.tick()
        x2 += sim.physics.x ** 2
        v2 += sim.physics.x_dot ** 2
        theta2 += sim.physics.theta ** 2
        duty2 += sim.duty ** 2
        tick += 1
        fell = sim.physics.fallen or telemetry.state != STATE_BALANCING

    return {"x2": x2 / tick, "v2": v2 / tick, "theta2": theta2 / tick, "duty2": duty2 / tick,
            "fell": float(fell), "survived": tick}


def python_cross_check(saved, payloads=48, runs=4):
    """Repeat the headline comparison in the original, slower Python simulator."""
    rng = rng_for(TEST, 100)
    payload_list = sample_payloads(rng, payloads)
    scenarios = sample_scenarios(rng, TEST, payloads * runs)

    # One entry per run: each payload is repeated `runs` times.
    loads = []
    ab = []
    for mass, height in payload_list:
        payload_ab = plant_ab(add_payload(RobotParams(), mass, height))
        for _ in range(runs):
            loads.append([mass, height])
            ab.append(payload_ab)

    stock = "LQR table"
    tuned = "LQR table, tuned Q/R"
    network = "NETWORK (C++ firmware)"
    gains = {}
    gains[stock] = lqr_table()(ab)
    gains[tuned] = lqr_table(saved["lqr_weights"])(ab)
    gains[network] = [None] * len(ab)   # python_run asks the C++ network

    print(f"\nCross-check in the original Python simulator ({payloads} payloads x {runs} runs)")
    costs = {}
    workers = min(16, multiprocessing.cpu_count())
    with ProcessPoolExecutor(workers) as pool:
        for player in gains:
            jobs = []
            for i in range(len(loads)):
                mass, height = loads[i]
                jobs.append([mass, height, scenarios[i], gains[player][i]])
            rows = list(pool.map(python_run, jobs, chunksize=4))

            # From one dictionary per run to one array per quantity.
            result = {}
            for quantity in rows[0]:
                values = []
                for row in rows:
                    values.append(row[quantity])
                result[quantity] = np.array(values)

            costs[player] = payload_costs(result, runs)
            score = geometric_mean(costs[player])
            falls = np.mean(result["fell"])
            print(f"  {player:26} J {score:.3f}, falls {falls:.2%}")

    for rival in [stock, tuned]:
        ratio, low, high = ratio_interval(costs[network], costs[rival], rng)
        print(f"  network vs {rival}: {ratio:.3f} [{low:.3f}, {high:.3f}]")


def main():
    _, saved = gn.load()
    for index, name in enumerate(CONDITIONS):
        evaluate(name, index, saved)
    python_cross_check(saved)


if __name__ == "__main__":
    main()
