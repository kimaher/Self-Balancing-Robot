"""
Train the (a, b) -> gains network in the full nonlinear, noisy simulator.

    python train_gain_network.py        (about 6 minutes on 24 threads)

1. search : CMA-ES finds the best 4 gains for each of 120 payloads.
2. fit    : the network is fitted to those gains (a starting point only: the
            optimum is flat and noisy, so gain error is not what matters).
3. refine : CMA-ES on the network's own 60 weights, scored by closed-loop
            cost on fresh payloads, robots and noise every generation.
4. lqr    : the rival gets the same treatment: its Q/R weights are tuned on
            the same score, so the network isn't just beating a badly tuned LQR.
5. fixed  : the best single set of gains for all payloads, tuned the same way.

A quarter of the runs are exactly physics.py; the rest use a randomised robot
(motor, CoM, IMU angle, motor and IMU lag, actuation delay, dry friction).
Steps 3 and 4 also add a 5% error to (a, b).
Checkpoints are picked on validation payloads. Test payloads are never used.
"""

import argparse
import time

import numpy as np
from scipy.optimize import least_squares

import gain_network as gn
from cma import CMA
from gain_tasks import (TRAIN, VALIDATION, FixedGains, GainTable, average_per_payload, geometric_mean,
                        lqr_table, make_tasks, payload_costs, rng_for, sample_payloads,
                        simulate)
from batch_sim import LQR_WEIGHTS, add_payload, lqr_gains, plant_ab
from physics import RobotParams

RANDOM_FRACTION = 0.75

# Training-only guard: the LQR cost barely sees tick-to-tick duty flipping,
# but real gearboxes do. Zero for any normal controller (~0.01).
CHATTER_LIMIT = 0.03
CHATTER_WEIGHT = 20.0


def training_costs(tasks, gains):
    """Cost per payload. gains: one row of 4 per run."""
    result = simulate(tasks, gains)
    costs = payload_costs(result, tasks.runs_per_payload)
    chatter = average_per_payload(result["chatter"], tasks.runs_per_payload)

    for i in range(len(costs)):
        if chatter[i] > CHATTER_LIMIT:
            costs[i] += CHATTER_WEIGHT * (chatter[i] - CHATTER_LIMIT)
    return costs


def search_best_gains(payloads, runs=32, generations=25, population=10):
    """The best 4 gains for each payload, found by one CMA-ES search per payload.
    Returns (ab, gains), one row per payload."""
    rng = rng_for(TRAIN, 1)

    ab = []
    for mass, height in payloads:
        ab.append(plant_ab(add_payload(RobotParams(), mass, height)))
    ab = np.array(ab)

    # Search over log(gain), so a step means "x% more" for big and small gains alike.
    lowest = np.log(gn.GAIN_LOW)
    highest = np.log(gn.GAIN_HIGH)
    searches = []
    for lqr_gains in lqr_table()(ab): # loops through each payload's 4 gains, to get a starting point for the search.
        searches.append(CMA(np.log(lqr_gains), 0.25, population, rng)) # array of len(payloads) of CMA objects, each with a mean of the log of the LQR gains for that payload.

    for _ in range(generations):
        tasks = make_tasks(rng, TRAIN, payloads, runs, random_fraction=RANDOM_FRACTION)

        # guesses[p][c] is payload p's candidate number c: 4 log-gains.
        guesses = []
        for search in searches:
            guesses.append(search.ask())

        # Simulate candidate c of every payload together, to keep all cores busy.
        costs = np.zeros((len(payloads), population))
        for c in range(population):
            gains = []
            for p in range(len(payloads)):
                allowed = np.clip(guesses[p][c], lowest, highest)
                for _run in range(runs):
                    gains.append(np.exp(allowed))
                # Guessing outside the limits is penalised.
                costs[p][c] = np.sum((guesses[p][c] - allowed) ** 2)
            costs[:, c] += np.log(training_costs(tasks, np.array(gains)))

        for p in range(len(payloads)):
            searches[p].tell(costs[p]) # updates the mean and covariance of the CMA object for payload p based on the costs of its candidates.

    best_gains = []
    for search in searches:
        best_gains.append(np.exp(np.clip(search.mean, lowest, highest)))
    return ab, np.array(best_gains)


def fit_network(ab, gains):
    """Network parameters that reproduce the given gains as closely as possible."""
    wanted = np.log(gains)

    def errors(parameters):
        """What least_squares makes small."""
        predicted = np.log(gn.GainNetwork(parameters)(ab))
        gain_errors = (predicted - wanted).flatten()
        size_penalty = 0.03 * parameters   # keeps the weights small, so the curve stays smooth
        return np.concatenate([gain_errors, size_penalty])

    # The result depends on the random start, so try 4 and keep the best.
    rng = rng_for(TRAIN, 2)
    best = None
    for _ in range(4):
        start = 0.5 * rng.standard_normal(gn.PARAMETERS)
        fit = least_squares(errors, start, max_nfev=60)
        if best is None or fit.cost < best.cost:
            best = fit
    return best.x


def evolve(name, make_schedule, start, sigma, population, generations, validation,
           payloads=48, runs=16, key=3):
    """CMA-ES on the closed-loop score of a whole gain schedule.

    make_schedule turns a list of parameters into a schedule: for the network
    those are its 60 weights, for the LQR table its 4 cost weights.
    Returns (best parameters, their validation J)."""

    def score(parameters, tasks):
        """Lower is better."""
        schedule = make_schedule(parameters)
        gains = schedule(tasks.ab)
        return geometric_mean(training_costs(tasks, gains))

    rng = rng_for(TRAIN, key)
    search = CMA(start, sigma, population, rng)
    best = np.array(start)
    best_score = score(start, validation)
    print(f"[{name}] start: validation J {best_score:.4f}", flush=True)
    start_time = time.time()

    for generation in range(1, generations + 1):
        # New payloads, robots and noise each time, so it can't memorise them.
        tasks = make_tasks(rng, TRAIN, sample_payloads(rng, payloads), runs,
                           random_fraction=RANDOM_FRACTION, ab_error=0.05)
        candidates = search.ask()
        scores = []
        for candidate in candidates:
            scores.append(score(candidate, tasks))
        search.tell(scores)

        # Every 10 generations, check the validation payloads and keep the best.
        if generation % 10 == 0:
            current_score = score(search.mean, validation)
            if current_score < best_score:
                best = search.mean.copy()
                best_score = current_score
            seconds = time.time() - start_time
            print(f"[{name}] gen {generation}: validation J {current_score:.4f} "
                  f"(best {best_score:.4f}), sigma {search.sigma:.3f}, {seconds:.0f} s", flush=True)
    return best, best_score


def lqr_weights(x):
    """Turns 4 search values into LQR weights (x, v, theta, theta_rate, duty).
    0 means "unchanged", +1 means about 2.7 times bigger. Only the ratios
    matter, so the duty weight stays fixed."""
    weights = []
    for i in range(4):
        original = max(LQR_WEIGHTS[i], 0.01)   # a weight of 0 could never grow
        weights.append(original * np.exp(x[i]))
    weights.append(LQR_WEIGHTS[4])
    return weights


def tuned_lqr_table(x):
    return lqr_table(lqr_weights(x))


def one_gain_set(log_gains):
    """Fixed gains from 4 log-gains, kept inside the same limits as the network's."""
    return FixedGains(np.clip(np.exp(log_gains), gn.GAIN_LOW, gn.GAIN_HIGH))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--generations", type=int, default=110)
    args = parser.parse_args()
    t0 = time.time()

    vrng = rng_for(VALIDATION, 1)
    validation = make_tasks(vrng, VALIDATION, sample_payloads(vrng, 100), 64,
                            random_fraction=RANDOM_FRACTION, ab_error=0.05)

    def validation_score(schedule):
        """One score for a gain schedule on the validation payloads (lower is better)."""
        gains = schedule(validation.ab)                        # 4 gains for every run
        cost_per_payload = training_costs(validation, gains)   # simulate, average each payload's runs
        return geometric_mean(cost_per_payload)                # every payload counts equally

    lqr_score = validation_score(lqr_table())
    print(f"LQR table: validation J {lqr_score:.4f}", flush=True)

    ab, best_gains = search_best_gains(sample_payloads(rng_for(TRAIN, 0), 120))
    searched_score = validation_score(GainTable(ab, best_gains))
    print(f"[search] done, {time.time() - t0:.0f} s; "
          f"table of searched gains: validation J {searched_score:.4f}", flush=True)

    fitted = fit_network(ab, best_gains)
    network, network_j = evolve("network", gn.GainNetwork, fitted, 0.08, 32,
                                args.generations, validation)
    tuned, tuned_j = evolve("lqr", tuned_lqr_table, np.zeros(4), 0.5, 12,
                            40, validation, key=4)
    print("tuned LQR weights (x, v, theta, rate | duty):", np.round(lqr_weights(tuned), 3))

    start = np.log(lqr_gains(RobotParams()))
    fixed, fixed_j = evolve("fixed", one_gain_set, start, 0.3, 12, 40, validation, key=5)
    fixed_gains = one_gain_set(fixed).gains
    print("best single set (angle Kp, Kd, speed Kp, Ki):", np.round(fixed_gains, 4))

    np.savez(gn.SAVED, network=network, fitted=fitted, lqr_weights=lqr_weights(tuned),
             fixed_gains=fixed_gains, search_ab=ab, search_gains=best_gains)
    gn.write_header(gn.GainNetwork(network))
    print(f"validation J: network {network_j:.4f}, tuned LQR {tuned_j:.4f}, "
          f"best single set {fixed_j:.4f}. "
          f"Saved. {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
