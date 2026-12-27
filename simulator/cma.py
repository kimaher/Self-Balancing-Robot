"""
Small CMA-ES (Hansen's tutorial, standard settings): finds the numbers that
give the lowest cost by educated trial and error.

    search = CMA(first_guess, step_size, population, rng)
    repeat:
        candidates = search.ask()       # random guesses around search.mean
        search.tell(their costs)        # move towards the best half

It learns two things as it goes: how far to step (sigma) and which directions
work well (covariance). The matrix maths follows the tutorial; `@` is matrix
multiplication.
"""

import math

import numpy as np


class CMA:
    def __init__(self, mean, sigma, population, rng):
        self.mean = np.array(mean, float)   # centre of the guesses, and the best answer so far
        self.sigma = sigma                  # overall step size
        self.population = population        # guesses per round
        self.rng = rng
        self.rounds = 0
        n = len(self.mean)
        self.n = n

        # Only the best half counts, and better guesses count more.
        half = population // 2
        weights = []
        for rank in range(1, half + 1):
            weights.append(math.log(half + 0.5) - math.log(rank))
        self.weights = np.array(weights) / sum(weights)
        # Roughly how many guesses are really being averaged.
        effective = 1 / np.sum(self.weights ** 2)
        self.effective = effective

        # Learning rates: standard formulas from the tutorial.
        self.shape_path_rate = (4 + effective / n) / (n + 4 + 2 * effective / n)
        self.step_path_rate = (effective + 2) / (n + effective + 5)
        self.path_rate = 2 / ((n + 1.3) ** 2 + effective)
        self.guess_rate = min(1 - self.path_rate,
                              2 * (effective - 2 + 1 / effective) / ((n + 2) ** 2 + effective))
        extra_damping = max(0, math.sqrt((effective - 1) / (n + 1)) - 1)
        self.damping = 1 + 2 * extra_damping + self.step_path_rate
        # Average length of a random n-dimensional step.
        self.expected_length = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))

        # Running averages of recent moves, and the shape of the guess cloud.
        self.shape_path = np.zeros(n)
        self.step_path = np.zeros(n)
        self.covariance = np.eye(n)         # starts as a round cloud

    def ask(self):
        """New guesses, one per row. returns 10 points in search space(4D), 
        each point is drawn randomely from a multivariate normal distribution 
        with mean=self.mean and covariance=self.sigma^2 * self.covariance."""
        # Split the cloud's shape into directions and how far it stretches along each.
        variances, self.directions = np.linalg.eigh(self.covariance)
        self.stretch = np.sqrt(np.maximum(variances, 1e-20))

        random_steps = self.rng.standard_normal((self.population, self.n))
        self.steps = (random_steps * self.stretch) @ self.directions.T
        return self.mean + self.sigma * self.steps

    def tell(self, costs):
        """Learn from the cost of each guess from the last ask()."""
        self.rounds += 1

        # Move the centre towards the best half of the guesses.
        best_first = np.argsort(costs)
        best_steps = self.steps[best_first[:len(self.weights)]]
        move = self.weights @ best_steps
        self.mean = self.mean + self.sigma * move

        # Step path: are recent moves all heading the same way?
        round_move = self.directions @ ((self.directions.T @ move) / self.stretch)
        rate = self.step_path_rate
        self.step_path = ((1 - rate) * self.step_path
                          + math.sqrt(rate * (2 - rate) * self.effective) * round_move)
        path_length = np.linalg.norm(self.step_path)

        # Pause the shape path while the step path is unusually long.
        start_up_correction = math.sqrt(1 - (1 - rate) ** (2 * self.rounds))
        limit = (1.4 + 2 / (self.n + 1)) * self.expected_length
        path_is_normal = path_length / start_up_correction < limit

        rate = self.shape_path_rate
        self.shape_path = (1 - rate) * self.shape_path
        if path_is_normal:
            self.shape_path = self.shape_path + math.sqrt(rate * (2 - rate) * self.effective) * move

        # Stretch the cloud along directions that worked.
        from_path = np.outer(self.shape_path, self.shape_path)
        if not path_is_normal:
            from_path = from_path + rate * (2 - rate) * self.covariance
        from_guesses = (best_steps.T * self.weights) @ best_steps
        keep = 1 - self.path_rate - self.guess_rate
        self.covariance = (keep * self.covariance
                           + self.path_rate * from_path
                           + self.guess_rate * from_guesses)

        # Longer steps if moves keep agreeing, shorter if they cancel out.
        growth = (self.step_path_rate / self.damping) * (path_length / self.expected_length - 1)
        self.sigma *= math.exp(min(1.0, growth))
