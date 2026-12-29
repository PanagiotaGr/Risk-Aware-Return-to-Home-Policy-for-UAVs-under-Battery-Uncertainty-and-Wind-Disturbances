"""Tabular Q-learning for the return decision, trained on a fast surrogate."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

import numpy as np

CONTINUE, RETURN = 0, 1


@dataclass(frozen=True)
class Discretization:
    """Bins over state of charge, distance home and headwind on the way home."""

    soc_bins: int = 25
    distance_bins: int = 25
    wind_bins: int = 7
    max_distance_m: float = 700.0
    max_wind_mps: float = 7.0

    def index(self, soc, distance_m, headwind_mps):
        """Return the table index for a continuous state."""
        def bin_of(value, limit, count):
            return min(count - 1, max(0, int(value / limit * count)))

        return (
            bin_of(soc, 1.0, self.soc_bins),
            bin_of(distance_m, self.max_distance_m, self.distance_bins),
            bin_of(headwind_mps, self.max_wind_mps, self.wind_bins),
        )


@dataclass(frozen=True)
class SurrogateFlight:
    """
    Point-mass out-and-back flight with the Gazebo vehicle's measured power.

    ``power_w`` is the cruise power observed in Gazebo. The wind triangle at a
    fixed airspeed sets the ground speed, as in the real mission manager.
    """

    capacity_wh: float = 10.0
    power_w: float = 196.0
    airspeed_mps: float = 8.0
    max_ground_speed_mps: float = 10.0
    takeoff_wh: float = 0.35
    landing_wh: float = 0.67
    turnaround_time_s: float = 2.5
    turnaround_wh: float = 0.35
    step_s: float = 2.0

    def ground_speed(self, tailwind_mps):
        """Return the ground speed for a signed tailwind."""
        return min(self.max_ground_speed_mps, max(0.5, self.airspeed_mps + tailwind_mps))

    def return_energy_wh(self, distance_m, headwind_mps):
        """Return the energy needed to turn around, fly home and land."""
        overshoot_m = self.ground_speed(headwind_mps) * self.turnaround_time_s
        time_s = (distance_m + overshoot_m) / self.ground_speed(-headwind_mps)
        return self.power_w * time_s / 3600.0 + self.turnaround_wh + self.landing_wh


def train(episodes=400000, seed=7, bins=None, flight=None, gamma=0.999):
    """Train a Q table on random missions and return it with the reward trace."""
    bins = bins or Discretization()
    flight = flight or SurrogateFlight()
    rng = np.random.default_rng(seed)
    shape = (bins.soc_bins, bins.distance_bins, bins.wind_bins, 2)
    # Unvisited states default to RETURN, the conservative action.
    table = np.zeros(shape)
    table[..., CONTINUE] = -1.0
    visits = np.zeros(shape, dtype=int)
    rewards = np.empty(episodes)

    for episode in range(episodes):
        goal_m = rng.uniform(100.0, bins.max_distance_m)
        headwind = rng.uniform(0.0, bins.max_wind_mps)
        # Random starts cover states that a full battery would rarely reach.
        distance = rng.uniform(0.0, 0.8 * goal_m)
        soc = rng.uniform(0.15, 1.0) - flight.takeoff_wh / flight.capacity_wh
        soc = max(0.02, soc)
        epsilon = max(0.05, 1.0 - episode / (0.7 * episodes))
        total = 0.0
        while True:
            observed = min(1.0, max(0.0, soc + rng.normal(0.0, 0.01)))
            wind = max(0.0, headwind + rng.normal(0.0, 0.4))
            state = bins.index(observed, distance, wind)
            action = int(rng.integers(2)) if rng.random() < epsilon else int(
                np.argmax(table[state])
            )
            done, reward = False, 0.0
            heading_home = action == RETURN
            if action == CONTINUE:
                speed = flight.ground_speed(headwind)
                distance += speed * flight.step_s
                draw = flight.power_w * rng.normal(1.0, 0.03)
                soc -= draw * flight.step_s / 3600.0 / flight.capacity_wh
                if soc <= 0.0:
                    done, reward = True, -20.0
                heading_home = distance >= goal_m
            if not done and heading_home:
                needed = flight.return_energy_wh(distance, headwind) * rng.normal(1.0, 0.05)
                home = soc * flight.capacity_wh >= needed
                completed = distance >= goal_m
                done = True
                if home:
                    reward = 10.0 if completed else 3.0 * distance / goal_m
                else:
                    # Failing closer to home is less bad, so a hopeless state still
                    # prefers turning back over flying on.
                    covered = max(0.0, soc) * flight.capacity_wh / needed
                    reward = -20.0 + 5.0 * covered

            visits[state][action] += 1
            rate = max(0.02, 1.0 / visits[state][action] ** 0.6)
            if done:
                target = reward
            else:
                following = bins.index(max(0.0, soc), distance, max(0.0, headwind))
                target = reward + gamma * float(np.max(table[following]))
            table[state][action] += rate * (target - table[state][action])
            total += reward
            if done:
                break
        rewards[episode] = total
    return table, rewards, bins, flight


class QPolicy:
    """Conservative greedy policy over a saved Q table."""

    def __init__(self, table, bins) -> None:
        """Check that the table matches its discretization."""
        table = np.asarray(table, dtype=float)
        expected = (bins.soc_bins, bins.distance_bins, bins.wind_bins, 2)
        if table.shape != expected or not np.all(np.isfinite(table)):
            raise ValueError(f'invalid Q table: shape {table.shape}, expected {expected}')
        self.table = table
        self.bins = bins

    def action(self, soc, distance_m, headwind_mps) -> int:
        """
        Return CONTINUE or RETURN.

        Continuing must beat returning and have a positive expected reward. In a
        state where the learned value is dominated by crashes the two actions are
        nearly tied, and flying further out is never the right way to break a tie.
        """
        values = self.table[self.bins.index(soc, distance_m, headwind_mps)]
        better = values[CONTINUE] > values[RETURN] and values[CONTINUE] > 0.0
        return CONTINUE if better else RETURN

    @classmethod
    def load(cls, path):
        """Load a table written by :func:`save`."""
        payload = json.loads(Path(path).read_text())
        return cls(payload['q_table'], Discretization(**payload['bins']))


def save(path, table, rewards, bins, flight, seed) -> None:
    """Write the table together with everything needed to reproduce it."""
    tail = rewards[-max(1, len(rewards) // 20):]
    payload = {
        'seed': seed,
        'episodes': len(rewards),
        'final_mean_reward': round(float(np.mean(tail)), 4),
        'bins': asdict(bins),
        'surrogate': asdict(flight),
        'q_table': np.round(table, 3).tolist(),
    }
    Path(path).write_text(json.dumps(payload, separators=(',', ':')) + '\n')


def headwind_home(position, wind) -> float:
    """Return the headwind component (m/s) on the direct way home."""
    distance = math.hypot(*position)
    if distance < 1e-6:
        return 0.0
    return max(0.0, (wind[0] * position[0] + wind[1] * position[1]) / distance)
