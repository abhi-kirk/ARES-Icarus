"""Draw one flight's inputs from a case."""

from __future__ import annotations

import itertools

import numpy as np

from hprsim.config import Case, Spread


def draw_spread(rng: np.random.Generator, factor: Spread) -> float:
    """One truncated-normal draw, returned in SI (degrees stay in degrees)."""
    mean = factor.mean_si
    std = factor.std_si
    tol = factor.tolerance_si
    if std == 0 or tol == 0:
        return mean
    for _ in range(10000):
        value = float(rng.normal(mean, std))
        if abs(value - mean) <= tol:
            return value
    return float(np.clip(mean, mean - tol, mean + tol))


def discrete_grid(case: Case) -> list[dict[str, float]]:
    """Every combination of the discrete inputs, values in SI."""
    names = list(case.choices)
    lists = [case.choices[name].values_si for name in names]
    grid = []
    for combo in itertools.product(*lists):
        grid.append(dict(zip(names, combo)))
    return grid


def draw_continuous(rng: np.random.Generator, case: Case) -> dict[str, float]:
    return {name: draw_spread(rng, factor) for name, factor in case.spreads.items()}


def mean_continuous(case: Case) -> dict[str, float]:
    return {name: factor.mean_si for name, factor in case.spreads.items()}
