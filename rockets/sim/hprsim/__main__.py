"""Run a case file.

    python -m hprsim path/to/case.json
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from hprsim.config import load_case
from hprsim.flight import FlightSession
from hprsim.report import write_outputs
from hprsim.sample import discrete_grid, draw_continuous, mean_continuous

import numpy as np


def _attach(row: dict, drawn: dict, kind: str) -> dict:
    row["kind"] = kind
    row["rail_length_m"] = drawn["rail_length"]
    row["empty_mass_kg"] = drawn["empty_mass"]
    row["cg_from_nose_m"] = drawn["cg_from_nose"]
    row["rail_angle_deg"] = drawn["rail_angle"]
    row["wind_speed_mps"] = drawn["wind_speed"]
    row["wind_direction_deg"] = drawn["wind_direction"]
    row["temperature_k"] = drawn["temperature"]
    row["pressure_pa"] = drawn["pressure"]
    return row


def run(case_path: Path, out_dir: Path | None) -> None:
    case = load_case(case_path)
    out_dir = out_dir or case_path.parent
    nominal = []
    monte_carlo = []
    means = mean_continuous(case)
    rng = np.random.default_rng(case.seed)
    grid = discrete_grid(case)

    with FlightSession(case) as session:
        for discrete in grid:
            drawn = {**means, **discrete}
            for delay in case.delays_s:
                nominal.append(_attach(session.fly(drawn, delay), drawn, "nominal"))
        for discrete in grid:
            for _ in range(case.samples):
                drawn = {**draw_continuous(rng, case), **discrete}
                monte_carlo.append(_attach(session.fly(drawn, case.primary_delay_s), drawn, "monte_carlo"))

    summary = write_outputs(case, nominal, monte_carlo, out_dir)
    print(f"wrote {out_dir}")
    for rail, cloud in summary["monte_carlo"].items():
        delay = cloud["optimum_delay_s"]
        exit_speed = cloud["rail_exit_ft_s"]
        print(
            f"{rail}: pass {cloud['pass_rate']:.0%}, "
            f"rail exit p05 {exit_speed.get('p05', float('nan')):.1f} ft/s, "
            f"optimum delay p50 {delay.get('p50', float('nan')):.2f} s"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description="Run an HPR case through OpenRocket.")
    parser.add_argument("case", type=Path)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    try:
        run(args.case, args.out)
    except Exception as exc:
        print(f"{exc.__class__.__name__}: {exc}", file=sys.stderr)
        raise


if __name__ == "__main__":
    main()
