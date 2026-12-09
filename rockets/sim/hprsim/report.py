"""Summarize a batch of flights and write the preflight files."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from hprsim.charts import histogram
from hprsim.config import Case, Gate

FT = 0.3048
MPS_TO_FTS = 1.0 / FT
M_TO_FT = 1.0 / FT


def _finite(rows: list[dict], key: str) -> np.ndarray:
    return np.array([row[key] for row in rows if np.isfinite(row.get(key, np.nan))], dtype=float)


def band(rows: list[dict], key: str) -> dict:
    values = _finite(rows, key)
    if values.size == 0:
        return {"n": 0}
    return {
        "n": int(values.size),
        "mean": float(np.mean(values)),
        "std": float(np.std(values, ddof=1)) if values.size > 1 else 0.0,
        "p05": float(np.percentile(values, 5)),
        "p50": float(np.percentile(values, 50)),
        "p95": float(np.percentile(values, 95)),
        "min": float(np.min(values)),
        "max": float(np.max(values)),
    }


def _gate_value(gate: Gate, row: dict) -> float:
    key = {
        "rail_exit": "rail_exit_mps",
        "stability_min": "stability_min_cal",
        "stability_max": "stability_min_cal",
        "landing": "landing_mps",
        "opening": "deploy_mps",
    }[gate.name]
    return row[key]


def passes(row: dict, gates: list[Gate]) -> bool:
    for gate in gates:
        value = _gate_value(gate, row)
        if not np.isfinite(value):
            return False
        limit = gate.value_si
        if gate.sense == "min" and value < limit:
            return False
        if gate.sense == "max" and value > limit:
            return False
    return True


def imperial_row(row: dict) -> dict:
    out = dict(row)
    out["rail_length_ft"] = row["rail_length_m"] / FT
    out["apogee_ft"] = row["apogee_m"] * M_TO_FT
    out["rail_exit_ft_s"] = row["rail_exit_mps"] * MPS_TO_FTS
    out["landing_ft_s"] = row["landing_mps"] * MPS_TO_FTS
    out["deploy_ft_s"] = row["deploy_mps"] * MPS_TO_FTS
    out["drift_ft"] = row["drift_m"] * M_TO_FT
    out["empty_mass_g"] = row["empty_mass_kg"] * 1000.0
    out["liftoff_mass_g"] = row["liftoff_mass_kg"] * 1000.0
    out["cg_from_nose_in"] = row["cg_from_nose_m"] / 0.0254
    out["wind_mph"] = row["wind_speed_mps"] / 0.44704
    out["temperature_f"] = (row["temperature_k"] - 273.15) * 9.0 / 5.0 + 32.0
    out["pressure_hpa"] = row["pressure_pa"] / 100.0
    return out


COLUMNS = [
    "kind",
    "rail_length_ft",
    "delay_s",
    "empty_mass_g",
    "cg_from_nose_in",
    "rail_angle_deg",
    "wind_mph",
    "wind_direction_deg",
    "temperature_f",
    "pressure_hpa",
    "liftoff_mass_g",
    "apogee_ft",
    "time_to_apogee_s",
    "rail_exit_ft_s",
    "stability_min_cal",
    "stability_burnout_cal",
    "optimum_delay_s",
    "deploy_ft_s",
    "landing_ft_s",
    "drift_ft",
    "max_velocity_mps",
    "flight_s",
    "passes_gates",
    "status",
]


def write_outputs(case: Case, nominal: list[dict], monte_carlo: list[dict], out_dir: Path) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    display = [imperial_row(row) for row in nominal + monte_carlo]
    for row, source in zip(display, nominal + monte_carlo):
        row["passes_gates"] = passes(source, case.gates)

    with (out_dir / "samples.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=COLUMNS, extrasaction="ignore")
        writer.writeheader()
        for row in display:
            writer.writerow({key: row.get(key, "") for key in COLUMNS})

    clouds: dict[str, dict] = {}
    rails = sorted({row["rail_length_m"] for row in monte_carlo})
    for rail in rails:
        group = [row for row in monte_carlo if row["rail_length_m"] == rail]
        shown = [imperial_row(row) for row in group]
        pass_count = sum(1 for row in group if passes(row, case.gates))
        clouds[f"{rail / FT:.0f}ft"] = {
            "n": len(group),
            "pass_rate": pass_count / len(group) if group else 0.0,
            "apogee_ft": band(shown, "apogee_ft"),
            "rail_exit_ft_s": band(shown, "rail_exit_ft_s"),
            "stability_min_cal": band(shown, "stability_min_cal"),
            "optimum_delay_s": band(shown, "optimum_delay_s"),
            "deploy_ft_s": band(shown, "deploy_ft_s"),
            "landing_ft_s": band(shown, "landing_ft_s"),
            "drift_ft": band(shown, "drift_ft"),
        }

    nominal_out = []
    for row in nominal:
        shown = imperial_row(row)
        nominal_out.append({
            "rail_length_ft": round(shown["rail_length_ft"], 2),
            "delay_s": row["delay_s"],
            "apogee_ft": round(shown["apogee_ft"], 0),
            "time_to_apogee_s": round(row["time_to_apogee_s"], 2),
            "rail_exit_ft_s": round(shown["rail_exit_ft_s"], 1),
            "stability_min_cal": None if not np.isfinite(row["stability_min_cal"]) else round(row["stability_min_cal"], 2),
            "optimum_delay_s": None if not np.isfinite(row["optimum_delay_s"]) else round(row["optimum_delay_s"], 2),
            "deploy_ft_s": round(shown["deploy_ft_s"], 1),
            "landing_ft_s": round(shown["landing_ft_s"], 1),
            "drift_ft": round(shown["drift_ft"], 0),
            "liftoff_mass_g": round(shown["liftoff_mass_g"], 0),
            "passes_gates": passes(row, case.gates),
        })

    summary = {
        "case": str(case.path),
        "rocket_file": str(case.rocket_file),
        "site": case.site_name,
        "motor": f"{case.motor_manufacturer} {case.motor_designation}",
        "samples_per_rail": case.samples,
        "seed": case.seed,
        "primary_delay_s": case.primary_delay_s,
        "nominal": nominal_out,
        "monte_carlo": clouds,
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")

    mc_shown = [imperial_row(row) for row in monte_carlo]
    histogram(
        out_dir / "rail-exit.png",
        mc_shown,
        "rail_exit_ft_s",
        "Rail-exit speed (ft/s)",
        "Rail exit under the Saturday weather and weigh-in spread",
        [(45.0, "45 ft/s")],
    )
    histogram(
        out_dir / "stability.png",
        mc_shown,
        "stability_min_cal",
        "Minimum stability during the burn (calibers)",
        "Stability under the mass and center-of-gravity spread",
        [(1.0, "1.0"), (2.0, "2.0")],
    )
    histogram(
        out_dir / "apogee.png",
        mc_shown,
        "apogee_ft",
        "Apogee (ft)",
        "Apogee under the Saturday weather and weigh-in spread",
    )
    histogram(
        out_dir / "optimum-delay.png",
        mc_shown,
        "optimum_delay_s",
        "Optimum delay (s)",
        "Optimum delay. The motor can be drilled to 8 s or 10 s.",
        [(8.0, "8 s"), (10.0, "10 s")],
    )
    histogram(
        out_dir / "opening.png",
        mc_shown,
        "deploy_ft_s",
        f"Vertical speed at opening, {case.primary_delay_s:.0f} s delay (ft/s)",
        "Vertical opening speed with the delay drilled to 8 s",
        [(30.0, "30 ft/s")],
    )
    return summary
