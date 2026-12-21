"""Compare a Blue Raven flight log against a preflight OpenRocket run.

    python -m hprsim.compare path/to/log.xlsx path/to/preflight_dir

The existing `python -m hprsim <case.json>` runner is unchanged. This
module is a separate entry point.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

from hprsim.blueraven import BlueRavenError, parse_flight

FT_M = 0.3048

COMPARE_METRICS = (
    ("apogee_ft", "apogee_ft", "ft"),
    ("time_to_apogee_s", "time_to_apogee_s", "s"),
    ("landing_ft_s", "landing_ft_s", "ft/s"),
    ("max_velocity_mps", "max_velocity_mps", "m/s"),
    ("flight_s", "flight_s", "s"),
)

RESIDUALS_NOTE = (
    "Drag and thrust Cd matching against this residual table is a separate "
    "analysis step. The numbers here only line the Raven metrics up with the "
    "OpenRocket preflight nominal and the Monte Carlo p10-p90 band."
)


def _finite(value) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return math.nan
    return number


def load_preflight(preflight_dir: Path) -> tuple[dict, list[dict]]:
    summary_path = preflight_dir / "summary.json"
    samples_path = preflight_dir / "samples.csv"
    if not summary_path.is_file():
        raise FileNotFoundError(summary_path)
    if not samples_path.is_file():
        raise FileNotFoundError(samples_path)
    summary = json.loads(summary_path.read_text())
    with samples_path.open(newline="") as handle:
        samples = list(csv.DictReader(handle))
    return summary, samples


def available_rails(summary: dict) -> list[float]:
    rails = []
    for row in summary.get("nominal", []):
        rail = float(row["rail_length_ft"])
        if rail not in rails:
            rails.append(rail)
    return rails


def pick_nominal(summary: dict, rail_ft: float | None, delay_s: float | None) -> dict:
    delay = float(summary["primary_delay_s"] if delay_s is None else delay_s)
    rails = available_rails(summary)
    if rail_ft is None:
        if len(rails) == 1:
            rail_ft = rails[0]
        else:
            raise BlueRavenError(
                "preflight summary has several rails "
                f"{rails}. Pass --rail-ft. primary_delay_s is {delay}."
            )
    matches = [
        row
        for row in summary.get("nominal", [])
        if abs(float(row["rail_length_ft"]) - float(rail_ft)) < 1e-6
        and abs(float(row["delay_s"]) - delay) < 1e-6
    ]
    if not matches:
        raise BlueRavenError(
            f"no nominal row for rail {rail_ft} ft and delay {delay} s. "
            f"Available rails: {rails}"
        )
    return matches[0]


def nominal_from_samples(samples: list[dict], rail_ft: float, delay_s: float) -> dict:
    matches = [
        row
        for row in samples
        if row.get("kind") == "nominal"
        and abs(_finite(row.get("rail_length_ft")) - rail_ft) < 1e-6
        and abs(_finite(row.get("delay_s")) - delay_s) < 1e-6
    ]
    if not matches:
        raise BlueRavenError(
            f"samples.csv has no nominal row for rail {rail_ft} ft and delay {delay_s} s"
        )
    return matches[0]


def monte_carlo_band(samples: list[dict], rail_ft: float, key: str) -> dict:
    values = []
    for row in samples:
        if row.get("kind") != "monte_carlo":
            continue
        if abs(_finite(row.get("rail_length_ft")) - rail_ft) > 1e-6:
            continue
        value = _finite(row.get(key))
        if math.isfinite(value):
            values.append(value)
    if not values:
        return {"n": 0, "p10": math.nan, "p50": math.nan, "p90": math.nan}
    array = np.array(values, dtype=float)
    return {
        "n": int(array.size),
        "p10": float(np.percentile(array, 10)),
        "p50": float(np.percentile(array, 50)),
        "p90": float(np.percentile(array, 90)),
    }


def _delta_pct(actual: float, nominal: float) -> float | None:
    if not math.isfinite(actual) or not math.isfinite(nominal) or nominal == 0:
        return None
    return (actual - nominal) / nominal * 100.0


def compare_flight(
    log_path: Path,
    preflight_dir: Path,
    *,
    sheet: str | None = None,
    time_col: str | None = None,
    alt_col: str | None = None,
    vel_col: str | None = None,
    accel_col: str | None = None,
    event_col: str | None = None,
    t0: float | None = None,
    rail_ft: float | None = None,
    delay_s: float | None = None,
    synthetic: bool = False,
) -> dict:
    flight = parse_flight(
        log_path,
        sheet=sheet,
        time_col=time_col,
        alt_col=alt_col,
        vel_col=vel_col,
        accel_col=accel_col,
        event_col=event_col,
        t0=t0,
    )
    summary, samples = load_preflight(preflight_dir)
    nominal_summary = pick_nominal(summary, rail_ft, delay_s)
    rail = float(nominal_summary["rail_length_ft"])
    delay = float(nominal_summary["delay_s"])
    nominal_sample = nominal_from_samples(samples, rail, delay)

    actuals = {
        "apogee_ft": flight.metrics["apogee_ft"],
        "time_to_apogee_s": flight.metrics["time_to_apogee_s"],
        "landing_ft_s": flight.metrics["landing_ft_s"],
        "max_velocity_mps": flight.metrics["max_velocity_mps"],
        "flight_s": flight.metrics["flight_s"],
    }
    nominals = {
        "apogee_ft": _finite(nominal_summary.get("apogee_ft", nominal_sample.get("apogee_ft"))),
        "time_to_apogee_s": _finite(
            nominal_summary.get("time_to_apogee_s", nominal_sample.get("time_to_apogee_s"))
        ),
        "landing_ft_s": _finite(nominal_summary.get("landing_ft_s", nominal_sample.get("landing_ft_s"))),
        "max_velocity_mps": _finite(nominal_sample.get("max_velocity_mps")),
        "flight_s": _finite(nominal_sample.get("flight_s")),
    }

    rows = []
    for key, sample_key, unit in COMPARE_METRICS:
        actual = _finite(actuals[key])
        nominal = _finite(nominals[key])
        band = monte_carlo_band(samples, rail, sample_key)
        inside = (
            math.isfinite(actual)
            and math.isfinite(band["p10"])
            and math.isfinite(band["p90"])
            and band["p10"] <= actual <= band["p90"]
        )
        delta = actual - nominal if math.isfinite(actual) and math.isfinite(nominal) else math.nan
        rows.append(
            {
                "metric": key,
                "unit": unit,
                "actual": actual,
                "preflight_nominal": nominal,
                "delta": delta,
                "delta_pct": _delta_pct(actual, nominal),
                "mc_p10": band["p10"],
                "mc_p50": band["p50"],
                "mc_p90": band["p90"],
                "mc_n": band["n"],
                "inside_band": inside,
            }
        )

    return {
        "synthetic_fixture": bool(synthetic),
        "postflight_residuals_note": RESIDUALS_NOTE,
        "log": str(log_path),
        "preflight_dir": str(preflight_dir),
        "sheet": flight.sheet,
        "sheet_names": flight.sheet_names,
        "headers": flight.headers,
        "column_map": flight.metrics["column_map"],
        "column_units": flight.metrics["column_units"],
        "t0_s": flight.t0_s,
        "t0_source": flight.t0_source,
        "ground_alt_m": flight.ground_alt_m,
        "accel_axis_note": flight.accel_axis_note,
        "rail_ft": rail,
        "delay_s": delay,
        "motor": summary.get("motor"),
        "site": summary.get("site"),
        "flight_metrics": {
            key: flight.metrics[key]
            for key in (
                "apogee_m",
                "apogee_ft",
                "time_to_apogee_s",
                "max_velocity_mps",
                "max_accel_g",
                "landing_t_s",
                "landing_speed_mps",
                "landing_ft_s",
                "landing_speed_window",
                "flight_s",
                "sample_rate_hz_median",
                "batt_min_v",
                "n_rows",
                "sync_merge",
            )
        },
        "warnings": flight.warnings,
        "rows": rows,
        "_aligned_rows": flight.rows,
    }


def format_table(result: dict) -> str:
    banner = (
        "SYNTHETIC FIXTURE: these actuals come from a generated log, not a Blue Raven download."
        if result["synthetic_fixture"]
        else "Blue Raven log compared with the OpenRocket preflight."
    )
    lines = [
        banner,
        f"t0 = {result['t0_s']:.4f} s (source: {result['t0_source']})",
        f"rail {result['rail_ft']:.0f} ft, delay {result['delay_s']:.1f} s",
        "",
        "| metric | actual | preflight nominal | delta | delta % | MC p10-p90 | inside_band |",
        "| --- | ---: | ---: | ---: | ---: | --- | --- |",
    ]
    for row in result["rows"]:
        delta_pct = "n/a" if row["delta_pct"] is None else f"{row['delta_pct']:.2f}"
        lines.append(
            "| {metric} ({unit}) | {actual:.3f} | {nominal:.3f} | {delta:.3f} | {pct} | "
            "{p10:.3f}-{p90:.3f} | {inside} |".format(
                metric=row["metric"],
                unit=row["unit"],
                actual=row["actual"],
                nominal=row["preflight_nominal"],
                delta=row["delta"],
                pct=delta_pct,
                p10=row["mc_p10"],
                p90=row["mc_p90"],
                inside=str(row["inside_band"]).lower(),
            )
        )
    lines.append("")
    lines.append(result["postflight_residuals_note"])
    if result["warnings"]:
        lines.append("")
        lines.append("Warnings:")
        for warning in result["warnings"]:
            lines.append(f"- {warning}")
    return "\n".join(lines) + "\n"


def _json_ready(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: _json_ready(v) for k, v in value.items() if k != "_aligned_rows"}
    if isinstance(value, list):
        return [_json_ready(v) for v in value]
    return value


def write_plots(result: dict, out_dir: Path) -> list[str]:
    """Write altitude and velocity traces. Plotly is already a sim dependency."""
    written: list[str] = []
    rows = result.get("_aligned_rows") or []
    if not rows:
        return written
    try:
        import plotly.graph_objects as go
        from plotly.subplots import make_subplots
    except ImportError:
        result.setdefault("warnings", []).append("plotly is not available; skipped plots")
        return written

    t = [row["t_s"] for row in rows]
    alt_ft = [row["alt_m"] / FT_M if math.isfinite(row["alt_m"]) else None for row in rows]
    vel = [row.get("vel_mps") for row in rows]
    fig = make_subplots(rows=2, cols=1, shared_xaxes=True, subplot_titles=("Altitude AGL", "Vertical velocity"))
    fig.add_trace(go.Scatter(x=t, y=alt_ft, name="alt_ft", mode="lines"), row=1, col=1)
    fig.add_trace(go.Scatter(x=t, y=vel, name="vel_mps", mode="lines"), row=2, col=1)
    fig.update_xaxes(title_text="t since liftoff (s)", row=2, col=1)
    fig.update_yaxes(title_text="ft", row=1, col=1)
    fig.update_yaxes(title_text="m/s", row=2, col=1)
    fig.update_layout(title="Blue Raven aligned flight", template="plotly_white", height=640)
    html_path = out_dir / "comparison.html"
    fig.write_html(html_path, include_plotlyjs="cdn")
    written.append(str(html_path))
    png_path = out_dir / "comparison.png"
    try:
        fig.write_image(png_path)
        written.append(str(png_path))
    except Exception as exc:
        result.setdefault("warnings", []).append(f"PNG export skipped: {exc}")
    return written


def write_outputs(result: dict, out_dir: Path) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    plots = write_plots(result, out_dir)
    payload = _json_ready(result)
    payload["plots"] = plots
    json_path = out_dir / "comparison.json"
    json_path.write_text(json.dumps(payload, indent=2) + "\n")
    table = format_table(result)
    (out_dir / "comparison.md").write_text(table)
    payload["comparison_json"] = str(json_path)
    return payload


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Compare a Blue Raven .xlsx or .csv log with a preflight directory."
    )
    parser.add_argument("log", type=Path, help="Blue Raven .xlsx or .csv export")
    parser.add_argument("preflight_dir", type=Path, help="Directory with summary.json and samples.csv")
    parser.add_argument("--out", type=Path, default=None, help="Output directory (default: <log>-compare)")
    parser.add_argument("--sheet", default=None)
    parser.add_argument("--time-col", default=None)
    parser.add_argument("--alt-col", default=None)
    parser.add_argument("--vel-col", default=None)
    parser.add_argument("--accel-col", default=None)
    parser.add_argument("--event-col", default=None)
    parser.add_argument("--t0", type=float, default=None, help="Liftoff time on the raw log clock")
    parser.add_argument("--rail-ft", type=float, default=None)
    parser.add_argument("--delay-s", type=float, default=None)
    parser.add_argument(
        "--synthetic",
        action="store_true",
        help="Mark the comparison as coming from a synthetic fixture",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    out_dir = args.out or args.log.with_name(args.log.stem + "-compare")
    try:
        result = compare_flight(
            args.log,
            args.preflight_dir,
            sheet=args.sheet,
            time_col=args.time_col,
            alt_col=args.alt_col,
            vel_col=args.vel_col,
            accel_col=args.accel_col,
            event_col=args.event_col,
            t0=args.t0,
            rail_ft=args.rail_ft,
            delay_s=args.delay_s,
            synthetic=args.synthetic,
        )
        write_outputs(result, out_dir)
    except (BlueRavenError, FileNotFoundError, OSError) as exc:
        print(f"{exc.__class__.__name__}: {exc}", file=sys.stderr)
        return 1
    print(format_table(result), end="")
    print(f"wrote {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
