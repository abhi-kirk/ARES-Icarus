"""Preflight charts.

The joint view is a Spearman heatmap of every varied input against every
flight result, plus a parallel-coordinates plot with one line per flight.
The boxes are the gate margins, one row per rail.
`charts.html` is the page. Each panel is also a PNG.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

RAIL_COLORS = ("#1f4e79", "#c4622d", "#2d6a4f", "#6b4c7a")

LAYOUT = dict(
    template="plotly_white",
    font=dict(family="system-ui, sans-serif", size=13, color="#1c1c1c"),
    paper_bgcolor="#ffffff",
    plot_bgcolor="#ffffff",
    margin=dict(l=90, r=28, t=56, b=48),
)


# Inputs the case is allowed to vary, in the units stored on each sample row.
FACTORS = (
    ("empty_mass_g", "Empty mass (g)"),
    ("cg_from_nose_in", "CG from nose (in)"),
    ("rail_length_ft", "Rail length (ft)"),
    ("rail_angle_deg", "Rail angle (deg)"),
    ("wind_mph", "Wind (mph)"),
    ("wind_direction_deg", "Wind from (deg)"),
    ("temperature_f", "Temperature (F)"),
    ("pressure_hpa", "Pressure (hPa)"),
)

RESULTS = (
    ("rail_exit_ft_s", "Rail exit (ft/s)"),
    ("stability_min_cal", "Stability (cal)"),
    ("apogee_ft", "Apogee (ft)"),
    ("optimum_delay_s", "Optimum delay (s)"),
    ("deploy_ft_s", "Opening (ft/s)"),
    ("landing_ft_s", "Landing (ft/s)"),
    ("drift_ft", "Drift (ft)"),
)


def _column(rows: list[dict], key: str) -> np.ndarray:
    return np.array([row[key] for row in rows], dtype=float)


def _ranks(values: np.ndarray) -> np.ndarray:
    """Average ranks so tied simulator outputs do not invent a correlation."""
    order = np.argsort(values, kind="mergesort")
    ranks = np.empty(values.size, dtype=float)
    ranks[order] = np.arange(1, values.size + 1, dtype=float)
    sorted_values = values[order]
    start = 0
    while start < values.size:
        end = start + 1
        while end < values.size and sorted_values[end] == sorted_values[start]:
            end += 1
        if end > start + 1:
            ranks[order[start:end]] = float(np.mean(ranks[order[start:end]]))
        start = end
    return ranks


def _spearman(x: np.ndarray, y: np.ndarray) -> float:
    mask = np.isfinite(x) & np.isfinite(y)
    x = x[mask]
    y = y[mask]
    if x.size < 3 or np.unique(x).size < 2 or np.unique(y).size < 2:
        return float("nan")
    correlation = np.corrcoef(_ranks(x), _ranks(y))[0, 1]
    return float(correlation)


def _varied(rows: list[dict], columns: tuple[tuple[str, str], ...]) -> list[tuple[str, str]]:
    kept = []
    for key, label in columns:
        if key not in rows[0]:
            continue
        values = _column(rows, key)
        if np.isfinite(values).sum() >= 3 and np.nanstd(values) > 0:
            kept.append((key, label))
    return kept


def sensitivity_figure(rows: list[dict]) -> go.Figure:
    """Spearman rank correlation of each varied input with each result.

    This is the standard first screen of a Monte Carlo sample: which knobs
    move which outputs, and which knobs the sample shows are idle.
    """
    factors = _varied(rows, FACTORS)
    results = _varied(rows, RESULTS)
    matrix = np.array([
        [_spearman(_column(rows, factor), _column(rows, result)) for result, _ in results]
        for factor, _ in factors
    ], dtype=float)
    text = [["" if not np.isfinite(value) else f"{value:+.2f}" for value in row] for row in matrix]
    fig = go.Figure(go.Heatmap(
        z=matrix,
        x=[label for _, label in results],
        y=[label for _, label in factors],
        zmin=-1,
        zmax=1,
        zmid=0,
        colorscale=[[0.0, "#1f4e79"], [0.5, "#f4f4f4"], [1.0, "#c4622d"]],
        colorbar=dict(title="Spearman", ticks="outside"),
        text=text,
        texttemplate="%{text}",
        hovertemplate="%{y} vs %{x}<br>Spearman %{z:.2f}<extra></extra>",
    ))
    fig.update_layout(
        title="Which inputs move the flight",
        xaxis=dict(side="bottom", tickangle=-30),
        yaxis=dict(autorange="reversed"),
        height=420 + 28 * len(factors),
        margin=dict(l=150, r=40, t=60, b=120),
        **{k: v for k, v in LAYOUT.items() if k != "margin"},
    )
    return fig


def factors_figure(rows: list[dict]) -> go.Figure:
    """One polyline per flight through every varied input and every result."""
    short = {
        "empty_mass_g": "Mass (g)",
        "cg_from_nose_in": "CG (in)",
        "rail_length_ft": "Rail (ft)",
        "rail_angle_deg": "Angle (deg)",
        "wind_mph": "Wind (mph)",
        "wind_direction_deg": "Wind from",
        "temperature_f": "Temp (F)",
        "pressure_hpa": "Pressure",
        "rail_exit_ft_s": "Exit (ft/s)",
        "stability_min_cal": "Stability",
        "apogee_ft": "Apogee (ft)",
        "optimum_delay_s": "Delay (s)",
        "deploy_ft_s": "Opening",
        "landing_ft_s": "Landing",
        "drift_ft": "Drift (ft)",
    }
    columns = [(key, short.get(key, label)) for key, label in _varied(rows, FACTORS + RESULTS)]
    rail = _column(rows, "rail_length_ft") if "rail_length_ft" in rows[0] else np.zeros(len(rows))
    dimensions = []
    for key, label in columns:
        values = _column(rows, key)
        finite = values[np.isfinite(values)]
        lo = float(finite.min())
        hi = float(finite.max())
        if lo == hi:
            hi = lo + 1.0
        dimensions.append(dict(
            label=label,
            values=values,
            range=[lo, hi],
        ))
    fig = go.Figure(go.Parcoords(
        line=dict(
            color=rail,
            colorscale=[[0.0, RAIL_COLORS[0]], [1.0, RAIL_COLORS[1]]],
            showscale=True,
            colorbar=dict(title="Rail (ft)"),
        ),
        dimensions=dimensions,
        labelangle=-20,
        labelfont=dict(size=11),
    ))
    fig.update_layout(
        title=dict(text="One line per flight", y=0.97, x=0.01, xanchor="left"),
        height=560,
        margin=dict(l=48, r=70, t=70, b=36),
        **{k: v for k, v in LAYOUT.items() if k != "margin"},
    )
    return fig


@dataclass(frozen=True)
class Panel:
    key: str
    filename: str
    xlabel: str
    title: str
    lines: tuple[tuple[float, str], ...] = ()


def _rails(rows: list[dict]) -> list[float]:
    return sorted({row["rail_length_m"] for row in rows})


def _series(rows: list[dict], rail: float, key: str) -> np.ndarray:
    values = [row[key] for row in rows if row["rail_length_m"] == rail and np.isfinite(row.get(key, np.nan))]
    return np.array(values, dtype=float)


def _label_rail(meters: float) -> str:
    feet = meters / 0.3048
    if abs(feet - round(feet)) < 0.05:
        return f"{round(feet):.0f} ft rail"
    return f"{feet:.1f} ft rail"


def _view(values: np.ndarray, lines: tuple[tuple[float, str], ...]) -> tuple[float, float, list[tuple[float, str]]]:
    """Axis span around the data. A gate line is drawn when it sits near that span."""
    lo = float(values.min())
    hi = float(values.max())
    span = max(hi - lo, 1e-6)
    view_lo = lo - 0.08 * span
    view_hi = hi + 0.18 * span
    shown = []
    for x, text in lines:
        if lo - span <= x <= hi + span:
            shown.append((x, text))
            view_lo = min(view_lo, x - 0.04 * span)
            view_hi = max(view_hi, x + 0.04 * span)
    return view_lo, view_hi, shown


def _add_panel(fig: go.Figure, rows: list[dict], panel: Panel, row: int | None = None) -> tuple[float, float]:
    rails = _rails(rows)
    pooled_parts = [_series(rows, rail, panel.key) for rail in rails if _series(rows, rail, panel.key).size]
    if not pooled_parts:
        return 0.0, 1.0
    pooled = np.concatenate(pooled_parts)
    view_lo, view_hi, lines = _view(pooled, panel.lines)
    axis = {} if row is None else {"row": row, "col": 1}
    for color, rail in zip(RAIL_COLORS, rails):
        values = _series(rows, rail, panel.key)
        if values.size == 0:
            continue
        label = _label_rail(rail)
        fig.add_trace(go.Box(
            x=values,
            name=label,
            legendgroup=label,
            showlegend=False,
            orientation="h",
            boxpoints="all",
            jitter=0.4,
            pointpos=-1.5,
            marker=dict(size=6, opacity=0.7, color=color),
            line=dict(color=color, width=1.5),
            fillcolor=color,
            opacity=0.35,
            hovertemplate="%{x:.4g}<extra>" + label + f"  n={values.size}</extra>",
            quartilemethod="inclusive",
        ), **axis)
    for x, text in lines:
        fig.add_vline(
            x=x,
            line_dash="dash",
            line_color="#222222",
            line_width=1,
            annotation_text=text,
            annotation_position="bottom right",
            annotation_font_size=12,
            **axis,
        )
    return view_lo, view_hi


def _finish(fig: go.Figure, title: str, xlabel: str, view: tuple[float, float], height: int) -> go.Figure:
    fig.update_layout(
        title=title,
        xaxis_title=xlabel,
        xaxis_range=list(view),
        boxgap=0.35,
        boxmode="group",
        showlegend=False,
        height=height,
        **LAYOUT,
    )
    fig.update_xaxes(showgrid=True, gridcolor="#ececec", zeroline=False)
    fig.update_yaxes(showgrid=False, categoryorder="array", categoryarray=["8 ft rail", "6 ft rail"])
    return fig


def write_charts(out_dir: Path, rows: list[dict], panels: list[Panel]) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    for panel in panels:
        saved = go.Figure()
        view = _add_panel(saved, rows, panel)
        _finish(saved, panel.title, panel.xlabel, view, 380)
        saved.write_image(out_dir / panel.filename, width=980, height=440, scale=2)

    dashboard = make_subplots(
        rows=len(panels),
        cols=1,
        subplot_titles=[panel.title for panel in panels],
        vertical_spacing=0.06,
    )
    for index, panel in enumerate(panels, start=1):
        view = _add_panel(dashboard, rows, panel, row=index)
        dashboard.update_xaxes(range=list(view), title_text=panel.xlabel, row=index, col=1)
    dashboard.update_layout(
        title="Monte Carlo",
        height=340 * len(panels),
        boxgap=0.35,
        boxmode="group",
        showlegend=False,
        **LAYOUT,
    )
    dashboard.update_annotations(font_size=14)
    dashboard.update_yaxes(categoryorder="array", categoryarray=["8 ft rail", "6 ft rail"])

    sensitivity = sensitivity_figure(rows)
    factors = factors_figure(rows)
    sensitivity.write_image(out_dir / "sensitivity.png", width=1100, height=640, scale=2)
    factors.write_image(out_dir / "factors.png", width=1400, height=620, scale=2)

    parts = [
        ("Which inputs move the flight", "Spearman rank correlation of each varied input with each result. A cell near zero is an input this sample does not move.", sensitivity),
        ("Every flight, all factors", "One line is one flight. The line runs from the inputs on the left through the results on the right. Color is the rail length.", factors),
        ("The gates", "Each box is one result. The 6 ft rail is the top row.", dashboard),
    ]
    body = []
    for index, (heading, note, fig) in enumerate(parts):
        fragment = fig.to_html(full_html=False, include_plotlyjs="cdn" if index == 0 else False)
        body.append(f"<h2>{heading}</h2><p>{note}</p>{fragment}")
    page = (
        "<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
        "<title>Monte Carlo</title>"
        "<style>body{font-family:system-ui,sans-serif;margin:28px;color:#1c1c1c}"
        "h2{font-weight:560;margin-top:36px}p{max-width:68ch}</style></head><body>"
        + "\n".join(body)
        + "</body></html>\n"
    )
    (out_dir / "charts.html").write_text(page)
