"""Preflight charts. One figure per question the delay decision depends on."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

RAIL_COLORS = ("#1f4e79", "#b85c38", "#2d6a4f", "#6b4c7a")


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


def histogram(path: Path, rows: list[dict], key: str, xlabel: str, title: str, lines: list[tuple[float, str]] | None = None) -> None:
    fig, ax = plt.subplots(figsize=(7.2, 4.4))
    rails = _rails(rows)
    pooled = np.concatenate([_series(rows, rail, key) for rail in rails if _series(rows, rail, key).size])
    bins = 16 if pooled.size == 0 else np.linspace(float(pooled.min()), float(pooled.max()), 17)
    for color, rail in zip(RAIL_COLORS, rails):
        values = _series(rows, rail, key)
        if values.size == 0:
            continue
        ax.hist(values, bins=bins, color=color, alpha=0.55, label=f"{_label_rail(rail)}  n={values.size}")
    if pooled.size and lines:
        lo = float(pooled.min())
        hi = float(pooled.max())
        span = max(hi - lo, 1e-6)
        view_lo = lo - 0.12 * span
        view_hi = hi + 0.12 * span
        for x, text in lines:
            if not (lo - span <= x <= hi + span):
                continue
            view_lo = min(view_lo, x - 0.04 * span)
            view_hi = max(view_hi, x + 0.04 * span)
            ax.axvline(x, color="#111111", linewidth=1.0, linestyle="--", label=text)
        ax.set_xlim(view_lo, view_hi)
    ax.set_xlabel(xlabel)
    ax.set_ylabel("Flights")
    ax.set_title(title)
    ax.legend(frameon=False, loc="upper right")
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)
