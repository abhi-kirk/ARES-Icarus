# Rocket sims

Headless OpenRocket runs for the airframes in this tree. A flight is a JSON case. The runner flies the means once for each discrete choice, then a Monte Carlo cloud around those means.

OpenRocket has to be installed locally. The runner uses the standard macOS app location, or the directory in `OPENROCKET_APP`. It runs the Java runtime bundled in that app. The Python side is [orhelper](https://pypi.org/project/orhelper/).

```bash
cd rockets/sim
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python -m hprsim ../icarus-i/preflight/2026-12-12/case.json
```

Charts, `summary.json`, and `samples.csv` land next to the case file. `charts.html` opens with a Spearman heatmap of every varied input against every result, then one line per flight through all of those factors, then the gate boxes. Each panel is also a PNG.

## What a case can say

Continuous inputs take `mean`, `std`, and `tolerance`, plus a `unit`. Draws come from a normal distribution and are kept only when they fall inside mean ± tolerance. A tolerance of 0, or a standard deviation of 0, stays on the mean. `tolerance` is the measurement bound: a value outside it is not a flight you are willing to claim.

`rail_length` is a list of `values`. Each value gets its own full cloud, so a 6 ft rail and an 8 ft rail are reported separately.

Units the loader accepts: `g`, `kg`, `in`, `ft`, `m`, `mph`, `m/s`, `ft/s`, `deg`, `F`, `C`, `K`, `Pa`, `hPa`, `cal`.

The rocket file is LOC's PK-48 RockSim model (`models/pk-48-loc-iv.rkt`, dated 2019-06-24, 38 mm motor mount). OpenRocket imports it. The published copy is the "LOC IV Rocksim" attachment, `PK-48-Loc-IV-3.zip`, on the LOC IV product page.

## What gets recorded

Stability is the minimum margin while the motor is still burning and the rocket is faster than 30 m/s, about 100 ft/s. The first fraction of a second off a tilted rail is a large angle of attack, and that transient is not the margin.

Opening speed and landing speed are the vertical component. The total speed at apogee still includes the sideways arc from wind and from the rail angle.

Wind direction is the direction the wind comes from. 0 is north and 90 is east. The rail is tilted into that wind.

## Post-flight comparison

`hprsim.compare` reads a Featherweight Blue Raven 2 low-rate `.xlsx` or `.csv` export with the standard library (no `openpyxl` required), aligns liftoff `t0`, and compares flight metrics against a preflight directory's nominal row and Monte Carlo `p10–p90` band. Pass `--rail-ft` when the preflight covers multiple rail lengths:

```bash
cd rockets/sim
.venv/bin/python -m hprsim.compare path/to/low_rate.xlsx ../icarus-i/preflight/2026-12-12 --rail-ft 6 --out /tmp/raven-compare
.venv/bin/python -m unittest discover -s tests -v
```

Column aliases and `Sync`-based low-rate/high-rate merging still need verification against the first Phase A `.xlsx` export. See `tests/fixtures/blueraven_synth_note.md`.
