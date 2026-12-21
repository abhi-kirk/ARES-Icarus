"""Read a Featherweight Blue Raven 2 flight log and extract flight metrics.

The phone app exports a summary, a low-rate (~50 Hz) log, and a high-rate
(~500 Hz) log. Those usually arrive as separate `.xlsx` (or `.csv`) files.
Low-rate and high-rate rows share a `Sync` millisecond counter that rolls
over every 250 ms. This module reads one file (or one sheet) at a time.
Merging low-rate and high-rate on `Sync` is left unimplemented until a real
Phase A export from the board on the bench is in hand.

`.xlsx` is read with the standard library (`zipfile` + `xml.etree`). No
third-party spreadsheet package is required.

Column names on Blue Raven exports change with firmware and with the sheet.
Headers are matched case-insensitively against an alias table. If `t_s` or
`alt_m` cannot be chosen without guessing, the reader raises and lists the
headers and sheet names it actually found.

Public firmware notes (not yet checked against this board's Phase A file):
low-rate logs carry `Flight_Time_(s)`, `Baro_Altitude_AGL_(feet)`,
`Velocity_Up` (ft/s), `Axial Accel (Gs)`, `Batt_Volts`, `Baro_Press_(atm)`,
a 0/1 `Liftoff` flag, and `Sync`. High-rate logs carry body-axis
`Accel_X`/`Y`/`Z` and typically no altitude. `Flight_Time_(s)` is already
near zero at the logger's liftoff detect and is negative on the pad.
Wall-clock `Year`/`Month`/`Day`/`Time` cells can show download time rather
than flight time on some app builds, so they are never used as the flight
clock.
"""

from __future__ import annotations

import csv
import math
import re
import statistics
import zipfile
from dataclasses import dataclass, field
from pathlib import Path
from xml.etree import ElementTree as ET

FT_M = 0.3048
ATM_PA = 101325.0
G0 = 9.80665

# Required canonical fields. Everything else is optional.
REQUIRED_FIELDS = ("t_s", "alt_m")

# Each alias is stored already normalized (see `normalize_header`).
# Ranked groups: the first group that matches any header wins. A later
# group is ignored once an earlier group has a hit. Two headers in the
# same winning group is ambiguous and fails.
#
# Documented Blue Raven names sit in the first group. The looser names
# from the importer handoff sit later so a real export still maps, and a
# homemade CSV still maps, without treating `Accel_X` as axial when
# `Axial Accel (Gs)` is present.
FIELD_ALIASES: dict[str, tuple[tuple[str, ...], ...]] = {
    "t_s": (
        (
            "flight_time_(s)",
            "flight_time_s",
            "flight_time",
            "flight time (s)",
            "flight time",
        ),
        ("t_s", "time (s)", "time_s", "time(s)"),
        ("time", "t"),
    ),
    "alt_m": (
        (
            "baro_altitude_agl_(feet)",
            "baro_altitude_agl_feet",
            "baro_altitude_agl",
            "baro altitude agl (feet)",
            "baro altitude agl",
        ),
        (
            "baro_press_alt_(ft)",
            "baro_press_alt_ft",
            "altitude (ft)",
            "alt_ft",
            "agl (ft)",
            "agl_ft",
            "baro alt (m)",
            "baro_alt_m",
            "alt_m",
            "altitude_m",
            "altitude (m)",
        ),
        (
            "baro_altitude_asl_(feet)",
            "baro_altitude_asl",
            "inertial_altitude",
            "altitude",
            "alt",
        ),
    ),
    "vel_mps": (
        ("velocity_up", "vel_up", "vertical velocity", "vertical_velocity"),
        ("vel_z", "velocity_z", "vel_mps", "velocity (m/s)", "velocity_mps"),
        ("fps", "velocity (ft/s)", "vel_ft_s", "velocity_ft_s"),
    ),
    "accel_g": (
        (
            "axial accel (gs)",
            "axial accel (g)",
            "axial_accel_(gs)",
            "axial_accel_gs",
            "axial_accel_g",
            "axial_accel",
            "a_axial",
        ),
        ("accel_g", "accel (g)", "acceleration (g)"),
        ("accel_x", "accel x", "g"),
    ),
    "press_pa": (
        (
            "baro_press_(atm)",
            "baro_press_atm",
            "baro press (atm)",
            "pressure (atm)",
        ),
        (
            "press_pa",
            "pressure_pa",
            "pressure (pa)",
            "baro_press_pa",
        ),
        (
            "press_hpa",
            "pressure_hpa",
            "pressure (hpa)",
            "baro_press_hpa",
            "pressure",
        ),
    ),
    "batt_v": (
        ("batt_volts", "batt volts", "battery_v", "batt_v", "battery (v)", "vbat"),
    ),
    "event": (
        ("liftoff", "launch_detect", "launch detect"),
        ("event", "state", "flight_state", "flight state"),
    ),
    "sync": (("sync", "sync_code", "sync code"),),
}

# Sheet-name tokens, best first. Low-rate is preferred because the
# comparison needs barometric altitude, which high-rate logs omit.
SHEET_PREFERENCE = (
    ("low", "lr", "low-rate", "low_rate", "lowrate"),
    ("flight",),
    ("data",),
    ("hr", "high", "high-rate", "high_rate", "highrate"),
)


class BlueRavenError(ValueError):
    """A log that cannot be read or mapped without guessing."""


@dataclass
class ColumnMap:
    """Which raw header was chosen for each canonical field."""

    fields: dict[str, str] = field(default_factory=dict)
    units: dict[str, str] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)


@dataclass
class FlightLog:
    """One parsed and aligned flight."""

    path: str
    sheet: str | None
    sheet_names: list[str]
    headers: list[str]
    column_map: ColumnMap
    t0_s: float
    t0_source: str
    ground_alt_m: float
    rows: list[dict]
    metrics: dict
    warnings: list[str]
    accel_axis_note: str | None = None


def normalize_header(name: str) -> str:
    """Lowercase a header and collapse internal whitespace."""
    return " ".join(str(name).strip().lower().split())


def _local(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def list_xlsx_sheets(path: Path) -> list[str]:
    """Return sheet names in workbook order."""
    with zipfile.ZipFile(path) as archive:
        workbook = ET.fromstring(archive.read("xl/workbook.xml"))
    names = []
    for element in workbook.iter():
        if _local(element.tag) == "sheet":
            name = element.attrib.get("name")
            if name:
                names.append(name)
    if not names:
        raise BlueRavenError(f"{path} has no sheets in xl/workbook.xml")
    return names


def _xlsx_sheet_target(archive: zipfile.ZipFile, sheet_name: str) -> str:
    workbook = ET.fromstring(archive.read("xl/workbook.xml"))
    rels = ET.fromstring(archive.read("xl/_rels/workbook.xml.rels"))
    rel_map = {}
    for element in rels.iter():
        if _local(element.tag) == "Relationship":
            rel_map[element.attrib.get("Id")] = element.attrib.get("Target")
    chosen_id = None
    for element in workbook.iter():
        if _local(element.tag) != "sheet":
            continue
        if element.attrib.get("name") == sheet_name:
            for key, value in element.attrib.items():
                if key.endswith("}id") or key == "id" or key.endswith(":id"):
                    chosen_id = value
                    break
            if chosen_id is None:
                # ElementTree keeps Clark notation off attributes; r:id
                # usually appears as the full namespace URI key.
                for key, value in element.attrib.items():
                    if key.endswith("id"):
                        chosen_id = value
                        break
    if chosen_id is None or chosen_id not in rel_map:
        raise BlueRavenError(
            f"sheet {sheet_name!r} is listed in the workbook but has no relationship target"
        )
    target = rel_map[chosen_id].lstrip("/")
    if not target.startswith("xl/"):
        target = "xl/" + target
    return target


def _shared_strings(archive: zipfile.ZipFile) -> list[str]:
    try:
        raw = archive.read("xl/sharedStrings.xml")
    except KeyError:
        return []
    root = ET.fromstring(raw)
    strings = []
    for si in root:
        if _local(si.tag) != "si":
            continue
        parts = []
        for node in si.iter():
            if _local(node.tag) == "t" and node.text:
                parts.append(node.text)
            elif _local(node.tag) == "t" and node.text is None:
                parts.append("")
        strings.append("".join(parts))
    return strings


def _col_index(cell_ref: str) -> int:
    letters = []
    for char in cell_ref:
        if char.isalpha():
            letters.append(char.upper())
        else:
            break
    if not letters:
        raise BlueRavenError(f"cell reference {cell_ref!r} has no column letters")
    index = 0
    for char in letters:
        index = index * 26 + (ord(char) - ord("A") + 1)
    return index - 1


def _cell_value(cell: ET.Element, shared: list[str]) -> str:
    cell_type = cell.attrib.get("t")
    if cell_type == "inlineStr":
        parts = []
        for node in cell.iter():
            if _local(node.tag) == "t" and node.text:
                parts.append(node.text)
        return "".join(parts)
    value_node = None
    for child in cell:
        if _local(child.tag) == "v":
            value_node = child
            break
    if value_node is None or value_node.text is None:
        # Some writers put the string directly under <is><t>.
        if cell_type == "s":
            return ""
        parts = []
        for node in cell.iter():
            if _local(node.tag) == "t" and node.text:
                parts.append(node.text)
        return "".join(parts)
    raw = value_node.text
    if cell_type == "s":
        try:
            return shared[int(raw)]
        except (ValueError, IndexError) as exc:
            raise BlueRavenError(f"shared string index {raw!r} is out of range") from exc
    if cell_type == "b":
        return "1" if raw in ("1", "true", "TRUE") else "0"
    return raw


def read_xlsx_sheet(path: Path, sheet_name: str) -> tuple[list[str], list[list[str]]]:
    """Return headers and data rows from one worksheet."""
    with zipfile.ZipFile(path) as archive:
        shared = _shared_strings(archive)
        target = _xlsx_sheet_target(archive, sheet_name)
        try:
            sheet_xml = archive.read(target)
        except KeyError as exc:
            raise BlueRavenError(f"{path} is missing worksheet part {target}") from exc
    root = ET.fromstring(sheet_xml)
    sparse_rows: list[dict[int, str]] = []
    max_col = -1
    for element in root.iter():
        if _local(element.tag) != "row":
            continue
        cells: dict[int, str] = {}
        auto_col = 0
        for cell in element:
            if _local(cell.tag) != "c":
                continue
            ref = cell.attrib.get("r")
            col = _col_index(ref) if ref else auto_col
            auto_col = col + 1
            cells[col] = _cell_value(cell, shared)
            if col > max_col:
                max_col = col
        if cells:
            sparse_rows.append(cells)
    if not sparse_rows:
        raise BlueRavenError(f"sheet {sheet_name!r} in {path} is empty")
    width = max_col + 1
    dense = []
    for cells in sparse_rows:
        dense.append([cells.get(i, "") for i in range(width)])
    headers = [str(h).strip() for h in dense[0]]
    if not any(headers):
        raise BlueRavenError(f"sheet {sheet_name!r} in {path} has an empty header row")
    data = []
    for row in dense[1:]:
        if not any(str(v).strip() for v in row):
            continue
        data.append(row)
    return headers, data


def read_csv_table(path: Path) -> tuple[list[str], list[list[str]]]:
    """Read a UTF-8 or UTF-8-SIG CSV. The first non-empty row is the header."""
    text = path.read_text(encoding="utf-8-sig")
    reader = csv.reader(text.splitlines())
    rows = [row for row in reader if any(str(c).strip() for c in row)]
    if not rows:
        raise BlueRavenError(f"{path} is empty")
    headers = [str(h).strip() for h in rows[0]]
    data = []
    width = len(headers)
    for row in rows[1:]:
        padded = list(row) + [""] * (width - len(row))
        data.append(padded[:width])
    return headers, data


def choose_sheet(sheet_names: list[str], requested: str | None) -> tuple[str, list[str]]:
    """Pick a worksheet. Ambiguous names fail with the discovered list."""
    warnings: list[str] = []
    if requested:
        for name in sheet_names:
            if name == requested or name.lower() == requested.lower():
                return name, warnings
        raise BlueRavenError(
            f"sheet {requested!r} was not found. Available sheets: {sheet_names}"
        )
    if len(sheet_names) == 1:
        return sheet_names[0], warnings
    lowered = [(name, name.lower()) for name in sheet_names]
    for tokens in SHEET_PREFERENCE:
        hits = [
            name
            for name, low in lowered
            if any(token == low or token in low for token in tokens)
        ]
        if len(hits) == 1:
            warnings.append(
                f"selected sheet {hits[0]!r} from {sheet_names} using name preference {tokens}"
            )
            return hits[0], warnings
        if len(hits) > 1:
            raise BlueRavenError(
                "several sheets match "
                f"{tokens}: {hits}. Pass --sheet. Available sheets: {sheet_names}"
            )
    warnings.append(
        f"no sheet name matched Low/Flight/Data/HR; defaulting to first sheet {sheet_names[0]!r}. "
        f"Available sheets: {sheet_names}"
    )
    return sheet_names[0], warnings


def _headers_by_norm(headers: list[str]) -> dict[str, list[str]]:
    grouped: dict[str, list[str]] = {}
    for header in headers:
        grouped.setdefault(normalize_header(header), []).append(header)
    return grouped


def _unit_from_header(header: str, field_name: str) -> str:
    text = normalize_header(header)
    compact = re.sub(r"[^a-z0-9/]+", "", text)
    if field_name == "alt_m":
        if any(token in text for token in ("(feet)", "(ft)", " feet", " ft", "_feet", "_ft", "agl (ft)")):
            return "ft"
        if any(token in text for token in ("(m)", " meter", "_m")) and "atm" not in text:
            return "m"
        if "inertial_altitude" in text.replace(" ", "_") or text == "inertial_altitude":
            return "ft"
        if text in ("altitude", "alt"):
            return "unknown"
        return "unknown"
    if field_name == "vel_mps":
        if any(token in text for token in ("ft/s", "ft/sec", "fps", "feet/s", "feet/sec")):
            return "ft/s"
        if any(token in text for token in ("m/s", "mps", "meter")):
            return "m/s"
        # Featherweight documents Velocity_Up in ft/s even though the
        # header itself carries no unit.
        if text in ("velocity_up", "vel_up", "vel_z", "velocity_z"):
            return "ft/s"
        return "unknown"
    if field_name == "accel_g":
        return "g"
    if field_name == "press_pa":
        if "atm" in text:
            return "atm"
        if "hpa" in text or "mbar" in text:
            return "hPa"
        if "pa" in compact and "hpa" not in compact:
            return "Pa"
        if text == "pressure":
            return "unknown"
        return "unknown"
    if field_name == "t_s":
        return "s"
    if field_name == "batt_v":
        return "V"
    return ""


def _accel_axis_note(header: str) -> str:
    text = normalize_header(header)
    if "axial" in text or text in ("a_axial", "axial_accel"):
        return (
            f"axial acceleration taken from {header!r}, the Blue Raven axial channel "
            "(already rotated into the rocket axis when that column is present)"
        )
    if text in ("accel_x", "accel x"):
        return (
            f"axial acceleration assumed from body-axis {header!r}. Blue Raven "
            "Accel_X is a sensor axis, and the board can be mounted in any "
            "orientation. Pass --accel-col if another axis is the rocket axis."
        )
    if text == "g":
        return (
            f"acceleration taken from column {header!r}. Confirm this is axial g "
            "and not a lateral or total-g channel. Pass --accel-col to override."
        )
    return f"acceleration taken from {header!r}; confirm the axis and that the unit is g"


def map_columns(
    headers: list[str],
    overrides: dict[str, str] | None = None,
    sheet_names: list[str] | None = None,
) -> ColumnMap:
    """Map raw headers onto canonical fields. Fail loudly when ambiguous."""
    overrides = overrides or {}
    sheet_names = sheet_names or []
    by_norm = _headers_by_norm(headers)
    mapped = ColumnMap()
    used_headers: dict[str, str] = {}

    def resolve_override(field_name: str, requested: str) -> str:
        for header in headers:
            if header == requested or normalize_header(header) == normalize_header(requested):
                return header
        raise BlueRavenError(
            f"--{field_name.replace('_', '-')} {requested!r} is not in the header row. "
            f"Discovered headers: {headers}. Sheets: {sheet_names}"
        )

    override_keys = {
        "t_s": "time_col",
        "alt_m": "alt_col",
        "vel_mps": "vel_col",
        "accel_g": "accel_col",
        "event": "event_col",
    }

    for field_name, groups in FIELD_ALIASES.items():
        override_name = override_keys.get(field_name)
        if override_name and overrides.get(override_name):
            header = resolve_override(override_name, overrides[override_name])
            mapped.fields[field_name] = header
            mapped.units[field_name] = _unit_from_header(header, field_name)
            used_headers[header] = field_name
            continue
        chosen = None
        for group in groups:
            hits: list[str] = []
            for alias in group:
                hits.extend(by_norm.get(alias, []))
            # Preserve header order, drop duplicates.
            unique_hits = []
            for header in headers:
                if header in hits and header not in unique_hits:
                    unique_hits.append(header)
            if len(unique_hits) > 1:
                raise BlueRavenError(
                    f"column for {field_name} is ambiguous: {unique_hits} all match "
                    f"the same alias rank. Pass an explicit override. "
                    f"Discovered headers: {headers}. Sheets: {sheet_names}"
                )
            if len(unique_hits) == 1:
                chosen = unique_hits[0]
                break
        if chosen is None:
            continue
        mapped.fields[field_name] = chosen
        mapped.units[field_name] = _unit_from_header(chosen, field_name)
        used_headers[chosen] = field_name

    missing = [name for name in REQUIRED_FIELDS if name not in mapped.fields]
    if missing:
        raise BlueRavenError(
            "required column(s) "
            + ", ".join(missing)
            + " could not be matched. Discovered headers: "
            + str(headers)
            + ". Sheets: "
            + str(sheet_names)
            + ". Pass --time-col / --alt-col if the export uses a new name."
        )

    # A bare `Time` column on a Blue Raven export is wall clock, not flight time.
    time_header = mapped.fields["t_s"]
    if normalize_header(time_header) == "time":
        mapped.notes.append(
            f"time column {time_header!r} is named Time. On Blue Raven exports that "
            "header is wall-clock time of day, which some app builds stamp with "
            "download time. Prefer Flight_Time_(s). Pass --time-col to override."
        )

    alt_header = mapped.fields["alt_m"]
    alt_unit = mapped.units["alt_m"]
    if alt_unit == "unknown":
        # Last-chance unit guess from the numeric scale happens after parse.
        mapped.notes.append(
            f"altitude column {alt_header!r} does not name feet or meters. "
            "The reader will infer the unit from the peak value and record that guess."
        )
    if "asl" in normalize_header(alt_header):
        mapped.notes.append(
            f"altitude column {alt_header!r} is above sea level. Ground baseline "
            "will be subtracted, but AGL is the preferred channel."
        )
    if "inertial" in normalize_header(alt_header):
        mapped.notes.append(
            f"altitude column {alt_header!r} is inertial altitude in feet, which "
            "can wrap as a 16-bit count. Prefer Baro_Altitude_AGL_(feet)."
        )

    if "vel_mps" in mapped.fields:
        vel_header = mapped.fields["vel_mps"]
        vel_unit = mapped.units["vel_mps"]
        if vel_unit == "ft/s" and "ft" not in normalize_header(vel_header) and "fps" not in normalize_header(vel_header):
            mapped.notes.append(
                f"velocity column {vel_header!r} has no unit in the header. "
                "Featherweight documents Velocity_Up in ft/s, so values are converted "
                "from ft/s to m/s. Pass --vel-col if this file is already SI."
            )
        if vel_unit == "unknown":
            mapped.notes.append(
                f"velocity column {vel_header!r} does not name ft/s or m/s. "
                "The reader will infer the unit from the peak value."
            )
    else:
        mapped.notes.append("no vertical-velocity column matched; max and landing speed will use d(alt)/dt")

    if "accel_g" in mapped.fields:
        note = _accel_axis_note(mapped.fields["accel_g"])
        mapped.notes.append(note)
    else:
        mapped.notes.append("no acceleration column matched; t0 cannot use the 2 g rule")

    if "sync" in mapped.fields:
        mapped.notes.append(
            f"Sync column {mapped.fields['sync']!r} is present. Low-rate and high-rate "
            "rows align on Sync (millisecond counter, wraps every 250 ms). This "
            "reader does not merge sheets or files on Sync yet."
        )

    if "press_pa" in mapped.fields and mapped.units["press_pa"] == "unknown":
        mapped.notes.append(
            f"pressure column {mapped.fields['press_pa']!r} does not name atm, hPa, or Pa"
        )

    return mapped


def _parse_float(value: str) -> float:
    text = str(value).strip()
    if text == "":
        return math.nan
    try:
        return float(text)
    except ValueError:
        return math.nan


def _looks_like_clock(values: list[str]) -> bool:
    hits = 0
    checked = 0
    for value in values[:20]:
        text = str(value).strip()
        if not text:
            continue
        checked += 1
        if ":" in text:
            hits += 1
    return checked > 0 and hits >= max(1, checked // 2)


def _infer_alt_unit(values: list[float], header: str) -> tuple[str, str | None]:
    finite = [v for v in values if math.isfinite(v)]
    if not finite:
        return "m", f"altitude column {header!r} has no numeric samples"
    peak = max(abs(v) for v in finite)
    # A model-rocket hop of a few hundred meters is thousands of feet.
    # If the peak is above 400 and the header did not say meters, feet is
    # the Blue Raven default.
    if peak > 400:
        return "ft", (
            f"altitude column {header!r} peaked at {peak:.1f} with no unit in the "
            "header; treating values as feet"
        )
    return "m", (
        f"altitude column {header!r} peaked at {peak:.1f} with no unit in the "
        "header; treating values as meters"
    )


def _infer_vel_unit(values: list[float], header: str) -> tuple[str, str | None]:
    finite = [abs(v) for v in values if math.isfinite(v)]
    if not finite:
        return "m/s", None
    peak = max(finite)
    if peak > 80:
        return "ft/s", (
            f"velocity column {header!r} peaked at {peak:.1f} with no unit in the "
            "header; treating values as ft/s"
        )
    return "m/s", (
        f"velocity column {header!r} peaked at {peak:.1f} with no unit in the "
        "header; treating values as m/s"
    )


def _to_si_alt(value: float, unit: str) -> float:
    if not math.isfinite(value):
        return math.nan
    if unit == "ft":
        return value * FT_M
    return value


def _to_si_vel(value: float, unit: str) -> float:
    if not math.isfinite(value):
        return math.nan
    if unit == "ft/s":
        return value * FT_M
    return value


def _to_si_press(value: float, unit: str) -> float:
    if not math.isfinite(value):
        return math.nan
    if unit == "atm":
        return value * ATM_PA
    if unit == "hPa":
        return value * 100.0
    return value


def _event_is_liftoff(value: str) -> bool:
    text = str(value).strip().lower()
    if text in ("1", "1.0", "true", "yes"):
        return True
    return "liftoff" in text or "launch" in text


def detect_t0(
    raw_t: list[float],
    alt_m: list[float],
    accel_g: list[float] | None,
    events: list[str] | None,
    override: float | None,
) -> tuple[float, str, list[str]]:
    """Return (t0, source, warnings). Source is override|event|accel|alt."""
    warnings: list[str] = []
    if override is not None:
        return float(override), "override", warnings

    if events is not None:
        for t, event in zip(raw_t, events):
            if math.isfinite(t) and _event_is_liftoff(event):
                return t, "event", warnings
        warnings.append(
            "an event/Liftoff column was present but no liftoff or launch marker was found"
        )

    if accel_g is not None:
        t0 = _first_sustained_accel(raw_t, accel_g, threshold_g=2.0, hold_s=0.1)
        if t0 is not None:
            return t0, "accel", warnings
        warnings.append(
            "no sustained acceleration > 2.0 g for >= 0.1 s; trying altitude rise"
        )

    t0 = _altitude_liftoff(raw_t, alt_m, rise_m=3.0)
    if t0 is not None:
        return t0, "alt", warnings

    raise BlueRavenError(
        "could not detect liftoff t0 from an override, a liftoff/launch event, "
        "sustained acceleration > 2.0 g for >= 0.1 s, or an altitude rise > 3 m. "
        "Pass --t0 with the raw timestamp of liftoff."
    )


def _first_sustained_accel(
    raw_t: list[float], accel_g: list[float], threshold_g: float, hold_s: float
) -> float | None:
    n = len(raw_t)
    i = 0
    while i < n:
        if not (math.isfinite(raw_t[i]) and math.isfinite(accel_g[i]) and accel_g[i] > threshold_g):
            i += 1
            continue
        start = i
        j = i
        while j < n and math.isfinite(accel_g[j]) and accel_g[j] > threshold_g:
            j += 1
        end = j - 1
        if end >= start and math.isfinite(raw_t[end]) and (raw_t[end] - raw_t[start]) >= hold_s:
            return raw_t[start]
        # A single sample can still qualify if the next sample is >= hold_s later
        # and also above threshold. The loop above already covers that when the
        # run is long enough. If the run is shorter than hold_s, keep searching.
        i = max(j, i + 1)
    return None


def _altitude_liftoff(raw_t: list[float], alt_m: list[float], rise_m: float) -> float | None:
    baseline_samples = [a for a in alt_m[: max(5, len(alt_m) // 20)] if math.isfinite(a)]
    if not baseline_samples:
        return None
    baseline = statistics.median(baseline_samples)
    for t, alt in zip(raw_t, alt_m):
        if math.isfinite(t) and math.isfinite(alt) and (alt - baseline) > rise_m:
            return t
    return None


def _median_dt(times: list[float]) -> float:
    dts = []
    for a, b in zip(times, times[1:]):
        dt = b - a
        if math.isfinite(dt) and dt > 0:
            dts.append(dt)
    if not dts:
        return math.nan
    return statistics.median(dts)


def _interp_velocity(t: list[float], alt: list[float]) -> list[float]:
    vel = [math.nan] * len(t)
    for i in range(1, len(t) - 1):
        dt = t[i + 1] - t[i - 1]
        if dt > 0 and math.isfinite(alt[i + 1]) and math.isfinite(alt[i - 1]):
            vel[i] = (alt[i + 1] - alt[i - 1]) / dt
    if len(t) >= 2:
        dt0 = t[1] - t[0]
        if dt0 > 0 and math.isfinite(alt[1]) and math.isfinite(alt[0]):
            vel[0] = (alt[1] - alt[0]) / dt0
        dtn = t[-1] - t[-2]
        if dtn > 0 and math.isfinite(alt[-1]) and math.isfinite(alt[-2]):
            vel[-1] = (alt[-1] - alt[-2]) / dtn
    return vel


def extract_metrics(rows: list[dict], warnings: list[str]) -> dict:
    """Compute flight metrics from aligned SI rows (t_s = 0 at liftoff)."""
    if not rows:
        raise BlueRavenError("no data rows after alignment")
    t = [row["t_s"] for row in rows]
    alt = [row["alt_m"] for row in rows]
    vel = [row.get("vel_mps", math.nan) for row in rows]
    accel = [row.get("accel_g", math.nan) for row in rows]
    batt = [row.get("batt_v", math.nan) for row in rows]

    finite_alt = [(ti, ai) for ti, ai in zip(t, alt) if math.isfinite(ti) and math.isfinite(ai)]
    if not finite_alt:
        raise BlueRavenError("altitude column has no numeric samples")
    apogee_t, apogee_m = max(finite_alt, key=lambda pair: pair[1])

    if not any(math.isfinite(v) for v in vel):
        vel = _interp_velocity(t, alt)
        warnings.append("vertical velocity was derived from altitude because no velocity column was usable")
        for row, value in zip(rows, vel):
            row["vel_mps"] = value

    max_velocity = max((v for v in vel if math.isfinite(v)), default=math.nan)
    max_accel = max((a for a in accel if math.isfinite(a)), default=math.nan)

    landing_t = math.nan
    for ti, ai in zip(t, alt):
        if ti >= apogee_t and math.isfinite(ai) and ai <= 3.0:
            landing_t = ti
            break
    if not math.isfinite(landing_t):
        landing_t = t[-1]
        warnings.append(
            "landing time is the last sample because altitude never returned within 3 m of the pad baseline"
        )

    window_speeds = []
    for ti, ai, vi in zip(t, alt, vel):
        if ti >= apogee_t and math.isfinite(ai) and math.isfinite(vi) and 5.0 <= ai <= 15.0:
            window_speeds.append(abs(vi))
    landing_note = "median |vertical velocity| while descending through 5-15 m above the pad baseline"
    if not window_speeds:
        for ti, vi in zip(t, vel):
            if math.isfinite(landing_t) and math.isfinite(ti) and math.isfinite(vi):
                if landing_t - 1.0 <= ti <= landing_t:
                    window_speeds.append(abs(vi))
        landing_note = (
            "5-15 m descent window was empty; landing speed is the median |vertical "
            "velocity| in the last 1 s before landing"
        )
        warnings.append(landing_note)
    landing_mps = statistics.median(window_speeds) if window_speeds else math.nan

    dt = _median_dt(t)
    sample_rate = (1.0 / dt) if math.isfinite(dt) and dt > 0 else math.nan
    batt_min = min((b for b in batt if math.isfinite(b)), default=math.nan)

    flight_s = landing_t if math.isfinite(landing_t) else (t[-1] - t[0])
    return {
        "apogee_m": apogee_m,
        "apogee_ft": apogee_m / FT_M,
        "time_to_apogee_s": apogee_t,
        "max_velocity_mps": max_velocity,
        "max_accel_g": None if not math.isfinite(max_accel) else max_accel,
        "landing_t_s": landing_t,
        "landing_speed_mps": landing_mps,
        "landing_ft_s": landing_mps / FT_M if math.isfinite(landing_mps) else math.nan,
        "landing_speed_window": landing_note,
        "flight_s": flight_s,
        "sample_rate_hz_median": sample_rate,
        "batt_min_v": None if not math.isfinite(batt_min) else batt_min,
        "n_rows": len(rows),
    }


def _column_values(headers: list[str], data: list[list[str]], header: str) -> list[str]:
    index = headers.index(header)
    values = []
    for row in data:
        values.append(row[index] if index < len(row) else "")
    return values


def load_table(
    path: Path, sheet: str | None = None
) -> tuple[list[str], list[list[str]], str | None, list[str], list[str]]:
    """Return headers, rows, chosen sheet, sheet names, warnings."""
    path = Path(path)
    if not path.is_file():
        raise BlueRavenError(f"log file not found: {path}")
    suffix = path.suffix.lower()
    warnings: list[str] = []
    if suffix == ".csv":
        headers, data = read_csv_table(path)
        return headers, data, None, [], warnings
    if suffix in (".xlsx", ".xlsm"):
        sheet_names = list_xlsx_sheets(path)
        chosen, sheet_warnings = choose_sheet(sheet_names, sheet)
        warnings.extend(sheet_warnings)
        headers, data = read_xlsx_sheet(path, chosen)
        return headers, data, chosen, sheet_names, warnings
    raise BlueRavenError(f"{path} is not a .csv or .xlsx log")


def parse_flight(
    path: Path | str,
    sheet: str | None = None,
    time_col: str | None = None,
    alt_col: str | None = None,
    vel_col: str | None = None,
    accel_col: str | None = None,
    event_col: str | None = None,
    t0: float | None = None,
) -> FlightLog:
    """Parse a Blue Raven `.csv` or `.xlsx` log into aligned SI rows and metrics."""
    path = Path(path)
    headers, data, chosen_sheet, sheet_names, warnings = load_table(path, sheet)
    overrides = {
        "time_col": time_col,
        "alt_col": alt_col,
        "vel_col": vel_col,
        "accel_col": accel_col,
        "event_col": event_col,
    }
    column_map = map_columns(headers, overrides, sheet_names)
    warnings.extend(column_map.notes)

    raw_t_text = _column_values(headers, data, column_map.fields["t_s"])
    if _looks_like_clock(raw_t_text):
        raise BlueRavenError(
            f"time column {column_map.fields['t_s']!r} looks like wall-clock "
            "HH:MM:SS, which on some Blue Raven app builds is download time "
            "rather than flight time. Use Flight_Time_(s) or pass --time-col. "
            f"Discovered headers: {headers}. Sheets: {sheet_names}"
        )

    raw_t = [_parse_float(v) for v in raw_t_text]
    raw_alt = [_parse_float(v) for v in _column_values(headers, data, column_map.fields["alt_m"])]

    alt_unit = column_map.units["alt_m"]
    if alt_unit == "unknown":
        alt_unit, note = _infer_alt_unit(raw_alt, column_map.fields["alt_m"])
        column_map.units["alt_m"] = alt_unit
        if note:
            warnings.append(note)
    alt_m = [_to_si_alt(v, alt_unit) for v in raw_alt]

    vel_mps = None
    if "vel_mps" in column_map.fields:
        raw_vel = [_parse_float(v) for v in _column_values(headers, data, column_map.fields["vel_mps"])]
        vel_unit = column_map.units["vel_mps"]
        if vel_unit == "unknown":
            vel_unit, note = _infer_vel_unit(raw_vel, column_map.fields["vel_mps"])
            column_map.units["vel_mps"] = vel_unit
            if note:
                warnings.append(note)
        vel_mps = [_to_si_vel(v, vel_unit) for v in raw_vel]

    accel_g = None
    accel_axis_note = None
    if "accel_g" in column_map.fields:
        accel_g = [_parse_float(v) for v in _column_values(headers, data, column_map.fields["accel_g"])]
        accel_axis_note = _accel_axis_note(column_map.fields["accel_g"])

    events = None
    if "event" in column_map.fields:
        events = _column_values(headers, data, column_map.fields["event"])

    press = None
    if "press_pa" in column_map.fields:
        raw_p = [_parse_float(v) for v in _column_values(headers, data, column_map.fields["press_pa"])]
        unit = column_map.units["press_pa"]
        if unit == "unknown":
            # Blue Raven baro is atmospheres, near 1.0 on the pad.
            finite = [v for v in raw_p if math.isfinite(v)]
            median = statistics.median(finite) if finite else math.nan
            if math.isfinite(median) and 0.5 <= median <= 1.5:
                unit = "atm"
                warnings.append(
                    f"pressure column {column_map.fields['press_pa']!r} looks like atmospheres"
                )
            elif math.isfinite(median) and 200 <= median <= 1200:
                unit = "hPa"
                warnings.append(
                    f"pressure column {column_map.fields['press_pa']!r} looks like hPa"
                )
            else:
                unit = "Pa"
                warnings.append(
                    f"pressure column {column_map.fields['press_pa']!r} unit was unknown; treating as Pa"
                )
            column_map.units["press_pa"] = unit
        press = [_to_si_press(v, unit) for v in raw_p]

    batt = None
    if "batt_v" in column_map.fields:
        batt = [_parse_float(v) for v in _column_values(headers, data, column_map.fields["batt_v"])]

    sync = None
    if "sync" in column_map.fields:
        sync = [_parse_float(v) for v in _column_values(headers, data, column_map.fields["sync"])]

    t0_s, t0_source, t0_warnings = detect_t0(raw_t, alt_m, accel_g, events, t0)
    warnings.extend(t0_warnings)
    warnings.append(f"liftoff t0 = {t0_s:.4f} s from source {t0_source!r} (raw clock, before shift)")

    pre_alts = [
        alt
        for t, alt in zip(raw_t, alt_m)
        if math.isfinite(t) and math.isfinite(alt) and t < t0_s
    ]
    if pre_alts:
        ground = statistics.median(pre_alts)
    else:
        finite_alt = [a for a in alt_m if math.isfinite(a)]
        ground = statistics.median(finite_alt[: max(1, min(10, len(finite_alt)))]) if finite_alt else 0.0
        warnings.append(
            "no pre-liftoff altitude samples; ground baseline is the median of the first samples"
        )

    rows = []
    for i, t in enumerate(raw_t):
        if not math.isfinite(t):
            continue
        row = {
            "t_s": t - t0_s,
            "raw_t_s": t,
            "alt_m": alt_m[i] - ground if math.isfinite(alt_m[i]) else math.nan,
        }
        if vel_mps is not None:
            row["vel_mps"] = vel_mps[i]
        if accel_g is not None:
            row["accel_g"] = accel_g[i]
        if press is not None:
            row["press_pa"] = press[i]
            row["press_hpa"] = press[i] / 100.0 if math.isfinite(press[i]) else math.nan
        if batt is not None:
            row["batt_v"] = batt[i]
        if events is not None:
            row["event"] = events[i]
        if sync is not None:
            row["sync"] = sync[i]
        rows.append(row)

    metrics = extract_metrics(rows, warnings)
    metrics["t0_s"] = t0_s
    metrics["t0_source"] = t0_source
    metrics["ground_alt_m"] = ground
    metrics["warnings"] = list(warnings)
    metrics["accel_axis_note"] = accel_axis_note
    metrics["column_map"] = dict(column_map.fields)
    metrics["column_units"] = dict(column_map.units)
    metrics["sync_merge"] = "not implemented; waiting on a real Phase A .xlsx"

    return FlightLog(
        path=str(path),
        sheet=chosen_sheet,
        sheet_names=sheet_names,
        headers=headers,
        column_map=column_map,
        t0_s=t0_s,
        t0_source=t0_source,
        ground_alt_m=ground,
        rows=rows,
        metrics=metrics,
        warnings=warnings,
        accel_axis_note=accel_axis_note,
    )


def merge_on_sync(low_rate: FlightLog, high_rate: FlightLog) -> FlightLog:
    """Placeholder for aligning low-rate and high-rate rows on Sync.

    Real Blue Raven exports keep those rates in separate files (or sheets)
    and share a Sync millisecond counter that wraps every 250 ms. This
    function stays unimplemented until a Phase A workbook from the board
    on the bench can be inspected.
    """
    raise NotImplementedError(
        "Sync merge of low-rate (50 Hz) and high-rate (500 Hz) logs is not "
        "implemented yet. Parse the low-rate file for altitude comparison. "
        f"low-rate={low_rate.path!r} high-rate={high_rate.path!r}"
    )
