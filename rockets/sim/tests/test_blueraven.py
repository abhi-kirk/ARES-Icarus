"""Blue Raven importer and preflight comparison tests."""

from __future__ import annotations

import csv
import json
import math
import tempfile
import unittest
import zipfile
from pathlib import Path
from xml.sax.saxutils import escape

from hprsim.blueraven import BlueRavenError, list_xlsx_sheets, parse_flight
from hprsim.compare import compare_flight, format_table, main, write_outputs

PREFLIGHT = Path(__file__).resolve().parents[2] / "icarus-i" / "preflight" / "2026-12-12"
FT = 0.3048
G0 = 9.80665


def _col_letter(index: int) -> str:
    n = index + 1
    letters = []
    while n:
        n, rem = divmod(n - 1, 26)
        letters.append(chr(ord("A") + rem))
    return "".join(reversed(letters))


def write_xlsx(path: Path, sheets: dict[str, list[list[object]]]) -> None:
    """Write a workbook. Strings go through sharedStrings.xml; numbers stay numeric."""
    path = Path(path)
    shared: list[str] = []
    shared_index: dict[str, int] = {}

    def sst(value: str) -> int:
        if value not in shared_index:
            shared_index[value] = len(shared)
            shared.append(value)
        return shared_index[value]

    sheet_xml: list[tuple[str, str]] = []
    for name, rows in sheets.items():
        lines = [
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
            '<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">',
            "<sheetData>",
        ]
        for r_i, row in enumerate(rows, start=1):
            lines.append(f'<row r="{r_i}">')
            for c_i, value in enumerate(row):
                ref = f"{_col_letter(c_i)}{r_i}"
                if value is None or value == "":
                    continue
                if isinstance(value, str):
                    lines.append(f'<c r="{ref}" t="s"><v>{sst(value)}</v></c>')
                elif isinstance(value, bool):
                    lines.append(f'<c r="{ref}" t="b"><v>{1 if value else 0}</v></c>')
                else:
                    lines.append(f'<c r="{ref}"><v>{value}</v></c>')
            lines.append("</row>")
        lines.append("</sheetData></worksheet>")
        sheet_xml.append((name, "\n".join(lines)))

    sst_items = "".join(f"<si><t>{escape(text)}</t></si>" for text in shared)
    workbook_sheets = []
    workbook_rels = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">',
    ]
    content_overrides = [
        '<Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>',
        '<Override PartName="/xl/sharedStrings.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sharedStrings+xml"/>',
    ]
    for i, (name, _) in enumerate(sheet_xml, start=1):
        workbook_sheets.append(f'<sheet name="{escape(name)}" sheetId="{i}" r:id="rId{i}"/>')
        workbook_rels.append(
            f'<Relationship Id="rId{i}" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet{i}.xml"/>'
        )
        content_overrides.append(
            f'<Override PartName="/xl/worksheets/sheet{i}.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>'
        )
    workbook_rels.append(
        f'<Relationship Id="rId{len(sheet_xml) + 1}" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/sharedStrings" Target="sharedStrings.xml"/>'
    )
    workbook_rels.append("</Relationships>")

    content_types = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="xml" ContentType="application/xml"/>'
        + "".join(content_overrides)
        + "</Types>"
    )
    root_rels = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="xl/workbook.xml"/>'
        "</Relationships>"
    )
    workbook = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" '
        'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">'
        "<sheets>"
        + "".join(workbook_sheets)
        + "</sheets></workbook>"
    )
    shared_xml = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        f'<sst xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" count="{len(shared)}" uniqueCount="{len(shared)}">'
        + sst_items
        + "</sst>"
    )

    path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("[Content_Types].xml", content_types)
        archive.writestr("_rels/.rels", root_rels)
        archive.writestr("xl/workbook.xml", workbook)
        archive.writestr("xl/_rels/workbook.xml.rels", "\n".join(workbook_rels))
        archive.writestr("xl/sharedStrings.xml", shared_xml)
        for i, (_, xml) in enumerate(sheet_xml, start=1):
            archive.writestr(f"xl/worksheets/sheet{i}.xml", xml)


def synth_rows(sample_hz: float = 50.0) -> list[dict]:
    """A hop with pad time, a 2 g+ boost, coast, and a parachute descent."""
    dt = 1.0 / sample_hz
    rows = []
    t = -1.0
    pad_m = 0.4
    alt_m = pad_m
    vel = 0.0
    landed = False
    while t <= 160.0:
        if t < 0.0:
            accel = 1.0
            vel = 0.0
            alt_m = pad_m
        elif t < 1.6:
            accel = 8.0
            vel += (accel - 1.0) * G0 * dt
            alt_m += vel * dt
        elif alt_m > pad_m or vel > 0.0:
            accel = 0.2
            if vel > 0.0:
                vel -= G0 * dt
            else:
                vel = -18.8 * FT
            alt_m += vel * dt
            if alt_m <= pad_m and vel <= 0.0:
                alt_m = pad_m
                vel = 0.0
                accel = 1.0
                landed = True
        else:
            accel = 1.0
            vel = 0.0
            alt_m = pad_m
            landed = True
        rows.append(
            {
                "Flight_Time_(s)": round(t, 4),
                "Sync": int((t + 1.0) * 1000) % 250,
                "Baro_Altitude_AGL_(feet)": alt_m / FT,
                "Velocity_Up": vel / FT,
                "Axial Accel (Gs)": accel,
                "Batt_Volts": 4.05 - 0.002 * max(t, 0.0),
                "Baro_Press_(atm)": 0.995 - 0.00001 * max(alt_m, 0.0),
            }
        )
        if landed and t > 2.0:
            break
        t += dt
    return rows


def write_synth_csv(path: Path, rows: list[dict] | None = None) -> Path:
    rows = rows or synth_rows()
    path = Path(path)
    fieldnames = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return path


def _write_csv(path: Path, headers: list[str], rows: list[list[object]], encoding: str = "utf-8") -> None:
    with path.open("w", newline="", encoding=encoding) as handle:
        writer = csv.writer(handle)
        writer.writerow(headers)
        writer.writerows(rows)


class CsvParseTests(unittest.TestCase):
    def test_csv_converts_feet_and_detects_t0_from_accel(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "flight.csv"
            headers = [
                "Flight_Time_(s)",
                "Baro_Altitude_AGL_(feet)",
                "Velocity_Up",
                "Axial Accel (Gs)",
            ]
            rows = []
            # 50 Hz pad, then a 0.2 s boost above 2 g, then a climb to 1000 ft.
            for i in range(800):
                t = -0.5 + i * 0.02
                if t < 0.0:
                    alt_ft, vel, accel = 2.0, 0.0, 1.0
                elif t < 0.20:
                    alt_ft, vel, accel = 2.0 + 40.0 * t, 80.0, 6.0
                else:
                    # Linear climb to 1000 ft at t = 10 s, then a slow descent.
                    if t <= 10.0:
                        alt_ft = 10.0 + (1000.0 - 10.0) * (t - 0.20) / 9.8
                        vel = 100.0
                    else:
                        alt_ft = max(0.0, 1000.0 - 20.0 * (t - 10.0))
                        vel = -20.0
                    accel = 0.3 if t < 12.0 else 1.0
                rows.append([t, alt_ft, vel, accel])
            _write_csv(path, headers, rows, encoding="utf-8-sig")

            flight = parse_flight(path)
            self.assertEqual(flight.t0_source, "accel")
            self.assertAlmostEqual(flight.t0_s, 0.0, places=2)
            self.assertAlmostEqual(flight.metrics["apogee_ft"], 1000.0, delta=5.0)
            self.assertAlmostEqual(flight.metrics["apogee_m"], 1000.0 * FT, delta=2.0)
            self.assertEqual(flight.column_map.units["alt_m"], "ft")
            self.assertEqual(flight.column_map.units["vel_mps"], "ft/s")
            # Velocity_Up 100 ft/s -> 30.48 m/s
            self.assertAlmostEqual(flight.metrics["max_velocity_mps"], 100.0 * FT, delta=0.5)
            self.assertIn("axial", flight.accel_axis_note.lower())
            # Ground baseline subtracted: pad sat near 2 ft.
            pad = [row["alt_m"] for row in flight.rows if row["t_s"] < 0]
            self.assertTrue(pad)
            self.assertLess(abs(sum(pad) / len(pad)), 0.2)

    def test_event_liftoff_beats_accel(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "event.csv"
            headers = ["t_s", "alt_m", "accel_g", "Liftoff"]
            rows = []
            for i in range(40):
                t = -0.2 + i * 0.02
                liftoff = 1 if t + 1e-9 >= 0.04 else 0
                accel = 5.0 if t >= 0.0 else 1.0
                alt = 0.0 if t < 0.04 else (t - 0.04) * 20.0
                rows.append([t, alt, accel, liftoff])
            _write_csv(path, headers, rows)
            flight = parse_flight(path)
            self.assertEqual(flight.t0_source, "event")
            self.assertAlmostEqual(flight.t0_s, 0.04, places=2)

    def test_t0_override(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "override.csv"
            _write_csv(
                path,
                ["time (s)", "altitude (ft)"],
                [[0.0, 0.0], [1.0, 100.0], [2.0, 50.0], [3.0, 0.0]],
            )
            flight = parse_flight(path, t0=1.0)
            self.assertEqual(flight.t0_source, "override")
            self.assertAlmostEqual(flight.t0_s, 1.0)
            self.assertAlmostEqual(flight.rows[1]["t_s"], 0.0)


class XlsxParseTests(unittest.TestCase):
    def test_xlsx_shared_strings_numeric_cells_and_sheet_choice(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "flight.xlsx"
            low_headers = [
                "Flight_Time_(s)",
                "Sync",
                "Baro_Altitude_AGL_(feet)",
                "Velocity_Up",
                "Axial Accel (Gs)",
                "Batt_Volts",
            ]
            low_rows = [low_headers]
            high_rows = [["Flight_Time_(s)", "Sync", "Accel_X", "Accel_Y", "Accel_Z"]]
            for i in range(60):
                t = -0.4 + i * 0.02
                accel = 1.0 if t < 0.0 else 7.0
                alt = 1.5 if t < 0.0 else 1.5 + 80.0 * t
                vel = 0.0 if t < 0.0 else 90.0
                low_rows.append([t, (i * 20) % 250, alt, vel, accel, 4.1])
                high_rows.append([t, (i * 2) % 250, 0.1, 0.0, accel])
            write_xlsx(
                path,
                {
                    "Summary": [["Max Altitude", 1234], ["Note", "synthetic"]],
                    "Low-Rate": low_rows,
                    "High-Rate": high_rows,
                },
            )
            self.assertEqual(list_xlsx_sheets(path), ["Summary", "Low-Rate", "High-Rate"])
            flight = parse_flight(path)
            self.assertEqual(flight.sheet, "Low-Rate")
            self.assertEqual(flight.t0_source, "accel")
            self.assertGreater(flight.metrics["apogee_ft"], 50.0)
            self.assertEqual(flight.column_map.fields["alt_m"], "Baro_Altitude_AGL_(feet)")
            self.assertTrue(any("Sync" in w for w in flight.warnings))

            with self.assertRaises(BlueRavenError) as ctx:
                parse_flight(path, sheet="High-Rate")
            self.assertIn("alt_m", str(ctx.exception))
            self.assertIn("Accel_X", str(ctx.exception))

    def test_high_rate_sheet_fails_without_altitude(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "hr.xlsx"
            write_xlsx(
                path,
                {
                    "High-Rate": [
                        ["Flight_Time_(s)", "Accel_X", "Accel_Y", "Accel_Z"],
                        [0.0, 1.0, 0.0, 0.1],
                        [0.002, 4.0, 0.0, 0.1],
                    ]
                },
            )
            with self.assertRaises(BlueRavenError) as ctx:
                parse_flight(path, sheet="High-Rate")
            message = str(ctx.exception)
            self.assertIn("alt_m", message)
            self.assertIn("Flight_Time_(s)", message)
            self.assertIn("Accel_X", message)
            self.assertIn("High-Rate", message)


class AmbiguousColumnTests(unittest.TestCase):
    def test_missing_altitude_lists_headers_and_sheets(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "missing.xlsx"
            write_xlsx(
                path,
                {
                    "Flight": [
                        ["Flight_Time_(s)", "Velocity_Up", "Batt_Volts"],
                        [0.0, 0.0, 4.0],
                        [0.1, 10.0, 4.0],
                    ]
                },
            )
            with self.assertRaises(BlueRavenError) as ctx:
                parse_flight(path)
            message = str(ctx.exception)
            self.assertIn("alt_m", message)
            self.assertIn("Flight_Time_(s)", message)
            self.assertIn("Velocity_Up", message)
            self.assertIn("Batt_Volts", message)
            self.assertIn("Flight", message)

    def test_two_altitude_columns_same_rank_fail(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "ambig.csv"
            _write_csv(
                path,
                ["t_s", "Altitude (ft)", "Alt_ft", "Velocity_Up"],
                [[0.0, 0.0, 0.0, 0.0], [1.0, 100.0, 100.0, 50.0]],
            )
            with self.assertRaises(BlueRavenError) as ctx:
                parse_flight(path)
            message = str(ctx.exception)
            self.assertIn("ambiguous", message)
            self.assertIn("Altitude (ft)", message)
            self.assertIn("Alt_ft", message)

    def test_wall_clock_time_column_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "clock.csv"
            _write_csv(
                path,
                ["Time", "Baro_Altitude_AGL_(feet)"],
                [["10:15:00.120", 0.0], ["10:15:00.140", 1.0]],
            )
            with self.assertRaises(BlueRavenError) as ctx:
                parse_flight(path)
            message = str(ctx.exception)
            self.assertIn("wall-clock", message)
            self.assertIn("Flight_Time_(s)", message)


class CompareTests(unittest.TestCase):
    def test_compare_against_real_preflight(self):
        self.assertTrue((PREFLIGHT / "summary.json").is_file(), PREFLIGHT)
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            log = write_synth_csv(tmp_path / "synth.csv", synth_rows())
            out = tmp_path / "out"
            result = compare_flight(log, PREFLIGHT, rail_ft=6.0, delay_s=8.0, synthetic=True)
            write_outputs(result, out)
            payload = json.loads((out / "comparison.json").read_text())
            self.assertTrue(payload["synthetic_fixture"])
            self.assertIn("Cd matching", payload["postflight_residuals_note"])
            self.assertEqual(payload["t0_source"], "accel")
            self.assertEqual(len(payload["rows"]), 5)
            metrics = {row["metric"] for row in payload["rows"]}
            self.assertEqual(
                metrics,
                {"apogee_ft", "time_to_apogee_s", "landing_ft_s", "max_velocity_mps", "flight_s"},
            )
            for row in payload["rows"]:
                self.assertIn("inside_band", row)
                self.assertTrue(math.isfinite(row["mc_p10"]))
                self.assertTrue(math.isfinite(row["mc_p90"]))
            table = format_table(result)
            self.assertIn("SYNTHETIC FIXTURE", table)
            self.assertIn("inside_band", table)
            self.assertTrue((out / "comparison.md").is_file())
            self.assertTrue((out / "comparison.html").is_file())

            code = main(
                [
                    str(log),
                    str(PREFLIGHT),
                    "--out",
                    str(tmp_path / "cli"),
                    "--rail-ft",
                    "6",
                    "--delay-s",
                    "8",
                    "--synthetic",
                ]
            )
            self.assertEqual(code, 0)
            self.assertTrue((tmp_path / "cli" / "comparison.json").is_file())

    def test_compare_requires_rail_when_preflight_has_two(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = write_synth_csv(Path(tmp) / "synth.csv")
            with self.assertRaises(BlueRavenError) as ctx:
                compare_flight(log, PREFLIGHT)
            self.assertIn("--rail-ft", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
