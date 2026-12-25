import assert from "node:assert/strict";
import { describe, test } from "node:test";
import {
  crsAltitudeOption,
  crsSpeedOption,
  falconCloudOption,
  faultLoadOption,
  formatMissionTime,
  isaDensityKgM3,
  overlayAltSpeedEnvelopeOption,
  overlayAltitudeOption,
  overlayAxialAccelOption,
  overlayDynamicPressureOption,
  overlaySpeedOption,
  peakAscent,
  starshipAltitudeOption,
  starshipOverlayOption,
  starshipSpeedOption,
  vehicleOverlayAltitudeOption,
  vehicleOverlaySpeedOption,
  survivalHeatmapOption,
  survivalMatrixOption,
} from "./labCharts.ts";
import type { CrsFlight, FalconFlight, FleetFlight, OverlayFlight, SurvivalRun } from "./types.ts";

function crsFlight(overrides: Partial<CrsFlight> = {}): CrsFlight {
  return {
    flight_id: "crs-test",
    vehicle: "falcon",
    rocket: "Falcon 9",
    mission: "CRS test",
    launch_utc: "2026-01-01T00:00:00Z",
    booster_serial: "B1000",
    landing_type: "ASDS",
    landing_site: "OCISLY",
    landing_outcome: "success",
    source_url: "https://example.com/crs",
    booster_touchdown_t_s: 420,
    gaps_s: { booster: { speed: [[100, 140], [200, Number.NaN]] } },
    note: "",
    series: [
      { t_s: 0, booster_alt_m: 0, booster_speed_mps: 0, gap_booster_speed: false, gap_booster_alt: false },
      { t_s: 80, booster_alt_m: 12000, booster_speed_mps: 400, gap_booster_speed: false, gap_booster_alt: false },
      { t_s: 120, booster_alt_m: null, booster_speed_mps: null, gap_booster_speed: true, gap_booster_alt: true },
      { t_s: 420, booster_alt_m: 0, booster_speed_mps: 2, gap_booster_speed: false, gap_booster_alt: false },
    ],
    ...overrides,
  };
}

function falcon(overrides: Partial<FalconFlight> = {}): FalconFlight {
  return {
    flight_id: "f-asds",
    booster_serial: "B1001",
    landing_type: "ASDS",
    landing_site: "OCISLY",
    landing_outcome: "success",
    booster_touchdown_t_s: 500,
    booster_max_alt_m: 120000,
    cov_booster_speed_pct: 91.2,
    ...overrides,
  };
}

function run(overrides: Partial<SurvivalRun> = {}): SurvivalRun {
  return {
    controller: "mpc",
    fault_type: "thrust_drop",
    fault_time: 6,
    fault_severity: 0.3,
    touch: "soft",
    miss_m: 1.2,
    end_vz: -0.4,
    max_q_pa: 18000,
    max_q_alpha: 900,
    max_g_lateral: 1.1,
    gimbal_travel_rad: 0.4,
    ...overrides,
  };
}

function seriesOf(option: { series?: unknown }) {
  assert.ok(Array.isArray(option.series));
  return option.series as Array<Record<string, unknown>>;
}

describe("crsAltitudeOption and crsSpeedOption", () => {
  test("leave null samples disconnected and paint speed-gap bands", () => {
    const flight = crsFlight();
    const alt = crsAltitudeOption(flight);
    const speed = crsSpeedOption(flight);
    for (const option of [alt, speed]) {
      const line = seriesOf(option)[0];
      assert.equal(line.connectNulls, false);
      const data = line.data as Array<[number, number | null]>;
      assert.equal(data.some((row) => row[1] === null), true);
      const mark = line.markArea as { data: unknown[] };
      assert.equal(mark.data.length, 1);
      const band = mark.data[0] as [{ xAxis: number }, { xAxis: number }];
      assert.equal(band[0].xAxis, 100);
      assert.equal(band[1].xAxis, 140);
    }
    const altData = seriesOf(alt)[0].data as Array<[number, number | null]>;
    assert.equal(altData.find((row) => row[0] === 80)?.[1], 12);
  });
});

describe("falconCloudOption", () => {
  const flights = [
    falcon(),
    falcon({
      flight_id: "f-rtls",
      landing_type: "RTLS",
      landing_site: "LZ-1",
      booster_touchdown_t_s: 430,
      booster_max_alt_m: 90000,
    }),
    falcon({
      flight_id: "f-other",
      landing_type: "expended",
      booster_touchdown_t_s: 200,
      booster_max_alt_m: 70000,
      cov_booster_speed_pct: null,
    }),
    falcon({ flight_id: "f-skip", booster_touchdown_t_s: null }),
  ];

  test("filters all, ASDS, and RTLS and keeps tooltip flight rows", () => {
    const all = falconCloudOption(flights, "all");
    const asds = falconCloudOption(flights, "ASDS");
    const rtls = falconCloudOption(flights, "RTLS");
    const ids = (option: ReturnType<typeof falconCloudOption>) =>
      seriesOf(option).flatMap((item) =>
        ((item.data as Array<{ flight: FalconFlight }>) ?? []).map((row) => row.flight.flight_id),
      );
    assert.deepEqual(ids(all).sort(), ["f-asds", "f-other", "f-rtls"]);
    assert.deepEqual(ids(asds), ["f-asds"]);
    assert.deepEqual(ids(rtls), ["f-rtls"]);

    const formatter = (all.tooltip as { formatter: (params: unknown) => string }).formatter;
    const tip = formatter({ data: { flight: flights[0] } });
    assert.match(tip, /f-asds/);
    assert.match(tip, /B1001/);
    assert.match(tip, /OCISLY/);
    assert.match(tip, /91\.2%/);
    const missing = formatter({ data: { flight: flights[2] } });
    assert.match(missing, /n\/a/);
  });
});

function fleetFlight(overrides: Partial<FleetFlight> = {}): FleetFlight {
  return {
    flight_id: "fleet-a",
    vehicle: "falcon",
    rocket: "Falcon 9",
    mission: "Fleet A",
    launch_utc: "2026-01-01T00:00:00Z",
    booster_serial: "B1067",
    landing_type: "ASDS",
    landing_site: "OCISLY",
    landing_outcome: "success",
    source_url: "https://example.com/fleet",
    booster_touchdown_t_s: 420,
    gaps_s: { booster: { speed: [[100, 140]], alt: [] } },
    ocr_glitches: [{ t_s: 80, stream: "booster", field: "alt", jump: 12000 }],
    series: [
      { t_s: 0, booster_alt_m: 0, booster_speed_mps: 0, gap_booster_speed: false, gap_booster_alt: false },
      { t_s: 80, booster_alt_m: 12000, booster_speed_mps: 400, gap_booster_speed: false, gap_booster_alt: false },
      { t_s: 120, booster_alt_m: null, booster_speed_mps: null, gap_booster_speed: true, gap_booster_alt: true },
      { t_s: 420, booster_alt_m: 0, booster_speed_mps: 2, gap_booster_speed: false, gap_booster_alt: false },
    ],
    ...overrides,
  };
}

describe("overlayAltitudeOption and overlaySpeedOption", () => {
  const flights: OverlayFlight[] = [
    { flight_id: "fleet-a", label: "Flight 1", flight: fleetFlight() },
    {
      flight_id: "fleet-b",
      label: "Flight 15",
      flight: fleetFlight({
        flight_id: "fleet-b",
        mission: "Fleet B",
        ocr_glitches: [{ t_s: 80, stream: "booster", field: "speed", jump: 180 }],
        series: [
          { t_s: 0, booster_alt_m: 0, booster_speed_mps: 0, gap_booster_speed: false, gap_booster_alt: false },
          { t_s: 80, booster_alt_m: 11000, booster_speed_mps: 380, gap_booster_speed: false, gap_booster_alt: false },
          { t_s: 120, booster_alt_m: null, booster_speed_mps: null, gap_booster_speed: true, gap_booster_alt: true },
          { t_s: 420, booster_alt_m: 0, booster_speed_mps: 3, gap_booster_speed: false, gap_booster_alt: false },
        ],
      }),
    },
  ];

  test("overlays flights with disconnected nulls and hollow OCR diamonds", () => {
    const alt = overlayAltitudeOption(flights);
    const speed = overlaySpeedOption(flights);
    for (const option of [alt, speed]) {
      const lines = seriesOf(option).filter((item) => item.type === "line");
      assert.equal(lines.length, 2);
      for (const line of lines) {
        assert.equal(line.connectNulls, false);
        const data = line.data as Array<[number, number | null]>;
        assert.equal(data.some((row) => row[1] === null), true);
      }
      const diamonds = seriesOf(option).filter((item) => item.type === "scatter");
      assert.equal(diamonds.length > 0, true);
      for (const diamond of diamonds) {
        assert.equal(diamond.symbol, "diamond");
        const style = diamond.itemStyle as { color: string; borderWidth: number };
        assert.equal(style.color, "transparent");
        assert.equal(style.borderWidth, 2);
      }
    }
    const altLine = seriesOf(alt).find((item) => item.type === "line");
    const mark = altLine?.markArea as { data: unknown[] };
    assert.equal(mark.data.length > 0, true);
  });

  test("builds derived dynamic pressure, axial accel, alt-speed envelope, and Starship overlays", () => {
    assert.ok(Math.abs(isaDensityKgM3(0) - 1.225) < 1e-4);
    assert.ok(isaDensityKgM3(11_000) < isaDensityKgM3(0) && isaDensityKgM3(50_000) < isaDensityKgM3(11_000));
    assert.equal(formatMissionTime(900.6), "T+900.6 s");
    assert.equal(formatMissionTime(81200.9), "T+22h 33m 21s");

    const q = overlayDynamicPressureOption(flights);
    const accel = overlayAxialAccelOption(flights);
    const env = overlayAltSpeedEnvelopeOption(flights);
    const starOv = starshipOverlayOption(flights, "booster", "alt");
    for (const opt of [q, accel, env, starOv]) {
      assert.ok(seriesOf(opt).length >= 2);
    }
    // Envelope has 4 iso-q reference curves + 2 flight curves
    assert.equal(seriesOf(env).length, 6);
  });
});

describe("starship dual-stage charts", () => {
  const flight = fleetFlight({
    flight_id: "2026-09-28_flight-14",
    vehicle: "starship",
    mission: "Starship Flight 14",
    booster_serial: "Booster 21",
    t_end_s: 900.585,
    cutoff_t_s: 900.585,
    gaps_s: {
      booster: { speed: [[387.1, 416.1]], alt: [] },
      ship: { speed: [[433.1, 434.2]], alt: [] },
    },
    ocr_glitches: [{ t_s: 200, stream: "ship", field: "speed", jump: 140 }],
    series: [
      {
        t_s: 0,
        booster_alt_m: 0,
        booster_speed_mps: 0,
        gap_booster_speed: false,
        gap_booster_alt: false,
        ship_alt_m: null,
        ship_speed_mps: null,
      },
      {
        t_s: 200,
        booster_alt_m: 80000,
        booster_speed_mps: 900,
        gap_booster_speed: false,
        gap_booster_alt: false,
        ship_alt_m: 80000,
        ship_speed_mps: 2100,
      },
      {
        t_s: 434,
        booster_alt_m: null,
        booster_speed_mps: null,
        gap_booster_speed: true,
        gap_booster_alt: true,
        ship_alt_m: 150000,
        ship_speed_mps: null,
      },
      {
        t_s: 900,
        booster_alt_m: null,
        booster_speed_mps: null,
        gap_booster_speed: true,
        gap_booster_alt: true,
        ship_alt_m: 228000,
        ship_speed_mps: 7400,
      },
    ],
  });

  test("builds booster and ship traces that stop at the Flight 14 cutoff", () => {
    const boosterAlt = starshipAltitudeOption(flight, "booster");
    const shipSpeed = starshipSpeedOption(flight, "ship");
    const boosterLine = seriesOf(boosterAlt)[0];
    const shipLine = seriesOf(shipSpeed)[0];
    assert.equal(boosterLine.connectNulls, false);
    assert.equal(shipLine.connectNulls, false);
    const shipData = shipLine.data as Array<[number, number | null]>;
    assert.equal(shipData.some((row) => row[1] === null), true);
    const cutoff = boosterLine.markLine as { data: Array<{ xAxis: number }> };
    assert.equal(cutoff.data[0].xAxis, 900.585);
    const diamonds = seriesOf(shipSpeed).filter((item) => item.type === "scatter");
    assert.equal(diamonds.length, 1);
    assert.equal(diamonds[0].symbol, "diamond");
  });
});

describe("vehicle overlay charts", () => {
  const falconFlight = fleetFlight({
    flight_id: "falcon-crs",
    vehicle: "falcon",
    mission: "CRS-35",
    series: [
      { t_s: 0, booster_alt_m: 0, booster_speed_mps: 0, gap_booster_speed: false, gap_booster_alt: false },
      { t_s: 80, booster_alt_m: 12000, booster_speed_mps: 400, gap_booster_speed: false, gap_booster_alt: false },
      { t_s: 120, booster_alt_m: null, booster_speed_mps: null, gap_booster_speed: true, gap_booster_alt: true },
      { t_s: 420, booster_alt_m: 80000, booster_speed_mps: 1800, gap_booster_speed: false, gap_booster_alt: false },
    ],
  });
  const starshipFlight = fleetFlight({
    flight_id: "starship-16",
    vehicle: "starship",
    mission: "Starship Flight 16",
    series: [
      {
        t_s: 0,
        booster_alt_m: 0,
        booster_speed_mps: 0,
        gap_booster_speed: false,
        gap_booster_alt: false,
        ship_alt_m: null,
        ship_speed_mps: null,
      },
      {
        t_s: 160,
        booster_alt_m: 70000,
        booster_speed_mps: 1500,
        gap_booster_speed: false,
        gap_booster_alt: false,
        ship_alt_m: 72000,
        ship_speed_mps: 2100,
      },
      {
        t_s: 400,
        booster_alt_m: 40000,
        booster_speed_mps: 300,
        gap_booster_speed: false,
        gap_booster_alt: false,
        ship_alt_m: 180000,
        ship_speed_mps: 7400,
      },
    ],
  });
  const newglennFlight = fleetFlight({
    flight_id: "ng-2",
    vehicle: "newglenn",
    mission: "NG-2 ESCAPADE",
    series: [
      {
        t_s: 0,
        booster_alt_m: null,
        booster_speed_mps: null,
        gap_booster_speed: true,
        gap_booster_alt: true,
        stack_alt_m: 0,
        stack_speed_mps: 0,
        upper_alt_m: null,
        upper_speed_mps: null,
      },
      {
        t_s: 200,
        booster_alt_m: 90000,
        booster_speed_mps: 1800,
        gap_booster_speed: false,
        gap_booster_alt: false,
        stack_alt_m: null,
        stack_speed_mps: null,
        upper_alt_m: 95000,
        upper_speed_mps: 2400,
      },
      {
        t_s: 500,
        booster_alt_m: 20000,
        booster_speed_mps: 200,
        gap_booster_speed: false,
        gap_booster_alt: false,
        stack_alt_m: null,
        stack_speed_mps: null,
        upper_alt_m: 190000,
        upper_speed_mps: 6800,
      },
    ],
  });
  const electronFlight = fleetFlight({
    flight_id: "electron-1",
    vehicle: "electron",
    mission: "Owl Around The World",
    series: [
      {
        t_s: 0,
        booster_alt_m: null,
        booster_speed_mps: null,
        gap_booster_speed: true,
        gap_booster_alt: true,
        stack_alt_m: 2000,
        stack_speed_mps: 140,
        upper_alt_m: null,
        upper_speed_mps: null,
      },
      {
        t_s: 150,
        booster_alt_m: null,
        booster_speed_mps: null,
        gap_booster_speed: true,
        gap_booster_alt: true,
        stack_alt_m: null,
        stack_speed_mps: null,
        upper_alt_m: null,
        upper_speed_mps: null,
      },
      {
        t_s: 400,
        booster_alt_m: null,
        booster_speed_mps: null,
        gap_booster_speed: true,
        gap_booster_alt: true,
        stack_alt_m: null,
        stack_speed_mps: null,
        upper_alt_m: 180000,
        upper_speed_mps: 7200,
      },
    ],
  });
  const flights: OverlayFlight[] = [
    { flight_id: "falcon-crs", label: "Falcon 9 · CRS-35", flight: falconFlight },
    { flight_id: "starship-16", label: "Starship · Flight 16", flight: starshipFlight },
    { flight_id: "ng-2", label: "New Glenn · NG-2 ESCAPADE", flight: newglennFlight },
    { flight_id: "electron-1", label: "Electron · Owl Around The World", flight: electronFlight },
  ];

  test("overlays Falcon, Starship, New Glenn, and Electron ascent with disconnected gaps", () => {
    const alt = vehicleOverlayAltitudeOption(flights);
    const speed = vehicleOverlaySpeedOption(flights);
    for (const option of [alt, speed]) {
      const lines = seriesOf(option).filter((item) => item.type === "line");
      assert.equal(lines.length, 4);
      assert.deepEqual(
        lines.map((item) => item.name),
        [
          "Falcon 9 · CRS-35",
          "Starship · Flight 16",
          "New Glenn · NG-2 ESCAPADE",
          "Electron · Owl Around The World",
        ],
      );
      for (const line of lines) {
        assert.equal(line.connectNulls, false);
      }
      const axis = option.xAxis as { axisLabel: { hideOverlap: boolean } };
      assert.equal(axis.axisLabel.hideOverlap, true);
      const legend = option.legend as { bottom: number; type: string };
      assert.equal(legend.bottom, 0);
      assert.equal(legend.type, "scroll");
    }
    const electronAlt = seriesOf(alt).find((item) => item.name === "Electron · Owl Around The World");
    const electronData = electronAlt?.data as Array<[number, number | null]>;
    assert.equal(electronData.find((row) => row[0] === 0)?.[1], 2);
    assert.equal(electronData.find((row) => row[0] === 150)?.[1], null);
    assert.equal(electronData.find((row) => row[0] === 400)?.[1], 180);
    const starshipSpeed = seriesOf(speed).find((item) => item.name === "Starship · Flight 16");
    const starshipData = starshipSpeed?.data as Array<[number, number | null]>;
    assert.equal(starshipData.find((row) => row[0] === 400)?.[1], 7400);
    const glennAlt = seriesOf(alt).find((item) => item.name === "New Glenn · NG-2 ESCAPADE");
    const glennData = glennAlt?.data as Array<[number, number | null]>;
    assert.equal(glennData.find((row) => row[0] === 500)?.[1], 190);
    assert.equal(peakAscent(starshipFlight).alt_m, 180000);
    assert.equal(peakAscent(electronFlight).speed_mps, 7200);
  });

  test("clips a Starship return after the coast so ascent overlays share one time axis", () => {
    const withReturn = fleetFlight({
      ...starshipFlight,
      series: [
        ...starshipFlight.series,
        {
          t_s: 80000,
          booster_alt_m: null,
          booster_speed_mps: null,
          gap_booster_speed: true,
          gap_booster_alt: true,
          ship_alt_m: 12000,
          ship_speed_mps: 80,
        },
      ],
    });
    const option = vehicleOverlayAltitudeOption([
      { flight_id: "starship-16", label: "Starship · Flight 16", flight: withReturn },
      { flight_id: "electron-1", label: "Electron · Owl Around The World", flight: electronFlight },
    ]);
    const starshipLine = seriesOf(option).find((item) => item.name === "Starship · Flight 16");
    const data = starshipLine?.data as Array<[number, number | null]>;
    assert.equal(data.some((row) => row[0] >= 80000), false);
    const xAxis = option.xAxis as { max: number };
    assert.equal(xAxis.max < 1000, true);
  });
});

describe("survival charts", () => {
  const runs = [
    run({ controller: "pid", touch: "hard", miss_m: 40, end_vz: -8 }),
    run({ controller: "mpc", touch: "soft" }),
    run({ controller: "scvx", touch: "place", miss_m: 30, end_vz: -0.5 }),
    run({ controller: "mpc", fault_type: "none", fault_time: 0, fault_severity: 0, touch: "soft" }),
    run({ controller: "mpc", fault_time: 10, fault_severity: 0.6, touch: "hard", miss_m: 22, end_vz: -6 }),
  ];

  test("survivalMatrixOption builds a  controller-by-fault heatmap", () => {
    const option = survivalMatrixOption(runs, "thrust_drop");
    const heat = seriesOf(option)[0];
    assert.equal(heat.type, "heatmap");
    const data = heat.data as Array<{ n: number; soft: number; fault: string; controller: string }>;
    assert.equal(data.length, 15);
    const mpcDrop = data.find((cell) => cell.controller === "mpc" && cell.fault === "thrust_drop");
    assert.equal(mpcDrop?.n, 2);
    assert.equal(mpcDrop?.soft, 1);
    const formatter = (option.tooltip as { formatter: (params: unknown) => string }).formatter;
    const tip = formatter({ data: mpcDrop });
    assert.match(tip, /Soft landings/);
    assert.match(tip, /1 of 2/);
  });

  test("faultLoadOption scatters miss against |vz| for the chosen fault", () => {
    const option = faultLoadOption(runs, "thrust_drop");
    const series = seriesOf(option);
    assert.equal(series.length, 3);
    const mpc = series.find((item) => item.name === "MPC");
    const data = mpc?.data as Array<{ miss_m: number; value: [number, number] }>;
    assert.equal(data.length, 2);
    assert.deepEqual(data[0].value, [1.2, 0.4]);
    const formatter = (option.tooltip as { formatter: (params: unknown) => string }).formatter;
    const tip = formatter({ data: data[0] });
    assert.match(tip, /Miss/);
    assert.match(tip, /1\.20 m/);
  });

  test("survivalHeatmapOption indexes fault time and severity", () => {
    const option = survivalHeatmapOption(runs, "thrust_drop", "mpc", "MPC");
    const heat = seriesOf(option)[0];
    const data = heat.data as Array<{ value: [number, number, number]; fault_time: number; touch: string }>;
    assert.equal(data.length, 2);
    assert.deepEqual(
      data.map((row) => row.fault_time).sort((a, b) => a - b),
      [6, 10],
    );
    const xAxis = option.xAxis as { data: string[] };
    const yAxis = option.yAxis as { data: string[] };
    assert.deepEqual(xAxis.data, ["6", "10"]);
    assert.deepEqual(yAxis.data, ["0.3", "0.6"]);
  });
});
