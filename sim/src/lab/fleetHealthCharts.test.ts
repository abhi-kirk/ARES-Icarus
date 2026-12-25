import assert from "node:assert/strict";
import { describe, test } from "node:test";
import type { FleetBooster, FleetFlight } from "./fleetHealth.ts";
import { boosterLoadOption, chartHasNaN, entrySeverityOption, fleetWearOption } from "./fleetHealthCharts.ts";

function flight(partial: Partial<FleetFlight> & Pick<FleetFlight, "id" | "serial" | "flight_n">): FleetFlight {
  return {
    vehicle: "falcon9",
    mission: "Test",
    date: "2024-01-01",
    landing_type: "ASDS",
    landing_outcome: "success",
    regime: "ASDS",
    q_ascent_kpa: 32,
    q_entry_kpa: 84,
    a_peak_g: 5,
    heat_index: 1,
    s: 1,
    descent_tracked: true,
    ocr_high: false,
    n_samples: 400,
    ...partial,
  };
}

function booster(serial: string, flights: number): FleetBooster {
  return {
    serial,
    vehicle: "falcon9",
    flights,
    first: "2020-01-01",
    last: "2024-01-01",
    asds: flights,
    rtls: 0,
    abort: 0,
    success: flights,
    failure: 0,
    no_attempt: 0,
    q_ascent_trend: [],
    s: [],
    damage_m25: null,
    last_outcome: "success",
    censored: true,
  };
}

describe("fleet health charts", () => {
  test("load, wear, and entry-severity builders stay finite", () => {
    const flights = [
      flight({ id: "a", serial: "B1067", flight_n: 1, s: 0.9 }),
      flight({ id: "b", serial: "B1067", flight_n: 2, s: 1.1, q_entry_kpa: null }),
      flight({ id: "c", serial: "B1058", flight_n: 1, regime: "RTLS", q_entry_kpa: 57, heat_index: 0.3 }),
    ];
    const load = boosterLoadOption(flights.filter((row) => row.serial === "B1067"), 2.5);
    const wear = fleetWearOption([booster("B1067", 37), booster("B1058", 19), booster("B1049", 8)], 2.2);
    const severity = entrySeverityOption(flights);
    for (const option of [load, wear, severity]) {
      assert.equal(chartHasNaN(option), false);
      assert.ok(Array.isArray(option.series) && option.series.length >= 2);
    }
    const loadSeries = load.series as Array<{ data: unknown[] }>;
    assert.equal(loadSeries[0].data.length, 2);
    const wearSeries = wear.series as Array<{ data: unknown[] }>;
    assert.ok(wearSeries[1].data.length >= 8);
  });

  test("empty fleets still produce finite empty or zeroed series", () => {
    const load = boosterLoadOption([], 2.5);
    const wear = fleetWearOption([], 2.2);
    const severity = entrySeverityOption([]);
    assert.equal(chartHasNaN(load), false);
    assert.equal(chartHasNaN(wear), false);
    assert.equal(chartHasNaN(severity), false);
  });

  test("raising the fatigue exponent changes the cumulative damage trace", () => {
    const flights = [
      flight({ id: "a", serial: "B1067", flight_n: 1, s: 1.2 }),
      flight({ id: "b", serial: "B1067", flight_n: 2, s: 1.2 }),
    ];
    const low = boosterLoadOption(flights, 1.5);
    const high = boosterLoadOption(flights, 4);
    const lowDamage = (low.series as Array<{ data: number[] }>)[2].data;
    const highDamage = (high.series as Array<{ data: number[] }>)[2].data;
    assert.ok(highDamage[1] > lowDamage[1]);
  });

  test("wear sensitivity supports censored KM and uncensored modes with projection markLines", () => {
    const fleet = [
      { ...booster("B1067", 37), censored: true },
      { ...booster("B1058", 19), censored: false },
      { ...booster("B1049", 8), censored: false },
    ];
    const km = fleetWearOption(fleet, 2.2, {
      mode: "km",
      selectedSerial: "B1058",
      selectedFlights: 19,
      projection: {
        eta: 22.5,
        medianLife: 19,
        b10Life: 8.1,
        leaderFlights: 37,
        leaderMargin: -18,
        selectedFlights: 19,
        selectedRemaining: 0,
      },
    });
    const uncensored = fleetWearOption(fleet, 2.2, { mode: "empirical" });
    assert.equal(chartHasNaN(km), false);
    assert.equal(chartHasNaN(uncensored), false);
    const kmSeries = km.series as Array<{ name?: string; markLine?: { data?: unknown[] } }>;
    assert.equal(kmSeries[0].name, "Kaplan-Meier (censored)");
    assert.equal(kmSeries[1].markLine?.data?.length, 3);
    const uncSeries = uncensored.series as Array<{ name?: string }>;
    assert.equal(uncSeries[0].name, "Fleet depth (uncensored)");
  });
});
