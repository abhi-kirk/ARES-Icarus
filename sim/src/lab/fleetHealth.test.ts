import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { describe, test } from "node:test";
import { fileURLToPath } from "node:url";
import {
  boosterOptions,
  cumulativeMiner,
  DEFAULT_FATIGUE_M,
  empiricalReuseSurvival,
  fitWeibullEta,
  isFleetHealthFile,
  kaplanMeierReuse,
  minerDamage,
  projectLife,
  weibullB10,
  weibullMedian,
  weibullSurvival,
  type FleetBooster,
  type FleetHealthFile,
} from "./fleetHealth.ts";

const DATA_PATH = join(dirname(fileURLToPath(import.meta.url)), "../../public/lab-data/fleet_health.json");

function booster(partial: Partial<FleetBooster> & Pick<FleetBooster, "serial" | "flights">): FleetBooster {
  return {
    vehicle: "falcon9",
    first: "2020-01-01",
    last: "2021-01-01",
    asds: partial.flights,
    rtls: 0,
    abort: 0,
    success: partial.flights,
    failure: 0,
    no_attempt: 0,
    q_ascent_trend: [],
    s: [],
    damage_m25: null,
    last_outcome: "success",
    censored: true,
    ...partial,
  };
}

describe("Miner cumulative damage", () => {
  test("D(N) = sum(S_i^m) and rises with the Wohler slope when S > 1", () => {
    const stresses = [1.2, 0.8, 1.1];
    const d25 = minerDamage(stresses, 2.5);
    const expected = 1.2 ** 2.5 + 0.8 ** 2.5 + 1.1 ** 2.5;
    assert.ok(Math.abs(d25 - expected) < 1e-12);
    assert.ok(minerDamage(stresses, 4) > minerDamage(stresses, 1.5));
  });

  test("null stresses add no damage and the running sum stays monotone", () => {
    const curve = cumulativeMiner([1, null, 1], 2);
    assert.deepEqual(curve, [1, 1, 2]);
    assert.equal(minerDamage([null, undefined], DEFAULT_FATIGUE_M), 0);
  });
});

describe("Weibull wear-out", () => {
  test("survival starts near 1 and falls as flight count grows", () => {
    const r1 = weibullSurvival(1, 2.2, 20);
    const r10 = weibullSurvival(10, 2.2, 20);
    const r30 = weibullSurvival(30, 2.2, 20);
    assert.ok(r1 > r10 && r10 > r30);
    assert.ok(r1 < 1 && r30 > 0);
  });

  test("median life is eta * (ln 2)^(1/beta) and B10 sits below the median", () => {
    const beta = 2.5;
    const eta = 24;
    const median = weibullMedian(beta, eta);
    const closed = eta * Math.log(2) ** (1 / beta);
    assert.ok(Math.abs(median - closed) < 1e-12);
    assert.ok(weibullB10(beta, eta) < median);
    assert.ok(Math.abs(weibullSurvival(median, beta, eta) - 0.5) < 1e-9);
  });

  test("fitted eta matches the empirical median reuse depth", () => {
    const fleet = [
      booster({ serial: "B1", flights: 4 }),
      booster({ serial: "B2", flights: 10 }),
      booster({ serial: "B3", flights: 16 }),
    ];
    const beta = 2;
    const eta = fitWeibullEta(fleet, beta);
    assert.ok(Math.abs(weibullMedian(beta, eta) - 10) < 1e-9);
  });
});

describe("empirical reuse survival", () => {
  test("share of boosters reaching flight n falls as n grows", () => {
    const fleet = [
      booster({ serial: "B1", flights: 2 }),
      booster({ serial: "B2", flights: 4 }),
      booster({ serial: "B3", flights: 4 }),
    ];
    const curve = empiricalReuseSurvival(fleet);
    assert.equal(curve[0].survival, 1);
    assert.equal(curve[1].survival, 1);
    assert.equal(curve[3].survival, 2 / 3);
    const km = kaplanMeierReuse([
      booster({ serial: "B1", flights: 2, censored: false }),
      booster({ serial: "B2", flights: 4, censored: true }),
    ]);
    assert.ok(km[1].survival < 1);
    assert.equal(km[3].survival, km[1].survival);
  });

  test("preferred booster serials lead the selector", () => {
    const options = boosterOptions([
      booster({ serial: "B1049", flights: 8 }),
      booster({ serial: "B1067", flights: 37 }),
      booster({ serial: "B1058", flights: 19 }),
    ]);
    assert.deepEqual(options.slice(0, 2), ["B1067", "B1058"]);
  });
});

describe("life projection", () => {
  test("fleet-leader margin is median life minus leader flights", () => {
    const fleet = [
      booster({ serial: "B1067", flights: 37 }),
      booster({ serial: "B1058", flights: 19 }),
      booster({ serial: "B1049", flights: 8 }),
    ];
    const projection = projectLife(fleet, 2.2, "B1067", "B1058");
    assert.ok(projection.eta > 0);
    assert.equal(projection.leaderFlights, 37);
    assert.ok(Math.abs(projection.leaderMargin - (projection.medianLife - 37)) < 1e-12);
    assert.ok(projection.selectedRemaining >= 0);
  });
});

describe("staged fleet_health.json", () => {
  test("compact export has finite numbers when the file is present", () => {
    let raw: string;
    try {
      raw = readFileSync(DATA_PATH, "utf8");
    } catch {
      return;
    }
    assert.equal(raw.includes("NaN"), false);
    assert.equal(raw.includes("Infinity"), false);
    assert.ok(raw.length < 400 * 1024);
    const file = JSON.parse(raw) as unknown;
    assert.equal(isFleetHealthFile(file), true);
    const data = file as FleetHealthFile;
    assert.ok(data.kpis.falcon9_flights >= 600);
    assert.equal(data.kpis.leader_serial, "B1067");
    assert.ok((data.kpis.leader_flights ?? 0) >= 30);
    for (const flight of data.flights) {
      for (const value of [flight.q_ascent_kpa, flight.q_entry_kpa, flight.a_peak_g, flight.heat_index, flight.s]) {
        if (value !== null) assert.equal(Number.isFinite(value), true);
      }
    }
  });
});
