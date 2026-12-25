import assert from "node:assert/strict";
import { describe, it } from "node:test";
import {
  empiricalSurvivalOption,
  isSurvivalStudyFile,
  kmAtFlight,
  turnaroundCadenceOption,
  type SurvivalStudyFile,
} from "./survivalStudy";

const SAMPLE: SurvivalStudyFile = {
  title: "Falcon 9 Block 5 empirical reuse survival",
  coverage: {
    ledger_rows_total: 700,
    launches_total: 674,
    block5_flight_rows: 658,
    block5_boosters_primary: 41,
    unintended_failure_events_primary: 7,
    unintended_failure_serials_primary: ["B1050", "B1056", "B1048", "B1059", "B1058", "B1062", "B1086"],
    right_censored_primary: 34,
    telemetry_matched_rows_total: 620,
    max_flights_primary: 37,
  },
  kaplan_meier: {
    overall: {
      n_boosters: 41,
      n_events: 7,
      curve: [
        { flight: 1, at_risk: 41, events: 1, censored: 1, survival: 0.976, greenwood_se: 0.024, ci95_low: 0.839, ci95_high: 0.997 },
        { flight: 10, at_risk: 26, events: 0, censored: 1, survival: 0.865, greenwood_se: 0.058, ci95_low: 0.705, ci95_high: 0.942 },
        { flight: 20, at_risk: 16, events: 0, censored: 2, survival: 0.819, greenwood_se: 0.070, ci95_low: 0.632, ci95_high: 0.917 },
      ],
    },
    by_cohort: {
      early_2018_2021: {
        n_boosters: 17,
        n_events: 6,
        curve: [
          { flight: 1, at_risk: 17, events: 1, censored: 0, survival: 0.941, greenwood_se: 0.057, ci95_low: 0.65, ci95_high: 0.99 },
          { flight: 20, at_risk: 6, events: 0, censored: 0, survival: 0.624, greenwood_se: 0.12, ci95_low: 0.35, ci95_high: 0.81 },
        ],
      },
      mature_2022_2026: {
        n_boosters: 24,
        n_events: 1,
        curve: [
          { flight: 1, at_risk: 24, events: 0, censored: 0, survival: 1.0, greenwood_se: 0, ci95_low: 1.0, ci95_high: 1.0 },
          { flight: 20, at_risk: 10, events: 0, censored: 1, survival: 0.955, greenwood_se: 0.044, ci95_low: 0.72, ci95_high: 0.99 },
        ],
      },
      logrank_early_vs_mature: { chi2: 6.78, p_value: 0.0092 },
    },
  },
  weibull: {
    n_boosters: 41,
    n_events: 7,
    n_censored: 34,
    shape_beta: 0.8478,
    shape_beta_ci95: [0.5406, 1.6446],
    scale_eta_flights: 125.353,
    scale_eta_ci95: [47.641, 953.384],
    median_life_flights: 81.357,
  },
  turnaround: {
    n_turnarounds_primary: 622,
    compression_curve: [
      { year: "2018", n_turnarounds: 4, median_days: 102.0, p10_days: 78.4, p25_days: 84.2, min_days: 74.6 },
      { year: "2025", n_turnarounds: 157, median_days: 37.4, p10_days: 25.8, p25_days: 30.4, min_days: 9.2 },
    ],
  },
};

describe("survivalStudy helpers and ECharts builders", () => {
  it("validates survival_study.json payloads and rejects invalid objects", () => {
    assert.equal(isSurvivalStudyFile(SAMPLE), true);
    assert.equal(isSurvivalStudyFile(null), false);
    assert.equal(isSurvivalStudyFile({ coverage: {} }), false);
  });

  it("looks up step-function Kaplan-Meier survival at arbitrary flight numbers", () => {
    const s10 = kmAtFlight(SAMPLE.kaplan_meier.overall.curve, 10);
    const s15 = kmAtFlight(SAMPLE.kaplan_meier.overall.curve, 15);
    assert.equal(s10?.survival, 0.865);
    assert.equal(s15?.survival, 0.865);
  });

  it("builds valid empirical survival and turnaround cadence chart options", () => {
    const surv = empiricalSurvivalOption(SAMPLE);
    assert.ok(Array.isArray(surv.series));
    assert.equal(surv.series.length, 5);

    const turn = turnaroundCadenceOption(SAMPLE);
    assert.ok(Array.isArray(turn.series));
    assert.equal(turn.series.length, 4);
  });
});
