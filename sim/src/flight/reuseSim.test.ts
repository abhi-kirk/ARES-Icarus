import assert from "node:assert/strict";
import { describe, test } from "node:test";
import {
  DEFAULT_KNOBS,
  FALLBACK_STRESS,
  ILLUSTRATIVE_LAB_LABEL,
  fallbackStress,
  metricsAreFinite,
  parseSurvivalFile,
  parseWeibullSummary,
  runCampaign,
  runPolicy,
  stressFromRuns,
  type PolicyMetrics,
} from "./reuseSim.ts";
import type { SurvivalRun } from "../lab/types.ts";

function wearLov(metrics: PolicyMetrics): number {
  return metrics.failures.tvc + metrics.failures.structure;
}

function run(overrides: Partial<SurvivalRun> = {}): SurvivalRun {
  return {
    controller: "mpc",
    fault_type: "none",
    fault_time: 0,
    fault_severity: 0,
    touch: "soft",
    miss_m: 2.5,
    end_vz: -1.9,
    max_q_pa: 400,
    max_q_alpha: 762,
    max_g_lateral: 0.58,
    gimbal_travel_rad: 4.5,
    ...overrides,
  };
}

describe("reuseSim determinism", () => {
  test("repeats the same campaign under the default seed", () => {
    const first = runCampaign({ fleet: 500, seed: 2026 }, { includePareto: false });
    const second = runCampaign({ fleet: 500, seed: 2026 }, { includePareto: false });
    assert.deepEqual(first.policies.run_to_failure.survival, second.policies.run_to_failure.survival);
    assert.deepEqual(first.policies.fixed_interval.failures, second.policies.fixed_interval.failures);
    assert.equal(first.policies.residual_gate.costPerFlight, second.policies.residual_gate.costPerFlight);
    const other = runCampaign({ fleet: 500, seed: 7 }, { includePareto: false });
    assert.notDeepEqual(first.policies.run_to_failure.survival, other.policies.run_to_failure.survival);
  });
});

describe("reuseSim competing risks", () => {
  test("keeps series survival at or below each single-mode survival", () => {
    const knobs = { ...DEFAULT_KNOBS, fleet: 500 };
    const stress = fallbackStress("mpc");
    const series = runPolicy(knobs, stress, "run_to_failure");
    const tvc = runPolicy(knobs, stress, "run_to_failure", { tvc: true, structure: false, shock: false });
    const structure = runPolicy(knobs, stress, "run_to_failure", { tvc: false, structure: true, shock: false });
    const shock = runPolicy(knobs, stress, "run_to_failure", { tvc: false, structure: false, shock: true });
    for (let i = 0; i < series.survival.length; i += 1) {
      assert.ok(series.survival[i] <= tvc.survival[i] + 1e-12);
      assert.ok(series.survival[i] <= structure.survival[i] + 1e-12);
      assert.ok(series.survival[i] <= shock.survival[i] + 1e-12);
    }
  });

  test("lets fixed-interval and residual-gate cut TVC and structure losses when wear-out beta exceeds 1", () => {
    const campaign = runCampaign(
      {
        fleet: 700,
        seed: 2026,
        tvcBetaMul: 1,
        structureBetaMul: 1,
        intervalK: 8,
        gateSensitivity: 0.7,
        detectionRecall: 0.9,
      },
      { includePareto: false },
    );
    assert.ok(campaign.knobs.weibull.tvc.beta > 1);
    assert.ok(campaign.knobs.weibull.structure.beta > 1);
    const rtf = wearLov(campaign.policies.run_to_failure);
    const fixed = wearLov(campaign.policies.fixed_interval);
    const gated = wearLov(campaign.policies.residual_gate);
    assert.ok(rtf > 0, `run-to-failure wear LOV was ${rtf}`);
    assert.ok(fixed < rtf, `fixed ${fixed} vs run-to-failure ${rtf}`);
    assert.ok(gated < rtf, `residual ${gated} vs run-to-failure ${rtf}`);
  });
});

describe("reuseSim numeric bounds", () => {
  test("stays finite across interval and beta extremes", () => {
    for (const intervalK of [3, 8, 15]) {
      for (const beta of [0.8, 2.4, 3.5]) {
        const campaign = runCampaign(
          {
            fleet: 500,
            intervalK,
            weibull: {
              tvc: { beta, eta: 28 },
              structure: { beta, eta: 34 },
              shock: { beta: 1, eta: 140 },
            },
          },
          { includePareto: intervalK === 8 && beta === 2.4 },
        );
        for (const metrics of Object.values(campaign.policies)) {
          assert.equal(metricsAreFinite(metrics), true);
        }
        for (const point of campaign.pareto) {
          assert.equal(Number.isFinite(point.lovPer100Flights), true);
          assert.equal(Number.isFinite(point.costPerFlight), true);
        }
      }
    }
  });
});

describe("reuseSim lab-data fallbacks", () => {
  test("uses documented fallbacks when survival runs are absent and reads staged runs when present", () => {
    assert.match(ILLUSTRATIVE_LAB_LABEL, /Illustrative lab parameters/);
    assert.equal(parseSurvivalFile(null), null);
    assert.equal(parseSurvivalFile({ runs: [] }), null);
    const fallback = fallbackStress("pid");
    assert.equal(fallback.source, "fallback");
    assert.equal(fallback.nominalGimbalRad, FALLBACK_STRESS.pid.nominalGimbalRad);

    const file = parseSurvivalFile({
      n_runs: 2,
      runs: [
        run({ controller: "mpc", fault_type: "none", max_q_alpha: 800, gimbal_travel_rad: 5 }),
        run({
          controller: "mpc",
          fault_type: "thrust_drop",
          touch: "hard",
          max_q_alpha: 1600,
          gimbal_travel_rad: 7,
        }),
      ],
    });
    assert.ok(file);
    const stress = stressFromRuns(file.runs, "mpc");
    assert.equal(stress.source, "survival_runs");
    assert.equal(stress.nominalQAlpha, 800);
    assert.equal(stress.softRate, 0);
  });

  test("reads optional Weibull summary fields and ignores empty payloads", () => {
    assert.equal(parseWeibullSummary(null), null);
    assert.equal(parseWeibullSummary({ note: "empty" }), null);
    const summary = parseWeibullSummary({
      parameters: {
        tvc: { beta: 2.2, eta: 18 },
        costs: { lov: 90, plannedRefurb: 2, unplannedInspect: 5 },
      },
    });
    assert.equal(summary?.tvc?.beta, 2.2);
    assert.equal(summary?.costs?.lov, 90);
    const campaign = runCampaign({ fleet: 500 }, { weibullSummary: summary, includePareto: false });
    assert.equal(campaign.weibullSource, "weibull_summary");
    assert.equal(campaign.knobs.weibull.tvc.beta, 2.2);
    assert.equal(campaign.knobs.costs.lov, 90);
  });
});
