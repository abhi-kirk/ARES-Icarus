import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { PROGRAM_HISTORIES, fitCrowAmsaa, failureTrialsOf } from "./demrel.ts";
import { bayesianPosteriorOption, chartHasNaN, growthCurveOption, testSizingOption } from "./demrelCharts.ts";

describe("demrel charts", () => {
  test("all three chart builders produce finite ECharts options", () => {
    const sizing = testSizingOption(0.99, 0.9);
    const posterior = bayesianPosteriorOption(1, 1, 22, 0, 0.99, 0.9, 0.9);
    const starship = PROGRAM_HISTORIES.find((program) => program.id === "starship");
    assert.ok(starship);
    const fit = fitCrowAmsaa(failureTrialsOf(starship.flights), starship.flights.length);
    const growth = growthCurveOption(starship.flights, fit);
    for (const option of [sizing, posterior, growth]) {
      assert.equal(chartHasNaN(option), false);
      assert.ok(Array.isArray(option.series) && option.series.length >= 2);
    }
    const sizingSeries = sizing.series as Array<{ data: Array<[number, number]> }>;
    assert.equal(sizingSeries.length, 3);
    assert.ok(sizingSeries[0].data.length >= 20);
    const growthSeries = growth.series as Array<{ data: Array<[number, number]> }>;
    assert.equal(growthSeries[0].data.length, 16);
  });

  test("edge cases with zero successes or zero failures stay finite", () => {
    const emptyish = bayesianPosteriorOption(1, 1, 0, 0, 0.9, 0.9, 0);
    const noFail = bayesianPosteriorOption(18, 2, 40, 0, 0.95, 0.8, 0.94);
    const falcon = PROGRAM_HISTORIES[0];
    const growth = growthCurveOption(falcon.flights);
    assert.equal(chartHasNaN(emptyish), false);
    assert.equal(chartHasNaN(noFail), false);
    assert.equal(chartHasNaN(growth), false);
    assert.equal(chartHasNaN(testSizingOption(0.8, 0.5)), false);
    assert.equal(chartHasNaN(testSizingOption(0.999, 0.99)), false);
  });
});
