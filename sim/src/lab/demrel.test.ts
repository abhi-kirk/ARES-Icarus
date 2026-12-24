import assert from "node:assert/strict";
import { describe, test } from "node:test";
import {
  betaPosterior,
  clopperPearsonLower,
  DEFAULT_QUAL_SUBSYSTEMS,
  failureTrialsOf,
  fitCrowAmsaa,
  PROGRAM_HISTORIES,
  programCounts,
  requiredTests,
  seriesReliability,
} from "./demrel.ts";

describe("zero-failure test sizing", () => {
  test("matches the closed form for the textbook 90/90 and 99/90 cases", () => {
    assert.equal(requiredTests(0.9, 0.9, 0), 22);
    assert.equal(requiredTests(0.99, 0.9, 0), 230);
    assert.equal(Math.ceil(Math.log(0.1) / Math.log(0.9) - 1e-12), 22);
    assert.equal(Math.ceil(Math.log(0.1) / Math.log(0.99) - 1e-12), 230);
  });

  test("n is monotonic in allowed failures, reliability, and confidence", () => {
    const n0 = requiredTests(0.95, 0.9, 0);
    const n1 = requiredTests(0.95, 0.9, 1);
    const n2 = requiredTests(0.95, 0.9, 2);
    const n3 = requiredTests(0.95, 0.9, 3);
    assert.ok(n0 < n1 && n1 < n2 && n2 < n3, `${n0} ${n1} ${n2} ${n3}`);
    assert.ok(requiredTests(0.9, 0.9, 0) < requiredTests(0.99, 0.9, 0));
    assert.ok(requiredTests(0.95, 0.8, 1) < requiredTests(0.95, 0.95, 1));
  });
});

describe("Clopper-Pearson lower bound", () => {
  test("zero-failure bound matches (1-C)^(1/n)", () => {
    const bound = clopperPearsonLower(22, 22, 0.9);
    const closed = 0.1 ** (1 / 22);
    assert.ok(Math.abs(bound - closed) < 1e-9, `${bound} vs ${closed}`);
    assert.ok(bound >= 0.9);
    assert.ok(clopperPearsonLower(21, 21, 0.9) < 0.9);
  });

  test("stays inside [0, 1] at the empty and all-fail edges", () => {
    assert.equal(clopperPearsonLower(0, 0, 0.9), 0);
    assert.equal(clopperPearsonLower(0, 10, 0.9), 0);
    const allSuccess = clopperPearsonLower(10, 10, 0.9);
    assert.ok(allSuccess > 0 && allSuccess < 1);
    const mixed = clopperPearsonLower(8, 10, 0.9);
    assert.ok(mixed > 0 && mixed < allSuccess);
  });
});

describe("Bayesian Beta-Binomial updating", () => {
  test("posterior mean and LCB rise toward the observed rate as n grows", () => {
    const small = betaPosterior(1, 1, 8, 2, 0.9);
    const large = betaPosterior(1, 1, 80, 20, 0.9);
    assert.ok(Math.abs(small.mean - 9 / 12) < 1e-12);
    assert.ok(Math.abs(large.mean - 81 / 102) < 1e-12);
    assert.ok(large.lowerCredibleBound > small.lowerCredibleBound);
    assert.ok(large.variance < small.variance);
    assert.ok(large.pdf.length > 20);
    assert.ok(large.pdf.every((point) => Number.isFinite(point[0]) && Number.isFinite(point[1])));
  });

  test("finite outputs with zero successes or zero failures", () => {
    const none = betaPosterior(1, 1, 0, 0, 0.9);
    const noFail = betaPosterior(1, 1, 22, 0, 0.9);
    const noSuccess = betaPosterior(2, 2, 0, 5, 0.9);
    for (const row of [none, noFail, noSuccess]) {
      assert.ok(Number.isFinite(row.mean));
      assert.ok(Number.isFinite(row.variance));
      assert.ok(Number.isFinite(row.lowerCredibleBound));
      assert.ok(row.pdf.every((point) => Number.isFinite(point[1])));
    }
    assert.ok(noFail.lowerCredibleBound > none.lowerCredibleBound);
    assert.ok(noSuccess.mean < none.mean);
  });
});

describe("Crow-AMSAA growth", () => {
  test("improving sequence has beta below 1 and degrading sequence has beta above 1", () => {
    const improving = fitCrowAmsaa([1, 2, 4, 7], 40);
    const degrading = fitCrowAmsaa([33, 36, 38, 40], 40);
    assert.ok(improving.beta < 1, `improving beta ${improving.beta}`);
    assert.ok(degrading.beta > 1, `degrading beta ${degrading.beta}`);
    assert.equal(improving.badge, "Improving");
    assert.equal(degrading.badge, "Degrading");
    assert.ok(improving.intensity.every((point) => Number.isFinite(point[1])));
    assert.ok(degrading.cumulativeReliability.every((point) => Number.isFinite(point[1])));
  });

  test("zero failures stays finite and reports no failures", () => {
    const fit = fitCrowAmsaa([], 12);
    assert.equal(fit.failures, 0);
    assert.equal(fit.badge, "No failures");
    assert.equal(fit.lambda, 0);
    assert.ok(fit.cumulativeReliability.every((point) => point[1] === 1));
  });
});

describe("cited program histories", () => {
  test("Falcon 9, Starship, and Electron sequences keep GCAT counts", () => {
    const falcon = PROGRAM_HISTORIES.find((program) => program.id === "falcon9");
    const starship = PROGRAM_HISTORIES.find((program) => program.id === "starship");
    const electron = PROGRAM_HISTORIES.find((program) => program.id === "electron");
    assert.ok(falcon && starship && electron);
    assert.deepEqual(programCounts(falcon.flights), { trials: 712, successes: 709, failures: 3 });
    assert.deepEqual(programCounts(starship.flights), { trials: 16, successes: 12, failures: 4 });
    assert.deepEqual(programCounts(electron.flights), { trials: 93, successes: 89, failures: 4 });
    assert.deepEqual(failureTrialsOf(starship.flights), [1, 2, 7, 8]);
    assert.equal(starship.flights[0]?.launchTag, "2023-F05");
    assert.equal(starship.flights[15]?.launchTag, "2026-291");
    const falconFit = fitCrowAmsaa(failureTrialsOf(falcon.flights), falcon.flights.length);
    assert.ok(Number.isFinite(falconFit.beta));
    assert.ok(falcon.sourceNote.includes("planet4589.org/space/gcat"));
  });
});

describe("qualification matrix defaults", () => {
  test("five teaching rows roll up as a series product of zero-failure bounds", () => {
    assert.equal(DEFAULT_QUAL_SUBSYSTEMS.length, 5);
    const bounds = DEFAULT_QUAL_SUBSYSTEMS.map((row) => clopperPearsonLower(row.defaultCompleted, row.defaultCompleted, 0.9));
    const rollup = seriesReliability(bounds);
    assert.ok(rollup > 0 && rollup < 1);
    for (const row of DEFAULT_QUAL_SUBSYSTEMS) {
      assert.ok(row.explanation.length > 40);
      assert.ok(row.standardNote.length > 20);
    }
  });
});
