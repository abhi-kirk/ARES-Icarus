import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { analyzeFaultTree, betaSensitivity } from "./faultTree.ts";
import { betaSensitivityOption, chartHasNaN, importanceBarOption } from "./faultTreeCharts.ts";
import { ROCKET_TREE } from "./rocketTreeData.ts";

describe("fault tree charts", () => {
  test("importance and beta charts are valid and free of NaNs", () => {
    const analysis = analyzeFaultTree(ROCKET_TREE, { beta: 0.08 });
    const birnbaum = importanceBarOption(analysis.importance, 12, "birnbaum");
    const fussell = importanceBarOption(analysis.importance, 12, "fussellVesely");
    const curve = betaSensitivityOption(betaSensitivity(ROCKET_TREE, { beta: 0.08 }));
    assert.equal(chartHasNaN(birnbaum), false);
    assert.equal(chartHasNaN(fussell), false);
    assert.equal(chartHasNaN(curve), false);
    const birnbaumSeries = birnbaum.series as Array<{ data: number[] }>;
    const fussellSeries = fussell.series as Array<{ data: number[] }>;
    assert.equal(birnbaumSeries.length, 1);
    assert.equal(fussellSeries.length, 1);
    assert.ok(birnbaumSeries[0].data.length > 0);
    assert.ok(fussellSeries[0].data.length > 0);
    const grid = birnbaum.grid as { left: number };
    assert.ok(grid.left >= 140);
    const line = (curve.series as Array<{ data: Array<[number, number]> }>)[0].data;
    assert.ok(line.length >= 5);
    assert.ok(line.every((point) => point[0] >= 0 && point[0] <= 0.25 && point[1] >= 0 && point[1] <= 1));
  });
});
