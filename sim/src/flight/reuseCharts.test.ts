import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { optionLooksValid, reuseFailureModeOption, reuseParetoOption, reuseSurvivalOption } from "./reuseCharts.ts";
import { runCampaign } from "./reuseSim.ts";

function seriesOf(option: { series?: unknown }) {
  assert.ok(Array.isArray(option.series));
  return option.series as Array<Record<string, unknown>>;
}

describe("reuse chart options", () => {
  const campaign = runCampaign({ fleet: 500, seed: 2026 });

  test("builds a 3-policy survival curve with a 90% reference", () => {
    const option = reuseSurvivalOption(campaign);
    assert.equal(optionLooksValid(option), true);
    const series = seriesOf(option);
    assert.equal(series.length, 3);
    const data = series[0].data as Array<[number, number]>;
    assert.equal(data.length, 30);
    assert.equal(data[0][0], 1);
    assert.equal(data[29][0], 30);
    const mark = series[0].markLine as { data: Array<{ yAxis: number }> };
    assert.equal(mark.data[0].yAxis, 0.9);
  });

  test("builds grouped failure-mode bars for the three policies", () => {
    const option = reuseFailureModeOption(campaign);
    assert.equal(optionLooksValid(option), true);
    const series = seriesOf(option);
    assert.equal(series.length, 3);
    assert.equal(series.every((item) => item.type === "bar"), true);
    const xAxis = option.xAxis as { data: string[] };
    assert.deepEqual(xAxis.data, ["TVC wear", "Structure fatigue", "Shock / unrecovered fault"]);
  });

  test("builds a cost versus LOV Pareto sweep and marks the active settings", () => {
    const option = reuseParetoOption(campaign);
    assert.equal(optionLooksValid(option), true);
    const series = seriesOf(option);
    assert.equal(series.length, 3);
    const fixed = series[0].data as Array<{ active: boolean; k?: number }>;
    assert.equal(fixed.some((point) => point.active && point.k === 8), true);
    const residual = series[1].data as Array<{ active: boolean }>;
    assert.equal(residual.some((point) => point.active), true);
  });
});
