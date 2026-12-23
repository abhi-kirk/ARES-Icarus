import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { KNOBS, SCENES, durationOf } from "./scenes.ts";
import { STAGE_DATA_COLORS, chartOption, liveDomain, liveOption, liveSeriesColor } from "./chartOption.ts";

describe("chartOption builders", () => {
  test("liveOption and chartOption build valid ECharts options for all 53 scenes", () => {
    for (const scene of SCENES) {
      const duration = durationOf(scene.id);
      for (const t of [0, duration * 0.5]) {
        const live = liveOption(scene.id, KNOBS, t);
        assert.ok(Array.isArray(live.series) && live.series.length > 0, `${scene.id} live series at t=${t}`);
        for (const item of live.series) {
          assert.ok(Array.isArray(item.data) && item.data.length > 0, `${scene.id} live data non-empty`);
        }
      }

      const full = chartOption(scene.id, KNOBS, scene.live, scene.chartTitle, duration * 0.5);
      assert.ok(Array.isArray(full.series) && full.series.length >= scene.live.length, `${scene.id} full series`);
    }
  });

  test("phaseOption, liveDomain, and liveSeriesColor behave as expected", () => {
    const phase = chartOption("state", KNOBS, ["rate"], "Phase plane", 1.5, "height");
    assert.ok(Array.isArray(phase.series) && phase.series.length === 2);

    assert.equal(liveDomain("mass", 0.2), 1);
    assert.equal(liveDomain("mass", 4.5), 4.5);
    assert.equal(liveDomain("mass", 99), 8);

    const primaryColor = liveSeriesColor("mass", "accel");
    assert.equal(primaryColor, STAGE_DATA_COLORS[0]);
    assert.equal(liveSeriesColor("mass", "qKpa"), null);
  });
});
