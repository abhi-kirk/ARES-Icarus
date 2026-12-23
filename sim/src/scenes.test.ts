import assert from "node:assert/strict";
import { describe, test } from "node:test";
import {
  KNOBS,
  SCENES,
  axisOf,
  bodyAt,
  chartMarkers,
  chatBrief,
  clampKnob,
  durationOf,
  knobsOf,
  plotOf,
  readout,
  rowsFor,
  springHeight,
  springRate,
  steppedHeight,
  steppedRate,
  viewSpan,
} from "./scenes.ts";
import { eqBurnout } from "./propellantPlant.ts";
import { interferencePf, minerInfo, snLifeFlights } from "./reliabilityPlant.ts";
import { kOfNRel, parallelCcf, parallelIdeal, seriesRel, weibullHazard } from "./reliabilityPlant2.ts";

describe("Rocket Dynamics & Reliability scenes", () => {
  test("all 53 scenes produce finite rows, poses, axes, readouts, and briefs", () => {
    assert.equal(SCENES.length, 53);

    for (const scene of SCENES) {
      const duration = durationOf(scene.id);
      assert.ok(Number.isFinite(duration) && duration > 0, `${scene.id} duration`);

      const rows = rowsFor(scene.id, KNOBS);
      assert.ok(rows.length > 0, `${scene.id} rows`);
      for (let i = 1; i < rows.length; i += 1) {
        assert.ok(rows[i].t >= rows[i - 1].t, `${scene.id} monotonic t`);
      }

      for (const col of scene.askable) {
        for (const row of rows) {
          assert.ok(Number.isFinite(row[col]), `${scene.id}.${col} finite at t=${row.t}`);
        }
      }

      for (const t of [0, duration * 0.5, duration]) {
        const pose = bodyAt(scene.id, t, KNOBS);
        assert.ok(Number.isFinite(pose.height), `${scene.id} pose.height at t=${t}`);
        assert.ok(Number.isFinite(pose.truth), `${scene.id} pose.truth at t=${t}`);
        assert.ok(Number.isFinite(pose.flame), `${scene.id} pose.flame at t=${t}`);

        const lines = readout(scene.id, t, KNOBS);
        assert.ok(lines.length > 0, `${scene.id} readout at t=${t}`);
      }

      const series = plotOf(scene.id, scene.live, KNOBS, duration);
      assert.equal(series.length, scene.live.length, `${scene.id} live series count`);
      const axis = axisOf(scene.id, scene.live, KNOBS);
      assert.ok(Number.isFinite(axis.y[0]) && Number.isFinite(axis.y[1]) && axis.y[0] < axis.y[1], `${scene.id} y axis`);
      if (axis.y2) {
        assert.ok(Number.isFinite(axis.y2[0]) && Number.isFinite(axis.y2[1]) && axis.y2[0] < axis.y2[1], `${scene.id} y2 axis`);
      }

      const span = viewSpan(scene.id, KNOBS);
      assert.ok(Number.isFinite(span.min) && Number.isFinite(span.max) && span.min <= span.max, `${scene.id} viewSpan`);

      const markers = chartMarkers(scene.id, KNOBS);
      assert.ok(Array.isArray(markers));

      const brief = chatBrief(scene.id, KNOBS);
      assert.ok(brief.length > 20, `${scene.id} chatBrief`);

      const lo = clampKnob(scene.id, -1e9);
      const hi = clampKnob(scene.id, 1e9);
      assert.ok(lo <= hi, `${scene.id} clampKnob order`);

      const controls = knobsOf(scene.id, KNOBS);
      for (const control of controls) {
        assert.ok(control.min < control.max, `${scene.id}.${control.key} min < max`);
      }
    }
  });

  test("spring conserves orbital invariant and explicit Euler grows energy vs semi-implicit", () => {
    const x0 = 1.2;
    const v0 = -0.6;
    const inv0 = x0 * x0 + v0 * v0;
    for (const t of [0.5, 2.0, Math.PI, 5.5]) {
      const x = springHeight(t, x0, v0);
      const v = springRate(t, x0, v0);
      assert.ok(Math.abs(x * x + v * v - inv0) < 1e-12);
    }

    const explicitE = steppedHeight(2 * Math.PI, 0.4, 0) ** 2 + steppedRate(2 * Math.PI, 0.4, 0) ** 2;
    const sympE = steppedHeight(2 * Math.PI, 0.4, 1) ** 2 + steppedRate(2 * Math.PI, 0.4, 1) ** 2;
    assert.ok(explicitE > 1.5, "explicit Euler energy grows");
    assert.ok(sympE < explicitE, "semi-implicit stays closer to unit circle");
  });

  test("propellant and reliability math obey physical monotonicity", () => {
    const dvLow = eqBurnout({ ratio: 2, isp: 300, expand: 16, split: 0.75, structure: 0.08, throttle: 1 }).speed;
    const dvHigh = eqBurnout({ ratio: 4, isp: 300, expand: 16, split: 0.75, structure: 0.08, throttle: 1 }).speed;
    const dvHighIsp = eqBurnout({ ratio: 4, isp: 380, expand: 16, split: 0.75, structure: 0.08, throttle: 1 }).speed;
    assert.ok(dvHigh > dvLow);
    assert.ok(dvHighIsp > dvHigh);

    assert.ok(snLifeFlights(180, 4) < snLifeFlights(120, 4));
    const miner2 = minerInfo({ ...KNOBS, hardCount: 2 }).damage;
    const miner6 = minerInfo({ ...KNOBS, hardCount: 6 }).damage;
    assert.ok(miner6 > miner2);

    assert.ok(interferencePf(1.8, 12).pf < interferencePf(1.2, 12).pf);
    assert.ok(interferencePf(1.4, 30).pf > interferencePf(1.4, 10).pf);

    assert.ok(weibullHazard(20, 0.6, 18) < weibullHazard(2, 0.6, 18));
    assert.ok(Math.abs(weibullHazard(20, 1.0, 18) - weibullHazard(2, 1.0, 18)) < 1e-12);
    assert.ok(weibullHazard(20, 2.5, 18) > weibullHazard(2, 2.5, 18));

    assert.ok(seriesRel(0.95, 10) < seriesRel(0.95, 3));
    assert.ok(parallelCcf(3, 0.1, 0.9) < parallelIdeal(3, 0.9));
    assert.ok(kOfNRel(7, 9, 0.96) >= kOfNRel(8, 9, 0.96));
    assert.ok(kOfNRel(8, 9, 0.96) >= kOfNRel(9, 9, 0.96));
  });
});
