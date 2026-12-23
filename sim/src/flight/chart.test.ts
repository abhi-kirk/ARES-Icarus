import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { flightTrace, FLIGHT_SIGNALS } from "./chart.ts";
import type { Sample } from "./samples.ts";

function sample(t: number, extra: Partial<Sample> = {}): Sample {
  return {
    t,
    x: 0,
    y: 0,
    z: 100 - t,
    vx: 0,
    vy: 0,
    vz: -10,
    fuel: 500,
    fx: 0,
    fy: 0,
    fz: 10000,
    padX: 0,
    padY: 0,
    roll: 0,
    pitch: 0,
    yaw: 0,
    gimbalX: 0,
    gimbalY: 0,
    ...extra,
  };
}

function seriesOf(option: ReturnType<typeof flightTrace>) {
  return Array.isArray(option.series) ? option.series : [];
}

describe("FLIGHT_SIGNALS", () => {
  test("includes the E1 and E2 channels", () => {
    const ids = FLIGHT_SIGNALS.map((item) => item.id);
    for (const id of ["qPa", "qAlpha", "gAxial", "gLateral", "gimbalTravel", "resAz", "resAx", "nisAlt", "nisPos", "estAttErrDeg"]) {
      assert.ok(ids.includes(id as (typeof ids)[number]), id);
    }
  });
});

describe("flightTrace marks", () => {
  test("draws a fault onset line and the altimeter NIS gate", () => {
    const samples = [sample(0, { nisAlt: 1, qAlpha: 4 }), sample(6, { nisAlt: 5, qAlpha: 20 }), sample(8, { nisAlt: 2, qAlpha: 8 })];
    const nis = flightTrace(samples, 8, "nisAlt", undefined, true, false, {
      faultTime: 6,
      faultType: "thrust_drop",
    });
    const nisSeries = seriesOf(nis)[0] as { markLine?: { data?: { xAxis?: number; yAxis?: number }[] } };
    const marks = nisSeries.markLine?.data ?? [];
    assert.ok(marks.some((item) => item.xAxis === 6));
    assert.ok(marks.some((item) => item.yAxis === 3.84));
    assert.equal((nis.grid as { top?: number }).top, 26);

    const empty = flightTrace([], 0, "nisAlt", undefined, true, false, {
      faultTime: 6,
      faultType: "thrust_drop",
    });
    const emptySeries = seriesOf(empty)[0] as { markLine?: { data?: { xAxis?: number }[] } };
    assert.equal((emptySeries.markLine?.data ?? []).some((item) => item.xAxis === 6), false);

    const pos = flightTrace(samples, 8, "nisPos");
    const posSeries = seriesOf(pos)[0] as { markLine?: { data?: { yAxis?: number }[] } };
    assert.ok((posSeries.markLine?.data ?? []).some((item) => item.yAxis === 7.81));
  });

  test("adds dashed overlay series for the other controllers", () => {
    const active = [sample(0, { qAlpha: 1 }), sample(4, { qAlpha: 3 })];
    const other = [sample(0, { qAlpha: 2 }), sample(4, { qAlpha: 5 })];
    const option = flightTrace(active, 4, "qAlpha", undefined, true, false, {
      overlays: [{ name: "PID", samples: other }],
    });
    const names = seriesOf(option).map((item) => ("name" in item ? item.name : ""));
    assert.ok(names.includes("Aero bending q·α"));
    assert.ok(names.includes("PID Aero bending q·α"));
  });

  test("qAlpha and resAz traces carry the sample values", () => {
    const samples = [sample(0, { qAlpha: 12, resAz: -0.5 }), sample(2, { qAlpha: 18, resAz: -2.5 })];
    const bending = seriesOf(flightTrace(samples, 2, "qAlpha"))[0] as { data: [number, number][] };
    assert.deepEqual(bending.data[1], [2, 18]);
    const residual = seriesOf(flightTrace(samples, 2, "resAz"))[0] as { data: [number, number][] };
    assert.deepEqual(residual.data[1], [2, -2.5]);
  });
});
