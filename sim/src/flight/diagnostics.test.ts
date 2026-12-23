import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { diagnose, landingKind } from "./diagnostics.ts";
import type { Sample } from "./samples.ts";

function sample(partial: Partial<Sample> & Pick<Sample, "t" | "z" | "vz" | "fuel">): Sample {
  return {
    x: 0,
    y: 0,
    vx: 0,
    vy: 0,
    fx: 0,
    fy: 0,
    fz: 0,
    padX: 0,
    padY: 0,
    roll: 0,
    pitch: 0,
    yaw: 0,
    gimbalX: 0,
    gimbalY: 0,
    ...partial,
  };
}

describe("diagnose", () => {
  test("classifies a soft landing and records peak loads", () => {
    const samples = [
      sample({ t: 0, z: 100, vz: -10, fuel: 600, qPa: 100, qAlpha: 10, gLateral: 0.2, gimbalTravel: 0 }),
      sample({ t: 8, z: 0.2, vz: -0.4, fuel: 540, x: 2, qPa: 800, qAlpha: 90, gLateral: 0.7, gimbalTravel: 1.2 }),
    ];
    const row = diagnose(samples);
    assert.ok(row);
    assert.equal(row.kind, "soft");
    assert.equal(row.max_q_pa, 800);
    assert.equal(row.max_q_alpha, 90);
    assert.equal(row.gimbal_travel_rad, 1.2);
    assert.equal(row.fuel_burned_kg, 60);
  });

  test("counts altimeter dropouts and residual peaks", () => {
    const samples = [
      sample({ t: 0, z: 40, vz: -8, fuel: 500, resAz: -0.4, nisAlt: 1.1, estAttErrDeg: 0.2, altDropped: false }),
      sample({ t: 1, z: 20, vz: -4, fuel: 490, resAz: -4.2, nisAlt: 5.5, estAttErrDeg: 1.4, altDropped: true }),
      sample({ t: 2, z: 0.3, vz: -0.5, fuel: 480, resAz: -1.0, nisAlt: 0, estAttErrDeg: 0.6, altDropped: true }),
    ];
    const row = diagnose(samples);
    assert.ok(row);
    assert.equal(row.alt_drops, 2);
    assert.equal(row.min_res_az, -4.2);
    assert.equal(row.max_nis, 5.5);
    assert.equal(row.max_att_err_deg, 1.4);
  });

  test("airborne, place, and hard gates match the plant", () => {
    assert.equal(landingKind([sample({ t: 1, z: 12, vz: -3, fuel: 400 })]), "air");
    assert.equal(landingKind([sample({ t: 1, z: 0.2, vz: -0.4, fuel: 400, x: 40 })]), "place");
    assert.equal(landingKind([sample({ t: 1, z: 0.2, vz: -3.1, fuel: 400 })]), "hard");
  });
});
