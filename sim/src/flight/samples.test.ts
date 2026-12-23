import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { parseSample, sampleAt } from "./samples.ts";
import { touchOf } from "./touch.ts";

const BASE = {
  t: 1,
  x: 10,
  y: 0,
  z: 100,
  vx: 0,
  vy: 0,
  vz: -10,
  fuel: 500,
  fx: 0,
  fy: 0,
  fz: 12000,
  padX: 0,
  padY: 0,
};

describe("parseSample E1 and E2 fields", () => {
  test("reads stress, residual, and dropout fields", () => {
    const sample = parseSample(
      JSON.stringify({
        ...BASE,
        qPa: 1200,
        qAlpha: 80,
        gAxial: 1.4,
        gLateral: 0.3,
        gimbalTravel: 0.42,
        estPosErr: 1.1,
        estVelErr: 0.2,
        estAttErrDeg: 0.8,
        nisAlt: 2.2,
        nisPos: 4.4,
        resAx: 0.1,
        resAz: -3.5,
        altDropped: true,
      }),
    );
    assert.ok(sample);
    assert.equal(sample.qPa, 1200);
    assert.equal(sample.qAlpha, 80);
    assert.equal(sample.gAxial, 1.4);
    assert.equal(sample.gLateral, 0.3);
    assert.equal(sample.gimbalTravel, 0.42);
    assert.equal(sample.estAttErrDeg, 0.8);
    assert.equal(sample.nisAlt, 2.2);
    assert.equal(sample.nisPos, 4.4);
    assert.equal(sample.resAz, -3.5);
    assert.equal(sample.altDropped, true);
  });
});

describe("sampleAt", () => {
  test("interpolates altitude and residual channels", () => {
    const left = parseSample(JSON.stringify({ ...BASE, t: 0, z: 100, resAz: -1, qPa: 10 }));
    const right = parseSample(JSON.stringify({ ...BASE, t: 2, z: 80, resAz: -3, qPa: 30 }));
    assert.ok(left && right);
    const mid = sampleAt([left, right], 1);
    assert.ok(mid);
    assert.equal(mid.z, 90);
    assert.equal(mid.resAz, -2);
    assert.equal(mid.qPa, 20);
  });
});

describe("touchOf", () => {
  test("soft landing returns null, place and hard return a touch", () => {
    const soft = parseSample(JSON.stringify({ ...BASE, t: 10, z: 0.2, x: 1, vz: -0.4 }));
    const place = parseSample(JSON.stringify({ ...BASE, t: 10, z: 0.2, x: 40, vz: -0.4 }));
    const hard = parseSample(JSON.stringify({ ...BASE, t: 10, z: 0.2, x: 1, vz: -3.2 }));
    const air = parseSample(JSON.stringify({ ...BASE, t: 10, z: 12, vz: -3.2 }));
    assert.ok(soft && place && hard && air);
    assert.equal(touchOf([soft]), null);
    assert.equal(touchOf([place])?.kind, "place");
    assert.equal(touchOf([hard])?.kind, "hard");
    assert.equal(touchOf([air]), null);
  });
});
