import assert from "node:assert/strict";
import { describe, test } from "node:test";
import {
  NOMINAL_CASE,
  caseFromSearch,
  withController,
  withFault,
  withKnob,
  withNavMode,
  withWorld,
} from "./case.ts";

describe("NOMINAL_CASE", () => {
  test("keeps the historical hop and the E2 defaults", () => {
    const sim = NOMINAL_CASE.simulation;
    assert.equal(sim.controller, "mpc");
    assert.equal(sim.fault_type, "none");
    assert.equal(sim.nav_mode, "truth");
    assert.equal(sim.wind_to_planner, "true");
    assert.equal(sim.alt_dropout_min_z, 0);
    assert.equal(sim.alt_dropout_max_z, 0);
    assert.equal(sim.alt_noise_m, 0.5);
    assert.equal(sim.imu_gyro_noise, 0.002);
    assert.equal(sim.imu_accel_noise, 0.05);
    assert.equal(sim.imu_accel_bias_step, 0);
    assert.equal(sim.gimbal_rate_max_deg_s, 0);
    assert.equal(sim.thrust_min, 0);
    assert.equal(sim.thrust_max, 25000);
  });
});

describe("withKnob and withWorld", () => {
  test("Earth ceiling stays inside 12 to 25 kN", () => {
    const next = withKnob(NOMINAL_CASE, "ceiling", 18);
    assert.equal(next.simulation.thrust_max, 18000);
  });

  test("Moon world writes the lunar thrust band", () => {
    const moon = withWorld(NOMINAL_CASE, "moon");
    assert.equal(moon.simulation.gravity, 1.62);
    assert.equal(moon.simulation.drag_scale, 0);
    assert.ok(Math.abs(moon.simulation.thrust_max - 18000 * (1.62 / 9.81)) < 1e-6);
    assert.ok(Math.abs(moon.simulation.thrust_min - 7200 * (1.62 / 9.81)) < 1e-6);
    assert.ok(moon.simulation.thrust_max < 12000);
  });

  test("a ceiling write on the Moon leaves the lunar band in place", () => {
    const moon = withWorld(NOMINAL_CASE, "moon");
    const next = withKnob(moon, "ceiling", 18);
    assert.equal(next.simulation.thrust_max, moon.simulation.thrust_max);
    assert.equal(next.simulation.thrust_min, moon.simulation.thrust_min);
  });

  test("Earth world restores the 7.2 to 18 kN band", () => {
    const earth = withWorld(withWorld(NOMINAL_CASE, "moon"), "earth");
    assert.equal(earth.simulation.gravity, 9.81);
    assert.equal(earth.simulation.thrust_min, 7200);
    assert.equal(earth.simulation.thrust_max, 18000);
  });
});

describe("fault and navigation helpers", () => {
  test("withFault fills a usable onset when leaving none", () => {
    const next = withFault(NOMINAL_CASE, "thrust_drop");
    assert.equal(next.simulation.fault_type, "thrust_drop");
    assert.equal(next.simulation.fault_time, 6);
    assert.equal(next.simulation.fault_severity, 0.3);
  });

  test("withNavMode mekf keeps dropout off until asked", () => {
    const next = withNavMode(NOMINAL_CASE, "mekf");
    assert.equal(next.simulation.nav_mode, "mekf");
    assert.equal(next.simulation.alt_dropout_max_z, 0);
  });
});

describe("matrix URL preset", () => {
  test("preset=matrix matches fault_campaign.mjs", () => {
    const next = caseFromSearch(
      "?preset=matrix&controller=pid&fault_type=thrust_drop&fault_time=6&fault_severity=0.3",
    );
    assert.ok(next);
    assert.equal(next.simulation.controller, "pid");
    assert.equal(next.simulation.fault_type, "thrust_drop");
    assert.equal(next.simulation.fault_time, 6);
    assert.equal(next.simulation.fault_severity, 0.3);
    assert.equal(next.simulation.nav_mode, "mekf");
    assert.equal(next.simulation.wind_to_planner, "mean");
    assert.equal(next.simulation.initial_z_pos, NOMINAL_CASE.simulation.initial_z_pos);
  });

  test("invalid controller and fault fall back without throwing", () => {
    const next = caseFromSearch("?preset=matrix&controller=lqr&fault_type=engine_out&fault_time=nope");
    assert.ok(next);
    assert.equal(next.simulation.controller, "mpc");
    assert.equal(next.simulation.fault_type, "none");
    assert.equal(next.simulation.nav_mode, "mekf");
  });

  test("a bare simulator URL is not a matrix preset", () => {
    assert.equal(caseFromSearch(""), null);
    assert.equal(caseFromSearch("?world=earth"), null);
  });

  test("withController keeps the rest of the case", () => {
    const next = withController(NOMINAL_CASE, "scvx");
    assert.equal(next.simulation.controller, "scvx");
    assert.equal(next.simulation.initial_fuel, 600);
  });
});
