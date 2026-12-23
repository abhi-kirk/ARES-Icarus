// caseFromRequest: nominal landing, clamps, and fields the request cannot flip.
import { describe, test } from "node:test";
import assert from "node:assert/strict";
import { caseFromRequest } from "./case.mjs";

const NOMINAL = {
  inner_pid_vertical_velocity: { gains: { kp: 0.5, ki: 0.1, kd: 0.0 } },
  outer_pid_vertical_position: { gains: { kp: 0.1, ki: 0.0, kd: 0.0 } },
  inner_pid_horizontal_velocity: { gains: { kp: 0.1, ki: 0.0, kd: 0.0 } },
  outer_pid_horizontal_position: { gains: { kp: 0.5, ki: 0.0, kd: 0.0 } },
  simulation: {
    timestep_inner: 0.02,
    timestep_outer: 0.1,
    timestep_inner_h: 0.1,
    timestep_outer_h: 0.3,
    initial_x_pos: 120,
    initial_y_pos: -80,
    initial_z_pos: 300,
    initial_x_velocity: 8,
    initial_y_velocity: -5,
    initial_z_velocity: -20,
    initial_pad_x_pos: 0,
    initial_pad_y_pos: 0,
    initial_pad_x_velocity: 0.5,
    initial_pad_y_velocity: -0.3,
    wind_x_velocity: 3.0,
    wind_y_velocity: 1.5,
    gust_magnitude: 2.0,
    gust_frequency: 0.2,
    initial_fuel: 600.0,
    max_ref_accel_vertical: 1.5,
    max_ref_accel_horizontal: 3.0,
    thrust_min: 0.0,
    thrust_max: 25000.0,
    pointing_cone_deg: 90.0,
    glide_cone_deg: 90.0,
    glide_pull: 0.5,
    thrust_tau: 0.0,
    drag_scale: 1.0,
    gravity: 9.81,
    thrust_slew: 0.0,
    use_6dof: true,
    Ixx: 2000.0,
    Iyy: 2000.0,
    Izz: 400.0,
    gimbal_lever: 8.0,
    gimbal_max_deg: 15.0,
    attitude_kp: 1.5,
    attitude_kd: 2.45,
    controller: "mpc",
    entry: false,
    mpc_horizon: 50,
    mpc_dt: 0.1,
    mpc_w_pos: 40.0,
    mpc_w_vel: 50.0,
    mpc_w_u: 1.0e-9,
    mpc_w_terminal: 120.0,
    fault_type: "none",
    fault_time: 0.0,
    fault_severity: 0.0,
    nav_mode: "truth",
    wind_to_planner: "true",
    sensor_seed: 42,
    alt_dropout_min_z: 0.0,
    alt_dropout_max_z: 0.0,
    alt_noise_m: 0.5,
    imu_gyro_noise: 0.002,
    imu_accel_noise: 0.05,
    imu_accel_bias_step: 0.0,
    gimbal_rate_max_deg_s: 0.0,
    use_rerun: false,
    rerun_spawn_viewer: false,
    rerun_save_rrd: false,
  },
};

function simulation(fields) {
  return caseFromRequest({ simulation: fields }).simulation;
}

function label(input) {
  if (input === undefined) return "undefined";
  return JSON.stringify(input);
}

describe("empty, null, and non-object input", () => {
  test("returns the full nominal landing", () => {
    const inputs = [undefined, null, 0, 1, false, true, "", "case", [], {}];
    for (const input of inputs) {
      const landed = caseFromRequest(input);
      const sim = landed.simulation;
      assert.equal(sim.controller, "mpc", label(input));
      assert.equal(sim.use_rerun, false, label(input));
      assert.equal(sim.rerun_spawn_viewer, false, label(input));
      assert.equal(sim.rerun_save_rrd, false, label(input));
      assert.equal(sim.wind_x_velocity, 3.0, label(input));
      assert.equal(sim.wind_y_velocity, 1.5, label(input));
      assert.equal(sim.gust_magnitude, 2.0, label(input));
      assert.equal(sim.gust_frequency, 0.2, label(input));
      assert.equal(sim.initial_pad_x_velocity, 0.5, label(input));
      assert.equal(sim.initial_pad_y_velocity, -0.3, label(input));
      assert.deepEqual(landed, NOMINAL, label(input));
    }
    assert.deepEqual(caseFromRequest(), NOMINAL);
  });
});

describe("moon-band thrust", () => {
  test("1189..2972 N, gravity 1.62, and drag 0 pass through under 12000 N", () => {
    const sim = simulation({
      thrust_min: 1189,
      thrust_max: 2972,
      gravity: 1.62,
      drag_scale: 0,
    });
    assert.equal(sim.thrust_min, 1189);
    assert.equal(sim.thrust_max, 2972);
    assert.ok(sim.thrust_min < 12000);
    assert.ok(sim.thrust_max < 12000);
    assert.equal(sim.gravity, 1.62);
    assert.equal(sim.drag_scale, 0);
  });
});

describe("thrust clamp", () => {
  test("out-of-range thrust clamps to 0..25000 N", () => {
    const low = simulation({ thrust_min: -10, thrust_max: 15000 });
    assert.equal(low.thrust_min, 0);
    assert.equal(low.thrust_max, 15000);

    const high = simulation({ thrust_min: 100, thrust_max: 40000 });
    assert.equal(high.thrust_min, 100);
    assert.equal(high.thrust_max, 25000);

    const bothLow = simulation({ thrust_min: -5, thrust_max: -1 });
    assert.equal(bothLow.thrust_min, 0);
    assert.equal(bothLow.thrust_max, 0);

    const bothHigh = simulation({ thrust_min: 80000, thrust_max: 90000 });
    assert.equal(bothHigh.thrust_min, 25000);
    assert.equal(bothHigh.thrust_max, 25000);

    const edges = simulation({ thrust_min: 0, thrust_max: 25000 });
    assert.equal(edges.thrust_min, 0);
    assert.equal(edges.thrust_max, 25000);

    // 20000 N is above the retired floor knob, and 5000 N is under the retired ceiling knob.
    const wide = simulation({ thrust_min: 20000, thrust_max: 22000 });
    assert.equal(wide.thrust_min, 20000);
    assert.equal(wide.thrust_max, 22000);

    const ordered = simulation({ thrust_min: 18000, thrust_max: 5000 });
    assert.equal(ordered.thrust_max, 5000);
    assert.equal(ordered.thrust_min, 5000);
  });
});

describe("controller, fault, nav, and wind knowledge", () => {
  test("invalid values fall back to the nominal strings", () => {
    const sim = simulation({
      controller: "lqr",
      fault_type: "engine_out",
      nav_mode: "ins",
      wind_to_planner: "false",
    });
    assert.equal(sim.controller, "mpc");
    assert.equal(sim.fault_type, "none");
    assert.equal(sim.nav_mode, "truth");
    assert.equal(sim.wind_to_planner, "true");

    const typed = simulation({
      controller: 1,
      fault_type: null,
      nav_mode: true,
      wind_to_planner: 0,
    });
    assert.equal(typed.controller, "mpc");
    assert.equal(typed.fault_type, "none");
    assert.equal(typed.nav_mode, "truth");
    assert.equal(typed.wind_to_planner, "true");

    const cased = simulation({
      fault_type: "THRUST_DROP",
      nav_mode: "MEKF",
      wind_to_planner: "MEAN",
    });
    assert.equal(cased.fault_type, "none");
    assert.equal(cased.nav_mode, "truth");
    assert.equal(cased.wind_to_planner, "true");
  });

  test("valid values pass through, and controller ignores case", () => {
    for (const controller of ["pid", "PID", "Pid", "mpc", "MPC", "scvx", "Scvx"]) {
      assert.equal(simulation({ controller }).controller, controller.toLowerCase(), controller);
    }
    for (const fault_type of ["none", "thrust_drop", "gimbal_stuck", "gimbal_rate", "cg_shift"]) {
      assert.equal(simulation({ fault_type }).fault_type, fault_type, fault_type);
    }
    for (const nav_mode of ["truth", "mekf"]) {
      assert.equal(simulation({ nav_mode }).nav_mode, nav_mode, nav_mode);
    }
    for (const wind_to_planner of ["true", "mean", "zero"]) {
      assert.equal(simulation({ wind_to_planner }).wind_to_planner, wind_to_planner, wind_to_planner);
    }
  });
});

describe("fault time, severity, and sensor seed", () => {
  test("fault_time clamps to 0..120, fault_severity to 0..1, and sensor_seed truncates into 0..2147483647", () => {
    const low = simulation({ fault_time: -4, fault_severity: -0.2, sensor_seed: -4.8 });
    assert.equal(low.fault_time, 0);
    assert.equal(low.fault_severity, 0);
    assert.equal(low.sensor_seed, 0);

    const high = simulation({ fault_time: 120.5, fault_severity: 2, sensor_seed: 2147483648.7 });
    assert.equal(high.fault_time, 120);
    assert.equal(high.fault_severity, 1);
    assert.equal(high.sensor_seed, 2147483647);

    const inside = simulation({ fault_time: 45.5, fault_severity: 0.25, sensor_seed: 42.9 });
    assert.equal(inside.fault_time, 45.5);
    assert.equal(inside.fault_severity, 0.25);
    assert.equal(inside.sensor_seed, 42);

    const seedEdge = simulation({ sensor_seed: 2147483647.2 });
    assert.equal(seedEdge.sensor_seed, 2147483647);

    const fraction = simulation({ sensor_seed: 0.9 });
    assert.equal(fraction.sensor_seed, 0);
  });
});

describe("rerun flags", () => {
  test("the request cannot turn rerun, the viewer, or the rrd file on", () => {
    const sim = simulation({
      use_rerun: true,
      rerun_spawn_viewer: true,
      rerun_save_rrd: true,
    });
    assert.equal(sim.use_rerun, false);
    assert.equal(sim.rerun_spawn_viewer, false);
    assert.equal(sim.rerun_save_rrd, false);

    const odd = simulation({
      use_rerun: 1,
      rerun_spawn_viewer: "true",
      rerun_save_rrd: "yes",
    });
    assert.equal(odd.use_rerun, false);
    assert.equal(odd.rerun_spawn_viewer, false);
    assert.equal(odd.rerun_save_rrd, false);
  });
});

describe("inertia", () => {
  test("Iyy tracks the clamped Ixx", () => {
    const mid = simulation({ Ixx: 2500, Iyy: 900 });
    assert.equal(mid.Ixx, 2500);
    assert.equal(mid.Iyy, 2500);

    const low = simulation({ Ixx: 100, Iyy: 4000 });
    assert.equal(low.Ixx, 500);
    assert.equal(low.Iyy, 500);

    const high = simulation({ Ixx: 9000, Iyy: 500 });
    assert.equal(high.Ixx, 5000);
    assert.equal(high.Iyy, 5000);

    const ignored = simulation({ Iyy: 3500 });
    assert.equal(ignored.Ixx, 2000);
    assert.equal(ignored.Iyy, 2000);
  });
});

describe("non-finite and non-number knobs", () => {
  test("NaN, Infinity, and non-numbers keep the nominal value", () => {
    const landed = caseFromRequest({
      simulation: {
        initial_z_pos: NaN,
        initial_x_pos: Infinity,
        initial_y_pos: -Infinity,
        initial_z_velocity: "slow",
        initial_x_velocity: null,
        initial_y_velocity: undefined,
        initial_fuel: false,
        wind_x_velocity: "3.0",
        wind_y_velocity: {},
        initial_pad_x_velocity: [],
        initial_pad_y_velocity: new Number(-0.3),
        gust_magnitude: Number.POSITIVE_INFINITY,
        thrust_min: NaN,
        thrust_max: Infinity,
        pointing_cone_deg: "90",
        glide_cone_deg: undefined,
        thrust_tau: null,
        drag_scale: "0",
        gravity: new Number(1.62),
        gimbal_max_deg: [],
        Ixx: NaN,
        fault_time: "10",
        fault_severity: Infinity,
        sensor_seed: "42",
        gust_frequency: "0.2",
        max_ref_accel_vertical: NaN,
        max_ref_accel_horizontal: Infinity,
        alt_dropout_min_z: "0",
        alt_dropout_max_z: null,
        alt_noise_m: undefined,
        imu_gyro_noise: false,
        imu_accel_noise: [],
        imu_accel_bias_step: {},
        gimbal_rate_max_deg_s: new Number(0),
      },
      outer_pid_vertical_position: { gains: { kp: "0.4" } },
    });
    assert.deepEqual(landed, NOMINAL);

    const gain = caseFromRequest({
      outer_pid_vertical_position: { gains: { kp: NaN } },
    });
    assert.deepEqual(gain, NOMINAL);
  });
});

describe("B6 default parity", () => {
  test("omitted keys keep the published nominal, including mpc and the sea state", () => {
    const sim = caseFromRequest({ simulation: {} }).simulation;
    assert.equal(sim.controller, "mpc");
    assert.equal(sim.max_ref_accel_vertical, 1.5);
    assert.equal(sim.max_ref_accel_horizontal, 3.0);
    assert.equal(sim.wind_x_velocity, 3.0);
    assert.equal(sim.wind_y_velocity, 1.5);
    assert.equal(sim.gust_magnitude, 2.0);
    assert.equal(sim.gust_frequency, 0.2);
    assert.equal(sim.initial_pad_x_velocity, 0.5);
    assert.equal(sim.initial_pad_y_velocity, -0.3);
    assert.equal(sim.rerun_spawn_viewer, false);
    assert.equal(sim.rerun_save_rrd, false);
  });

  test("gust frequency and the two reference accelerations copy and clamp", () => {
    const inside = simulation({
      gust_frequency: 0.4,
      max_ref_accel_vertical: 1.8,
      max_ref_accel_horizontal: 2.5,
    });
    assert.equal(inside.gust_frequency, 0.4);
    assert.equal(inside.max_ref_accel_vertical, 1.8);
    assert.equal(inside.max_ref_accel_horizontal, 2.5);

    const high = simulation({
      gust_frequency: 9,
      max_ref_accel_vertical: 40,
      max_ref_accel_horizontal: 40,
    });
    assert.equal(high.gust_frequency, 5);
    assert.equal(high.max_ref_accel_vertical, 20);
    assert.equal(high.max_ref_accel_horizontal, 20);

    const low = simulation({
      gust_frequency: -1,
      max_ref_accel_vertical: 0,
      max_ref_accel_horizontal: -2,
    });
    assert.equal(low.gust_frequency, 0);
    assert.equal(low.max_ref_accel_vertical, 0.1);
    assert.equal(low.max_ref_accel_horizontal, 0.1);
  });
});

describe("E2 sensor and dropout fields", () => {
  test("nominal defaults stay put when the request omits the new keys", () => {
    const sim = caseFromRequest({ simulation: { initial_z_pos: 300 } }).simulation;
    assert.equal(sim.alt_dropout_min_z, 0);
    assert.equal(sim.alt_dropout_max_z, 0);
    assert.equal(sim.alt_noise_m, 0.5);
    assert.equal(sim.imu_gyro_noise, 0.002);
    assert.equal(sim.imu_accel_noise, 0.05);
    assert.equal(sim.imu_accel_bias_step, 0);
    assert.equal(sim.gimbal_rate_max_deg_s, 0);
  });

  test("dropout window, noise, bias, and gimbal rate clamp to the published bounds", () => {
    const plume = simulation({ alt_dropout_min_z: 0, alt_dropout_max_z: 50 });
    assert.equal(plume.alt_dropout_min_z, 0);
    assert.equal(plume.alt_dropout_max_z, 50);

    const high = simulation({
      alt_dropout_min_z: 900,
      alt_dropout_max_z: 900,
      alt_noise_m: 40,
      imu_gyro_noise: 1,
      imu_accel_noise: 8,
      imu_accel_bias_step: 20,
      gimbal_rate_max_deg_s: 180,
    });
    assert.equal(high.alt_dropout_min_z, 600);
    assert.equal(high.alt_dropout_max_z, 600);
    assert.equal(high.alt_noise_m, 20);
    assert.equal(high.imu_gyro_noise, 0.1);
    assert.equal(high.imu_accel_noise, 2);
    assert.equal(high.imu_accel_bias_step, 10);
    assert.equal(high.gimbal_rate_max_deg_s, 90);

    const low = simulation({
      alt_dropout_min_z: -4,
      alt_dropout_max_z: -1,
      alt_noise_m: -0.2,
      imu_gyro_noise: -1,
      imu_accel_noise: -1,
      imu_accel_bias_step: -20,
      gimbal_rate_max_deg_s: -5,
    });
    assert.equal(low.alt_dropout_min_z, 0);
    assert.equal(low.alt_dropout_max_z, 0);
    assert.equal(low.alt_noise_m, 0);
    assert.equal(low.imu_gyro_noise, 0);
    assert.equal(low.imu_accel_noise, 0);
    assert.equal(low.imu_accel_bias_step, -10);
    assert.equal(low.gimbal_rate_max_deg_s, 0);
  });
});
