// The case the engine already reads. Knobs edit a few fields. The rest stay
// at the nominal landing so a request cannot change the timestep or invent a new rocket.

export type Gains = { kp: number; ki: number; kd: number };

export type FlightCase = {
  inner_pid_vertical_velocity: { gains: Gains };
  outer_pid_vertical_position: { gains: Gains };
  inner_pid_horizontal_velocity: { gains: Gains };
  outer_pid_horizontal_position: { gains: Gains };
  simulation: {
    timestep_inner: number;
    timestep_outer: number;
    timestep_inner_h: number;
    timestep_outer_h: number;
    initial_x_pos: number;
    initial_y_pos: number;
    initial_z_pos: number;
    initial_x_velocity: number;
    initial_y_velocity: number;
    initial_z_velocity: number;
    initial_pad_x_pos: number;
    initial_pad_y_pos: number;
    initial_pad_x_velocity: number;
    initial_pad_y_velocity: number;
    wind_x_velocity: number;
    wind_y_velocity: number;
    gust_magnitude: number;
    gust_frequency: number;
    initial_fuel: number;
    max_ref_accel_vertical: number;
    max_ref_accel_horizontal: number;
    // Actuator bounds on the assembled thrust vector. Newtons and degrees.
    thrust_min: number;
    thrust_max: number;
    pointing_cone_deg: number;
    // Approach corridor from the pad. Degrees from vertical; 90 is open.
    glide_cone_deg: number;
    // First-order engine lag time constant (s). 0 means instantaneous.
    thrust_tau: number;
    // Quadratic drag multiplier. 1 is the historical plant. 0 is vacuum.
    drag_scale: number;
    // Surface gravity, m/s^2. 9.81 is Earth. 1.62 is the Moon.
    gravity: number;
    // 6-DOF / TVC. Gimbal limit in degrees; Ixx (= Iyy) in kg·m².
    use_6dof: boolean;
    gimbal_max_deg: number;
    Ixx: number;
    Iyy: number;
    // Force ask: "pid" cascade, "mpc" tracking plan, or "scvx" fuel-optimal plan.
    controller: "pid" | "mpc" | "scvx";
    // 100 km coast. The page leaves this false. A direct stream case can set it.
    entry: boolean;
    mpc_horizon: number;
    mpc_dt: number;
    mpc_w_pos: number;
    mpc_w_vel: number;
    mpc_w_u: number;
    mpc_w_terminal: number;
    // Mid-burn plant fault. Guidance is not told; the closed loop reacts.
    fault_type: "none" | "thrust_drop" | "gimbal_stuck" | "gimbal_rate" | "cg_shift";
    fault_time: number;
    fault_severity: number;
    // Navigation source. "truth" keeps the historical exact state.
    nav_mode: "truth" | "mekf";
    // Wind the planner is told. "true" keeps the historical exact gust.
    wind_to_planner: "true" | "mean" | "zero";
    sensor_seed: number;
    // Slice E2 sensor and dropout fields. Historical defaults keep a nominal
    // landing byte-for-byte the same until the console turns a control.
    alt_dropout_min_z: number;
    alt_dropout_max_z: number;
    alt_noise_m: number;
    imu_gyro_noise: number;
    imu_accel_noise: number;
    imu_accel_bias_step: number;
    gimbal_rate_max_deg_s: number;
    use_rerun: boolean;
    rerun_spawn_viewer: boolean;
    rerun_save_rrd: boolean;
  };
};

export type FaultName = FlightCase["simulation"]["fault_type"];
export type NavMode = FlightCase["simulation"]["nav_mode"];
export type WindToPlanner = FlightCase["simulation"]["wind_to_planner"];

export type KnobKey =
  | "height"
  | "offset"
  | "cross"
  | "along"
  | "across"
  | "descent"
  | "fuel"
  | "wind"
  | "pad"
  | "gust"
  | "gain"
  | "floor"
  | "ceiling"
  | "cone"
  | "glide"
  | "lag"
  | "gimbal"
  | "inertia";

export type KnobSpec = {
  key: KnobKey;
  label: string;
  min: number;
  max: number;
  step: number;
  unit: string;
};

export const KNOBS: KnobSpec[] = [
  { key: "height", label: "Altitude", min: 40, max: 600, step: 1, unit: "m" },
  { key: "offset", label: "Downrange", min: -300, max: 300, step: 1, unit: "m" },
  { key: "cross", label: "Crossrange", min: -300, max: 300, step: 1, unit: "m" },
  { key: "along", label: "Down speed", min: -40, max: 40, step: 0.5, unit: "m/s" },
  { key: "across", label: "Cross speed", min: -40, max: 40, step: 0.5, unit: "m/s" },
  { key: "descent", label: "Rate", min: -60, max: 10, step: 0.5, unit: "m/s" },
  { key: "fuel", label: "Fuel", min: 50, max: 1200, step: 5, unit: "kg" },
  { key: "wind", label: "Wind", min: -15, max: 15, step: 0.1, unit: "m/s" },
  { key: "pad", label: "Barge", min: -4, max: 4, step: 0.1, unit: "m/s" },
  { key: "gust", label: "Gust", min: 0, max: 20, step: 0.5, unit: "m/s" },
  { key: "gain", label: "Gain", min: 0.02, max: 0.5, step: 0.01, unit: "" },
  // Floor / ceiling in kN for the scrubber; written to the case as newtons.
  { key: "floor", label: "Floor", min: 0, max: 15, step: 0.5, unit: "kN" },
  { key: "ceiling", label: "Ceiling", min: 12, max: 25, step: 0.5, unit: "kN" },
  { key: "cone", label: "Tilt", min: 5, max: 90, step: 1, unit: "°" },
  { key: "glide", label: "Glide", min: 5, max: 90, step: 1, unit: "°" },
  { key: "lag", label: "Lag", min: 0, max: 1.5, step: 0.05, unit: "s" },
  { key: "gimbal", label: "Gimbal", min: 4, max: 25, step: 1, unit: "°" },
  { key: "inertia", label: "Inertia", min: 500, max: 5000, step: 100, unit: "kg·m²" },
];

export const NOMINAL_CASE: FlightCase = {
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
    thrust_tau: 0.0,
    drag_scale: 1.0,
    gravity: 9.81,
    use_6dof: true,
    gimbal_max_deg: 15.0,
    Ixx: 2000.0,
    Iyy: 2000.0,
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
    alt_dropout_min_z: 0,
    alt_dropout_max_z: 0,
    alt_noise_m: 0.5,
    imu_gyro_noise: 0.002,
    imu_accel_noise: 0.05,
    imu_accel_bias_step: 0,
    gimbal_rate_max_deg_s: 0,
    use_rerun: false,
    rerun_spawn_viewer: false,
    rerun_save_rrd: false,
  },
};

function clamp(value: number, min: number, max: number): number {
  if (value < min) return min;
  if (value > max) return max;
  return value;
}

function specFor(key: KnobKey): KnobSpec {
  const found = KNOBS.find((item) => item.key === key);
  if (!found) return KNOBS[0];
  return found;
}

export function readKnob(flight: FlightCase, key: KnobKey): number {
  if (key === "height") return flight.simulation.initial_z_pos;
  if (key === "offset") return flight.simulation.initial_x_pos;
  if (key === "cross") return flight.simulation.initial_y_pos;
  if (key === "along") return flight.simulation.initial_x_velocity;
  if (key === "across") return flight.simulation.initial_y_velocity;
  if (key === "descent") return flight.simulation.initial_z_velocity;
  if (key === "fuel") return flight.simulation.initial_fuel;
  if (key === "wind") return flight.simulation.wind_x_velocity;
  if (key === "pad") return flight.simulation.initial_pad_x_velocity;
  if (key === "gust") return flight.simulation.gust_magnitude;
  if (key === "floor") return flight.simulation.thrust_min / 1000;
  if (key === "ceiling") return flight.simulation.thrust_max / 1000;
  if (key === "cone") return flight.simulation.pointing_cone_deg;
  if (key === "glide") return flight.simulation.glide_cone_deg;
  if (key === "lag") return flight.simulation.thrust_tau;
  if (key === "gimbal") return flight.simulation.gimbal_max_deg;
  if (key === "inertia") return flight.simulation.Ixx;
  return flight.outer_pid_vertical_position.gains.kp;
}

function writeKnob(flight: FlightCase, key: KnobKey, value: number): void {
  if (key === "height") flight.simulation.initial_z_pos = value;
  else if (key === "offset") flight.simulation.initial_x_pos = value;
  else if (key === "cross") flight.simulation.initial_y_pos = value;
  else if (key === "along") flight.simulation.initial_x_velocity = value;
  else if (key === "across") flight.simulation.initial_y_velocity = value;
  else if (key === "descent") flight.simulation.initial_z_velocity = value;
  else if (key === "fuel") flight.simulation.initial_fuel = value;
  else if (key === "wind") flight.simulation.wind_x_velocity = value;
  else if (key === "pad") flight.simulation.initial_pad_x_velocity = value;
  else if (key === "gust") flight.simulation.gust_magnitude = value;
  else if (key === "floor") flight.simulation.thrust_min = value * 1000;
  else if (key === "ceiling") flight.simulation.thrust_max = value * 1000;
  else if (key === "cone") flight.simulation.pointing_cone_deg = value;
  else if (key === "glide") flight.simulation.glide_cone_deg = value;
  else if (key === "lag") flight.simulation.thrust_tau = value;
  else if (key === "gimbal") flight.simulation.gimbal_max_deg = value;
  else if (key === "inertia") {
    flight.simulation.Ixx = value;
    flight.simulation.Iyy = value;
  } else flight.outer_pid_vertical_position.gains.kp = value;
}

export function withKnob(flight: FlightCase, key: KnobKey, value: number): FlightCase {
  const next: FlightCase = structuredClone(flight);
  // The Moon band sits near 1.19 to 2.97 kN, under the Earth ceiling knob
  // minimum of 12 kN. Leave that band alone so a stray write cannot lift it.
  if ((key === "floor" || key === "ceiling") && flight.simulation.gravity < 3) {
    return next;
  }
  const spec = specFor(key);
  writeKnob(next, key, clamp(value, spec.min, spec.max));
  if (next.simulation.thrust_min > next.simulation.thrust_max) {
    next.simulation.thrust_min = next.simulation.thrust_max;
  }
  return next;
}

export type WorldName = "earth" | "moon";
export type ControllerName = "pid" | "mpc" | "scvx";

const EARTH_G = 9.81;
const MOON_G = 1.62;
// Earth landing-burn band, 7.2–18 kN. The Moon uses the same fraction of weight.
const BURN_THRUST_MAX = 18000;
const BURN_THRUST_MIN = 7200;
const MOON_SCALE = MOON_G / EARTH_G;

// A world is the air, the gravity, the pad, and the thrust band. The start
// stays as it was: a drop, a divert, or the numbers already on the case.
// The controller stays as it was.
export function withWorld(flight: FlightCase, world: WorldName): FlightCase {
  const next: FlightCase = structuredClone(flight);
  const sim = next.simulation;
  sim.glide_cone_deg = 20;
  sim.pointing_cone_deg = 25;
  sim.initial_z_pos = 280;
  sim.initial_z_velocity = -23.5;
  if (world === "moon") {
    sim.gravity = MOON_G;
    sim.drag_scale = 0;
    sim.thrust_max = BURN_THRUST_MAX * MOON_SCALE;
    sim.thrust_min = BURN_THRUST_MIN * MOON_SCALE;
    sim.wind_x_velocity = 0;
    sim.wind_y_velocity = 0;
    sim.gust_magnitude = 0;
    sim.initial_pad_x_velocity = 0;
    sim.initial_pad_y_velocity = 0;
    sim.initial_fuel = 80;
  } else {
    sim.gravity = EARTH_G;
    sim.drag_scale = 1;
    sim.thrust_max = BURN_THRUST_MAX;
    sim.thrust_min = BURN_THRUST_MIN;
    sim.wind_x_velocity = 3;
    sim.wind_y_velocity = 1.5;
    sim.gust_magnitude = 2;
    sim.initial_pad_x_velocity = 0.5;
    sim.initial_pad_y_velocity = -0.3;
    sim.initial_fuel = 600;
  }
  if (sim.thrust_min > sim.thrust_max) sim.thrust_min = sim.thrust_max;
  return next;
}

const DIVERT_X = 70;
const DIVERT_Y = -40;

// On is the scored divert. Off is a drop over the pad. Both have no sideways speed.
export function withDivert(flight: FlightCase, on: boolean): FlightCase {
  const next: FlightCase = structuredClone(flight);
  const sim = next.simulation;
  sim.initial_x_velocity = 0;
  sim.initial_y_velocity = 0;
  sim.initial_x_pos = on ? DIVERT_X : 0;
  sim.initial_y_pos = on ? DIVERT_Y : 0;
  return next;
}

export function withController(flight: FlightCase, controller: ControllerName): FlightCase {
  const next: FlightCase = structuredClone(flight);
  next.simulation.controller = controller;
  return next;
}

const FAULTS: FaultName[] = ["none", "thrust_drop", "gimbal_stuck", "gimbal_rate", "cg_shift"];

export function withFault(
  flight: FlightCase,
  fault: FaultName,
  time = flight.simulation.fault_time,
  severity = flight.simulation.fault_severity,
): FlightCase {
  const next: FlightCase = structuredClone(flight);
  next.simulation.fault_type = FAULTS.includes(fault) ? fault : "none";
  next.simulation.fault_time = clamp(time, 0, 120);
  next.simulation.fault_severity = clamp(severity, 0, 1);
  if (next.simulation.fault_type === "none") {
    next.simulation.fault_time = 0;
    next.simulation.fault_severity = 0;
  } else if (next.simulation.fault_time === 0 && next.simulation.fault_severity === 0) {
    next.simulation.fault_time = 6;
    next.simulation.fault_severity = 0.3;
  }
  return next;
}

export function withNavMode(flight: FlightCase, nav: NavMode): FlightCase {
  const next: FlightCase = structuredClone(flight);
  next.simulation.nav_mode = nav === "mekf" ? "mekf" : "truth";
  if (next.simulation.nav_mode === "truth") {
    next.simulation.alt_dropout_min_z = 0;
    next.simulation.alt_dropout_max_z = 0;
  }
  return next;
}

export function withWindToPlanner(flight: FlightCase, wind: WindToPlanner): FlightCase {
  const next: FlightCase = structuredClone(flight);
  next.simulation.wind_to_planner = wind === "mean" || wind === "zero" ? wind : "true";
  return next;
}

export function withDropout(flight: FlightCase, on: boolean): FlightCase {
  const next: FlightCase = structuredClone(flight);
  next.simulation.alt_dropout_min_z = 0;
  next.simulation.alt_dropout_max_z = on ? 50 : 0;
  return next;
}

export function withSensorSeed(flight: FlightCase, seed: number): FlightCase {
  const next: FlightCase = structuredClone(flight);
  const truncated = Number.isFinite(seed) ? Math.trunc(seed) : 42;
  next.simulation.sensor_seed = clamp(truncated, 0, 2147483647);
  return next;
}

export function faultsActive(flight: FlightCase): boolean {
  const sim = flight.simulation;
  return (
    sim.fault_type !== "none" ||
    sim.nav_mode === "mekf" ||
    sim.wind_to_planner !== "true" ||
    sim.alt_dropout_max_z > sim.alt_dropout_min_z
  );
}

function parseController(value: string | null): ControllerName | null {
  if (value === "pid" || value === "mpc" || value === "scvx") return value;
  return null;
}

function parseFault(value: string | null): FaultName | null {
  if (value && (FAULTS as string[]).includes(value)) return value as FaultName;
  return null;
}

function parseNumber(value: string | null): number | null {
  if (value === null || value === "") return null;
  const parsed = Number(value);
  if (!Number.isFinite(parsed)) return null;
  return parsed;
}

// Matrix drill-down matches engine/scripts/fault_campaign.mjs: nominal hop,
// MEKF on, planner told the mean wind, then the cell's controller and fault.
export function caseFromSearch(search: string): FlightCase | null {
  const params = new URLSearchParams(search.startsWith("?") ? search.slice(1) : search);
  const preset = params.get("preset");
  const controller = parseController(params.get("controller"));
  const fault = parseFault(params.get("fault_type"));
  if (preset !== "matrix" && controller === null && fault === null) return null;

  let next = structuredClone(NOMINAL_CASE);
  next.simulation.nav_mode = "mekf";
  next.simulation.wind_to_planner = "mean";
  if (controller) next = withController(next, controller);
  const time = parseNumber(params.get("fault_time"));
  const severity = parseNumber(params.get("fault_severity"));
  if (fault && fault !== "none") {
    next = withFault(next, fault, time ?? 6, severity ?? 0.3);
  } else if (fault === "none") {
    next = withFault(next, "none");
  }
  return next;
}

export function formatKnob(key: KnobKey, value: number): string {
  const spec = specFor(key);
  const digits = spec.step < 1 ? 2 : spec.step < 5 ? 1 : 0;
  const shown = value.toFixed(digits);
  if (!spec.unit) return shown;
  return `${shown} ${spec.unit}`;
}

export function sameCase(a: FlightCase, b: FlightCase): boolean {
  return JSON.stringify(a) === JSON.stringify(b);
}
