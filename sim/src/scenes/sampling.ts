import { LOOP_LIMIT, LOOP_T0, loopRowAt, loopRowsFor } from "../loopPlant";
import { turnAt, turnRows, type TurnSample } from "../turnPlant";
import { vehicleAt, vehicleRows, type VehicleSample } from "../vehiclePlant";
import { descentAt, descentRows, missOutcome, type DescentSample } from "../descentPlant";
import { propAt, propMarkers, propRows, type PropSample } from "../propellantPlant";
import { freqRows, freqSampleAt, type FreqSample } from "../frequencyPlant";
import { reliabilityAt, reliabilityRows, type ReliabilitySample } from "../reliabilityPlant";
import { reliability2Rows, weibullHazard, type Reliability2Sample } from "../reliabilityPlant2";
import {
  ASK_AT,
  BURN,
  DRY,
  FUEL,
  G,
  LIMIT,
  LIMITS,
  SPRING_K,
  SPRING_M,
  blank,
  clampNamed,
  type BodyDraw,
  type ChartMarker,
  type Column,
  type Knobs,
  type PlotSeries,
  type Row,
  type SceneId,
} from "./types";
import {
  COLUMNS,
  clampKnob,
  durationOf,
  isDescentScene,
  isFrequencyScene,
  isLoopScene,
  isPropellantScene,
  isReliability2Scene,
  isReliabilityScene,
  isStaticChart,
  isTurnScene,
  isVehicleScene,
} from "./catalog";

function fromReliabilitySample(row: ReliabilitySample): Row {
  const next = blank(row.t);
  next.height = row.height;
  next.rate = row.rate;
  next.accel = row.accel;
  next.attack = row.attack;
  next.qKpa = row.qKpa;
  next.qAlpha = row.qAlpha;
  next.heatFrac = row.heatFrac;
  next.gAxial = row.gAxial;
  next.damage = row.damage;
  next.reference = row.reference;
  next.loadPdf = row.loadPdf;
  next.strengthPdf = row.strengthPdf;
  return next;
}

function fromReliability2Sample(row: Reliability2Sample): Row {
  const next = blank(row.t);
  next.hazard = row.hazard;
  next.survival = row.survival;
  next.failure = row.failure;
  next.etaEst = row.etaEst;
  next.naiveEst = row.naiveEst;
  next.sysRel = row.sysRel;
  next.idealRel = row.idealRel;
  next.resMag = row.resMag;
  next.persistCnt = row.persistCnt;
  next.tpr = row.tpr;
  next.fpr = row.fpr;
  next.reference = row.reference;
  return next;
}

export function springHeight(t: number, x0 = 1, v0 = 0): number {
  return x0 * Math.cos(t) + v0 * Math.sin(t);
}

export function springRate(t: number, x0 = 1, v0 = 0): number {
  return -x0 * Math.sin(t) + v0 * Math.cos(t);
}

function springRows(x0: number, v0: number): Row[] {
  const rows: Row[] = [];
  const end = durationOf("state");
  const startHeight = clampNamed("x0", x0);
  const startRate = clampNamed("v0", v0);
  for (let t = 0; t <= end + 1e-9; t += 0.05) {
    const row = blank(t);
    row.height = springHeight(t, startHeight, startRate);
    row.rate = springRate(t, startHeight, startRate);
    row.accel = (-SPRING_K / SPRING_M) * row.height;
    row.truth = row.height;
    rows.push(row);
  }
  return rows;
}

// Explicit Euler: both updates use the old state, so energy grows.
function eulerStep(height: number, rate: number, step: number): { height: number; rate: number } {
  const accel = -SPRING_K * height;
  return {
    height: height + step * rate,
    rate: rate + step * accel,
  };
}

// Semi-implicit (symplectic) Euler: rate first, then height with the new rate.
function semiImplicitStep(height: number, rate: number, step: number): { height: number; rate: number } {
  const accel = -SPRING_K * height;
  const nextRate = rate + step * accel;
  return {
    height: height + step * nextRate,
    rate: nextRate,
  };
}

function integratorStep(
  height: number,
  rate: number,
  step: number,
  method: number,
): { height: number; rate: number } {
  if (method >= 0.5) return semiImplicitStep(height, rate, step);
  return eulerStep(height, rate, step);
}

export function eulerHold(t: number, dt: number, method = 0): { height: number; rate: number } {
  let height = 1;
  let rate = 0;
  let tau = 0;
  const step = clampKnob("step", dt);
  while (tau + step <= t + 1e-9) {
    const next = integratorStep(height, rate, step, method);
    height = next.height;
    rate = next.rate;
    tau += step;
  }
  return { height, rate };
}

export function steppedHeight(t: number, dt: number, method = 0): number {
  return eulerHold(t, dt, method).height;
}

export function steppedRate(t: number, dt: number, method = 0): number {
  return eulerHold(t, dt, method).rate;
}

export function springEnergy(height: number, rate: number): number {
  return 0.5 * SPRING_M * rate * rate + 0.5 * SPRING_K * height * height;
}

export function stairPoints(dt: number, until: number, method = 0): [number, number][] {
  const step = clampKnob("step", dt);
  const end = Math.min(until, durationOf("step"));
  const points: [number, number][] = [[0, 1]];
  let height = 1;
  let rate = 0;
  let tau = 0;
  while (tau + step <= end + 1e-9) {
    const nextTime = tau + step;
    points.push([nextTime, height]);
    const next = integratorStep(height, rate, step, method);
    points.push([nextTime, next.height]);
    height = next.height;
    rate = next.rate;
    tau = nextTime;
  }
  if (end > tau + 1e-6) points.push([end, height]);
  return points;
}

function stepRows(dt: number, method: number): Row[] {
  const rows: Row[] = [];
  const sample = 0.02;
  for (let t = 0; t <= durationOf("step") + 1e-9; t += sample) {
    const held = eulerHold(t, dt, method);
    const row = blank(t);
    row.height = held.height;
    row.rate = held.rate;
    row.truth = springHeight(t);
    row.stepped = held.height;
    row.accel = springEnergy(held.height, held.rate);
    rows.push(row);
  }
  return rows;
}

/** Pad contact: the rocket sits on the ground instead of falling through it. */
function holdPad(height: number, rate: number): { height: number; rate: number } {
  if (height >= 0) return { height, rate };
  return { height: 0, rate: Math.max(rate, 0) };
}

function massRows(thrust: number): Row[] {
  const rows: Row[] = [];
  const force = clampKnob("mass", thrust);
  let velocity = 0;
  let height = 0;
  const step = 0.02;
  for (let t = 0; t <= durationOf("mass") + 1e-9; t += step) {
    const fuelLeft = Math.max(0, FUEL * (1 - t / BURN));
    const mass = DRY + fuelLeft;
    const pushing = t < BURN ? force : 0;
    const accel = pushing / mass - G;
    const row = blank(t);
    row.height = height;
    row.rate = velocity;
    row.accel = accel;
    row.mass = mass;
    row.actual = pushing;
    rows.push(row);
    velocity += accel * step;
    height += velocity * step;
    const held = holdPad(height, velocity);
    height = held.height;
    velocity = held.rate;
  }
  return rows;
}

export function engineStepAt(tau: number, lead: number): number {
  const lag = clampKnob("engine", tau);
  if (lead >= 0.5) return Math.max(0, ASK_AT - lag);
  return ASK_AT;
}

function engineRows(tau: number, ask: number, lead: number): Row[] {
  const rows: Row[] = [];
  const lag = clampKnob("engine", tau);
  const asked = clampNamed("ask", ask);
  const stepAt = engineStepAt(tau, lead);
  const mass = 2.5;
  let thrust = 0;
  let velocity = 0;
  let height = 0;
  const step = 0.02;
  for (let t = 0; t <= durationOf("engine") + 1e-9; t += step) {
    const command = t < stepAt ? 0 : asked;
    thrust += ((command - thrust) / lag) * step;
    if (thrust > LIMIT) thrust = LIMIT;
    if (thrust < 0) thrust = 0;
    const accel = thrust / mass - G;
    const row = blank(t);
    row.height = height;
    row.rate = velocity;
    row.accel = accel;
    row.command = command;
    row.actual = thrust;
    rows.push(row);
    velocity += accel * step;
    height += velocity * step;
    const held = holdPad(height, velocity);
    height = held.height;
    velocity = held.rate;
  }
  return rows;
}

let rowCache: { key: string; rows: Row[] } | null = null;

function fromLoopRow(row: ReturnType<typeof loopRowAt>): Row {
  const next = blank(row.t);
  next.height = row.height;
  next.rate = row.rate;
  next.command = row.command;
  next.actual = row.actual;
  next.reference = row.reference;
  next.pHeight = row.pHeight;
  next.iHeight = row.iHeight;
  next.dHeight = row.dHeight;
  next.nonlinear = row.nonlinear;
  next.linear = row.linear;
  next.openHeight = row.openHeight;
  next.closedHeight = row.closedHeight;
  next.measured = row.measured;
  next.hiddenMode = row.hiddenMode;
  next.continuous = row.continuous;
  next.discrete = row.discrete;
  next.thrust = row.thrust;
  return next;
}

function fromTurnSample(row: TurnSample): Row {
  const next = blank(row.t);
  next.worldX = row.worldX;
  next.worldZ = row.worldZ;
  next.pitch = row.pitch;
  next.axisGap = row.axisGap;
  next.quatW = row.quatW;
  next.quatZ = row.quatZ;
  next.angle = row.angle;
  next.spin = row.spin;
  next.side = row.side;
  next.moment = row.moment;
  next.attack = row.attack;
  next.fill = row.fill;
  next.offset = row.offset;
  return next;
}

function fromVehicleSample(row: VehicleSample): Row {
  const next = blank(row.t);
  next.height = row.height;
  next.rate = row.rate;
  next.downrange = row.downrange;
  next.attack = row.attack;
  next.estimate = row.estimate;
  next.measured = row.measured;
  next.pitch = row.pitch;
  next.aim = row.aim;
  next.mass = row.mass;
  next.accel = row.accel;
  next.thrust = row.thrust;
  return next;
}

function fromDescentSample(row: DescentSample): Row {
  const next = blank(row.t);
  next.height = row.height;
  next.rate = row.rate;
  next.downrange = row.downrange;
  next.thrust = row.thrust;
  next.command = row.command;
  next.reference = row.reference;
  return next;
}

function fromFreqSample(row: FreqSample): Row {
  const next = blank(row.t);
  next.height = row.height;
  next.rate = row.rate;
  next.thrust = row.thrust;
  return next;
}

function fromPropSample(row: PropSample): Row {
  const next = blank(row.t);
  next.height = row.height;
  next.rate = row.rate;
  next.accel = row.accel;
  next.mass = row.mass;
  next.thrust = row.thrust;
  next.ideal = row.ideal;
  next.isp = row.isp;
  next.push = row.push;
  return next;
}

export function rowsFor(id: SceneId, knobs: Knobs): Row[] {
  const key = `${id}|${knobs.dt}|${knobs.thrust}|${knobs.tau}|${knobs.ask}|${knobs.kp}|${knobs.ki}|${knobs.kd}|${knobs.perturb}|${knobs.unstable}|${knobs.coupling}|${knobs.extraThrust}|${knobs.yaw}|${knobs.pitch}|${knobs.tumble}|${knobs.rate}|${knobs.inertia}|${knobs.gimbal}|${knobs.margin}|${knobs.slosh}|${knobs.lift}|${knobs.lean}|${knobs.wind}|${knobs.trust}|${knobs.kick}|${knobs.hold}|${knobs.care}|${knobs.spend}|${knobs.cone}|${knobs.floor}|${knobs.pass}|${knobs.region}|${knobs.gust}|${knobs.fuel}|${knobs.noise}|${knobs.schedule}|${knobs.twist}|${knobs.method}|${knobs.x0}|${knobs.v0}|${knobs.lead}|${knobs.cause}|${knobs.ratio}|${knobs.isp}|${knobs.expand}|${knobs.split}|${knobs.structure}|${knobs.throttle}|${knobs.gain}|${knobs.damp}|${knobs.lag}|${knobs.sample}|${knobs.bend}|${knobs.notch}|${knobs.climbAcc}|${knobs.qBucket}|${knobs.relWind}|${knobs.relGust}|${knobs.entrySpeed}|${knobs.shieldCap}|${knobs.relStress}|${knobs.snSlope}|${knobs.hardCount}|${knobs.hardStress}|${knobs.relScatter}|${knobs.relFS}|${knobs.weibBeta}|${knobs.weibEta}|${knobs.censorAt}|${knobs.partRel}|${knobs.chainLen}|${knobs.redCount}|${knobs.ccfBeta}|${knobs.kReq}|${knobs.engRel}|${knobs.diagDrop}|${knobs.diagGate}|${knobs.rocSep}|${knobs.rocTau}|${knobs.persistN}`;
  if (rowCache && rowCache.key === key) return rowCache.rows;

  let rows: Row[];
  if (id === "state") rows = springRows(knobs.x0, knobs.v0);
  else if (id === "step") rows = stepRows(knobs.dt, knobs.method);
  else if (id === "mass") rows = massRows(knobs.thrust);
  else if (id === "engine") rows = engineRows(knobs.tau, knobs.ask, knobs.lead);
  else if (isTurnScene(id)) rows = turnRows(id, knobs).map(fromTurnSample);
  else if (isVehicleScene(id)) rows = vehicleRows(id, knobs).map(fromVehicleSample);
  else if (isDescentScene(id)) rows = descentRows(id, knobs).map(fromDescentSample);
  else if (isPropellantScene(id)) rows = propRows(id, knobs).map(fromPropSample);
  else if (isFrequencyScene(id)) rows = freqRows(id, knobs).map(fromFreqSample);
  else if (isReliabilityScene(id)) rows = reliabilityRows(id, knobs).map(fromReliabilitySample);
  else if (isReliability2Scene(id)) rows = reliability2Rows(id, knobs).map(fromReliability2Sample);
  else rows = loopRowsFor(id, knobs).map(fromLoopRow);

  rowCache = { key, rows };
  return rows;
}

export function rowAt(rows: Row[], t: number): Row {
  let chosen = rows[0];
  for (const row of rows) {
    if (row.t <= t + 1e-9) chosen = row;
    else break;
  }
  return chosen;
}

function still(height: number, truth: number, flame: number): BodyDraw {
  return { height, truth, flame, yaw: 0, tilt: 0, gimbal: 0, slosh: 0, cp: 0, fill: 1, drift: 0, aim: 0, estimate: height };
}

export function bodyAt(id: SceneId, t: number, knobs: Knobs): BodyDraw {
  if (id === "state") {
    const height = springHeight(t, knobs.x0, knobs.v0);
    return still(height, height, 0);
  }
  if (id === "step") {
    return still(steppedHeight(t, knobs.dt, knobs.method), springHeight(t), 0);
  }
  if (isTurnScene(id)) {
    const sample = turnAt(id, t, knobs);
    return {
      height: 0,
      truth: 0,
      flame: sample.flame,
      yaw: sample.yaw,
      tilt: sample.tilt,
      gimbal: sample.gimbal,
      slosh: sample.slosh,
      cp: sample.cp,
      fill: id === "turnSlosh" ? sample.fill / 1.5 : 1,
      drift: 0,
      aim: 0,
      estimate: 0,
    };
  }
  if (isVehicleScene(id)) {
    const sample = vehicleAt(id, t, knobs);
    return {
      height: sample.height,
      truth: sample.height,
      flame: sample.flame,
      yaw: 0,
      tilt: sample.tilt,
      gimbal: 0,
      slosh: 0,
      cp: 0,
      fill: sample.mass > 0 ? sample.mass / 3 : 1,
      drift: sample.drift,
      aim: sample.aim / (180 / Math.PI),
      estimate: sample.estimate,
    };
  }
  if (isDescentScene(id)) {
    const sample = descentAt(id, t, knobs);
    return {
      height: sample.height,
      truth: sample.height,
      flame: sample.flame,
      yaw: 0,
      tilt: sample.tilt,
      gimbal: 0,
      slosh: 0,
      cp: 0,
      fill: 1,
      drift: sample.drift,
      aim: 0,
      estimate: sample.height,
    };
  }
  if (isFrequencyScene(id)) {
    const here = freqSampleAt(id, t, knobs);
    const flame = Math.min(1, 0.22 + Math.abs(here.thrust) / 50);
    return still(here.height, here.height, flame);
  }
  if (isReliabilityScene(id)) {
    const sample = reliabilityAt(id, t, knobs);
    return {
      height: sample.height,
      truth: sample.height,
      flame: sample.flame,
      yaw: 0,
      tilt: sample.tilt,
      gimbal: 0,
      slosh: 0,
      cp: 0,
      fill: 1,
      drift: sample.drift,
      aim: 0,
      estimate: sample.height,
    };
  }
  if (isReliability2Scene(id)) {
    return still(0, 0, 0);
  }
  if (isPropellantScene(id)) {
    const sample = propAt(id, t, knobs);
    // Staging is a speed picture: the frame is Δv, so the drop and the gap read.
    // Gravity loss is a log of altitude, so a hundred-kilometre climb still leaves the pad.
    const pictured = id === "propStage" ? sample.rate : id === "propLoss" ? Math.log10(1 + sample.height) : sample.height;
    return {
      height: pictured,
      truth: id === "propStage" ? sample.ideal : sample.height,
      flame: sample.flame,
      yaw: 0,
      tilt: 0,
      gimbal: 0,
      slosh: 0,
      cp: sample.flare,
      fill: sample.mass > 0 ? Math.min(1, sample.mass / 4000) : 1,
      drift: sample.drift,
      aim: 0,
      estimate: id === "propStage" ? sample.drop : sample.height,
    };
  }
  const row = rowAt(rowsFor(id, knobs), t);
  if (id === "mass") {
    const burning = t < BURN && knobs.thrust > 0;
    return still(row.height, row.height, burning ? knobs.thrust / LIMITS.thrust.max : 0);
  }
  if (isLoopScene(id)) {
    const thrust = row.actual || row.thrust || LOOP_T0;
    return still(row.height, row.height, Math.min(1, Math.max(0, (thrust - LOOP_T0 * 0.85) / (LOOP_LIMIT - LOOP_T0 * 0.85))));
  }
  return still(row.height, row.height, row.actual / LIMIT);
}

export function seriesPoints(id: SceneId, column: Column, knobs: Knobs, until: number): [number, number][] {
  if (id === "step" && column === "stepped") return stairPoints(knobs.dt, until, knobs.method);
  // Static full-domain charts store a non-time axis in t, so the live curtain must not hide the curve.
  // weibHazard starts at 0.5 flights, so a clock at 0 still shows the first sample.
  const liveUntil = id === "weibHazard" ? Math.max(until, 0.5) : until;
  const rows = rowsFor(id, knobs).filter((row) => isStaticChart(id) || row.t <= liveUntil + 1e-9);
  // Estimate scene: chart sensor and estimate as errors from truth so the wave is visible.
  const points = rows.map((row) => {
    let value = row[column];
    if (id === "vehEstimate" && (column === "measured" || column === "estimate")) {
      value = row[column] - row.height;
    }
    return [row.t, value] as [number, number];
  });
  const wantsTip = id === "state" || (id === "step" && column === "truth");
  if (wantsTip) {
    const tip = points[points.length - 1];
    if (!tip || Math.abs(tip[0] - until) > 1e-4) {
      // Step truth stays on the unit spring. The spring scene uses (x0, v0).
      const x0 = id === "state" ? knobs.x0 : 1;
      const v0 = id === "state" ? knobs.v0 : 0;
      const value = column === "rate" ? springRate(until, x0, v0) : springHeight(until, x0, v0);
      points.push([until, value]);
    }
  }
  return points;
}

export function plotOf(id: SceneId, columns: Column[], knobs: Knobs, until: number): PlotSeries[] {
  const primaryUnit = COLUMNS[columns[0] ?? "height"].unit;
  // Height and rate on the spring share one scale. Splitting them by unit
  // would park the rate on an axis that is not drawn.
  const shareScale = id === "state";
  return columns.map((column) => {
    // Unstable hover: open loop runs to huge heights. Put it on its own log axis
    // so the closed-loop landing stays readable. Hidden mode: keep measured height
    // on the left axis and the internal coordinate on the right.
    let axis: 0 | 1 = shareScale || COLUMNS[column].unit === primaryUnit ? 0 : 1;
    if (id === "loopHover" && column === "openHeight") axis = 1;
    if (id === "loopHover" && column === "closedHeight") axis = 0;
    if (id === "loopError" && column === "iHeight") axis = 1;
    if (id === "loopError" && (column === "pHeight" || column === "dHeight" || column === "closedHeight" || column === "reference")) axis = 0;
    if (id === "loopMode" && column === "hiddenMode") axis = 1;
    if (id === "loopMode" && column === "measured") axis = 0;
    if (id === "loadMaxQ" || id === "loadQAlpha" || id === "fatSN" || id === "fatMiner" || id === "fatMargin") axis = 0;
    if (id === "loadEnv" && column === "heatFrac") axis = 0;
    if (id === "loadEnv" && column === "gAxial") axis = 1;
    if (id === "weibHazard" || id === "weibSurvival" || id === "weibCensor" || id === "sysSeries" || id === "sysParallel" || id === "sysKofN" || id === "diagRes" || id === "diagRoc") axis = 0;
    if (id === "diagDelay" && column === "resMag") axis = 0;
    if (id === "diagDelay" && column === "persistCnt") axis = 1;
    if (id === "diagDelay" && column === "reference") axis = 0;
    if (id === "vehAuto" && column === "estimate") axis = 1;
    if (id === "vehAuto" && column === "pitch") axis = 0;
    let name = COLUMNS[column].label;
    if (id === "vehEstimate" && column === "measured") name = "Sensor − truth (m)";
    if (id === "vehEstimate" && column === "estimate") name = "Estimate − truth (m)";
    if (id === "vehAuto" && column === "estimate") name = "Gain used K";
    if (id === "vehAuto" && column === "measured") name = "Air stiffness κ";
    if (id === "vehAuto" && column === "rate") name = "Speed v (m/s)";
    if (id === "turnGimbal" && column === "pitch") name = "Gimbal δ₁ (°)";
    if (id === "turnGimbal" && column === "angle") name = "Gimbal δ₂ (°)";
    if (id === "loopError" && column === "closedHeight") name = "PID (m)";
    if (id === "loopError" && column === "iHeight") name = "I alone (m)";
    if (id === "propEq" && column === "rate") name = "Speed (m/s)";
    if (id === "propStage" && column === "rate") name = "Staged (m/s)";
    if (id === "propStage" && column === "ideal") name = "One stage (m/s)";
    if (id === "propLoss" && column === "rate") name = "Speed (m/s)";
    if (id === "propLoss" && column === "ideal") name = "Ideal Δv (m/s)";
    if (id === "loadMaxQ" && column === "qKpa") name = "q (kPa)";
    if (id === "loadMaxQ" && column === "reference") name = "Limit 35 kPa";
    if (id === "loadQAlpha" && column === "qAlpha") name = "q·α (kPa·deg)";
    if (id === "loadQAlpha" && column === "reference") name = "Limit 90 kPa·deg";
    if (id === "loadEnv" && column === "heatFrac") name = "Heat fraction";
    if (id === "loadEnv" && column === "gAxial") name = "Axial g";
    if (id === "fatSN" && column === "damage") name = "Life consumed (%)";
    if (id === "fatSN" && column === "reference") name = "Baseline 140 MPa (%)";
    if (id === "fatMiner" && column === "damage") name = "Damage D";
    if (id === "fatMiner" && column === "reference") name = "All-nominal D";
    if (id === "fatMargin" && column === "loadPdf") name = "Load";
    if (id === "fatMargin" && column === "strengthPdf") name = "Strength";
    if (id === "weibHazard" && column === "hazard") name = "h(t) (1/flight)";
    if (id === "weibHazard" && column === "reference") name = "β = 1 baseline";
    if (id === "weibSurvival" && column === "survival") name = "Survive R (%)";
    if (id === "weibSurvival" && column === "failure") name = "Failed F (%)";
    if (id === "weibCensor" && column === "etaEst") name = "MLE η̂";
    if (id === "weibCensor" && column === "naiveEst") name = "Failed-only";
    if (id === "sysSeries" && column === "sysRel") name = "Chain R (%)";
    if (id === "sysSeries" && column === "reference") name = "Single part";
    if (id === "sysParallel" && column === "sysRel") name = "With CCF (%)";
    if (id === "sysParallel" && column === "reference") name = "Ideal parallel";
    if (id === "sysKofN" && column === "sysRel") name = "k-of-9 (%)";
    if (id === "sysKofN" && column === "reference") name = "All 9 req. (%)";
    if (id === "diagRes" && column === "resMag") name = "|Residual|";
    if (id === "diagRes" && column === "reference") name = "Gate";
    if (id === "diagRoc" && column === "tpr") name = "Detection %";
    if (id === "diagRoc" && column === "fpr") name = "False alarm %";
    if (id === "diagDelay" && column === "resMag") name = "|Residual|";
    if (id === "diagDelay" && column === "persistCnt") name = "Count";
    return {
      name,
      column,
      gold:
        column === "rate" ||
        column === "stepped" ||
        column === "accel" ||
        column === "actual" ||
        column === "height" ||
        column === "pHeight" ||
        column === "nonlinear" ||
        column === "openHeight" ||
        column === "measured" ||
        column === "discrete" ||
        column === "qKpa" ||
        column === "qAlpha" ||
        column === "heatFrac" ||
        column === "damage" ||
        column === "loadPdf" ||
        column === "hazard" ||
        column === "survival" ||
        column === "etaEst" ||
        column === "sysRel" ||
        column === "resMag" ||
        column === "tpr",
      points: seriesPoints(id, column, knobs, until),
      axis,
    };
  });
}

export function axisOf(id: SceneId, columns: Column[], knobs: Knobs): { y: [number, number]; y2?: [number, number]; y2Log?: boolean } {
  if (id === "state") {
    const reach = Math.max(1.25, Math.hypot(knobs.x0, knobs.v0) * 1.15);
    return { y: [-reach, reach] };
  }
  const full = plotOf(id, columns, knobs, durationOf(id));
  const primary = full.filter((series) => series.axis === 0).flatMap((series) => series.points.map((point) => point[1]));
  const secondary = full.filter((series) => series.axis === 1).flatMap((series) => series.points.map((point) => point[1]));
  if (id === "loopHover" && secondary.length) {
    const openValues = secondary.filter((value) => value > 0);
    const openHi = openValues.length ? Math.max(...openValues) : 1;
    const openLo = openValues.length ? Math.min(...openValues) : 0.01;
    return {
      y: pad(primary, true),
      y2: [Math.max(1e-3, openLo * 0.8), Math.max(openHi * 1.2, 1)],
      y2Log: true,
    };
  }
  if (id === "loopError" && secondary.length) {
    return {
      y: pad(primary, true),
      y2: pad(secondary, true),
    };
  }
  if (id === "loadMaxQ") {
    const hi = Math.max(35, ...primary);
    return { y: pad([0, hi], true) };
  }
  if (id === "loadQAlpha") {
    const hi = Math.max(25, ...primary);
    return { y: pad([0, hi], true) };
  }
  if (id === "loadEnv") {
    const heat = full.filter((series) => series.column === "heatFrac").flatMap((series) => series.points.map((point) => point[1]));
    const axial = full.filter((series) => series.column === "gAxial").flatMap((series) => series.points.map((point) => point[1]));
    return {
      y: pad([0, Math.max(1, ...heat)], true),
      y2: axial.length ? pad(axial, true) : undefined,
    };
  }
  if (id === "fatSN") return { y: [0, 150] };
  if (id === "fatMiner") {
    const hi = Math.max(1.2, ...primary);
    return { y: pad([0, hi], true) };
  }
  if (id === "fatMargin") return { y: pad(primary, true) };
  if (id === "weibHazard") {
    let infantHi = 0;
    for (let i = 0; i < 201; i++) {
      const t = 0.5 + (i / 200) * 29.5;
      infantHi = Math.max(infantHi, weibullHazard(t, 0.6, knobs.weibEta));
    }
    const hi = Math.max(0.12, infantHi, ...primary);
    return { y: pad([0, hi], true) };
  }
  if (id === "weibSurvival" || id === "sysSeries" || id === "sysKofN" || id === "diagRoc") {
    return { y: [0, 100] };
  }
  if (id === "sysParallel") {
    const lo = primary.length ? Math.min(...primary) : 90;
    return { y: [Math.floor(Math.min(88, lo) - 1), 100] };
  }
  if (id === "weibCensor") {
    const hi = Math.max(40, ...primary);
    return { y: pad([0, hi], true) };
  }
  if (id === "diagRes") {
    const hi = Math.max(knobs.diagGate, ...primary, 1);
    return { y: pad([0, hi], true) };
  }
  if (id === "diagDelay") {
    const mag = full.filter((series) => series.column === "resMag" || series.column === "reference").flatMap((series) => series.points.map((point) => point[1]));
    const count = full.filter((series) => series.column === "persistCnt").flatMap((series) => series.points.map((point) => point[1]));
    return {
      y: pad([0, Math.max(3.4, knobs.diagGate, ...mag)], true),
      y2: count.length ? [0, Math.max(4, Math.round(knobs.persistN) + 1)] : undefined,
    };
  }
  return {
    y: pad(primary, true),
    y2: secondary.length ? pad(secondary, false) : undefined,
  };
}

function pad(values: number[], includeZero: boolean): [number, number] {
  let lo = Math.min(...values);
  let hi = Math.max(...values);
  if (includeZero) {
    lo = Math.min(lo, 0);
    hi = Math.max(hi, 0);
  }
  const span = hi - lo || 1;
  let padLo = lo - span * 0.08;
  let padHi = hi + span * 0.08;
  // A trace that never crosses zero should not grow a large empty side.
  if (lo >= 0) padLo = 0;
  if (hi <= 0) padHi = 0;
  return nice(padLo, padHi);
}

function nice(lo: number, hi: number): [number, number] {
  const span = hi - lo || 1;
  const raw = span / 4;
  const exp = Math.pow(10, Math.floor(Math.log10(raw)));
  const base = raw / exp;
  let step = exp;
  if (base > 5) step = 10 * exp;
  else if (base > 2) step = 5 * exp;
  else if (base > 1) step = 2 * exp;
  const start = Math.floor(lo / step) * step;
  const end = Math.ceil(hi / step) * step;
  return [Math.round(start * 1000) / 1000, Math.round(end * 1000) / 1000];
}

export function viewSpan(id: SceneId, knobs: Knobs): { min: number; max: number } {
  if (id === "state") {
    const reach = Math.max(1, Math.hypot(knobs.x0, knobs.v0) * 1.1);
    return { min: -reach, max: reach };
  }
  if (id === "step") {
    let min = -1;
    let max = 1;
    for (const point of stairPoints(knobs.dt, durationOf("step"), knobs.method)) {
      min = Math.min(min, point[1]);
      max = Math.max(max, point[1]);
    }
    return { min, max };
  }
  if (isTurnScene(id)) return { min: -1, max: 1 };
  if (isFrequencyScene(id)) {
    // Fixed frame. A settling hover stays in view. A runaway climbs out the top.
    return { min: 0, max: 2.4 };
  }
  if (id === "fatSN" || id === "fatMiner" || id === "fatMargin") return { min: 0, max: 4 };
  if (isReliability2Scene(id)) return { min: 0, max: 4 };
  if (id === "loadEnv") return { min: 0, max: 2500 };
  const rows = rowsFor(id, knobs);
  if (id === "propStage") {
    let max = 1;
    for (const row of rows) max = Math.max(max, row.rate, row.ideal);
    return { min: 0, max };
  }
  if (id === "propLoss") {
    let peak = 0;
    for (const row of rows) peak = Math.max(peak, row.height);
    return { min: 0, max: Math.max(1, Math.log10(1 + peak)) };
  }
  let min = 0;
  let max = 0;
  for (const row of rows) {
    min = Math.min(min, row.height);
    max = Math.max(max, row.height);
  }
  if (max - min < 4) max = min + 4;
  return { min, max };
}

export function chartMarkers(id: SceneId, knobs: Knobs): ChartMarker[] {
  if (id === "mass") return [{ t: BURN, label: "tank empty" }];
  if (id === "engine") {
    if (knobs.lead >= 0.5) {
      return [
        { t: engineStepAt(knobs.tau, knobs.lead), label: "lead ask" },
        { t: ASK_AT, label: "need" },
      ];
    }
    return [{ t: ASK_AT, label: "command" }];
  }
  if (id === "loopOpen") return [{ t: 1, label: "extra thrust" }];
  if (id === "loopError") return [{ t: 2, label: "target step" }];
  if (id === "loopMode") return [{ t: 1.5, label: "target step" }];
  if (id === "turnGimbal") return [{ t: 1.5, label: "commands hold" }];
  if (id === "turnLock" && knobs.pitch >= 90) return [{ t: durationOf(id), label: "nose vertical" }];
  if (id === "turnQuat") return [{ t: durationOf(id) * (90 / knobs.tumble), label: "nose vertical" }];
  if (id === "turnAir" && knobs.margin < 0) {
    const rows = rowsFor(id, knobs);
    const tumble = rows.find((row) => Math.abs(row.attack) >= 179.5);
    return [{ t: tumble ? tumble.t : 0, label: "unstable" }];
  }
  if (id === "desCost") {
    const rows = rowsFor(id, knobs);
    if (rows[0].thrust > 0.05) return [];
    const lift = rows.find((row) => row.thrust > 0.05);
    return [{ t: lift ? lift.t : 0, label: "thrust floor" }];
  }
  if (id === "desPath") {
    const rows = rowsFor(id, knobs);
    const outside = rows.find((row) => Math.abs(row.downrange) > row.reference + 0.05);
    return outside ? [{ t: outside.t, label: "outside cone" }] : [];
  }
  if (id === "desLoss") {
    const rows = rowsFor(id, knobs);
    const over = rows.find((row) => row.command > 55 + 0.05);
    return over ? [{ t: over.t, label: "above ceiling" }] : [];
  }
  if (id === "vehGuide") return [{ t: 0, label: "target" }];
  if (id === "vehAuto") return [{ t: 0.4, label: "pitch command" }];
  if (id === "desReplan") {
    const markers: ChartMarker[] = [{ t: 2.2, label: "gust" }];
    const rows = rowsFor(id, knobs);
    const cone = (12 * Math.PI) / 180;
    const outside = rows.find((row) => Math.abs(row.downrange) > row.height * Math.tan(cone) + 0.05);
    if (outside) markers.push({ t: outside.t, label: "outside cone" });
    const end = rows[rows.length - 1];
    if (Math.abs(end.downrange) > 1.2 || (end.height < 0.5 && Math.abs(end.rate) > 0.8)) {
      markers.push({ t: end.t, label: "miss" });
    }
    return markers;
  }
  if (id === "desMiss") {
    const rows = rowsFor(id, knobs);
    const markers: ChartMarker[] = [];
    if (knobs.cause < 0.5) {
      const empty = rows.find((row, index) => index > 0 && row.reference <= 1e-6 && rows[index - 1].reference > 1e-6);
      if (empty) markers.push({ t: empty.t, label: "fuel out" });
    }
    const touch = rows.find((row) => row.height <= 1e-3);
    const outcome = missOutcome(knobs);
    if (touch) {
      const label =
        outcome.status === "infeasible" ? "INFEASIBLE" : outcome.status === "soft" ? "soft" : "miss";
      markers.push({ t: touch.t, label });
    }
    return markers;
  }
  if (isPropellantScene(id)) return propMarkers(id, knobs);
  if (id === "loadMaxQ" && knobs.qBucket >= 0.5) {
    return [
      { t: 25, label: "bucket on" },
      { t: 48, label: "bucket off" },
    ];
  }
  if (id === "loadQAlpha" && knobs.relGust >= 0.5) return [{ t: 40, label: "gust" }];
  if (id === "loadEnv") return [{ t: 0, label: "Shield limit", y: 1 }];
  if (id === "fatSN") return [{ t: 0, label: "Failure (100%)", y: 100 }];
  if (id === "fatMiner") return [{ t: 0, label: "Failure (D = 1)", y: 1 }];
  if (id === "weibSurvival") return [{ t: 0, label: "B10 (90% survive)", y: 90 }];
  if (id === "weibCensor") return [{ t: 0, label: "True η = 22", y: 22 }];
  if (id === "diagRoc") return [{ t: knobs.rocTau, label: "Active gate" }];
  if (id === "diagDelay") return [{ t: 0, label: "Gate", y: knobs.diagGate }];
  if (id === "diagRes") return [{ t: 4, label: "thrust drop" }];
  if (id === "loopSample") {
    const markers: ChartMarker[] = [{ t: 1, label: "target step" }];
    for (let t = knobs.dt; t < durationOf(id) - 1e-9; t += knobs.dt) {
      markers.push({ t, label: "sample" });
      if (markers.length >= 9) break;
    }
    return markers;
  }
  return [];
}
