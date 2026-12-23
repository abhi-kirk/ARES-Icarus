// Core types, knob defaults, and shared bounds for Rocket Dynamics scenes.

export type SceneId =
  | "state"
  | "step"
  | "mass"
  | "engine"
  | "loopOpen"
  | "loopError"
  | "loopEquil"
  | "loopHover"
  | "loopMode"
  | "loopSample"
  | "turnFrames"
  | "turnLock"
  | "turnQuat"
  | "turnSpin"
  | "turnInertia"
  | "turnGimbal"
  | "turnAir"
  | "turnSlosh"
  | "vehAscent"
  | "vehNose"
  | "vehWind"
  | "vehEstimate"
  | "vehGuide"
  | "vehAuto"
  | "desCost"
  | "desPath"
  | "desLoss"
  | "desScvx"
  | "desGusto"
  | "desReplan"
  | "desMiss"
  | "propEq"
  | "propNozzle"
  | "propStage"
  | "propLoss"
  | "freqMargin"
  | "freqDelay"
  | "freqNotch"
  | "loadMaxQ"
  | "loadQAlpha"
  | "loadEnv"
  | "fatSN"
  | "fatMiner"
  | "fatMargin"
  | "weibHazard"
  | "weibSurvival"
  | "weibCensor"
  | "sysSeries"
  | "sysParallel"
  | "sysKofN"
  | "diagRes"
  | "diagRoc"
  | "diagDelay";

export type Column =
  | "height"
  | "rate"
  | "stepped"
  | "truth"
  | "accel"
  | "mass"
  | "command"
  | "actual"
  | "reference"
  | "pHeight"
  | "iHeight"
  | "dHeight"
  | "nonlinear"
  | "linear"
  | "openHeight"
  | "closedHeight"
  | "measured"
  | "hiddenMode"
  | "continuous"
  | "discrete"
  | "thrust"
  | "worldX"
  | "worldZ"
  | "pitch"
  | "axisGap"
  | "quatW"
  | "quatZ"
  | "angle"
  | "spin"
  | "side"
  | "moment"
  | "attack"
  | "fill"
  | "offset"
  | "downrange"
  | "estimate"
  | "aim"
  | "ideal"
  | "isp"
  | "push"
  | "qKpa"
  | "qAlpha"
  | "heatFrac"
  | "gAxial"
  | "damage"
  | "loadPdf"
  | "strengthPdf"
  | "hazard"
  | "survival"
  | "failure"
  | "etaEst"
  | "naiveEst"
  | "sysRel"
  | "idealRel"
  | "resMag"
  | "persistCnt"
  | "tpr"
  | "fpr";

export type Row = {
  t: number;
  height: number;
  rate: number;
  stepped: number;
  truth: number;
  accel: number;
  mass: number;
  command: number;
  actual: number;
  reference: number;
  pHeight: number;
  iHeight: number;
  dHeight: number;
  nonlinear: number;
  linear: number;
  openHeight: number;
  closedHeight: number;
  measured: number;
  hiddenMode: number;
  continuous: number;
  discrete: number;
  thrust: number;
  worldX: number;
  worldZ: number;
  pitch: number;
  axisGap: number;
  quatW: number;
  quatZ: number;
  angle: number;
  spin: number;
  side: number;
  moment: number;
  attack: number;
  fill: number;
  offset: number;
  downrange: number;
  estimate: number;
  aim: number;
  ideal: number;
  isp: number;
  push: number;
  qKpa: number;
  qAlpha: number;
  heatFrac: number;
  gAxial: number;
  damage: number;
  loadPdf: number;
  strengthPdf: number;
  hazard: number;
  survival: number;
  failure: number;
  etaEst: number;
  naiveEst: number;
  sysRel: number;
  idealRel: number;
  resMag: number;
  persistCnt: number;
  tpr: number;
  fpr: number;
};

export type Knobs = {
  dt: number;
  thrust: number;
  tau: number;
  ask: number;
  kp: number;
  ki: number;
  kd: number;
  perturb: number;
  unstable: number;
  coupling: number;
  extraThrust: number;
  yaw: number;
  pitch: number;
  tumble: number;
  rate: number;
  inertia: number;
  gimbal: number;
  margin: number;
  slosh: number;
  lift: number;
  lean: number;
  wind: number;
  trust: number;
  kick: number;
  hold: number;
  care: number;
  spend: number;
  cone: number;
  floor: number;
  pass: number;
  region: number;
  gust: number;
  fuel: number;
  noise: number;
  schedule: number;
  twist: number;
  // Step scene: 0 = explicit Euler, 1 = semi-implicit Euler.
  method: number;
  // Spring scene: initial height and rate at t = 0.
  x0: number;
  v0: number;
  // Engine scene: 0 = step at need time, 1 = ask one τ early (lead the lag).
  lead: number;
  // Miss scene: 0 = fuel budget miss, 1 = low-ceiling INFEASIBLE.
  cause: number;
  // The propellant. Mass ratio, specific impulse (s), nozzle expansion,
  // first-stage propellant share, structure fraction, and throttle.
  ratio: number;
  isp: number;
  expand: number;
  split: number;
  structure: number;
  throttle: number;
  // The frequency. Proportional gain, derivative gain, pure delay (s),
  // sample-and-hold period (s), bend frequency (rad/s), notch on or off.
  gain: number;
  damp: number;
  lag: number;
  sample: number;
  bend: number;
  notch: number;
  // The loads. Climb acceleration (m/s²), Max-Q throttle bucket, crosswind (m/s),
  // gust on or off, entry speed (m/s), and heat-shield capacity.
  climbAcc: number;
  qBucket: number;
  relWind: number;
  relGust: number;
  entrySpeed: number;
  shieldCap: number;
  // The fatigue. Cyclic stress (MPa), Basquin slope, hard-flight count,
  // hard-flight stress (MPa), load scatter (MPa), and factor of safety.
  relStress: number;
  snSlope: number;
  hardCount: number;
  hardStress: number;
  relScatter: number;
  relFS: number;
  // The Weibull. Shape β, scale η (flights), and the right-censor cutoff.
  weibBeta: number;
  weibEta: number;
  censorAt: number;
  // The systems. Series part reliability and chain length, parallel branch
  // count and common-cause β, octaweb k and single-engine reliability.
  partRel: number;
  chainLen: number;
  redCount: number;
  ccfBeta: number;
  kReq: number;
  engRel: number;
  // The diagnostics. Thrust-drop fraction, residual gate (m/s²), ROC
  // separation (σ), active gate τ (σ), and persistence sample count.
  diagDrop: number;
  diagGate: number;
  rocSep: number;
  rocTau: number;
  persistN: number;
};

export const KNOBS: Knobs = {
  dt: 0.4,
  thrust: 40,
  tau: 0.35,
  ask: 90,
  extraThrust: 15,
  kp: 12,
  ki: 8,
  kd: 15,
  perturb: 0.35,
  unstable: 1.5,
  coupling: 0.35,
  yaw: 90,
  pitch: 90,
  tumble: 180,
  rate: 45,
  inertia: 1,
  gimbal: 8,
  margin: 0.6,
  slosh: 16,
  lift: 40,
  lean: 15,
  wind: 8,
  trust: 2,
  kick: 90,
  hold: 6,
  care: 1,
  spend: 1,
  cone: 15,
  floor: 12,
  pass: 3,
  region: 3,
  gust: 6,
  fuel: 0.4,
  noise: 12,
  schedule: 1,
  twist: 10,
  method: 0,
  x0: 1,
  v0: 0,
  lead: 0,
  cause: 0,
  ratio: 4,
  isp: 300,
  expand: 16,
  split: 0.75,
  structure: 0.08,
  throttle: 1,
  gain: 11.2,
  damp: 5.5,
  lag: 0,
  sample: 0.2,
  bend: 8,
  notch: 0,
  climbAcc: 22,
  qBucket: 0,
  relWind: 12,
  relGust: 0,
  entrySpeed: 90,
  shieldCap: 1,
  relStress: 140,
  snSlope: 4,
  hardCount: 2,
  hardStress: 160,
  relScatter: 12,
  relFS: 1.4,
  weibBeta: 2.6,
  weibEta: 18,
  censorAt: 14,
  partRel: 0.97,
  chainLen: 6,
  redCount: 2,
  ccfBeta: 0.08,
  kReq: 8,
  engRel: 0.97,
  diagDrop: 0.35,
  diagGate: 1.2,
  rocSep: 2.4,
  rocTau: 1.5,
  persistN: 3,
};

// Undamped spring. Mass 1 kg, stiffness 1 N/m, so one swing takes 2π seconds.
// Default release from rest 1 m above rest: height = cos(t), rate = -sin(t).
// General start (x0, v0): height = x0 cos(t) + v0 sin(t).
export const SPRING_M = 1;
export const SPRING_K = 1;

export const G = 9.81;
export const DRY = 1.5;
export const FUEL = 1.5;
export const BURN = 4;
export const LIMIT = 50;
export const ASK_AT = 0.4;


export type KnobKey =
  | "dt"
  | "thrust"
  | "tau"
  | "ask"
  | "kp"
  | "ki"
  | "kd"
  | "perturb"
  | "unstable"
  | "coupling"
  | "extraThrust"
  | "yaw"
  | "pitch"
  | "tumble"
  | "rate"
  | "inertia"
  | "gimbal"
  | "margin"
  | "slosh"
  | "lift"
  | "lean"
  | "wind"
  | "trust"
  | "kick"
  | "hold"
  | "care"
  | "spend"
  | "cone"
  | "floor"
  | "pass"
  | "region"
  | "gust"
  | "fuel"
  | "noise"
  | "schedule"
  | "twist"
  | "method"
  | "x0"
  | "v0"
  | "lead"
  | "cause"
  | "ratio"
  | "isp"
  | "expand"
  | "split"
  | "structure"
  | "throttle"
  | "gain"
  | "damp"
  | "lag"
  | "sample"
  | "bend"
  | "notch"
  | "climbAcc"
  | "qBucket"
  | "relWind"
  | "relGust"
  | "entrySpeed"
  | "shieldCap"
  | "relStress"
  | "snSlope"
  | "hardCount"
  | "hardStress"
  | "relScatter"
  | "relFS"
  | "weibBeta"
  | "weibEta"
  | "censorAt"
  | "partRel"
  | "chainLen"
  | "redCount"
  | "ccfBeta"
  | "kReq"
  | "engRel"
  | "diagDrop"
  | "diagGate"
  | "rocSep"
  | "rocTau"
  | "persistN";

export const LIMITS: Record<KnobKey, { min: number; max: number }> = {
  dt: { min: 0.05, max: 0.5 },
  thrust: { min: 20, max: 80 },
  tau: { min: 0.05, max: 0.8 },
  ask: { min: 0, max: 120 },
  extraThrust: { min: 0, max: 35 },
  kp: { min: 4, max: 24 },
  ki: { min: 2, max: 16 },
  kd: { min: 4, max: 28 },
  perturb: { min: 0.08, max: 0.8 },
  // μ in the lesson ẍ = μ² x. Keep μ² under Kp/m so closed loop can land.
  unstable: { min: 0.8, max: 2.5 },
  coupling: { min: 0.1, max: 0.7 },
  yaw: { min: 30, max: 180 },
  pitch: { min: 30, max: 90 },
  tumble: { min: 90, max: 180 },
  rate: { min: 15, max: 120 },
  inertia: { min: 0.4, max: 4 },
  // turnGimbal: signed side-force command (N). Other scenes do not use this range.
  gimbal: { min: -25, max: 25 },
  twist: { min: -45, max: 45 },
  margin: { min: -1, max: 1.5 },
  slosh: { min: 4, max: 35 },
  // Below weight (~19.6 N on 2 kg) the ascent stays on the pad; keep that case reachable.
  lift: { min: 10, max: 70 },
  // Past θ* ≈ 66.9° vertical accel is ≤ 0 for T=50 N on 2 kg; keep that case on the slider.
  lean: { min: 0, max: 75 },
  wind: { min: 0, max: 25 },
  trust: { min: 0, max: 6 },
  noise: { min: 0, max: 20 },
  // Target downrange for closed-loop guidance (meters).
  kick: { min: 40, max: 160 },
  hold: { min: 2, max: 14 },
  schedule: { min: 0, max: 1 },
  care: { min: 0.05, max: 4 },
  spend: { min: 0.25, max: 4 },
  // Above ~35° the wall is wider than the path needs, so further opening does nothing.
  cone: { min: 8, max: 35 },
  // Below ~12 N the guidance command already sits above the floor, so those settings match.
  floor: { min: 12, max: 28 },
  pass: { min: 1, max: 5 },
  // Above ~6 N the first GuSTO trial tends to reject the same way; keep the interesting band.
  region: { min: 1, max: 6 },
  gust: { min: 0, max: 14 },
  // Near 0.7 kg arrival speed is already nearly gone; more fuel only sits unused.
  fuel: { min: 0.2, max: 0.75 },
  method: { min: 0, max: 1 },
  x0: { min: -1.5, max: 1.5 },
  v0: { min: -1.5, max: 1.5 },
  lead: { min: 0, max: 1 },
  cause: { min: 0, max: 1 },
  ratio: { min: 1.5, max: 8 },
  isp: { min: 200, max: 450 },
  expand: { min: 4, max: 80 },
  split: { min: 0.15, max: 0.9 },
  structure: { min: 0, max: 0.16 },
  throttle: { min: 0.25, max: 1 },
  // Kp below 5.625 (m μ²) and this hover runs away. 11.2 is 6 dB above that floor.
  gain: { min: 4, max: 36 },
  damp: { min: 0, max: 24 },
  lag: { min: 0, max: 0.8 },
  sample: { min: 0.02, max: 0.5 },
  bend: { min: 4, max: 18 },
  notch: { min: 0, max: 1 },
  climbAcc: { min: 10, max: 40 },
  qBucket: { min: 0, max: 1 },
  relWind: { min: 0, max: 30 },
  relGust: { min: 0, max: 1 },
  entrySpeed: { min: 40, max: 140 },
  shieldCap: { min: 0.5, max: 2 },
  relStress: { min: 80, max: 220 },
  snSlope: { min: 2.5, max: 6 },
  hardCount: { min: 0, max: 10 },
  hardStress: { min: 120, max: 200 },
  relScatter: { min: 5, max: 35 },
  relFS: { min: 1.1, max: 2 },
  weibBeta: { min: 0.6, max: 3.5 },
  weibEta: { min: 8, max: 30 },
  censorAt: { min: 6, max: 28 },
  partRel: { min: 0.85, max: 0.995 },
  chainLen: { min: 1, max: 20 },
  redCount: { min: 1, max: 5 },
  ccfBeta: { min: 0, max: 0.25 },
  kReq: { min: 6, max: 9 },
  engRel: { min: 0.85, max: 0.995 },
  diagDrop: { min: 0, max: 0.5 },
  diagGate: { min: 0.2, max: 6 },
  rocSep: { min: 0.8, max: 4 },
  rocTau: { min: 0.2, max: 4 },
  persistN: { min: 1, max: 8 },
};

export function clampNamed(key: KnobKey, value: number): number {
  const limit = LIMITS[key];
  return clamp(value, limit.min, limit.max);
}

export function clamp(value: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, value));
}

export function blank(t: number): Row {
  return {
    t,
    height: 0,
    rate: 0,
    stepped: 0,
    truth: 0,
    accel: 0,
    mass: 0,
    command: 0,
    actual: 0,
    reference: 0,
    pHeight: 0,
    iHeight: 0,
    dHeight: 0,
    nonlinear: 0,
    linear: 0,
    openHeight: 0,
    closedHeight: 0,
    measured: 0,
    hiddenMode: 0,
    continuous: 0,
    discrete: 0,
    thrust: 0,
    worldX: 0,
    worldZ: 0,
    pitch: 0,
    axisGap: 0,
    quatW: 0,
    quatZ: 0,
    angle: 0,
    spin: 0,
    side: 0,
    moment: 0,
    attack: 0,
    fill: 0,
    offset: 0,
    downrange: 0,
    estimate: 0,
    aim: 0,
    ideal: 0,
    isp: 0,
    push: 0,
    qKpa: 0,
    qAlpha: 0,
    heatFrac: 0,
    gAxial: 0,
    damage: 0,
    loadPdf: 0,
    strengthPdf: 0,
    hazard: 0,
    survival: 0,
    failure: 0,
    etaEst: 0,
    naiveEst: 0,
    sysRel: 0,
    idealRel: 0,
    resMag: 0,
    persistCnt: 0,
    tpr: 0,
    fpr: 0,
  };
}

export type BodyDraw = {
  height: number;
  truth: number;
  flame: number;
  yaw: number;
  tilt: number;
  gimbal: number;
  slosh: number;
  cp: number;
  fill: number;
  drift: number;
  aim: number;
  estimate: number;
};

export type PlotSeries = {
  name: string;
  column: Column;
  gold: boolean;
  points: [number, number][];
  axis: 0 | 1;
};

export type ColumnUnit =
  | "m"
  | "m/s"
  | "m/s2"
  | "kg"
  | "N"
  | "Nm"
  | "deg"
  | "deg/s"
  | "s"
  | "unitless"
  | "kPa"
  | "kPa·deg"
  | "g"
  | "%"
  | "MPa"
  | "%/MPa"
  | "1/flight"
  | "flights";

export type ReadoutLine = { name: string; text: string; column?: Column };

export type KnobControl = {
  key: KnobKey;
  label: string;
  value: number;
  min: number;
  max: number;
  step: number;
  show: string;
  aside?: string;
};

export type ChartMarker = { t: number; label: string; y?: number };
