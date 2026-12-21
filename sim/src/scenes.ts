// Rocket Dynamics. One clock per scene. Each scene has a claim, a knob you can drag, and chart columns.

import {
  loopRowAt,
  loopRowsFor,
  LOOP_HIDDEN_LAMBDA,
  LOOP_HOVER_KD,
  LOOP_HOVER_KP,
  LOOP_LIMIT,
  LOOP_M,
  LOOP_SAMPLE_DELAY_MARK,
  LOOP_T0,
} from "./loopPlant";
import { turnAt, turnBrief, turnDuration, turnRows, type TurnId, type TurnSample } from "./turnPlant";
import {
  ascentTw,
  ascentWeight,
  noseBreakEvenDeg,
  noseClimbAccel,
  noseSideAccel,
  vehicleAt,
  vehicleBrief,
  vehicleDuration,
  vehicleRows,
  type VehicleId,
  type VehicleSample,
} from "./vehiclePlant";
import {
  costGains,
  descentAt,
  descentBrief,
  descentDuration,
  descentRows,
  gustoInfo,
  missOutcome,
  MISS_HARD_CEILING,
  scvxPassInfo,
  TOUCH_SPEED,
  type DescentId,
  type DescentSample,
} from "./descentPlant";
import {
  eqBurnout,
  lossScore,
  nozzleFlow,
  propAt,
  propBrief,
  propDuration,
  propMarkers,
  propRows,
  stageScore,
  type PropellantId,
  type PropSample,
} from "./propellantPlant";
import {
  freqBode,
  freqBrief,
  freqRows,
  freqSampleAt,
  FREQ_TIME,
  type FreqId,
  type FreqSample,
} from "./frequencyPlant";
import {
  envInfo,
  interferencePf,
  maxQInfo,
  minerInfo,
  qAlphaInfo,
  reliabilityAt,
  reliabilityBrief,
  reliabilityDuration,
  reliabilityRows,
  snLifeFlights,
  type ReliabilityId,
  type ReliabilitySample,
} from "./reliabilityPlant";
import {
  censorEstimates,
  delayCountAt,
  delayInfo,
  hazardRegime,
  kOfNRel,
  parallelCcf,
  parallelIdeal,
  reliability2At,
  reliability2Brief,
  reliability2Duration,
  reliability2Rows,
  rocMetrics,
  seriesRel,
  weibB10,
  weibullHazard,
  type Reliability2Id,
  type Reliability2Sample,
} from "./reliabilityPlant2";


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
const SPRING_M = 1;
const SPRING_K = 1;

const G = 9.81;
const DRY = 1.5;
const FUEL = 1.5;
const BURN = 4;
const LIMIT = 50;
const ASK_AT = 0.4;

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

const LIMITS: Record<KnobKey, { min: number; max: number }> = {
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

export const SCENES: {
  id: SceneId;
  name: string;
  title: string;
  lede: string;
  opener: string;
  live: Column[];
  askable: Column[];
  chartTitle: string;
  visual: string;
}[] = [
  {
    id: "state",
    name: "The spring",
    title: "The spring",
    lede: "A mass hangs from a spring with no friction damper, so only the spring force acts, and the same start height with two rates leaves two ways.",
    opener: "Height and rate together are the state, so drag the mass to set the start height or use the Rate knob, and you can ask about a symbol or give a time.",
    live: ["height", "rate"],
    askable: ["height", "rate", "accel"],
    chartTitle: "Rate against height",
    visual: "Drag the mass to set start height x0. The Rate knob sets start rate v0. The phase loop is that pair, with a bright white dot at the current state.",
  },
  {
    id: "step",
    name: "The step",
    title: "The step",
    lede: "Explicit Euler holds the old height and rate for a whole Δt, then jumps. That freezes a stale force, so mechanical energy grows and the blue orbit spirals out. Semi-implicit updates the rate first, then the height, and stays closer to the wire box.",
    opener: "The gold mass is the stepped height and the wire box is the true height, so you can ask what a symbol means or set a step.",
    live: ["stepped", "truth"],
    askable: ["stepped", "truth", "height", "rate"],
    chartTitle: "Phase orbit: true and stepped",
    visual: "Phase: gold is the numerical orbit, pale is the true ellipse. Explicit Euler spirals out as energy grows. Semi-implicit stays nearer the wire box.",
  },
  {
    id: "mass",
    name: "The burn",
    title: "The burn",
    lede: "Thrust stays on while the tank empties, and at four seconds the tank is empty so the thrust stops, while height and rate come from integrating that acceleration.",
    opener: "Height and rate are the state, thrust is an input until the tank is empty, and you can ask what a symbol means or set a thrust.",
    live: ["accel", "rate"],
    askable: ["height", "rate", "accel", "mass", "actual"],
    chartTitle: "Acceleration and rate",
    visual: "The cutaway tank drains as the burn runs. The amber column is empty at 4 s, and the flame cuts out with it.",
  },
  {
    id: "engine",
    name: "The engine",
    title: "The engine",
    lede: "The pale line is the command and the blue line is the thrust the engine makes, capped at 50 N, and Lead asks one τ early so the actual thrust is closer when you need it.",
    opener: "The command is an input and Lead asks early so the lagging engine is nearer the need, while height and rate follow the actual thrust on a 2.5 kg vehicle.",
    live: ["actual", "command"],
    askable: ["actual", "command", "height", "rate", "accel"],
    chartTitle: "Command and actual",
    visual: "The pale command tick jumps on the force bar. The sky-blue piston lags by τ and stops at the 50 N pad. Lead moves the command step one τ early.",
  },
  {
    id: "loopOpen",
    name: "Open loop",
    title: "Open loop",
    lede: "The planner picks a thrust schedule and the rocket follows it. The command stays on that schedule, so a fixed extra thrust after one second lets the rocket drift above the target.",
    opener: "Reference height is the target and height is what the fixed thrust produces, so drag the rocket to change the extra thrust.",
    live: ["reference", "height"],
    askable: ["reference", "height", "rate", "thrust"],
    chartTitle: "Reference and height",
    visual: "The reference is the desired height. Thrust follows the schedule alone, so a small extra push keeps accumulating motion.",
  },
  {
    id: "loopError",
    name: "Three reactions to an error",
    title: "Three reactions to an error",
    lede: "The target steps at two seconds, P, I, and D each fly alone while PID flies all three together, and I alone can run far so it sits on its own axis.",
    opener: "P, D, and PID share the left axis and I is on the right, so drag a lane rocket to change Kp.",
    live: ["pHeight", "dHeight", "closedHeight", "iHeight"],
    askable: ["reference", "pHeight", "iHeight", "dHeight", "closedHeight", "height", "rate", "thrust"],
    chartTitle: "P, D, PID, and I",
    visual: "Three lane rockets chase one target bar: pale P, amber D, sky-blue PID. The far-right tick is I alone.",
  },
  {
    id: "loopEquil",
    name: "Equilibrium and linearization",
    title: "Equilibrium and linearization",
    lede: "Near hover, the same closed-loop law is shown twice: the full thrust-height relation and the linearized one. For a small starting offset they stay on top of each other.",
    opener: "Nonlinear is the real plant and linear is the small-signal model, so drag the rocket to change the starting offset.",
    live: ["nonlinear", "linear"],
    askable: ["nonlinear", "linear", "height", "rate", "thrust"],
    chartTitle: "Nonlinear and linear",
    visual: "The nonlinear trace uses the full thrust law. The linear trace uses the local small-signal model near hover.",
  },
  {
    id: "loopHover",
    name: "Hover that is unstable and still lands",
    title: "Hover that is unstable and still lands",
    lede: "Open loop has a wrong-sign term, so height runs away from equilibrium. With feedback on height, the same plant follows a landing profile and settles on the pad.",
    opener: "Open loop runs away from the hover and closed loop follows the landing down to the pad, so drag a lane rocket to raise the open-loop growth μ.",
    live: ["openHeight", "closedHeight"],
    askable: ["reference", "openHeight", "closedHeight", "height", "rate", "thrust"],
    chartTitle: "Open loop and closed loop",
    visual: "The pale open-loop rocket runs away and tints red at the frame edge. The sky-blue closed-loop rocket settles on the pad.",
  },
  {
    id: "loopMode",
    name: "A mode the loop misses",
    title: "A mode the loop misses",
    lede: "Height is what you measure, and a hidden flexible mode can grow on its own while feedback acts on that height.",
    opener: "Measured height is what the loop sees and the hidden mode is internal, so drag the bending rocket to change how strongly the mode pushes on the motion.",
    live: ["measured", "hiddenMode"],
    askable: ["reference", "measured", "hiddenMode", "height", "rate", "thrust"],
    chartTitle: "Measured and hidden mode",
    visual: "The segmented spine bows with the hidden mode. The height marker stays on measured height while the flex tint runs from sky-blue to red.",
  },
  {
    id: "loopSample",
    name: "Sample time and delay",
    title: "Sample time and delay",
    lede: "Continuous feedback updates every instant, while discrete feedback holds the thrust between samples and delay uses an old height reading, so the same gains land differently.",
    opener: "Continuous is the ideal loop and discrete uses a sample time and a delay, so drag a lane rocket to change how old the delayed height reading is.",
    live: ["continuous", "discrete"],
    askable: ["reference", "continuous", "discrete", "height", "rate", "command", "actual"],
    chartTitle: "Continuous and discrete",
    visual: "The pale continuous rocket updates every instant. The sky-blue discrete rocket holds thrust, and its base LED flashes white on each sample.",
  },
  {
    id: "freqMargin",
    name: "The margins",
    title: "The margins",
    lede: "Phase margin is how many degrees of extra lag this hover can take at the gain crossover before it rings, and gain margin is how far Kp sits above the gain that just holds.",
    opener: "The mark is the gain crossover, where the magnitude crosses 0 dB, and dragging the rocket adds delay while the clock keeps playing the hover.",
    live: ["height"],
    askable: ["height", "rate"],
    chartTitle: "Open-loop Bode",
    visual: "Frequency on the horizontal axis, not time. A click on the chart does not move the clock. Magnitude is decibels, phase is degrees, and the mark is the gain crossover.",
  },
  {
    id: "freqDelay",
    name: "Delay",
    title: "Delay",
    lede: "A delay of τ seconds subtracts ωτ radians of phase, and a sample-and-hold subtracts about half of that, ωT/2, while also trimming the magnitude by a sinc.",
    opener: "Delay and sample time are different lags, so dragging the rocket changes the sample time while the gains stay the ones from The margins.",
    live: ["height"],
    askable: ["height", "rate"],
    chartTitle: "Delay and hold",
    visual: "The phase curve falls by ωτ from the delay and by about ωT/2 from the hold. The rocket plays that same loop.",
  },
  {
    id: "freqNotch",
    name: "The notch",
    title: "The notch",
    lede: "A bend rings at one frequency, so it is a peak on the Bode plot, and a notch tuned to 8 rad/s takes that peak out, which is a different thing from the hidden mode in The loop that grew with no frequency of its own.",
    opener: "With the notch off the peak is near +10 dB and the height grows, and turning the notch on settles the hover until the bend is dragged off 8 rad/s and the peak comes back.",
    live: ["height"],
    askable: ["height", "rate"],
    chartTitle: "Bend and notch",
    visual: "The spine rings at the bend frequency. Notch on at 8 rad/s straightens it. Dragging the bend off 8 brings the whip back.",
  },
  {
    id: "turnFrames",
    name: "Frames",
    title: "Frames",
    lede: "The gold arrow is fixed to the rocket, and the pale arrow is that same direction drawn in the world, so its two components change as the rocket yaws.",
    opener: "The body arrow stays fixed on the rocket, worldX and worldZ are that arrow in the world, and dragging the rocket changes how far it yaws.",
    live: ["worldX", "worldZ"],
    askable: ["worldX", "worldZ"],
    chartTitle: "World components",
    visual: "The gold arrow stays on the body. The pale arrow stays on the world axis. Yaw turns one relative to the other.",
  },
  {
    id: "turnLock",
    name: "Gimbal lock",
    title: "Gimbal lock",
    lede: "Pitch tips the nose up from the horizon. At 90 degrees the nose lies on the vertical yaw axis, so a roll about the nose is the same turn as a yaw.",
    opener: "Pitch is how far the nose has risen and the gap is the angle left between the nose and the vertical axis, so drag the gimbal rings to change the final pitch.",
    live: ["pitch", "axisGap"],
    askable: ["pitch", "axisGap"],
    chartTitle: "Pitch and axis gap",
    visual: "Yaw, pitch, and roll rings hold a miniature rocket. Near 90° pitch the yaw and roll rings collapse into one plane and flash red.",
  },
  {
    id: "turnQuat",
    name: "Quaternions",
    title: "Quaternions",
    lede: "The same pitch, carried past vertical, stays a smooth pair of numbers. The cosine and sine of half the angle keep their roles and stay finite when the nose crosses the yaw axis.",
    opener: "quatW and quatZ are one rotation about the pitch axis. Drag the miniature rocket to change how far past vertical the nose goes.",
    live: ["quatW", "quatZ"],
    askable: ["quatW", "quatZ", "pitch"],
    chartTitle: "Quaternion components",
    visual: "The miniature rocket sweeps past vertical. The unit-circle dot is (qw, qz) = (cos(θ/2), sin(θ/2)), with no hinge collapse.",
  },
  {
    id: "turnSpin",
    name: "Spin",
    title: "Spin",
    lede: "Torque is zero, so the spin rate stays put and the angle is that rate times time. The stripe on the body walks around at a steady pace.",
    opener: "Spin is the rate and the angle is how far that rate has carried the body, so drag the rocket to change the rate.",
    live: ["angle", "spin"],
    askable: ["angle", "spin"],
    chartTitle: "Angle and spin",
    visual: "The rocket yaws at a constant rate. The angle on the chart is a straight ramp.",
  },
  {
    id: "turnInertia",
    name: "Inertia and torque",
    title: "Inertia and torque",
    lede: "A steady torque makes the spin rate climb in a straight line. More inertia, same torque, and the line is shallower.",
    opener: "The torque is fixed at 2 N·m, so drag the rocket to change the inertia and watch the spin climb more slowly.",
    live: ["angle", "spin"],
    askable: ["angle", "spin", "moment"],
    chartTitle: "Angle and spin",
    visual: "The rocket speeds up as it turns. A larger inertia reaches the same angle later.",
  },
  {
    id: "turnGimbal",
    name: "Gimbal and allocation",
    title: "Gimbal and allocation",
    lede: "Two engines share side-force and moment commands through an allocation matrix. Each gimbal is signed and clipped to ±15°. When the solve hits a limit, the delivered force and moment fall short of the ask.",
    opener: "Side force and moment are what the allocated gimbals deliver. Drag a nozzle bell to change the side-force command.",
    live: ["side", "moment"],
    askable: ["side", "moment", "pitch", "angle"],
    chartTitle: "Side force and moment",
    visual: "Left bell is δ₁ and right bell is δ₂. Each plume follows its bell. The ±15° stops flash when that actuator saturates.",
  },
  {
    id: "turnAir",
    name: "Air and center of pressure",
    title: "Air and center of pressure",
    lede: "Air pushes at the center of pressure. When that point sits behind the center of mass, the moment turns the nose back toward the wind.",
    opener: "Positive margin means the center of pressure is behind the center of mass. Drag the rocket to move that margin.",
    live: ["attack", "moment"],
    askable: ["attack", "moment"],
    chartTitle: "Angle and moment",
    visual: "The gold mark is the center of mass. The pale blue mark is the center of pressure. The rocket's tilt is the angle of attack.",
  },
  {
    id: "turnSlosh",
    name: "Tank that drains and sloshes",
    title: "Tank that drains and sloshes",
    lede: "The tank empties from the bottom while the fuel still in it swings. That swing shifts the center of mass sideways, and the shift shrinks as the fuel runs out.",
    opener: "Fill is the fuel still aboard and offset is how far the swinging fuel has moved the center of mass, so drag the rocket to change the swing.",
    live: ["fill", "offset"],
    askable: ["fill", "offset"],
    chartTitle: "Fuel and offset",
    visual: "The gold slug is the fuel that is still free to swing. It rides up the tank as the propellant burns, and its sideways travel moves the center of mass.",
  },
  {
    id: "vehAscent",
    name: "Ascent",
    title: "Ascent",
    lede: "Mass is 2 kg, so weight is 19.6 N, and thrust above that weight lifts off while thrust at or below it stays on the pad, which is what T/W is measuring.",
    opener: "Height and rate come from one thrust on a fixed mass, and T/W above 1 is what lifts the vehicle off the pad, so drag the rocket to change the thrust.",
    live: ["height", "rate"],
    askable: ["height", "rate", "accel", "thrust"],
    chartTitle: "Height and rate",
    visual: "The flame is the thrust. T/W above 1 climbs; T/W at or below 1 stays on the pad.",
  },
  {
    id: "vehNose",
    name: "Thrust along the nose",
    title: "Thrust along the nose",
    lede: "Thrust points along the nose, so cosine fights weight and sine goes downrange, and at about 66.9° the climb acceleration hits zero and the vehicle stays on the pad.",
    opener: "Gold is thrust along the nose and the pale arrows are the vertical and side shares, so drag the rocket to change the tilt.",
    live: ["height", "downrange"],
    askable: ["height", "downrange", "rate", "pitch"],
    chartTitle: "Height and downrange",
    visual: "Thrust along the nose splits into climb and downrange. Past the break-even tilt the pad holds.",
  },
  {
    id: "vehWind",
    name: "Wind",
    title: "Wind",
    lede: "The nose stays vertical, so the angle of attack is arctan(W/v), 90° at liftoff and then falling as climb speed grows, and a teaching side load also drifts the vehicle downrange.",
    opener: "Attack is the air angle on the nose and drift is the teaching side load, so drag the rocket to change the wind.",
    live: ["attack", "downrange"],
    askable: ["rate", "attack", "height", "downrange"],
    chartTitle: "Attack and downrange",
    visual: "Pale wind arrow. Attack starts near 90° and falls. Downrange grows from the side load.",
  },
  {
    id: "vehEstimate",
    name: "Sensors and an estimate",
    title: "Sensors and an estimate",
    lede: "A fixed-gain filter predicts height from thrust and then pulls toward the sensor, so a high gain follows the sensor wave and a low gain stays with the prediction.",
    opener: "The rocket is the true height and the pale mark is the estimate, so drag the rocket to change the gain.",
    live: ["measured", "estimate"],
    askable: ["height", "estimate", "measured", "rate"],
    chartTitle: "Sensor error and estimate error",
    visual: "Chart values are errors from truth. Raise Noise to grow the wave. Gain 0 trusts only the model.",
  },
  {
    id: "vehGuide",
    name: "Guidance",
    title: "Guidance",
    lede: "Closed-loop guidance aims the nose at a ground target from a filtered estimate of downrange and height. The body follows that command, and the path bends as the nose tips.",
    opener: "Downrange and height are the flown path, so drag the rocket to change the target downrange.",
    live: ["downrange", "height"],
    askable: ["downrange", "height", "aim", "pitch", "estimate"],
    chartTitle: "Downrange and height",
    visual: "The pale arrow is the live pitch command toward the target. Estimate is the filtered downrange used for aiming.",
  },
  {
    id: "vehAuto",
    name: "Autopilot as mass and air change",
    title: "Autopilot as mass and air change",
    lede: "The autopilot pitches toward a command while mass falls and air stiffness grows with speed squared. Schedule scales the gain with mass so the twist stays matched to inertia. Fixed holds one K the whole burn.",
    opener: "Pitch is the nose angle and the gain used is the live K, so drag the rocket to change the base gain.",
    live: ["pitch", "estimate"],
    askable: ["pitch", "estimate", "mass", "rate", "measured", "aim", "height"],
    chartTitle: "Pitch and gain used",
    visual: "Estimate is the live gain K. Measured is air stiffness κ = c v². Rate is speed.",
  },
  {
    id: "desCost",
    name: "A cost that makes a gain",
    title: "A cost that makes a gain",
    lede: "The weight on height chooses the gain, so a heavier weight checks the fall sooner and peaks the thrust later and higher, and because the cost has no ground in it the path can pass through the pad.",
    opener: "Height is the state and thrust is what the gain asks for, floored at zero, so drag the rocket to change the weight on height.",
    live: ["height", "thrust"],
    askable: ["height", "thrust", "rate", "command"],
    chartTitle: "Height and thrust",
    visual: "The rocket falls toward the pad. A heavier weight on height brakes sooner. Thrust can sit at zero until the demand rises.",
  },
  {
    id: "desPath",
    name: "A path under constraints",
    title: "A path under constraints",
    lede: "Thrust stays between 6 N and 55 N, and the vehicle has to remain inside a cone that opens from the pad. A tight cone puts the path on the wall.",
    opener: "Downrange is the path and the pale wall is the cone limit, so drag the rocket to change the cone.",
    live: ["downrange", "reference"],
    askable: ["height", "downrange", "reference", "thrust", "rate"],
    chartTitle: "Downrange and cone wall",
    visual: "Downrange is the vehicle. The pale wall is |x| = z tan θ. Outside that wall is a cone violation.",
  },
  {
    id: "desLoss",
    name: "Lossless convexification",
    title: "Lossless convexification",
    lede: "Allowed thrust is a ring, with a hole of pushes that are too small. The landing charges for a slack at least as large as the inner rim, and the thrust you see stays on that charge.",
    opener: "Thrust is the push that flies and command is the push the guidance asked for before the floor, so drag the rocket to raise the floor.",
    live: ["thrust", "command"],
    askable: ["thrust", "command", "reference", "height", "rate", "downrange"],
    chartTitle: "Thrust and command",
    visual: "Thrust is flown (|T| = σ). Command is the uncapped ask. The ceiling is 55 N.",
  },
  {
    id: "desScvx",
    name: "Successive convexification",
    title: "Successive convexification",
    lede: "Each pass flies the current thrust, solves a pad-aiming subproblem, limits the step with a trust region, and may add virtual slack, so early passes miss the pad and later ones close in.",
    opener: "Height is this pass and the dashed line is the pass before it, so drag the rocket to change the pass.",
    live: ["height", "reference"],
    askable: ["height", "reference", "downrange", "thrust", "rate"],
    chartTitle: "This pass and the one before",
    visual: "The rocket flies the pass you picked. Early passes fall through the pad. The aside shows end error, trust radius, and whether the next step was accepted.",
  },
  {
    id: "desGusto",
    name: "GuSTO",
    title: "GuSTO",
    lede: "GuSTO iterates with a hard trust region and a merit test. A modest Δ improves the fall. A huge Δ trusts a bad local model and can overshoot or be rejected.",
    opener: "Height is after the GuSTO iterations and the dashed line is the weak first push, so drag the rocket to change the starting trust region.",
    live: ["height", "reference"],
    askable: ["height", "reference", "downrange", "thrust"],
    chartTitle: "Corrected path and the first push",
    visual: "The rocket flies the accepted iterates. The aside shows end error, final Δ, and accept/reject counts.",
  },
  {
    id: "desReplan",
    name: "Replanning",
    title: "Replanning",
    lede: "A gust changes the sideways speed and guidance recomputes from the state you have now, inside a thrust ceiling and a glide cone, so a modest gust recovers and a large one saturates the limits and misses.",
    opener: "Downrange is the live plan and the dashed line is the plan from before the gust, so drag the rocket to change the gust.",
    live: ["downrange", "reference"],
    askable: ["downrange", "reference", "height", "rate", "thrust"],
    chartTitle: "New plan and the old one",
    visual: "Gust at 2.2 s. Thrust ≤ 40 N, cone 12° from vertical. Large gusts can miss the pad.",
  },
  {
    id: "desMiss",
    name: "Runs that do not land",
    title: "Runs that do not land",
    lede: "A soft landing needs |rate| ≤ 0.5 m/s at the pad, and fuel-out or a ceiling that is too low both miss, which is what the Cause knob switches.",
    opener: "Status is soft, miss, or INFEASIBLE. Drag the cutaway rocket to change the fuel, or flip Cause to a hard ceiling.",
    live: ["height", "rate"],
    askable: ["height", "rate", "thrust"],
    chartTitle: "Height and rate",
    visual: "The tank drains as the descent burns. Fuel-out or a low ceiling leaves a hard arrival, and the pad ring flashes red.",
  },
  {
    id: "propEq",
    name: "The rocket equation",
    title: "The rocket equation",
    lede: "Gravity is off and there is no air, so the final speed is the exhaust speed times the log of the mass ratio, and dragging the rocket sets that ratio while the Isp knob sets the exhaust speed.",
    opener: "The traces are speed and acceleration, and at the default ratio of 4 the tank goes from 4000 kg to 1000 kg in 10 s.",
    live: ["rate", "accel"],
    askable: ["rate", "accel", "mass", "height"],
    chartTitle: "Speed and acceleration",
    visual: "The tank stretches with mass ratio. The amber column drains over the 10 s burn. Ratio 4 and Isp 300 s finish at 4078 m/s.",
  },
  {
    id: "propNozzle",
    name: "The nozzle",
    title: "The nozzle",
    lede: "Thrust is the momentum of the exhaust plus the pressure push on the bell. Drag sets how wide the bell is. The rocket climbs from the pad to 60 km on a clock, so the air thins under it.",
    opener: "Isp and the pressure term. Expansion 16 gives 295 s at sea level and 326 s in vacuum.",
    live: ["isp", "push"],
    askable: ["isp", "push", "height", "thrust"],
    chartTitle: "Isp and the pressure term",
    visual: "The matched altitude, where exit pressure equals the air, is 4.2 km at expansion 16. A wide bell is negative at the pad. Once exit pressure drops below 0.4 of the air, the plume separates and this ideal term stops being the real thrust.",
  },
  {
    id: "propStage",
    name: "Two stages",
    title: "Two stages",
    lede: "The same propellant, split across two stages, drops the empty lower structure. The pale vehicle keeps that structure. Drag sets how much propellant rides in the first stage.",
    opener: "Staged speed and the single-stage speed. The two traces match until the drop, then the upper stage pulls ahead.",
    live: ["rate", "ideal"],
    askable: ["rate", "ideal", "mass"],
    chartTitle: "Staged speed and one stage",
    visual: "Split 0.75 and structure 0.08: the burns are 2865 m/s and 2948 m/s, total 5814 m/s. One stage ends at 5211 m/s. Structure 0 makes both end at 6464 m/s.",
  },
  {
    id: "propLoss",
    name: "Gravity loss",
    title: "Gravity loss",
    lede: "Flying straight up, gravity takes the free-space speed down by g times the length of the burn. A lower throttle burns longer, so gravity takes more. The picture is a log of altitude, so the pad stays in the frame. The readout is the true height.",
    opener: "The traces are speed and the ideal free-space Δv, full thrust finishes the burn at 2996 m/s, and the clock runs 240 s so the chart is the way through a burn that long.",
    live: ["rate", "ideal"],
    askable: ["rate", "ideal", "height", "mass", "thrust"],
    chartTitle: "Speed and ideal Δv",
    visual: "Full thrust, 80 kN, burns 110 s and loses 1082 m/s. Half thrust loses 2165 m/s and finishes at 1914 m/s. Quarter thrust is under the starting weight and is still on the pad at 240 s.",
  },
  {
    id: "loadMaxQ",
    name: "Dynamic pressure and Max\u2011Q",
    title: "Dynamic pressure and Max\u2011Q",
    lede: "Dynamic pressure is half the air density times speed squared, so it rises as the rocket speeds up and then falls as the air thins, and the peak of that product is Max-Q.",
    opener: "The sky-blue trace is q and the pale dashed line is 35 kPa, so drag the rocket to change the climb acceleration or turn the throttle bucket on through Max-Q.",
    live: ["qKpa", "reference"],
    askable: ["qKpa", "reference", "height", "rate"],
    chartTitle: "Dynamic pressure (kPa)",
    visual: "Density streaks thin as the rocket climbs. The bow shell grows and warms with q, then shrinks and cools when the bucket cuts thrust from 25 s to 48 s.",
  },
  {
    id: "loadQAlpha",
    name: "Angle of attack and q·α",
    title: "Angle of attack and q·α",
    lede: "A crosswind tilts the air relative to the nose, and the bending load is dynamic pressure times that angle of attack, so the same wind hurts more when q is high.",
    opener: "The sky-blue trace is q·α and the pale dashed line is 90 kPa·deg, so drag the rocket to change the crosswind or turn the gust on.",
    live: ["qAlpha", "reference"],
    askable: ["qAlpha", "reference", "attack", "qKpa"],
    chartTitle: "Bending load q·α (kPa·deg)",
    visual: "The rocket leans into the crosswind arrow. The skirt collar thickens with q·α. A gust at 40 s lifts q·α near the q peak and turns the arrow amber.",
  },
  {
    id: "loadEnv",
    name: "Heat shield and load limits",
    title: "Heat shield and load limits",
    lede: "Entry dumps speed into the air, so axial g follows density times speed squared while heat follows the square root of density times speed cubed, and the shield has a heat budget of 1.",
    opener: "The sky-blue trace is heat fraction and the amber trace is axial g, so drag the rocket to change entry speed or lower the shield capacity.",
    live: ["heatFrac", "gAxial"],
    askable: ["heatFrac", "gAxial", "height", "rate"],
    chartTitle: "Heat fraction and axial load",
    visual: "Air streaks race up past the falling rocket. The aft shield heats from steel to amber to red, and the waist collar thickens with axial g.",
  },
  {
    id: "fatSN",
    name: "Stress and cycles to failure",
    title: "Stress and cycles to failure",
    lede: "A part that survives one flight can still fail after many, and Basquin's law says the flights to failure fall as a power of the cyclic stress.",
    opener: "The sky-blue trace is life consumed and the pale dashed line is the 140 MPa baseline, so drag the specimen to change the flight peak stress.",
    live: ["damage", "reference"],
    askable: ["damage", "reference"],
    chartTitle: "Life consumed vs baseline (%)",
    visual: "A dogbone coupon stretches in the jaws. The edge crack grows with life consumed. Raising stress from 140 MPa to 180 MPa with slope 4 uses life about 2.7 times faster.",
  },
  {
    id: "fatMiner",
    name: "Miner's rule across mixed flights",
    title: "Miner's rule across mixed flights",
    lede: "Miner adds each flight as one over the life at that flight's stress, so a hard landing spends several nominal flights of life in one step.",
    opener: "The sky-blue staircase is cumulative damage D and the pale dashed line is the all-nominal baseline, so drag the specimen to change how many hard landings sit in the 20-flight history.",
    live: ["damage", "reference"],
    askable: ["damage", "reference"],
    chartTitle: "Cumulative Miner damage (D)",
    visual: "The coupon crack grows as the 20-flight strip lights. Hard landings are the tall amber bars. Failure is D = 1, and the coupon snaps.",
  },
  {
    id: "fatMargin",
    name: "Factor of safety and scatter",
    title: "Factor of safety and scatter",
    lede: "A factor of safety puts the mean strength above the mean load, and failure still happens in the overlap where a high load meets a weak part.",
    opener: "The sky-blue bell is the load and the amber bell is the strength, so drag the rack to widen the load scatter or raise the factor of safety.",
    live: ["loadPdf", "strengthPdf"],
    askable: ["loadPdf", "strengthPdf"],
    chartTitle: "Load vs strength distributions",
    visual: "Twenty-four amber rods sit on a 50 to 250 MPa rack. The sky-blue load zone widens with scatter. Rods inside the high load tail turn red and split. The failure bar is P(fail).",
  },
  {
    id: "weibHazard",
    name: "The hazard rate and shape β",
    title: "The hazard rate and shape β",
    lede: "The hazard rate is the chance a still-flying booster fails on the next flight, and the Weibull shape β decides whether that chance falls, stays flat, or climbs with age.",
    opener: "The sky-blue trace is h(t) and the pale dashed line is the memoryless β = 1 baseline 1/η, so drag the rack to change the shape β or raise the scale η.",
    live: ["hazard", "reference"],
    askable: ["hazard", "reference"],
    chartTitle: "Hazard rate h(t) (1/flight)",
    visual: "Twenty miniature boosters sit in a 2×10 rack. Each unit stays sky-blue until its Weibull life, then turns red and drops into the bay. Raising β past 1 makes late failures bunch up.",
  },
  {
    id: "weibSurvival",
    name: "Survival curve and B10 life",
    title: "Survival curve and B10 life",
    lede: "Survival R(t) is the share of the fleet still flying after t flights, and B10 is the flight count at which 10% have already failed.",
    opener: "The sky-blue trace is survival R and the amber trace is failed F, so drag the rack to change the shape β or raise the scale η.",
    live: ["survival", "failure"],
    askable: ["survival", "failure"],
    chartTitle: "Survival R(t) and failed F(t) (%)",
    visual: "The same 20-unit rack counts surviving sky-blue tubes against failed red ones. The pale line at 90% is B10, about 5.16 flights at the default β = 1.8 and η = 18.",
  },
  {
    id: "weibCensor",
    name: "Right-censored fleets",
    title: "Right-censored fleets",
    lede: "A fleet inspection stops at a cutoff, so boosters still flying are right-censored, and a failed-only average throws those survivors away.",
    opener: "The sky-blue trace is the Weibull MLE η̂ and the amber trace is the failed-only mean, so drag the cutoff wall to change how far the fleet has flown.",
    live: ["etaEst", "naiveEst"],
    askable: ["etaEst", "naiveEst", "reference"],
    chartTitle: "MLE η̂ versus failed-only mean",
    visual: "Twenty lifetime bars run toward a red cutoff wall. Bars that end left of the wall cap with a red failure dot. Bars still active past the wall stay sky-blue and open-ended.",
  },
  {
    id: "sysSeries",
    name: "Series chains and weakest links",
    title: "Series chains and weakest links",
    lede: "A series chain works only while every part works, so the chain reliability is the part reliability raised to the number of parts.",
    opener: "The sky-blue trace is chain R and the pale dashed line is one part, so drag the chain to change the part reliability p or add parts with the n knob.",
    live: ["sysRel", "reference"],
    askable: ["sysRel", "reference"],
    chartTitle: "Series chain reliability (%)",
    visual: "Machined modules sit on a steel bus. One central block pulses amber and red, and every block downstream of that break goes dim, because one open part drops the chain.",
  },
  {
    id: "sysParallel",
    name: "Parallel redundancy and common cause",
    title: "Parallel redundancy and common cause",
    lede: "Parallel branches fail only when every lane fails, and a shared common-cause path can still take the whole group down together.",
    opener: "The sky-blue trace is reliability with common cause and the pale dashed line is the independent parallel ideal, so drag a lane to change the branch count or raise the CCF β.",
    live: ["sysRel", "reference"],
    askable: ["sysRel", "idealRel", "reference"],
    chartTitle: "Parallel reliability with common cause (%)",
    visual: "Stacked sky-blue lanes run between two bus bars. An amber power trunk along the top glows brighter as the common-cause β rises.",
  },
  {
    id: "sysKofN",
    name: "Engine-out: k-of-n voting",
    title: "Engine-out: k-of-n voting",
    lede: "A k-of-n cluster still flies when at least k of n engines run, so requiring fewer than all nine engines raises mission reliability.",
    opener: "The sky-blue trace is k-of-9 reliability and the pale dashed line is the all-nine requirement, so drag the octaweb to change k or lower the engine reliability p.",
    live: ["sysRel", "reference"],
    askable: ["sysRel", "reference"],
    chartTitle: "k-of-9 mission reliability (%)",
    visual: "Nine Rao bells face the viewer, eight around one center. The 9 − k outer bells glow amber or red as tolerated failures, and the remaining k bells stay sky-blue.",
  },
  {
    id: "diagRes",
    name: "Innovation residuals and χ² gates",
    title: "Innovation residuals and χ² gates",
    lede: "An innovation residual is the gap between the sensor and the estimate, and a gate trips when that gap grows past the noise the filter still expects.",
    opener: "The sky-blue trace is |residual| and the pale dashed line is the gate, so drag the engine to change the thrust-drop fraction or raise the gate.",
    live: ["resMag", "reference"],
    askable: ["resMag", "reference"],
    chartTitle: "Innovation residual |r| (m/s²)",
    visual: "A cutaway fuselage holds an upper IMU node and a lower engine node. At 4 s the residual steps up, and the engine node plus the alarm ring flash red once |residual| exceeds the gate.",
  },
  {
    id: "diagRoc",
    name: "False alarms vs. missed faults",
    title: "False alarms vs. missed faults",
    lede: "A lower detection gate catches more real faults and also fires more false alarms, so the gate is a trade between those two errors.",
    opener: "The sky-blue trace is detection TPR and the amber trace is false-alarm FPR, so drag the board to change the separation or move the active gate τ.",
    live: ["tpr", "fpr"],
    askable: ["tpr", "fpr"],
    chartTitle: "Detection and false-alarm rates (%)",
    visual: "A 2×2 confusion board scales each tile with its live probability: TP sky-blue, FP amber, FN red, TN slate. Raising τ shrinks the false-alarm tile and grows the miss tile.",
  },
  {
    id: "diagDelay",
    name: "Persistence windows and safe aborts",
    title: "Persistence windows and safe aborts",
    lede: "A persistence window waits for N samples above the gate before it trips, so a two-sample glitch can be ignored while a real fault still confirms.",
    opener: "The sky-blue trace is |residual| and the amber trace is the consecutive count, so drag the LED strip to change N or raise the gate.",
    live: ["resMag", "persistCnt"],
    askable: ["resMag", "persistCnt", "reference"],
    chartTitle: "Residual and persistence count",
    visual: "A cutaway avionics view sits above an N-LED strip. The count lights amber sample by sample, resets after the 2.0 s glitch when N is at least 3, then fills red and fires the alarm after the 5.0 s fault.",
  },
];

export function sceneById(id: SceneId) {
  const found = SCENES.find((scene) => scene.id === id);
  if (!found) return SCENES[0];
  return found;
}

export function durationOf(id: SceneId): number {
  if (id === "state" || id === "step") return 2 * Math.PI;
  if (id === "mass") return 8;
  if (id === "engine") return 5;
  if (id === "loopOpen") return 10;
  if (id === "loopError") return 14;
  if (id === "loopEquil") return 10;
  if (id === "loopHover") return 14;
  if (id === "loopMode") return 5;
  if (id === "loopSample") return 12;
  if (isTurnScene(id)) return turnDuration(id);
  if (isVehicleScene(id)) return vehicleDuration(id);
  if (isDescentScene(id)) return descentDuration(id);
  if (isPropellantScene(id)) return propDuration(id);
  if (isFrequencyScene(id)) return FREQ_TIME;
  if (isReliabilityScene(id)) return reliabilityDuration(id);
  if (isReliability2Scene(id)) return reliability2Duration(id);
  return 5;
}

export function isLoopScene(id: SceneId): boolean {
  return id.startsWith("loop");
}

export function isTurnScene(id: SceneId): id is TurnId {
  return id.startsWith("turn");
}

export function isVehicleScene(id: SceneId): id is VehicleId {
  return id.startsWith("veh");
}

export function isDescentScene(id: SceneId): id is DescentId {
  return id.startsWith("des");
}

export function isPropellantScene(id: SceneId): id is PropellantId {
  return id.startsWith("prop");
}

export function isFrequencyScene(id: SceneId): id is FreqId {
  return id.startsWith("freq");
}

export function isReliabilityScene(id: SceneId): id is ReliabilityId {
  return id.startsWith("load") || id.startsWith("fat");
}

export function isReliability2Scene(id: SceneId): id is Reliability2Id {
  return id.startsWith("weib") || id.startsWith("sys") || id.startsWith("diag");
}

export function isStaticChart(id: SceneId): boolean {
  return (
    id === "fatMargin" ||
    id === "weibCensor" ||
    id === "sysSeries" ||
    id === "sysParallel" ||
    id === "sysKofN" ||
    id === "diagRoc"
  );
}

export function clampKnob(id: SceneId, value: number): number {
  if (id === "step") return clampNamed("dt", value);
  if (id === "mass") return clampNamed("thrust", value);
  if (id === "engine") return clampNamed("tau", value);
  if (id === "loopSample") return clampNamed("tau", value);
  if (id === "loopOpen") return clampNamed("extraThrust", value);
  if (id === "loopError") return clampNamed("kp", value);
  if (id === "loopEquil") return clampNamed("perturb", value);
  if (id === "loopHover") return clampNamed("unstable", value);
  if (id === "loopMode") return clampNamed("coupling", value);
  if (id === "turnFrames") return clampNamed("yaw", value);
  if (id === "turnLock") return clampNamed("pitch", value);
  if (id === "turnQuat") return clampNamed("tumble", value);
  if (id === "turnSpin") return clampNamed("rate", value);
  if (id === "turnInertia") return clampNamed("inertia", value);
  if (id === "turnGimbal") return clampNamed("gimbal", value);
  if (id === "turnAir") return clampNamed("margin", value);
  if (id === "turnSlosh") return clampNamed("slosh", value);
  if (id === "vehAscent") return clampNamed("lift", value);
  if (id === "vehNose") return clampNamed("lean", value);
  if (id === "vehWind") return clampNamed("wind", value);
  if (id === "vehEstimate") return clampNamed("trust", value);
  if (id === "vehGuide") return clampNamed("kick", value);
  if (id === "vehAuto") return clampNamed("hold", value);
  if (id === "desCost") return clampNamed("care", value);
  if (id === "desPath") return clampNamed("cone", value);
  if (id === "desLoss") return clampNamed("floor", value);
  if (id === "desScvx") return clampNamed("pass", value);
  if (id === "desGusto") return clampNamed("region", value);
  if (id === "desReplan") return clampNamed("gust", value);
  if (id === "desMiss") return clampNamed("fuel", value);
  if (id === "propEq") return clampNamed("ratio", value);
  if (id === "propNozzle") return clampNamed("expand", value);
  if (id === "propStage") return clampNamed("split", value);
  if (id === "propLoss") return clampNamed("throttle", value);
  if (id === "freqMargin") return clampNamed("lag", value);
  if (id === "freqDelay") return clampNamed("sample", value);
  if (id === "freqNotch") return clampNamed("bend", value);
  if (id === "loadMaxQ") return clampNamed("climbAcc", value);
  if (id === "loadQAlpha") return clampNamed("relWind", value);
  if (id === "loadEnv") return clampNamed("entrySpeed", value);
  if (id === "fatSN") return clampNamed("relStress", value);
  if (id === "fatMiner") return Math.round(clampNamed("hardCount", value));
  if (id === "fatMargin") return clampNamed("relScatter", value);
  if (id === "weibHazard" || id === "weibSurvival") return clampNamed("weibBeta", value);
  if (id === "weibCensor") return clampNamed("censorAt", value);
  if (id === "sysSeries") return clampNamed("partRel", value);
  if (id === "sysParallel") return Math.round(clampNamed("redCount", value));
  if (id === "sysKofN") return Math.round(clampNamed("kReq", value));
  if (id === "diagRes") return clampNamed("diagDrop", value);
  if (id === "diagRoc") return clampNamed("rocSep", value);
  if (id === "diagDelay") return Math.round(clampNamed("persistN", value));
  return value;
}

function clamp(value: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, value));
}

function blank(t: number): Row {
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

function eulerHold(t: number, dt: number, method = 0): { height: number; rate: number } {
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

function springEnergy(height: number, rate: number): number {
  return 0.5 * SPRING_M * rate * rate + 0.5 * SPRING_K * height * height;
}

function stairPoints(dt: number, until: number, method = 0): [number, number][] {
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

function engineStepAt(tau: number, lead: number): number {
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

export const COLUMNS: Record<Column, { name: string; label: string; unit: ColumnUnit; words: string[] }> = {
  height: { name: "Height", label: "Height (m)", unit: "m", words: ["height", "state", "position"] },
  rate: { name: "Rate", label: "Rate (m/s)", unit: "m/s", words: ["rate", "slope", "speed"] },
  stepped: { name: "Step", label: "Step (m)", unit: "m", words: ["step", "stair", "euler"] },
  truth: { name: "True height", label: "True height (m)", unit: "m", words: ["true", "truth", "exact"] },
  accel: { name: "Acceleration", label: "Acceleration (m/s²)", unit: "m/s2", words: ["accel", "acceleration"] },
  mass: { name: "Mass", label: "Mass (kg)", unit: "kg", words: ["mass", "weight", "tank"] },
  command: { name: "Command", label: "Command (N)", unit: "N", words: ["command", "ask"] },
  actual: { name: "Actual", label: "Actual (N)", unit: "N", words: ["actual", "thrust", "engine"] },
  reference: { name: "Reference", label: "Reference (m)", unit: "m", words: ["reference", "target", "setpoint"] },
  pHeight: { name: "P response", label: "P (m)", unit: "m", words: ["proportional", "p"] },
  iHeight: { name: "I response", label: "I (m)", unit: "m", words: ["integral", "i"] },
  dHeight: { name: "D response", label: "D (m)", unit: "m", words: ["derivative", "d"] },
  nonlinear: { name: "Nonlinear", label: "Nonlinear (m)", unit: "m", words: ["nonlinear", "full"] },
  linear: { name: "Linear", label: "Linear (m)", unit: "m", words: ["linear", "linearized"] },
  openHeight: { name: "Open loop", label: "Open loop (m)", unit: "m", words: ["open", "unstable"] },
  closedHeight: { name: "Closed loop", label: "Closed loop (m)", unit: "m", words: ["closed", "feedback"] },
  measured: { name: "Measured", label: "Measured (m)", unit: "m", words: ["measured", "sensor"] },
  hiddenMode: { name: "Hidden mode", label: "Hidden mode", unit: "unitless", words: ["hidden", "mode", "internal"] },
  continuous: { name: "Continuous", label: "Continuous (m)", unit: "m", words: ["continuous", "analog"] },
  discrete: { name: "Discrete", label: "Discrete (m)", unit: "m", words: ["discrete", "sample", "digital"] },
  thrust: { name: "Thrust", label: "Thrust (N)", unit: "N", words: ["thrust", "force"] },
  worldX: { name: "World X", label: "World X", unit: "unitless", words: ["world", "x", "component"] },
  worldZ: { name: "World Z", label: "World Z", unit: "unitless", words: ["world", "z", "component"] },
  pitch: { name: "Pitch", label: "Pitch (deg)", unit: "deg", words: ["pitch", "tip"] },
  axisGap: { name: "Axis gap", label: "Axis gap (deg)", unit: "deg", words: ["gap", "lock", "axis"] },
  quatW: { name: "quat w", label: "quat w", unit: "unitless", words: ["quaternion", "w"] },
  quatZ: { name: "quat z", label: "quat z", unit: "unitless", words: ["quaternion", "z"] },
  angle: { name: "Angle", label: "Angle (deg)", unit: "deg", words: ["angle", "theta"] },
  spin: { name: "Spin", label: "Spin (deg/s)", unit: "deg/s", words: ["spin", "rate", "omega"] },
  side: { name: "Side force", label: "Side force (N)", unit: "N", words: ["side", "force"] },
  moment: { name: "Moment", label: "Moment (N·m)", unit: "Nm", words: ["moment", "torque"] },
  attack: { name: "Attack", label: "Attack (deg)", unit: "deg", words: ["attack", "alpha", "aoa"] },
  fill: { name: "Fuel", label: "Fuel (kg)", unit: "kg", words: ["fuel", "fill", "propellant"] },
  offset: { name: "Offset", label: "Offset (m)", unit: "m", words: ["offset", "slosh", "cg"] },
  downrange: { name: "Downrange", label: "Downrange (m)", unit: "m", words: ["downrange", "range", "sideways"] },
  estimate: { name: "Estimate", label: "Estimate (m)", unit: "m", words: ["estimate", "filter", "prediction"] },
  aim: { name: "Aim", label: "Aim (deg)", unit: "deg", words: ["aim", "command", "guidance", "kick"] },
  ideal: { name: "Ideal", label: "Ideal (m/s)", unit: "m/s", words: ["ideal", "single", "stage"] },
  isp: { name: "Isp", label: "Isp (s)", unit: "s", words: ["isp", "impulse", "specific"] },
  push: { name: "Pressure", label: "Pressure (N)", unit: "N", words: ["pressure", "bell", "exit"] },
  qKpa: { name: "q", label: "q (kPa)", unit: "kPa", words: ["q", "dynamic", "pressure", "max-q"] },
  qAlpha: { name: "q·α", label: "q·α (kPa·deg)", unit: "kPa·deg", words: ["qalpha", "bending", "alpha"] },
  heatFrac: { name: "Heat frac", label: "Heat fraction", unit: "unitless", words: ["heat", "shield", "fraction"] },
  gAxial: { name: "Axial g", label: "Axial g", unit: "g", words: ["g", "axial", "load"] },
  damage: { name: "Damage", label: "Damage", unit: "unitless", words: ["damage", "life", "miner"] },
  loadPdf: { name: "Load", label: "Load density", unit: "%/MPa", words: ["load", "pdf", "scatter"] },
  strengthPdf: { name: "Strength", label: "Strength density", unit: "%/MPa", words: ["strength", "pdf", "margin"] },
  hazard: { name: "Hazard", label: "Hazard h(t)", unit: "1/flight", words: ["hazard", "weibull", "rate"] },
  survival: { name: "Survive", label: "Survival R (%)", unit: "%", words: ["survival", "reliability", "weibull"] },
  failure: { name: "Failed", label: "Failed F (%)", unit: "%", words: ["failure", "failed", "cdf"] },
  etaEst: { name: "MLE η̂", label: "MLE η̂ (flights)", unit: "flights", words: ["mle", "eta", "censor"] },
  naiveEst: { name: "Failed-only", label: "Failed-only mean", unit: "flights", words: ["naive", "mean", "failed"] },
  sysRel: { name: "System R", label: "System R (%)", unit: "%", words: ["system", "reliability", "series"] },
  idealRel: { name: "Ideal R", label: "Ideal R (%)", unit: "%", words: ["ideal", "parallel", "independent"] },
  resMag: { name: "|Residual|", label: "|Residual| (m/s²)", unit: "m/s2", words: ["residual", "innovation", "gate"] },
  persistCnt: { name: "Count", label: "Count", unit: "unitless", words: ["count", "persist", "window"] },
  tpr: { name: "Detection", label: "Detection %", unit: "%", words: ["tpr", "detection", "roc"] },
  fpr: { name: "False alarm", label: "False alarm %", unit: "%", words: ["fpr", "false", "alarm"] },
};

export function columnName(column: Column): string {
  return COLUMNS[column].name;
}

export function columnLabel(column: Column): string {
  return COLUMNS[column].label;
}

export function columnUnit(column: Column): ColumnUnit {
  return COLUMNS[column].unit;
}

export function columnWords(column: Column): string[] {
  return COLUMNS[column].words;
}

export function chartColumns(id: SceneId): Column[] {
  return sceneById(id).askable;
}

export function visualContext(id: SceneId): string {
  return sceneById(id).visual;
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

function formatReadout(value: number, column: Column): string {
  const unit = COLUMNS[column].unit;
  const suffix =
    unit === "deg"
      ? "°"
      : unit === "deg/s"
        ? "°/s"
        : unit === "Nm"
          ? " N·m"
          : unit === "unitless"
            ? ""
            : unit === "kPa·deg"
              ? " kPa·deg"
              : ` ${unit.replace("m/s2", "m/s²")}`;
  const digits = Math.abs(value) >= 100 ? 0 : Math.abs(value) >= 10 ? 1 : 2;
  return `${value.toFixed(digits)}${suffix}`;
}

export type ReadoutLine = { name: string; text: string; column?: Column };

function freqReadout(id: FreqId, t: number, knobs: Knobs): ReadoutLine[] {
  const here = freqSampleAt(id, t, knobs);
  const margins = freqBode(id, knobs).margins;
  const height =
    here.away > 0 ? "runs away" : here.height < 0.05 ? "on the pad" : `${here.height.toFixed(2)} m`;
  const phase = phaseText(margins.pm);
  const lines: ReadoutLine[] = [
    { name: "Time", text: `${t.toFixed(2)} s` },
    { name: "Height", text: height, column: "height" },
    { name: "Phase margin", text: phase },
  ];
  if (id === "freqDelay") {
    lines.push({
      name: "Phase lag",
      text: `delay ${margins.delayDeg.toFixed(0)}° · hold ${margins.holdDeg.toFixed(0)}°`,
    });
  } else if (id === "freqNotch") {
    lines.push({ name: "Peak", text: margins.covered ? "gone" : `${margins.peakDb.toFixed(0)} dB` });
  } else {
    lines.push({ name: "Gain margin", text: `${margins.gmDb.toFixed(1)} dB` });
  }
  return lines;
}

function formatPf(pf: number): string {
  const pct = pf * 100;
  if (pct < 0.01) return `${pct.toFixed(3)}%`;
  return `${pct.toFixed(2)}%`;
}

function reliabilityReadout(id: ReliabilityId, t: number, knobs: Knobs): ReadoutLine[] {
  const here = reliabilityAt(id, t, knobs);
  if (id === "loadMaxQ") {
    const info = maxQInfo(knobs);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Peak q", text: `${info.peakQ.toFixed(1)} kPa`, column: "qKpa" },
      { name: "Altitude", text: `${(here.height / 1000).toFixed(1)} km`, column: "height" },
      { name: "Speed", text: `${here.rate.toFixed(0)} m/s`, column: "rate" },
      { name: "q", text: `${here.qKpa.toFixed(1)} kPa`, column: "qKpa" },
    ];
  }
  if (id === "loadQAlpha") {
    const info = qAlphaInfo(knobs);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Peak q·α", text: `${info.peakQa.toFixed(1)} kPa·deg`, column: "qAlpha" },
      { name: "Attack", text: `${here.attack.toFixed(1)}°`, column: "attack" },
      { name: "q", text: `${here.qKpa.toFixed(1)} kPa`, column: "qKpa" },
    ];
  }
  if (id === "loadEnv") {
    const info = envInfo(knobs);
    const heat = here.heatFrac > 1 ? `${here.heatFrac.toFixed(2)} (exceed)` : here.heatFrac.toFixed(2);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Heat frac", text: heat, column: "heatFrac" },
      { name: "Peak g", text: `${info.peakG.toFixed(2)} g`, column: "gAxial" },
      { name: "Speed", text: `${here.rate.toFixed(0)} m/s`, column: "rate" },
    ];
  }
  if (id === "fatSN") {
    const life = snLifeFlights(knobs.relStress, knobs.snSlope);
    const ratio = Math.pow(knobs.relStress / 140, knobs.snSlope);
    return [
      { name: "Time", text: `${t.toFixed(1)}` },
      { name: "Flights", text: `${t.toFixed(1)}` },
      { name: "Life N", text: `${life.toFixed(0)} flights` },
      { name: "Used", text: `${here.damage.toFixed(1)}%`, column: "damage" },
      { name: "Ratio", text: `${ratio.toFixed(2)}×` },
    ];
  }
  if (id === "fatMiner") {
    const info = minerInfo(knobs);
    const status = here.damage >= 1 ? "Failed" : "OK";
    return [
      { name: "Time", text: `${t.toFixed(1)}` },
      { name: "Flights", text: `${t.toFixed(1)}` },
      { name: "Damage D", text: here.damage.toFixed(3), column: "damage" },
      { name: "Hard eq.", text: `${info.hardEq.toFixed(2)}` },
      { name: "Status", text: status },
    ];
  }
  const fit = interferencePf(knobs.relFS, knobs.relScatter);
  return [
    { name: "Time", text: `${t.toFixed(0)} MPa` },
    { name: "FS", text: knobs.relFS.toFixed(2) },
    { name: "Margin Z", text: `${fit.z.toFixed(2)} σ` },
    { name: "P(fail)", text: formatPf(fit.pf) },
    { name: "Load SD", text: `${knobs.relScatter.toFixed(0)} MPa` },
  ];
}

function reliability2Readout(id: Reliability2Id, t: number, knobs: Knobs): ReadoutLine[] {
  if (id === "weibHazard") {
    const here = reliability2At(id, Math.max(t, 0.5), knobs);
    return [
      { name: "Time", text: `${t.toFixed(1)}` },
      { name: "Flights", text: `${t.toFixed(1)}` },
      { name: "Shape β", text: knobs.weibBeta.toFixed(2) },
      { name: "Scale η", text: `${knobs.weibEta.toFixed(1)}` },
      { name: "h(t)", text: `${here.hazard.toFixed(3)} 1/flight`, column: "hazard" },
      { name: "Regime", text: hazardRegime(knobs.weibBeta) },
    ];
  }
  if (id === "weibSurvival") {
    const here = reliability2At(id, t, knobs);
    const b10 = weibB10(knobs.weibBeta, knobs.weibEta);
    return [
      { name: "Time", text: `${t.toFixed(1)}` },
      { name: "Flights", text: `${t.toFixed(1)}` },
      { name: "Survive R", text: `${here.survival.toFixed(1)}%`, column: "survival" },
      { name: "Failed F", text: `${here.failure.toFixed(1)}%`, column: "failure" },
      { name: "B10", text: `${b10.toFixed(2)} flights` },
    ];
  }
  if (id === "weibCensor") {
    const fit = censorEstimates(knobs.censorAt);
    return [
      { name: "Time", text: `${knobs.censorAt.toFixed(1)}` },
      { name: "Cutoff", text: `${knobs.censorAt.toFixed(1)}` },
      { name: "Failed", text: `${fit.failed}/20` },
      { name: "MLE η̂", text: `${fit.etaMle.toFixed(2)}`, column: "etaEst" },
      { name: "Naive mean", text: `${fit.naiveMean.toFixed(2)}`, column: "naiveEst" },
      { name: "True η", text: "22" },
    ];
  }
  if (id === "sysSeries") {
    const n = Math.round(knobs.chainLen);
    const chain = 100 * seriesRel(knobs.partRel, n);
    const drop = (knobs.partRel - seriesRel(knobs.partRel, n)) * 100;
    return [
      { name: "Time", text: `${n}` },
      { name: "Parts n", text: `${n}` },
      { name: "Part p", text: knobs.partRel.toFixed(3) },
      { name: "Chain R", text: `${chain.toFixed(2)}%`, column: "sysRel" },
      { name: "Drop", text: `${drop.toFixed(2)}%` },
    ];
  }
  if (id === "sysParallel") {
    const m = Math.round(knobs.redCount);
    const ideal = 100 * parallelIdeal(m);
    const withCcf = 100 * parallelCcf(m, knobs.ccfBeta);
    return [
      { name: "Time", text: `${m}` },
      { name: "Branches", text: `${m}` },
      { name: "Ideal R", text: `${ideal.toFixed(2)}%`, column: "reference" },
      { name: "With CCF", text: `${withCcf.toFixed(2)}%`, column: "sysRel" },
      { name: "CCF penalty", text: `${(ideal - withCcf).toFixed(2)}%` },
    ];
  }
  if (id === "sysKofN") {
    const k = Math.round(knobs.kReq);
    const mission = 100 * kOfNRel(k, 9, knobs.engRel);
    const all = 100 * Math.pow(knobs.engRel, 9);
    return [
      { name: "Time", text: knobs.engRel.toFixed(3) },
      { name: "Engines out", text: `${9 - k}` },
      { name: "Mission R", text: `${mission.toFixed(2)}%`, column: "sysRel" },
      { name: "All 9 req.", text: `${all.toFixed(2)}%`, column: "reference" },
      { name: "Engine p", text: knobs.engRel.toFixed(3) },
    ];
  }
  if (id === "diagRes") {
    const here = reliability2At(id, t, knobs);
    const alarm = here.resMag > knobs.diagGate ? "Tripped" : "Nominal";
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "|Residual|", text: `${here.resMag.toFixed(2)} m/s²`, column: "resMag" },
      { name: "Gate", text: `${knobs.diagGate.toFixed(2)} m/s²`, column: "reference" },
      { name: "Alarm", text: alarm },
    ];
  }
  if (id === "diagRoc") {
    const fit = rocMetrics(knobs.rocSep, knobs.rocTau);
    return [
      { name: "Time", text: knobs.rocTau.toFixed(2) },
      { name: "Gate τ", text: `${knobs.rocTau.toFixed(2)} σ` },
      { name: "Detect (TPR)", text: `${fit.tpr.toFixed(2)}%`, column: "tpr" },
      { name: "False (FPR)", text: `${fit.fpr.toFixed(2)}%`, column: "fpr" },
      { name: "Miss (FNR)", text: `${fit.fnr.toFixed(2)}%` },
    ];
  }
  const now = delayCountAt(t, knobs);
  const info = delayInfo(knobs);
  const persistN = Math.round(knobs.persistN);
  return [
    { name: "Time", text: `${t.toFixed(2)} s` },
    { name: "Count", text: `${now.count} / ${persistN}`, column: "persistCnt" },
    { name: "Glitch trip", text: info.glitchTrip ? "Yes" : "Filtered" },
    { name: "Delay", text: `${info.delayS.toFixed(1)} s` },
  ];
}

export function readout(id: SceneId, t: number, knobs: Knobs): ReadoutLine[] {
  if (isFrequencyScene(id)) return freqReadout(id, t, knobs);
  if (isReliabilityScene(id)) return reliabilityReadout(id, t, knobs);
  if (isReliability2Scene(id)) return reliability2Readout(id, t, knobs);
  if (id === "state") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${springHeight(t, knobs.x0, knobs.v0).toFixed(2)} m`, column: "height" },
      { name: "Rate", text: `${springRate(t, knobs.x0, knobs.v0).toFixed(2)} m/s`, column: "rate" },
    ];
  }
  if (id === "step") {
    const held = eulerHold(t, knobs.dt, knobs.method);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Step", text: `${held.height.toFixed(2)} m`, column: "stepped" },
      { name: "True", text: `${springHeight(t).toFixed(2)} m`, column: "truth" },
      { name: "Energy", text: `${springEnergy(held.height, held.rate).toFixed(2)} J` },
    ];
  }
  const row = rowAt(rowsFor(id, knobs), t);
  if (id === "mass") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
    ];
  }
  if (id === "desLoss") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
      { name: "Thrust", text: `${row.thrust.toFixed(0)} N`, column: "thrust" },
      { name: "Command", text: `${row.command.toFixed(0)} N`, column: "command" },
    ];
  }
  if (id === "vehAscent") {
    const tw = ascentTw(knobs.lift);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
      { name: "T/W", text: tw.toFixed(2) },
    ];
  }
  if (id === "vehNose") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Downrange", text: `${row.downrange.toFixed(1)} m`, column: "downrange" },
      { name: "a_y", text: `${noseClimbAccel(knobs.lean).toFixed(2)} m/s²` },
    ];
  }
  if (id === "vehWind") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Attack", text: `${row.attack.toFixed(1)}°`, column: "attack" },
      { name: "Downrange", text: `${row.downrange.toFixed(1)} m`, column: "downrange" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
    ];
  }
  if (id === "desMiss") {
    const outcome = missOutcome(knobs);
    const status =
      outcome.status === "infeasible" ? "INFEASIBLE" : outcome.status === "soft" ? "soft" : "miss";
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
      { name: "Status", text: `${status} · |v|≤${TOUCH_SPEED}` },
    ];
  }
  if (id === "propEq") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Speed", text: `${row.rate.toFixed(0)} m/s`, column: "rate" },
      { name: "Accel", text: `${row.accel.toFixed(0)} m/s²`, column: "accel" },
      { name: "Mass", text: `${row.mass.toFixed(0)} kg`, column: "mass" },
    ];
  }
  if (id === "propNozzle") {
    const flow = nozzleFlow(knobs.expand);
    const separated = row.isp > 0 && propAt(id, t, knobs).separated > 0;
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Altitude", text: `${(row.height / 1000).toFixed(1)} km`, column: "height" },
      { name: "Isp", text: `${row.isp.toFixed(0)} s`, column: "isp" },
      { name: "Pressure", text: `${(row.push / 1000).toFixed(1)} kN`, column: "push" },
      { name: "Bell", text: separated ? "separates" : `match ${flow.matchKm.toFixed(1)} km` },
    ];
  }
  if (id === "propStage") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Staged", text: `${row.rate.toFixed(0)} m/s`, column: "rate" },
      { name: "One stage", text: `${row.ideal.toFixed(0)} m/s`, column: "ideal" },
    ];
  }
  if (id === "propLoss") {
    const here = propAt(id, t, knobs);
    const held = here.thrust > 0 && here.thrust <= here.mass * 9.81 + 1 && here.height < 1;
    return [
      { name: "Time", text: `${t.toFixed(0)} s` },
      { name: "Speed", text: `${here.rate.toFixed(0)} m/s`, column: "rate" },
      { name: "Ideal", text: `${here.ideal.toFixed(0)} m/s`, column: "ideal" },
      { name: "Height", text: held ? "on the pad" : `${(here.height / 1000).toFixed(1)} km`, column: "height" },
    ];
  }
  if (isTurnScene(id) || isVehicleScene(id) || isDescentScene(id)) {
    const live = sceneById(id).live;
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: columnName(live[0]), text: formatReadout(row[live[0]], live[0]), column: live[0] },
      { name: columnName(live[1]), text: formatReadout(row[live[1]], live[1]), column: live[1] },
    ];
  }
  if (isLoopScene(id)) {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(2)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(2)} m/s`, column: "rate" },
    ];
  }
  return [
    { name: "Time", text: `${t.toFixed(2)} s` },
    { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
    { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
    { name: "Actual", text: `${row.actual.toFixed(0)} N`, column: "actual" },
  ];
}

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

function knob(
  key: KnobKey,
  label: string,
  value: number,
  min: number,
  max: number,
  step: number,
  show: string,
  aside?: string,
): KnobControl {
  return { key, label, value, min, max, step, show, aside };
}

export function knobsOf(id: SceneId, knobs: Knobs): KnobControl[] {
  if (id === "state") {
    return [
      knob("x0", "x0", knobs.x0, LIMITS.x0.min, LIMITS.x0.max, 0.05, `${knobs.x0.toFixed(2)} m`, "height at t=0"),
      knob("v0", "v0", knobs.v0, LIMITS.v0.min, LIMITS.v0.max, 0.05, `${knobs.v0.toFixed(2)} m/s`, "rate at t=0"),
    ];
  }
  if (id === "step") {
    const semi = knobs.method >= 0.5;
    return [
      knob("dt", "Step", knobs.dt, LIMITS.dt.min, LIMITS.dt.max, 0.05, `${knobs.dt.toFixed(2)} s`),
      knob("method", "Method", knobs.method, LIMITS.method.min, LIMITS.method.max, 1, semi ? "semi" : "Euler", semi ? "rate then height" : "explicit Euler"),
    ];
  }
  if (id === "mass") {
    return [knob("thrust", "Thrust", knobs.thrust, LIMITS.thrust.min, LIMITS.thrust.max, 1, `${knobs.thrust.toFixed(0)} N`)];
  }
  if (id === "engine") {
    const leading = knobs.lead >= 0.5;
    return [
      knob("ask", "Command", knobs.ask, LIMITS.ask.min, LIMITS.ask.max, 1, `${knobs.ask.toFixed(0)} N`, "ceiling 50 N"),
      knob("tau", "Lag", knobs.tau, LIMITS.tau.min, LIMITS.tau.max, 0.01, `${knobs.tau.toFixed(2)} s`),
      knob(
        "lead",
        "Lead",
        knobs.lead,
        LIMITS.lead.min,
        LIMITS.lead.max,
        1,
        leading ? "on" : "off",
        leading ? `ask at ${engineStepAt(knobs.tau, 1).toFixed(2)} s (need ${ASK_AT.toFixed(1)} s)` : `ask at need ${ASK_AT.toFixed(1)} s`,
      ),
    ];
  }
  if (id === "loopOpen") {
    return [knob("extraThrust", "Extra", knobs.extraThrust, LIMITS.extraThrust.min, LIMITS.extraThrust.max, 1, `${knobs.extraThrust.toFixed(0)} N`)];
  }
  if (id === "loopError") {
    return [
      knob("kp", "Kp", knobs.kp, LIMITS.kp.min, LIMITS.kp.max, 1, knobs.kp.toFixed(0), "proportional"),
      knob("ki", "Ki", knobs.ki, LIMITS.ki.min, LIMITS.ki.max, 1, knobs.ki.toFixed(0), "integral"),
      knob("kd", "Kd", knobs.kd, LIMITS.kd.min, LIMITS.kd.max, 1, knobs.kd.toFixed(0), "derivative"),
    ];
  }
  if (id === "loopEquil") {
    return [knob("perturb", "Offset", knobs.perturb, LIMITS.perturb.min, LIMITS.perturb.max, 0.02, `${knobs.perturb.toFixed(2)} m`)];
  }
  if (id === "loopHover") {
    const mu2 = knobs.unstable * knobs.unstable;
    const margin = LOOP_HOVER_KP / LOOP_M - mu2;
    return [
      knob(
        "unstable",
        "μ",
        knobs.unstable,
        LIMITS.unstable.min,
        LIMITS.unstable.max,
        0.1,
        `${knobs.unstable.toFixed(1)} /s`,
        `open-loop growth · μ² ${mu2.toFixed(2)} · Kp/m ${((LOOP_HOVER_KP / LOOP_M).toFixed(2))} · margin ${margin.toFixed(2)}`,
      ),
    ];
  }
  if (id === "loopMode") {
    return [knob("coupling", "Coupling", knobs.coupling, LIMITS.coupling.min, LIMITS.coupling.max, 0.02, `${knobs.coupling.toFixed(2)}`)];
  }
  if (id === "loopSample") {
    return [
      knob("dt", "Sample", knobs.dt, LIMITS.dt.min, LIMITS.dt.max, 0.01, `${knobs.dt.toFixed(2)} s`),
      knob(
        "tau",
        "Delay",
        knobs.tau,
        LIMITS.tau.min,
        LIMITS.tau.max,
        0.01,
        `${knobs.tau.toFixed(2)} s`,
        `mark ~${LOOP_SAMPLE_DELAY_MARK.toFixed(2)} s`,
      ),
    ];
  }
  if (id === "turnFrames") return [knob("yaw", "Yaw", knobs.yaw, LIMITS.yaw.min, LIMITS.yaw.max, 1, `${knobs.yaw.toFixed(0)}°`)];
  if (id === "turnLock") return [knob("pitch", "Pitch", knobs.pitch, LIMITS.pitch.min, LIMITS.pitch.max, 1, `${knobs.pitch.toFixed(0)}°`)];
  if (id === "turnQuat") return [knob("tumble", "Pitch", knobs.tumble, LIMITS.tumble.min, LIMITS.tumble.max, 1, `${knobs.tumble.toFixed(0)}°`)];
  if (id === "turnSpin") return [knob("rate", "Spin", knobs.rate, LIMITS.rate.min, LIMITS.rate.max, 1, `${knobs.rate.toFixed(0)}°/s`)];
  if (id === "turnInertia") return [knob("inertia", "Inertia", knobs.inertia, LIMITS.inertia.min, LIMITS.inertia.max, 0.1, `${knobs.inertia.toFixed(1)} kg·m²`)];
  if (id === "turnGimbal") {
    const rows = turnRows("turnGimbal", knobs);
    const end = rows[rows.length - 1];
    const hit = Math.abs(end.pitch) >= 14.9 || Math.abs(end.angle) >= 14.9;
    const aside = `δ₁ ${end.pitch.toFixed(1)}° · δ₂ ${end.angle.toFixed(1)}°${hit ? " · limit" : ""}`;
    return [
      knob("gimbal", "Side Fy", knobs.gimbal, LIMITS.gimbal.min, LIMITS.gimbal.max, 1, `${knobs.gimbal.toFixed(0)} N`, aside),
      knob("twist", "Moment M", knobs.twist, LIMITS.twist.min, LIMITS.twist.max, 1, `${knobs.twist.toFixed(0)} N·m`, "±15° actuators"),
    ];
  }
  if (id === "turnAir") {
    return [
      knob(
        "margin",
        "Margin",
        knobs.margin,
        LIMITS.margin.min,
        LIMITS.margin.max,
        0.1,
        `${knobs.margin.toFixed(1)} cal`,
        knobs.margin < 0 ? "unstable" : "restoring",
      ),
    ];
  }
  if (id === "turnSlosh") return [knob("slosh", "Swing", knobs.slosh, LIMITS.slosh.min, LIMITS.slosh.max, 1, `${knobs.slosh.toFixed(0)}°`)];
  if (id === "vehAscent") {
    const weight = ascentWeight();
    const tw = ascentTw(knobs.lift);
    return [
      knob(
        "lift",
        "Thrust",
        knobs.lift,
        LIMITS.lift.min,
        LIMITS.lift.max,
        1,
        `${knobs.lift.toFixed(0)} N`,
        `T/W ${tw.toFixed(2)} · weight ${weight.toFixed(1)} N`,
      ),
    ];
  }
  if (id === "vehNose") {
    const ay = noseClimbAccel(knobs.lean);
    const breakEven = noseBreakEvenDeg();
    const aside =
      ay <= 0
        ? `a_y ${ay.toFixed(2)} · pad · θ* ${breakEven.toFixed(1)}°`
        : `a_y ${ay.toFixed(2)} · a_x ${noseSideAccel(knobs.lean).toFixed(2)} · θ* ${breakEven.toFixed(1)}°`;
    return [knob("lean", "Tilt", knobs.lean, LIMITS.lean.min, LIMITS.lean.max, 1, `${knobs.lean.toFixed(0)}°`, aside)];
  }
  if (id === "vehWind") {
    const side = 0.1 * knobs.wind;
    return [
      knob(
        "wind",
        "Wind",
        knobs.wind,
        LIMITS.wind.min,
        LIMITS.wind.max,
        1,
        `${knobs.wind.toFixed(0)} m/s`,
        `a_x ${side.toFixed(2)} m/s² · α→90° at liftoff`,
      ),
    ];
  }
  if (id === "vehEstimate") {
    return [
      knob("trust", "Gain", knobs.trust, LIMITS.trust.min, LIMITS.trust.max, 0.1, knobs.trust.toFixed(1), "fixed-gain filter"),
      knob("noise", "Noise", knobs.noise, LIMITS.noise.min, LIMITS.noise.max, 0.5, `${knobs.noise.toFixed(1)} m`, "sensor wave"),
    ];
  }
  if (id === "vehGuide") {
    return [knob("kick", "Target", knobs.kick, LIMITS.kick.min, LIMITS.kick.max, 5, `${knobs.kick.toFixed(0)} m`, "ground target x")];
  }
  if (id === "vehAuto") {
    const scheduled = knobs.schedule >= 0.5;
    return [
      knob("hold", "Gain", knobs.hold, LIMITS.hold.min, LIMITS.hold.max, 0.5, knobs.hold.toFixed(1), scheduled ? "base K₀" : "fixed K"),
      knob(
        "schedule",
        "Schedule",
        knobs.schedule,
        LIMITS.schedule.min,
        LIMITS.schedule.max,
        1,
        scheduled ? "K(m)" : "fixed",
        "0 fixed · 1 K∝m",
      ),
    ];
  }
  if (id === "desCost") {
    const gains = costGains(knobs.care, knobs.spend);
    return [
      knob(
        "care",
        "Weight q",
        knobs.care,
        LIMITS.care.min,
        LIMITS.care.max,
        0.05,
        knobs.care.toFixed(2),
        `kp ${gains.kp.toFixed(2)}  kd ${gains.kd.toFixed(2)}`,
      ),
      knob("spend", "Weight r", knobs.spend, LIMITS.spend.min, LIMITS.spend.max, 0.05, knobs.spend.toFixed(2), "thrust cost"),
    ];
  }
  if (id === "desPath") {
    return [
      knob(
        "cone",
        "Cone",
        knobs.cone,
        LIMITS.cone.min,
        LIMITS.cone.max,
        1,
        `${knobs.cone.toFixed(0)}°`,
        "T 6–55 N",
      ),
    ];
  }
  if (id === "desLoss") {
    return [
      knob(
        "floor",
        "Floor",
        knobs.floor,
        LIMITS.floor.min,
        LIMITS.floor.max,
        1,
        `${knobs.floor.toFixed(0)} N`,
        `σ = |T| · ceiling ${55} N`,
      ),
    ];
  }
  if (id === "desScvx") {
    const infos = scvxPassInfo();
    const index = Math.min(infos.length, Math.max(1, Math.round(knobs.pass))) - 1;
    const info = infos[index];
    const aside = info
      ? `err ${info.error.toFixed(2)} m · Δ ${info.radius.toFixed(1)} N · ${info.accepted ? "accept" : "reject"}`
      : undefined;
    return [knob("pass", "Pass", knobs.pass, LIMITS.pass.min, LIMITS.pass.max, 1, `${Math.round(knobs.pass)}`, aside)];
  }
  if (id === "desGusto") {
    // Force the GuSTO iterate so the aside matches the knob.
    descentRows("desGusto", knobs);
    const info = gustoInfo();
    const aside = info
      ? `err ${info.error.toFixed(2)} m · Δ ${info.radius.toFixed(1)} N · ${info.accepts}↑ ${info.rejects}↓`
      : undefined;
    return [knob("region", "Trust", knobs.region, LIMITS.region.min, LIMITS.region.max, 0.5, `${knobs.region.toFixed(1)} N`, aside)];
  }
  if (id === "desReplan") {
    const rows = descentRows("desReplan", knobs);
    const end = rows[rows.length - 1];
    const missed = Math.abs(end.downrange) > 1.2 || (end.height < 0.5 && Math.abs(end.rate) > 0.8);
    const aside = missed
      ? `miss · |x| ${Math.abs(end.downrange).toFixed(1)} m · T≤40 N · cone 12°`
      : `ok · T≤40 N · cone 12°`;
    return [knob("gust", "Gust", knobs.gust, LIMITS.gust.min, LIMITS.gust.max, 0.5, `${knobs.gust.toFixed(1)} m/s`, aside)];
  }
  if (id === "desMiss") {
    const hard = knobs.cause >= 0.5;
    const outcome = missOutcome(knobs);
    const status =
      outcome.status === "infeasible" ? "INFEASIBLE" : outcome.status === "soft" ? "soft" : "miss";
    return [
      knob(
        "cause",
        "Cause",
        knobs.cause,
        LIMITS.cause.min,
        LIMITS.cause.max,
        1,
        hard ? "ceiling" : "fuel",
        hard ? `T≤${MISS_HARD_CEILING} N · ${status}` : `${status} · |v|≤${TOUCH_SPEED} m/s`,
      ),
      ...(hard
        ? []
        : [knob("fuel", "Fuel", knobs.fuel, LIMITS.fuel.min, LIMITS.fuel.max, 0.05, `${knobs.fuel.toFixed(2)} kg`)]),
    ];
  }
  if (id === "propEq") {
    const end = eqBurnout(knobs);
    return [
      knob(
        "ratio",
        "Ratio",
        knobs.ratio,
        LIMITS.ratio.min,
        LIMITS.ratio.max,
        0.1,
        knobs.ratio.toFixed(2),
        `mf ${end.mf.toFixed(0)} kg · Δv ${end.speed.toFixed(0)} m/s`,
      ),
      knob(
        "isp",
        "Isp",
        knobs.isp,
        LIMITS.isp.min,
        LIMITS.isp.max,
        5,
        `${knobs.isp.toFixed(0)} s`,
        `ve ${end.ve.toFixed(0)} m/s`,
      ),
    ];
  }
  if (id === "propNozzle") {
    const flow = nozzleFlow(knobs.expand);
    const where = flow.separatesAtSea
      ? `separates at the pad · sea ${flow.seaIsp.toFixed(0)} s`
        : flow.matchKm <= 0
          ? `exit above the air · vac ${flow.vacIsp.toFixed(0)} s`
          : `sea ${flow.seaIsp.toFixed(0)} s · vac ${flow.vacIsp.toFixed(0)} s · ${flow.matchKm.toFixed(1)} km`;
    return [
      knob("expand", "Expand", knobs.expand, LIMITS.expand.min, LIMITS.expand.max, 1, `ε ${knobs.expand.toFixed(0)}`, where),
    ];
  }
  if (id === "propStage") {
    const score = stageScore(knobs);
    const splitAside = score.flat
      ? `every split · ${score.staged.toFixed(0)} m/s`
      : `staged ${score.staged.toFixed(0)} · one ${score.single.toFixed(0)} · best ${score.best.toFixed(2)}`;
    return [
      knob("split", "Split", knobs.split, LIMITS.split.min, LIMITS.split.max, 0.01, knobs.split.toFixed(2), splitAside),
      knob(
        "structure",
        "Structure",
        knobs.structure,
        LIMITS.structure.min,
        LIMITS.structure.max,
        0.01,
        knobs.structure.toFixed(2),
        "kg dry per kg propellant",
      ),
    ];
  }
  if (id === "propLoss") {
    const score = lossScore(knobs);
    const aside = score.onPad
      ? `on the pad through 240 s · liftoff ${score.liftoff.toFixed(0)} s`
      : `burnout ${score.speed.toFixed(0)} m/s · loss ${score.loss.toFixed(0)} m/s · ${score.burnout.toFixed(0)} s`;
    return [
      knob(
        "throttle",
        "Throttle",
        knobs.throttle,
        LIMITS.throttle.min,
        LIMITS.throttle.max,
        0.05,
        `${(knobs.throttle * 100).toFixed(0)}%`,
        aside,
      ),
    ];
  }
  if (isFrequencyScene(id)) return freqKnobs(id, knobs);
  if (isReliabilityScene(id)) return reliabilityKnobs(id, knobs);
  if (isReliability2Scene(id)) return reliability2Knobs(id, knobs);
  return [];
}

function reliability2Knobs(id: Reliability2Id, knobs: Knobs): KnobControl[] {
  if (id === "weibHazard" || id === "weibSurvival") {
    const b10 = weibB10(knobs.weibBeta, knobs.weibEta);
    return [
      knob("weibBeta", "Shape β", knobs.weibBeta, LIMITS.weibBeta.min, LIMITS.weibBeta.max, 0.05, knobs.weibBeta.toFixed(2), hazardRegime(knobs.weibBeta)),
      knob("weibEta", "Scale η", knobs.weibEta, LIMITS.weibEta.min, LIMITS.weibEta.max, 0.5, `${knobs.weibEta.toFixed(1)}`, `B10 ${b10.toFixed(2)}`),
    ];
  }
  if (id === "weibCensor") {
    const fit = censorEstimates(knobs.censorAt);
    return [
      knob("censorAt", "Cutoff", knobs.censorAt, LIMITS.censorAt.min, LIMITS.censorAt.max, 0.5, `${knobs.censorAt.toFixed(1)}`, `failed ${fit.failed}/20`),
    ];
  }
  if (id === "sysSeries") {
    const n = Math.round(knobs.chainLen);
    const chain = 100 * seriesRel(knobs.partRel, n);
    return [
      knob("partRel", "Part p", knobs.partRel, LIMITS.partRel.min, LIMITS.partRel.max, 0.005, knobs.partRel.toFixed(3), `chain ${chain.toFixed(1)}%`),
      knob("chainLen", "Parts n", knobs.chainLen, LIMITS.chainLen.min, LIMITS.chainLen.max, 1, `${n}`, `R ${chain.toFixed(1)}%`),
    ];
  }
  if (id === "sysParallel") {
    const m = Math.round(knobs.redCount);
    const ideal = 100 * parallelIdeal(m);
    const withCcf = 100 * parallelCcf(m, knobs.ccfBeta);
    return [
      knob("redCount", "Branches", knobs.redCount, LIMITS.redCount.min, LIMITS.redCount.max, 1, `${m}`, `R ${withCcf.toFixed(1)}%`),
      knob("ccfBeta", "CCF β", knobs.ccfBeta, LIMITS.ccfBeta.min, LIMITS.ccfBeta.max, 0.01, knobs.ccfBeta.toFixed(2), `penalty ${(ideal - withCcf).toFixed(2)}%`),
    ];
  }
  if (id === "sysKofN") {
    const k = Math.round(knobs.kReq);
    const mission = 100 * kOfNRel(k, 9, knobs.engRel);
    return [
      knob("kReq", "Require k", knobs.kReq, LIMITS.kReq.min, LIMITS.kReq.max, 1, `${k}`, `${9 - k} out OK`),
      knob("engRel", "Engine p", knobs.engRel, LIMITS.engRel.min, LIMITS.engRel.max, 0.005, knobs.engRel.toFixed(3), `R ${mission.toFixed(1)}%`),
    ];
  }
  if (id === "diagRes") {
    return [
      knob("diagDrop", "Drop", knobs.diagDrop, LIMITS.diagDrop.min, LIMITS.diagDrop.max, 0.01, knobs.diagDrop.toFixed(2), `step ${(16 * knobs.diagDrop).toFixed(1)} m/s²`),
      knob("diagGate", "Gate", knobs.diagGate, LIMITS.diagGate.min, LIMITS.diagGate.max, 0.05, `${knobs.diagGate.toFixed(2)} m/s²`, "χ² gate"),
    ];
  }
  if (id === "diagRoc") {
    const fit = rocMetrics(knobs.rocSep, knobs.rocTau);
    return [
      knob("rocSep", "Separation", knobs.rocSep, LIMITS.rocSep.min, LIMITS.rocSep.max, 0.05, `${knobs.rocSep.toFixed(2)} σ`, `TPR ${fit.tpr.toFixed(1)}%`),
      knob("rocTau", "Gate τ", knobs.rocTau, LIMITS.rocTau.min, LIMITS.rocTau.max, 0.05, `${knobs.rocTau.toFixed(2)} σ`, `FPR ${fit.fpr.toFixed(1)}%`),
    ];
  }
  const persistN = Math.round(knobs.persistN);
  return [
    knob("persistN", "Persist N", knobs.persistN, LIMITS.persistN.min, LIMITS.persistN.max, 1, `${persistN}`, `${((persistN - 1) * 0.1).toFixed(1)} s delay`),
    knob("diagGate", "Gate", knobs.diagGate, 0.5, 3, 0.05, knobs.diagGate.toFixed(2), persistN <= 2 ? "glitch trips" : "glitch filtered"),
  ];
}

function reliabilityKnobs(id: ReliabilityId, knobs: Knobs): KnobControl[] {
  if (id === "loadMaxQ") {
    const info = maxQInfo(knobs);
    const bucket = knobs.qBucket >= 0.5;
    return [
      knob(
        "climbAcc",
        "Climb",
        knobs.climbAcc,
        LIMITS.climbAcc.min,
        LIMITS.climbAcc.max,
        0.5,
        `${knobs.climbAcc.toFixed(1)} m/s²`,
        `peak q ${info.peakQ.toFixed(1)} kPa`,
      ),
      knob(
        "qBucket",
        "Bucket",
        knobs.qBucket,
        LIMITS.qBucket.min,
        LIMITS.qBucket.max,
        1,
        bucket ? "on" : "off",
        bucket ? "0.62× from 25 s to 48 s" : "full climb",
      ),
    ];
  }
  if (id === "loadQAlpha") {
    const info = qAlphaInfo(knobs);
    const gust = knobs.relGust >= 0.5;
    return [
      knob(
        "relWind",
        "Wind",
        knobs.relWind,
        LIMITS.relWind.min,
        LIMITS.relWind.max,
        0.5,
        `${knobs.relWind.toFixed(1)} m/s`,
        `peak q·α ${info.peakQa.toFixed(1)}`,
      ),
      knob(
        "relGust",
        "Gust",
        knobs.relGust,
        LIMITS.relGust.min,
        LIMITS.relGust.max,
        1,
        gust ? "on" : "off",
        gust ? "+12 m/s at 40 s" : "steady",
      ),
    ];
  }
  if (id === "loadEnv") {
    const info = envInfo(knobs);
    return [
      knob(
        "entrySpeed",
        "Entry",
        knobs.entrySpeed,
        LIMITS.entrySpeed.min,
        LIMITS.entrySpeed.max,
        1,
        `${knobs.entrySpeed.toFixed(0)} m/s`,
        `peak ${info.peakG.toFixed(2)} g`,
      ),
      knob(
        "shieldCap",
        "Shield",
        knobs.shieldCap,
        LIMITS.shieldCap.min,
        LIMITS.shieldCap.max,
        0.05,
        knobs.shieldCap.toFixed(2),
        info.exceed ? "heat exceeds 1" : `heat ${info.heatFrac.toFixed(2)}`,
      ),
    ];
  }
  if (id === "fatSN") {
    const life = snLifeFlights(knobs.relStress, knobs.snSlope);
    return [
      knob(
        "relStress",
        "Stress",
        knobs.relStress,
        LIMITS.relStress.min,
        LIMITS.relStress.max,
        1,
        `${knobs.relStress.toFixed(0)} MPa`,
        `N ${life.toFixed(0)} flights`,
      ),
      knob(
        "snSlope",
        "Slope",
        knobs.snSlope,
        LIMITS.snSlope.min,
        LIMITS.snSlope.max,
        0.1,
        knobs.snSlope.toFixed(1),
        "Basquin b",
      ),
    ];
  }
  if (id === "fatMiner") {
    const info = minerInfo(knobs);
    return [
      knob(
        "hardCount",
        "Hard",
        knobs.hardCount,
        LIMITS.hardCount.min,
        LIMITS.hardCount.max,
        1,
        `${Math.round(knobs.hardCount)}`,
        `D ${info.damage.toFixed(3)}`,
      ),
      knob(
        "hardStress",
        "Hard S",
        knobs.hardStress,
        LIMITS.hardStress.min,
        LIMITS.hardStress.max,
        1,
        `${knobs.hardStress.toFixed(0)} MPa`,
        `${info.hardEq.toFixed(2)} nominal each`,
      ),
    ];
  }
  const fit = interferencePf(knobs.relFS, knobs.relScatter);
  return [
    knob(
      "relScatter",
      "Scatter",
      knobs.relScatter,
      LIMITS.relScatter.min,
      LIMITS.relScatter.max,
      0.5,
      `${knobs.relScatter.toFixed(1)} MPa`,
      `P(fail) ${formatPf(fit.pf)}`,
    ),
    knob(
      "relFS",
      "FS",
      knobs.relFS,
      LIMITS.relFS.min,
      LIMITS.relFS.max,
      0.05,
      knobs.relFS.toFixed(2),
      `Z ${fit.z.toFixed(2)}`,
    ),
  ];
}

function phaseText(pm: number | null): string {
  if (pm === null) return "no crossover";
  const rounded = Math.round(pm);
  if (rounded === 0) return "0°";
  return `${rounded}°`;
}

function spent(degrees: number): string {
  if (degrees < 0.5) return "0°";
  return `−${degrees.toFixed(0)}°`;
}

function freqKnobs(id: FreqId, knobs: Knobs): KnobControl[] {
  const margins = freqBode(id, knobs).margins;
  const phase = margins.pm === null ? "no crossover" : `PM ${phaseText(margins.pm)}`;
  const gainAside = `GM ${margins.gmDb.toFixed(1)} dB`;
  if (id === "freqMargin") {
    return [
      knob("gain", "Kp", knobs.gain, LIMITS.gain.min, LIMITS.gain.max, 0.1, knobs.gain.toFixed(1), gainAside),
      knob("damp", "Kd", knobs.damp, LIMITS.damp.min, LIMITS.damp.max, 0.1, knobs.damp.toFixed(1), phase),
      knob("lag", "Delay", knobs.lag, LIMITS.lag.min, LIMITS.lag.max, 0.01, `${knobs.lag.toFixed(2)} s`, spent(margins.delayDeg)),
    ];
  }
  if (id === "freqDelay") {
    return [
      knob("lag", "Delay", knobs.lag, LIMITS.lag.min, LIMITS.lag.max, 0.01, `${knobs.lag.toFixed(2)} s`, spent(margins.delayDeg)),
      knob(
        "sample",
        "Sample",
        knobs.sample,
        LIMITS.sample.min,
        LIMITS.sample.max,
        0.01,
        `${knobs.sample.toFixed(2)} s`,
        spent(margins.holdDeg),
      ),
    ];
  }
  const peak = margins.covered ? "peak gone" : `peak ${margins.peakDb.toFixed(0)} dB`;
  const tuned = Math.abs(knobs.bend - 8) < 0.35 ? "on the notch" : "off the notch";
  return [
    knob("bend", "Bend", knobs.bend, LIMITS.bend.min, LIMITS.bend.max, 0.1, `${knobs.bend.toFixed(1)} rad/s`, knobs.notch >= 0.5 ? tuned : peak),
    knob("notch", "Notch", knobs.notch, LIMITS.notch.min, LIMITS.notch.max, 1, knobs.notch >= 0.5 ? "on" : "off", peak),
  ];
}

export function dragHint(id: SceneId): string {
  if (id === "state") return "Drag to set height";
  if (id === "step") return "Drag the mass";
  if (id === "mass") return "Drag to set the thrust";
  if (id === "engine") return "Drag to set the lag";
  if (id === "loopError") return "Drag to set Kp";
  if (id === "loopHover") return "Drag to set the growth μ";
  if (id === "loopMode") return "Drag to set the coupling";
  if (id === "loopSample") return "Drag to set the delay";
  if (id === "turnLock") return "Drag to set the pitch";
  if (id === "turnQuat") return "Drag to set the tumble";
  if (id === "turnGimbal") return "Drag to set the side force";
  if (id === "desMiss") return "Drag to set the fuel";
  if (id === "propEq") return "Drag to set the mass ratio";
  if (id === "propNozzle") return "Drag to set the expansion";
  if (id === "propStage") return "Drag to set the split";
  if (id === "propLoss") return "Drag to set the throttle";
  if (id === "freqMargin") return "Drag to add delay";
  if (id === "freqDelay") return "Drag to set the sample time";
  if (id === "freqNotch") return "Drag to move the bend";
  if (id === "loadMaxQ") return "Drag to set climb acceleration";
  if (id === "loadQAlpha") return "Drag to set crosswind";
  if (id === "loadEnv") return "Drag to set entry speed";
  if (id === "fatSN") return "Drag specimen to set cyclic stress";
  if (id === "fatMiner") return "Drag specimen to set hard landings";
  if (id === "fatMargin") return "Drag rack to widen load scatter";
  if (id === "weibHazard" || id === "weibSurvival") return "Drag rack to set shape β";
  if (id === "weibCensor") return "Drag wall to set the cutoff";
  if (id === "sysSeries") return "Drag chain to set part reliability";
  if (id === "sysParallel") return "Drag lane to set branch count";
  if (id === "sysKofN") return "Drag octaweb to set required k";
  if (id === "diagRes") return "Drag engine to set the thrust drop";
  if (id === "diagRoc") return "Drag board to set the separation";
  if (id === "diagDelay") return "Drag strip to set persist N";
  return "Drag the rocket";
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

export type ChartMarker = { t: number; label: string; y?: number };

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

function allowedList(id: SceneId): string {
  return chartColumns(id).join(", ");
}

export function chatBrief(id: SceneId, knobs: Knobs): string {
  const scene = sceneById(id);
  if (id === "state") {
    return String.raw`${scene.title}. Undamped spring, mass ${SPRING_M} kg, stiffness ${SPRING_K} N/m. Start height $x_0 = ${knobs.x0.toFixed(2)}\,\mathrm{m}$, start rate $v_0 = ${knobs.v0.toFixed(2)}\,\mathrm{m/s}$. Height is $x_0 \cos t + v_0 \sin t$. Rate is $-x_0 \sin t + v_0 \cos t$. Acceleration is $-x$. Drag sets $x_0$ (keeps the current rate as $v_0$ and resets time). The live chart is a phase loop of rate against height. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "step") {
    const method = knobs.method >= 0.5 ? "semi-implicit Euler (rate then height)" : "explicit Euler (both updates from the old state)";
    return String.raw`${scene.title}. True height is $\cos t$. Stepped height uses ${method} with $\Delta t = ${knobs.dt.toFixed(2)}\,\mathrm{s}$ on a unit spring ($m = k = 1$). Explicit Euler grows mechanical energy and the phase orbit spirals out; semi-implicit stays nearer the true ellipse. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "mass") {
    return `${scene.title}. Thrust input is ${knobs.thrust.toFixed(0)} N until t = ${BURN} s, then zero. Dry mass ${DRY} kg, fuel ${FUEL} kg. Height and rate integrate acceleration. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "engine") {
    const stepAt = engineStepAt(knobs.tau, knobs.lead);
    const leadNote =
      knobs.lead >= 0.5
        ? `Lead is on: command steps at ${stepAt.toFixed(2)} s (one $\\tau$ early) so actual thrust is farther along by the need mark at ${ASK_AT} s.`
        : `Lead is off: command steps at the need time ${ASK_AT} s.`;
    return String.raw`${scene.title}. Command steps to ${knobs.ask.toFixed(0)} N. ${leadNote} Lag $\tau = ${knobs.tau.toFixed(2)}\,\mathrm{s}$. Thrust is clamped to ${LIMIT} N on a 2.5 kg vehicle. Height and rate integrate actual thrust. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopOpen") {
    return `${scene.title}. Hover thrust is ${LOOP_T0.toFixed(1)} N on a ${LOOP_M} kg rocket. Extra thrust ${knobs.extraThrust.toFixed(0)} N after 1 s with no feedback. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopError") {
    return String.raw`${scene.title}. Target steps to 2 m at 2 s. Gains $K_p = ${knobs.kp}$, $K_i = ${knobs.ki}$, $K_d = ${knobs.kd}$ for the three single-mode runs. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopEquil") {
    return `${scene.title}. Start offset ${knobs.perturb.toFixed(2)} m with closed-loop hover law. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopHover") {
    const mu2 = knobs.unstable * knobs.unstable;
    return String.raw`${scene.title}. Open loop $\ddot{x} = \mu^2 x$ with $\mu = ${knobs.unstable.toFixed(1)}$ ($\mu^2 = ${mu2.toFixed(2)}$). Closed loop adds $(K_p e - K_d \dot{x})/m$ with $K_p = ${LOOP_HOVER_KP}$, $K_d = ${LOOP_HOVER_KD}$; needs $K_p/m > \mu^2$ (${(LOOP_HOVER_KP / LOOP_M).toFixed(2)} > ${mu2.toFixed(2)}). Pad clamp at height 0. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopMode") {
    return String.raw`${scene.title}. Hidden mode $\ddot{q} = \lambda^2 q$ with $\lambda = ${LOOP_HIDDEN_LAMBDA}$, coupling $\varepsilon = ${knobs.coupling.toFixed(2)}$ into height. Measured height can look calm while $q$ grows. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopSample") {
    return String.raw`${scene.title}. Sample time $\Delta t = ${knobs.dt.toFixed(2)}\,\mathrm{s}$ and measurement delay $\tau = ${knobs.tau.toFixed(2)}\,\mathrm{s}$ versus continuous PID ($K_p = 12$, $K_i = 4$, $K_d = 15$). Delay near ${LOOP_SAMPLE_DELAY_MARK.toFixed(2)} s starts to pull discrete away from continuous. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (isTurnScene(id)) return turnBrief(id, knobs);
  if (isVehicleScene(id)) return vehicleBrief(id, knobs);
  if (isDescentScene(id)) return `${descentBrief(id, knobs)} Allowed chart columns: ${allowedList(id)}.`;
  if (isPropellantScene(id)) return `${propBrief(id, knobs)} Allowed chart columns: ${allowedList(id)}.`;
  if (isFrequencyScene(id)) return `${freqBrief(id, knobs)} Allowed chart columns: ${allowedList(id)}. The live chart is a Bode plot, so a click on it does not set the time.`;
  if (isReliabilityScene(id)) {
    const clock =
      id === "fatMargin"
        ? " The live chart is load and strength against stress, so a click on it does not set a flight time."
        : id === "fatSN" || id === "fatMiner"
          ? " The horizontal axis is flights."
          : "";
    return `${reliabilityBrief(id, knobs)} Allowed chart columns: ${allowedList(id)}.${clock}`;
  }
  if (isReliability2Scene(id)) {
    const clock = isStaticChart(id)
      ? " The live chart is a full-domain curve, so a click on it does not set a flight time."
      : id === "weibHazard" || id === "weibSurvival"
        ? " The horizontal axis is flights."
        : "";
    return `${reliability2Brief(id, knobs)} Allowed chart columns: ${allowedList(id)}.${clock}`;
  }
  return `${scene.title}. Allowed chart columns: ${allowedList(id)}.`;
}
