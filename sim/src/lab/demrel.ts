// Demonstrated reliability math for /lab/demrel.
// Frequentist test sizing uses the exact Clopper-Pearson lower bound.
// Bayesian updating is conjugate Beta-Binomial.
// Reliability growth is the Crow-AMSAA / Duane NHPP on flight number.
// Zero DOM or React imports.

import type { SceneId } from "../scenes/types";
import {
  ELECTRON_FLIGHTS,
  FALCON9_FLIGHTS,
  STARSHIP_FLIGHTS,
  type ProgramFlight,
} from "./demrelHistory";

export type { ProgramFlight };

export const GCAT_CITE = "Jonathan C. McDowell, GCAT, https://planet4589.org/space/gcat, CC BY 4.0";
export const GCAT_UPDATED = "2026-12-22";
export const ATLAS_BUILT = "2026-12-23";
export const LL2_CITE = "Launch Library 2, The Space Devs, https://ll.thespacedevs.com";

export const NASA_STD_5012_URL = "https://standards.nasa.gov/standard/NASA/NASA-STD-5012";
export const SMC_S_016_URL = "https://explorers.larc.nasa.gov/2019APSMEX/MO/pdf_files/SMC-S-016_05SEP2014.pdf";
export const MIL_HDBK_189C_URL = "https://quicksearch.dla.mil/qsDocDetails.aspx?ident_number=53928";

export type PriorPresetId = "uniform" | "skeptical" | "heritage";

export type PriorPreset = {
  id: PriorPresetId;
  label: string;
  alpha0: number;
  beta0: number;
  note: string;
};

export const PRIOR_PRESETS: PriorPreset[] = [
  {
    id: "uniform",
    label: "Uniform Beta(1,1)",
    alpha0: 1,
    beta0: 1,
    note: "A flat prior treats every reliability from 0 to 1 as equally plausible before any test.",
  },
  {
    id: "skeptical",
    label: "Skeptical Beta(2,2)",
    alpha0: 2,
    beta0: 2,
    note: "A skeptical prior puts a little mass near one-half, so a short success run moves the mean less than a flat prior.",
  },
  {
    id: "heritage",
    label: "Heritage Beta(18,2)",
    alpha0: 18,
    beta0: 2,
    note: "A heritage prior is a teaching stand-in for a vehicle family that already flew well, with mean 0.90 before the new campaign.",
  },
];

export type BetaPosterior = {
  alpha: number;
  beta: number;
  mean: number;
  variance: number;
  lowerCredibleBound: number;
  pdf: Array<[number, number]>;
};

export type CrowAmsaaFit = {
  beta: number;
  lambda: number;
  failures: number;
  trials: number;
  failureTrials: number[];
  intensity: Array<[number, number]>;
  cumulativeReliability: Array<[number, number]>;
  cumulativeMtbf: Array<[number, number]>;
  badge: "Improving" | "Flat" | "Degrading" | "No failures";
};

export type ProgramHistory = {
  id: "falcon9" | "starship" | "electron";
  name: string;
  shortName: string;
  flights: ProgramFlight[];
  sourceNote: string;
  scopeNote: string;
};

export type QualSubsystem = {
  id: string;
  name: string;
  testType: string;
  unit: string;
  target: number;
  defaultCompleted: number;
  explanation: string;
  standardNote: string;
  dynamicsSceneId: SceneId;
  labPath: string;
};

const MAX_TESTS = 20_000;
const PDF_POINTS = 96;
const EPS = 1e-14;

function clamp(value: number, lo: number, hi: number): number {
  if (!Number.isFinite(value)) return lo;
  return Math.min(hi, Math.max(lo, value));
}

function finiteOr(value: number, fallback: number): number {
  return Number.isFinite(value) ? value : fallback;
}

/** Lanczos log-gamma, accurate enough for binomial and Beta work on this page. */
export function logGamma(z: number): number {
  if (!(z > 0) || !Number.isFinite(z)) return Number.POSITIVE_INFINITY;
  const cof = [
    76.18009172947146, -86.50532032941677, 24.01409824083091, -1.231739572450155, 0.001208650973866179,
    -0.000005395239384953,
  ];
  let x = z;
  let y = z;
  let tmp = x + 5.5;
  tmp -= (x + 0.5) * Math.log(tmp);
  let ser = 1.000000000190015;
  for (const c of cof) {
    y += 1;
    ser += c / y;
  }
  return -tmp + Math.log((2.5066282746310005 * ser) / x);
}

function logBeta(a: number, b: number): number {
  return logGamma(a) + logGamma(b) - logGamma(a + b);
}

function betaContinuedFraction(x: number, a: number, b: number): number {
  const maxIter = 200;
  const tiny = 1e-30;
  const qab = a + b;
  const qap = a + 1;
  const qam = a - 1;
  let c = 1;
  let d = 1 - (qab * x) / qap;
  if (Math.abs(d) < tiny) d = tiny;
  d = 1 / d;
  let h = d;
  for (let m = 1; m <= maxIter; m += 1) {
    const m2 = 2 * m;
    let aa = (m * (b - m) * x) / ((qam + m2) * (a + m2));
    d = 1 + aa * d;
    if (Math.abs(d) < tiny) d = tiny;
    c = 1 + aa / c;
    if (Math.abs(c) < tiny) c = tiny;
    d = 1 / d;
    h *= d * c;
    aa = (-(a + m) * (qab + m) * x) / ((a + m2) * (qap + m2));
    d = 1 + aa * d;
    if (Math.abs(d) < tiny) d = tiny;
    c = 1 + aa / c;
    if (Math.abs(c) < tiny) c = tiny;
    d = 1 / d;
    const del = d * c;
    h *= del;
    if (Math.abs(del - 1) < 3e-14) break;
  }
  return h;
}

/** Regularized incomplete beta I_x(a, b). */
export function betainc(x: number, a: number, b: number): number {
  if (!(a > 0) || !(b > 0) || !Number.isFinite(x)) return 0;
  if (x <= 0) return 0;
  if (x >= 1) return 1;
  const front = Math.exp(a * Math.log(x) + b * Math.log(1 - x) - logBeta(a, b));
  if (x < (a + 1) / (a + b + 2)) {
    return clamp((front * betaContinuedFraction(x, a, b)) / a, 0, 1);
  }
  return clamp(1 - (front * betaContinuedFraction(1 - x, b, a)) / b, 0, 1);
}

/** Inverse of the Beta(a, b) CDF by bisection on the regularized incomplete beta. */
export function betaInv(p: number, a: number, b: number): number {
  const target = clamp(p, 0, 1);
  if (!(a > 0) || !(b > 0)) return 0;
  if (target <= 0) return 0;
  if (target >= 1) return 1;
  let lo = 0;
  let hi = 1;
  for (let i = 0; i < 80; i += 1) {
    const mid = 0.5 * (lo + hi);
    if (betainc(mid, a, b) < target) lo = mid;
    else hi = mid;
  }
  return 0.5 * (lo + hi);
}

export function betaPdf(x: number, a: number, b: number): number {
  if (!(a > 0) || !(b > 0) || !(x > 0) || !(x < 1)) {
    if (x === 0 && a === 1 && b >= 1) return finiteOr(b, 0);
    if (x === 1 && b === 1 && a >= 1) return finiteOr(a, 0);
    if (x === 0 && a > 1) return 0;
    if (x === 1 && b > 1) return 0;
    return 0;
  }
  const logDensity = (a - 1) * Math.log(x) + (b - 1) * Math.log(1 - x) - logBeta(a, b);
  return finiteOr(Math.exp(logDensity), 0);
}

/**
 * One-sided Clopper-Pearson lower bound on reliability.
 * After `successes` successes in `trials` Bernoulli trials, this is the
 * reliability that would make the observed success count look like a
 * (1 - confidence) tail.
 */
export function clopperPearsonLower(successes: number, trials: number, confidence: number): number {
  const n = Math.max(0, Math.floor(trials));
  const s = Math.max(0, Math.min(n, Math.floor(successes)));
  const c = clamp(confidence, 0, 1);
  if (n <= 0 || s <= 0) return 0;
  if (c <= 0) return 1;
  if (c >= 1) return 0;
  if (s === n) return clamp((1 - c) ** (1 / n), 0, 1);
  return clamp(betaInv(1 - c, s, n - s + 1), 0, 1);
}

/**
 * Smallest n such that seeing at most `allowedFailures` failures still
 * leaves the Clopper-Pearson lower bound at or above `reliability`.
 * For zero failures this matches n = ceil(ln(1-C) / ln(R)).
 */
export function requiredTests(reliability: number, confidence: number, allowedFailures: number): number {
  const r = clamp(reliability, EPS, 1 - EPS);
  const c = clamp(confidence, EPS, 1 - EPS);
  const k = Math.max(0, Math.floor(allowedFailures));
  if (k === 0) {
    const n = Math.ceil(Math.log(1 - c) / Math.log(r) - 1e-12);
    return Math.max(1, n);
  }
  let lo = k + 1;
  let hi = k + 1;
  while (hi < MAX_TESTS && clopperPearsonLower(hi - k, hi, c) + 1e-12 < r) {
    hi = Math.min(MAX_TESTS, hi * 2);
  }
  while (lo < hi) {
    const mid = Math.floor((lo + hi) / 2);
    if (clopperPearsonLower(mid - k, mid, c) + 1e-12 >= r) hi = mid;
    else lo = mid + 1;
  }
  return lo;
}

export function zeroFailureClosedForm(reliability: number, confidence: number): number {
  return requiredTests(reliability, confidence, 0);
}

function sampleBetaPdf(a: number, b: number): Array<[number, number]> {
  const points: Array<[number, number]> = [];
  for (let i = 0; i <= PDF_POINTS; i += 1) {
    const r = i / PDF_POINTS;
    const x = r <= 0 ? 1e-6 : r >= 1 ? 1 - 1e-6 : r;
    points.push([r, finiteOr(betaPdf(x, a, b), 0)]);
  }
  return points;
}

export function betaPosterior(
  alpha0: number,
  beta0: number,
  successes: number,
  failures: number,
  credibleLevel = 0.9,
): BetaPosterior {
  const a0 = Math.max(EPS, finiteOr(alpha0, 1));
  const b0 = Math.max(EPS, finiteOr(beta0, 1));
  const s = Math.max(0, finiteOr(successes, 0));
  const f = Math.max(0, finiteOr(failures, 0));
  const alpha = a0 + s;
  const beta = b0 + f;
  const denom = alpha + beta;
  const mean = denom > 0 ? alpha / denom : 0.5;
  const variance = denom > 0 ? (alpha * beta) / (denom * denom * (denom + 1)) : 0;
  const lowerCredibleBound = betaInv(1 - clamp(credibleLevel, EPS, 1 - EPS), alpha, beta);
  return {
    alpha,
    beta,
    mean: finiteOr(mean, 0.5),
    variance: finiteOr(variance, 0),
    lowerCredibleBound: finiteOr(lowerCredibleBound, 0),
    pdf: sampleBetaPdf(alpha, beta),
  };
}

export function priorPdf(alpha0: number, beta0: number): Array<[number, number]> {
  return sampleBetaPdf(Math.max(EPS, alpha0), Math.max(EPS, beta0));
}

export function growthBadge(beta: number, failures: number): CrowAmsaaFit["badge"] {
  if (failures <= 0) return "No failures";
  if (!Number.isFinite(beta)) return "Flat";
  if (beta < 0.95) return "Improving";
  if (beta > 1.05) return "Degrading";
  return "Flat";
}

/**
 * Crow-AMSAA MLE on a flight-numbered sequence.
 * Failure times are the flight numbers of unsuccessful trials.
 * Observation is treated as flight-terminated at `totalTrials`.
 */
export function fitCrowAmsaa(failureTrials: number[], totalTrials: number): CrowAmsaaFit {
  const trials = Math.max(0, Math.floor(totalTrials));
  const times = failureTrials
    .map((value) => Math.floor(value))
    .filter((value) => value >= 1 && value <= trials)
    .sort((a, b) => a - b);
  const failures = times.length;
  const intensity: Array<[number, number]> = [];
  const cumulativeReliability: Array<[number, number]> = [];
  const cumulativeMtbf: Array<[number, number]> = [];

  if (trials <= 0) {
    return {
      beta: 1,
      lambda: 0,
      failures: 0,
      trials: 0,
      failureTrials: [],
      intensity: [[1, 0]],
      cumulativeReliability: [[1, 1]],
      cumulativeMtbf: [[1, 1]],
      badge: "No failures",
    };
  }

  if (failures === 0) {
    for (let t = 1; t <= trials; t += 1) {
      intensity.push([t, 0]);
      cumulativeReliability.push([t, 1]);
      cumulativeMtbf.push([t, t]);
    }
    return {
      beta: 1,
      lambda: 0,
      failures: 0,
      trials,
      failureTrials: [],
      intensity,
      cumulativeReliability,
      cumulativeMtbf,
      badge: "No failures",
    };
  }

  let logSum = 0;
  for (const time of times) {
    const ratio = trials / Math.max(time, EPS);
    logSum += Math.log(Math.max(ratio, 1 + EPS));
  }
  const beta = logSum > EPS ? failures / logSum : 8;
  const lambda = failures / trials ** beta;
  for (let t = 1; t <= trials; t += 1) {
    const rho = lambda * beta * t ** (beta - 1);
    const expectedFailures = lambda * t ** beta;
    const reliability = clamp(1 - expectedFailures / t, 0, 1);
    const mtbf = expectedFailures > EPS ? t / expectedFailures : t;
    intensity.push([t, finiteOr(rho, 0)]);
    cumulativeReliability.push([t, finiteOr(reliability, 0)]);
    cumulativeMtbf.push([t, finiteOr(mtbf, t)]);
  }

  return {
    beta: finiteOr(beta, 1),
    lambda: finiteOr(lambda, 0),
    failures,
    trials,
    failureTrials: times,
    intensity,
    cumulativeReliability,
    cumulativeMtbf,
    badge: growthBadge(beta, failures),
  };
}

export function failureTrialsOf(flights: ProgramFlight[]): number[] {
  return flights.filter((flight) => !flight.success).map((flight) => flight.n);
}

export function empiricalCumulativeSuccess(flights: ProgramFlight[]): Array<[number, number]> {
  let successes = 0;
  return flights.map((flight) => {
    if (flight.success) successes += 1;
    return [flight.n, successes / flight.n];
  });
}

export function programCounts(flights: ProgramFlight[]): { trials: number; successes: number; failures: number } {
  const trials = flights.length;
  const successes = flights.filter((flight) => flight.success).length;
  return { trials, successes, failures: trials - successes };
}

export const PROGRAM_HISTORIES: ProgramHistory[] = [
  {
    id: "falcon9",
    name: "Falcon 9",
    shortName: "Falcon 9",
    flights: FALCON9_FLIGHTS,
    sourceNote: `${GCAT_CITE}. Tables updated ${GCAT_UPDATED}. Recovery overlays from the local failure atlas built ${ATLAS_BUILT} (${LL2_CITE}).`,
    scopeNote:
      "Every GCAT Falcon 9 orbital attempt in O.tsv and F.tsv, numbered by date. Falcon Heavy, Falcon 9R hops, the 19 Jan 2020 in-flight abort, and the Amos-6 pad explosion on 1 Sep 2016 stay out of the flight count. A flight counts as a success only when LaunchCode ends in S, so CRS-1 (OS85) is a partial score and stays a non-success here.",
  },
  {
    id: "starship",
    name: "Starship IFT-1 through Flight 16",
    shortName: "Starship",
    flights: STARSHIP_FLIGHTS,
    sourceNote: `${GCAT_CITE}. Tables updated ${GCAT_UPDATED}. Recovery and reentry overlays from the local failure atlas built ${ATLAS_BUILT} (${LL2_CITE}).`,
    scopeNote:
      "Integrated Super Heavy and Ship flights from Flight 1 on 20 Apr 2023 through Flight 16 on 21 Dec 2026. High-altitude SN hops stay out. GCAT LaunchCode is the success flag. A later ship or booster recovery loss is noted and does not rewrite that code.",
  },
  {
    id: "electron",
    name: "Electron",
    shortName: "Electron",
    flights: ELECTRON_FLIGHTS,
    sourceNote: `${GCAT_CITE}. Tables updated ${GCAT_UPDATED}.`,
    scopeNote:
      "Every GCAT Electron launch in O.tsv and F.tsv, from It's A Test on 25 May 2017 through the December 2026 flights in this extract.",
  },
];

export function programById(id: ProgramHistory["id"]): ProgramHistory {
  return PROGRAM_HISTORIES.find((program) => program.id === id) ?? PROGRAM_HISTORIES[0];
}

export const DEFAULT_QUAL_SUBSYSTEMS: QualSubsystem[] = [
  {
    id: "propulsion",
    name: "Propulsion / Turbopump",
    testType: "Hot-fire life",
    unit: "hot-fire cycles",
    target: 8,
    defaultCompleted: 3,
    explanation:
      "A hot-fire life test runs the engine or turbopump for a multiple of the flight burn so wear, bearing heat, and start cycles show up before the vehicle flies.",
    standardNote:
      "NASA-STD-5012C asks LCF analysis for 4.0 times service life, and asks pump-fed hot-fire qualification for twice the expected service life. This row uses a short 4× teaching lot so the life-factor idea is visible. It is a lab stand-in, not a copied SpaceX factor.",
    dynamicsSceneId: "propNozzle",
    labPath: "/lab/systems?event=propulsion",
  },
  {
    id: "tank",
    name: "Cryo Tank & COPV",
    testType: "Cryo proof and cycle",
    unit: "proof / cycle tests",
    target: 20,
    defaultCompleted: 8,
    explanation:
      "A cryogenic tank or COPV is proofed above flight pressure and cycled cold so a liner, weld, or composite wrap that will leak or burst does so on the stand.",
    standardNote:
      "Teaching default proof and cycle counts. Public vehicle specs quote proof and burst margins; this row does not invent a proprietary burst factor.",
    dynamicsSceneId: "turnSlosh",
    labPath: "/lab/systems?event=tanks",
  },
  {
    id: "tvc",
    name: "TVC Actuators",
    testType: "Duty-cycle life",
    unit: "duty cycles",
    target: 40,
    defaultCompleted: 12,
    explanation:
      "A thrust-vector actuator is cycled through the gimbal angles and rates the flight computer will ask for, including the hold at max deflection.",
    standardNote:
      "Teaching default duty-cycle target. MIL-HDBK-189C is the reliability-growth handbook for this kind of test-analyze-and-fix campaign.",
    dynamicsSceneId: "turnGimbal",
    labPath: "/lab/systems?event=tvcGimbal",
  },
  {
    id: "avionics",
    name: "Avionics & Flight Computer",
    testType: "Random vibe and thermal-vac",
    unit: "vibe / thermal-vac runs",
    target: 6,
    defaultCompleted: 2,
    explanation:
      "Random vibration and thermal-vacuum runs shake and bake the flight computer, IMU, and harness so a connector or solder joint fails on the stand.",
    standardNote:
      "Teaching default environmental lot. SMC-S-016 is the public Space Systems Command test-requirements document for launch vehicles.",
    dynamicsSceneId: "diagRes",
    labPath: "/lab/systems?event=gnc",
  },
  {
    id: "tps",
    name: "TPS / Stage Sep",
    testType: "Pyro and separation shock",
    unit: "shock / sep tests",
    target: 6,
    defaultCompleted: 2,
    explanation:
      "Stage separation and heat-shield closeout are fired or shocked on a flight-like joint so a frangible nut, pusher, or tile bond that will fail does so before flight.",
    standardNote:
      "Teaching default shock and separation lot. NASA-STD-5012 covers liquid propulsion strength and life; separation shock is the matching vehicle-level check.",
    dynamicsSceneId: "loadEnv",
    labPath: "/lab/systems?event=tpsTiles",
  },
];

export function seriesReliability(values: number[]): number {
  if (values.length === 0) return 1;
  return values.reduce((product, value) => product * clamp(value, 0, 1), 1);
}

export function formatReliability(value: number): string {
  if (!Number.isFinite(value)) return "n/a";
  return value.toFixed(4);
}

export function formatPercent(value: number): string {
  if (!Number.isFinite(value)) return "n/a";
  return `${(value * 100).toFixed(2)}%`;
}

export function priorById(id: PriorPresetId): PriorPreset {
  return PRIOR_PRESETS.find((preset) => preset.id === id) ?? PRIOR_PRESETS[0];
}
