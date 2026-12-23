import type { ControllerId, SurvivalFile, SurvivalRun } from "../lab/types";

/** Illustrative lab parameters (not SpaceX proprietary data). */
export const ILLUSTRATIVE_LAB_LABEL = "Illustrative lab parameters (not SpaceX proprietary data)";

export const DEFAULT_SEED = 2026;
export const DEFAULT_FLEET = 800;
export const MAX_FLIGHTS = 30;
export const MIN_FLEET = 500;
export const MAX_FLEET = 2000;
export const FIXED_INTERVALS = [3, 4, 6, 8, 10, 12, 15] as const;
export const GATE_SENSITIVITIES = [0.25, 0.4, 0.55, 0.7, 0.85] as const;

export type PolicyId = "run_to_failure" | "fixed_interval" | "residual_gate";
export type FailureMode = "tvc" | "structure" | "shock";

export type WeibullMode = {
  beta: number;
  eta: number;
};

export type CostParams = {
  lov: number;
  plannedRefurb: number;
  unplannedInspect: number;
};

/**
 * Default Weibull shapes, scales, and costs.
 * Illustrative lab parameters (not SpaceX proprietary data).
 */
export const ILLUSTRATIVE_WEIBULL = {
  tvc: { beta: 2.4, eta: 28 } satisfies WeibullMode,
  structure: { beta: 2.0, eta: 34 } satisfies WeibullMode,
  shock: { beta: 1.0, eta: 140 } satisfies WeibullMode,
};

/** Illustrative lab parameters (not SpaceX proprietary data). */
export const ILLUSTRATIVE_COSTS: CostParams = {
  lov: 100,
  plannedRefurb: 3,
  unplannedInspect: 4,
};

export type StressBaseline = {
  source: "survival_runs" | "fallback";
  controller: ControllerId;
  nominalQAlpha: number;
  nominalGimbalRad: number;
  nominalGLat: number;
  faultQAlpha: number;
  faultGimbalRad: number;
  faultGLat: number;
  softRate: number;
  faultRate: number;
};

/**
 * Documented deterministic nominal/fault stress presets used when
 * `/lab-data/survival_runs.json` is not staged.
 * Illustrative lab parameters (not SpaceX proprietary data).
 */
export const FALLBACK_STRESS: Record<ControllerId, Omit<StressBaseline, "source" | "controller">> = {
  pid: {
    nominalQAlpha: 835,
    nominalGimbalRad: 12.8,
    nominalGLat: 0.45,
    faultQAlpha: 2400,
    faultGimbalRad: 8.4,
    faultGLat: 0.62,
    softRate: 0.42,
    faultRate: 0.025,
  },
  mpc: {
    nominalQAlpha: 762,
    nominalGimbalRad: 4.5,
    nominalGLat: 0.58,
    faultQAlpha: 2100,
    faultGimbalRad: 6.2,
    faultGLat: 0.68,
    softRate: 0.42,
    faultRate: 0.025,
  },
  scvx: {
    nominalQAlpha: 760,
    nominalGimbalRad: 2.78,
    nominalGLat: 0.38,
    faultQAlpha: 1900,
    faultGimbalRad: 4.1,
    faultGLat: 0.46,
    softRate: 0.25,
    faultRate: 0.025,
  },
};

export type ReuseKnobs = {
  seed: number;
  fleet: number;
  maxFlights: number;
  controller: ControllerId;
  intervalK: number;
  gateSensitivity: number;
  detectionRecall: number;
  tvcBetaMul: number;
  tvcEtaMul: number;
  structureBetaMul: number;
  structureEtaMul: number;
  costs: CostParams;
  weibull: {
    tvc: WeibullMode;
    structure: WeibullMode;
    shock: WeibullMode;
  };
};

export const DEFAULT_KNOBS: ReuseKnobs = {
  seed: DEFAULT_SEED,
  fleet: DEFAULT_FLEET,
  maxFlights: MAX_FLIGHTS,
  controller: "mpc",
  intervalK: 8,
  gateSensitivity: 0.55,
  detectionRecall: 0.85,
  tvcBetaMul: 1,
  tvcEtaMul: 1,
  structureBetaMul: 1,
  structureEtaMul: 1,
  costs: { ...ILLUSTRATIVE_COSTS },
  weibull: {
    tvc: { ...ILLUSTRATIVE_WEIBULL.tvc },
    structure: { ...ILLUSTRATIVE_WEIBULL.structure },
    shock: { ...ILLUSTRATIVE_WEIBULL.shock },
  },
};

export type PolicyMetrics = {
  policy: PolicyId;
  survival: number[];
  r10: number;
  r20: number;
  r30: number;
  failures: { tvc: number; structure: number; shock: number };
  lovPer100Flights: number;
  refurbsPer100Flights: number;
  falseAlarmsPer100Flights: number;
  costPerFlight: number;
  flightsFlown: number;
  lovCount: number;
  refurbCount: number;
  falseAlarmCount: number;
};

export type ParetoPoint = {
  kind: "fixed" | "residual";
  label: string;
  k?: number;
  sensitivity?: number;
  lovPer100Flights: number;
  costPerFlight: number;
  active: boolean;
};

export type CampaignResult = {
  knobs: ReuseKnobs;
  stress: StressBaseline;
  weibullSource: "weibull_summary" | "illustrative";
  policies: Record<PolicyId, PolicyMetrics>;
  pareto: ParetoPoint[];
};

export type ModeMask = {
  tvc: boolean;
  structure: boolean;
  shock: boolean;
};

const ALL_MODES: ModeMask = { tvc: true, structure: true, shock: true };

export function mulberry32(seed: number): () => number {
  let t = seed >>> 0;
  return () => {
    t += 0x6d2b79f5;
    let r = Math.imul(t ^ (t >>> 15), 1 | t);
    r ^= r + Math.imul(r ^ (r >>> 7), 61 | r);
    return ((r ^ (r >>> 14)) >>> 0) / 4294967296;
  };
}

export function weibullInv(u: number, beta: number, eta: number): number {
  const uu = Math.min(1 - 1e-12, Math.max(1e-12, u));
  const shape = Math.max(0.05, beta);
  const scale = Math.max(1e-6, eta);
  return scale * Math.pow(-Math.log(1 - uu), 1 / shape);
}

function finite(value: number, fallback = 0): number {
  return Number.isFinite(value) ? value : fallback;
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

function median(values: number[]): number | null {
  const clean = values.filter((value) => Number.isFinite(value)).sort((a, b) => a - b);
  if (clean.length === 0) return null;
  const mid = Math.floor(clean.length / 2);
  if (clean.length % 2 === 1) return clean[mid];
  return (clean[mid - 1] + clean[mid]) / 2;
}

function isController(value: unknown): value is ControllerId {
  return value === "pid" || value === "mpc" || value === "scvx";
}

export function parseSurvivalFile(data: unknown): SurvivalFile | null {
  if (!data || typeof data !== "object") return null;
  const runs = (data as { runs?: unknown }).runs;
  if (!Array.isArray(runs) || runs.length === 0) return null;
  const parsed: SurvivalRun[] = [];
  for (const row of runs) {
    if (!row || typeof row !== "object") continue;
    const item = row as Partial<SurvivalRun>;
    if (!isController(item.controller)) continue;
    if (typeof item.max_q_alpha !== "number" || typeof item.gimbal_travel_rad !== "number") continue;
    parsed.push({
      controller: item.controller,
      fault_type: item.fault_type ?? "none",
      fault_time: finite(item.fault_time ?? 0),
      fault_severity: finite(item.fault_severity ?? 0),
      touch: item.touch ?? "hard",
      miss_m: finite(item.miss_m ?? 0),
      end_vz: finite(item.end_vz ?? 0),
      max_q_pa: finite(item.max_q_pa ?? 0),
      max_q_alpha: finite(item.max_q_alpha),
      max_g_lateral: finite(item.max_g_lateral ?? 0),
      gimbal_travel_rad: finite(item.gimbal_travel_rad),
    });
  }
  if (parsed.length === 0) return null;
  return { n_runs: parsed.length, runs: parsed };
}

export function fallbackStress(controller: ControllerId): StressBaseline {
  return { source: "fallback", controller, ...FALLBACK_STRESS[controller] };
}

export function stressFromRuns(runs: SurvivalRun[], controller: ControllerId): StressBaseline {
  const slice = runs.filter((run) => run.controller === controller);
  if (slice.length === 0) return fallbackStress(controller);
  const none = slice.filter((run) => run.fault_type === "none");
  const faults = slice.filter((run) => run.fault_type !== "none");
  const nominalPool = none.length > 0 ? none : slice.filter((run) => run.touch === "soft");
  const faultPool = faults.length > 0 ? faults : slice;
  const fallback = FALLBACK_STRESS[controller];
  const softFaults = faultPool.filter((run) => run.touch === "soft").length;
  return {
    source: "survival_runs",
    controller,
    nominalQAlpha: median(nominalPool.map((run) => run.max_q_alpha)) ?? fallback.nominalQAlpha,
    nominalGimbalRad: median(nominalPool.map((run) => run.gimbal_travel_rad)) ?? fallback.nominalGimbalRad,
    nominalGLat: median(nominalPool.map((run) => run.max_g_lateral)) ?? fallback.nominalGLat,
    faultQAlpha: median(faultPool.map((run) => run.max_q_alpha)) ?? fallback.faultQAlpha,
    faultGimbalRad: median(faultPool.map((run) => run.gimbal_travel_rad)) ?? fallback.faultGimbalRad,
    faultGLat: median(faultPool.map((run) => run.max_g_lateral)) ?? fallback.faultGLat,
    softRate: faultPool.length ? softFaults / faultPool.length : fallback.softRate,
    faultRate: fallback.faultRate,
  };
}

function readNumber(value: unknown): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

function readMode(value: unknown): WeibullMode | null {
  if (!value || typeof value !== "object") return null;
  const beta = readNumber((value as { beta?: unknown }).beta);
  const eta = readNumber((value as { eta?: unknown }).eta);
  if (beta === null || eta === null || beta <= 0 || eta <= 0) return null;
  return { beta, eta };
}

export type WeibullSummary = {
  tvc?: WeibullMode;
  structure?: WeibullMode;
  shock?: WeibullMode;
  costs?: Partial<CostParams>;
};

export function parseWeibullSummary(data: unknown): WeibullSummary | null {
  if (!data || typeof data !== "object") return null;
  const root = data as Record<string, unknown>;
  const params =
    root.parameters && typeof root.parameters === "object"
      ? (root.parameters as Record<string, unknown>)
      : root;
  const tvc = readMode(params.tvc) ?? readMode({ beta: params.beta_tvc ?? params.tvc_beta, eta: params.eta_tvc ?? params.tvc_eta });
  const structure =
    readMode(params.structure) ??
    readMode({ beta: params.beta_structure ?? params.structure_beta, eta: params.eta_structure ?? params.structure_eta });
  const shock =
    readMode(params.shock) ?? readMode({ beta: params.beta_shock ?? params.shock_beta ?? 1, eta: params.eta_shock ?? params.shock_eta });
  const costRoot =
    params.costs && typeof params.costs === "object" ? (params.costs as Record<string, unknown>) : params;
  const lov = readNumber(costRoot.lov ?? costRoot.costLov ?? costRoot.cost_lov);
  const planned = readNumber(costRoot.plannedRefurb ?? costRoot.costPlannedRefurb ?? costRoot.planned_refurb);
  const inspect = readNumber(costRoot.unplannedInspect ?? costRoot.costUnplannedInspect ?? costRoot.unplanned_inspect);
  const costs: Partial<CostParams> = {};
  if (lov !== null) costs.lov = lov;
  if (planned !== null) costs.plannedRefurb = planned;
  if (inspect !== null) costs.unplannedInspect = inspect;
  if (!tvc && !structure && !shock && Object.keys(costs).length === 0) return null;
  return { tvc: tvc ?? undefined, structure: structure ?? undefined, shock: shock ?? undefined, costs };
}

export function applyWeibullSummary(knobs: ReuseKnobs, summary: WeibullSummary | null): ReuseKnobs {
  if (!summary) return knobs;
  return {
    ...knobs,
    weibull: {
      tvc: summary.tvc ?? knobs.weibull.tvc,
      structure: summary.structure ?? knobs.weibull.structure,
      shock: summary.shock ?? knobs.weibull.shock,
    },
    costs: {
      lov: summary.costs?.lov ?? knobs.costs.lov,
      plannedRefurb: summary.costs?.plannedRefurb ?? knobs.costs.plannedRefurb,
      unplannedInspect: summary.costs?.unplannedInspect ?? knobs.costs.unplannedInspect,
    },
  };
}

export function normalizeKnobs(input: Partial<ReuseKnobs> = {}): ReuseKnobs {
  const weibull = input.weibull ?? DEFAULT_KNOBS.weibull;
  const costs = input.costs ?? DEFAULT_KNOBS.costs;
  return {
    seed: Math.trunc(finite(input.seed ?? DEFAULT_SEED, DEFAULT_SEED)),
    fleet: Math.round(clamp(finite(input.fleet ?? DEFAULT_FLEET, DEFAULT_FLEET), MIN_FLEET, MAX_FLEET)),
    maxFlights: Math.round(clamp(finite(input.maxFlights ?? MAX_FLIGHTS, MAX_FLIGHTS), 1, MAX_FLIGHTS)),
    controller: isController(input.controller) ? input.controller : "mpc",
    intervalK: Math.round(clamp(finite(input.intervalK ?? 8, 8), 3, 15)),
    gateSensitivity: clamp(finite(input.gateSensitivity ?? 0.55, 0.55), 0, 1),
    detectionRecall: clamp(finite(input.detectionRecall ?? 0.85, 0.85), 0, 1),
    tvcBetaMul: clamp(finite(input.tvcBetaMul ?? 1, 1), 0.2, 2),
    tvcEtaMul: clamp(finite(input.tvcEtaMul ?? 1, 1), 0.3, 3),
    structureBetaMul: clamp(finite(input.structureBetaMul ?? 1, 1), 0.2, 2),
    structureEtaMul: clamp(finite(input.structureEtaMul ?? 1, 1), 0.3, 3),
    costs: {
      lov: Math.max(0, finite(costs.lov, ILLUSTRATIVE_COSTS.lov)),
      plannedRefurb: Math.max(0, finite(costs.plannedRefurb, ILLUSTRATIVE_COSTS.plannedRefurb)),
      unplannedInspect: Math.max(0, finite(costs.unplannedInspect, ILLUSTRATIVE_COSTS.unplannedInspect)),
    },
    weibull: {
      tvc: {
        beta: clamp(finite(weibull.tvc?.beta ?? ILLUSTRATIVE_WEIBULL.tvc.beta, ILLUSTRATIVE_WEIBULL.tvc.beta), 0.8, 3.5),
        eta: Math.max(0.5, finite(weibull.tvc?.eta ?? ILLUSTRATIVE_WEIBULL.tvc.eta, ILLUSTRATIVE_WEIBULL.tvc.eta)),
      },
      structure: {
        beta: clamp(
          finite(weibull.structure?.beta ?? ILLUSTRATIVE_WEIBULL.structure.beta, ILLUSTRATIVE_WEIBULL.structure.beta),
          0.8,
          3.5,
        ),
        eta: Math.max(0.5, finite(weibull.structure?.eta ?? ILLUSTRATIVE_WEIBULL.structure.eta, ILLUSTRATIVE_WEIBULL.structure.eta)),
      },
      shock: {
        beta: clamp(finite(weibull.shock?.beta ?? ILLUSTRATIVE_WEIBULL.shock.beta, ILLUSTRATIVE_WEIBULL.shock.beta), 0.8, 3.5),
        eta: Math.max(0.5, finite(weibull.shock?.eta ?? ILLUSTRATIVE_WEIBULL.shock.eta, ILLUSTRATIVE_WEIBULL.shock.eta)),
      },
    },
  };
}

type FlightDraw = {
  uFault: number;
  uRecover: number;
  uJitter: number;
  uDetect: number;
  uFalse: number;
};

type BoosterDraw = {
  tvc: number[];
  structure: number[];
  shock: number[];
  flights: FlightDraw[];
};

function drawCampaign(seed: number, fleet: number, maxFlights: number, lives: number): BoosterDraw[] {
  const rng = mulberry32(seed);
  const boosters: BoosterDraw[] = [];
  for (let i = 0; i < fleet; i += 1) {
    const tvc: number[] = [];
    const structure: number[] = [];
    const shock: number[] = [];
    for (let k = 0; k < lives; k += 1) {
      tvc.push(rng());
      structure.push(rng());
      shock.push(rng());
    }
    const flights: FlightDraw[] = [];
    for (let f = 0; f < maxFlights; f += 1) {
      flights.push({
        uFault: rng(),
        uRecover: rng(),
        uJitter: rng(),
        uDetect: rng(),
        uFalse: rng(),
      });
    }
    boosters.push({ tvc, structure, shock, flights });
  }
  return boosters;
}

function resolvedModes(knobs: ReuseKnobs) {
  return {
    tvc: {
      beta: clamp(knobs.weibull.tvc.beta * knobs.tvcBetaMul, 0.8, 3.5),
      eta: Math.max(0.5, knobs.weibull.tvc.eta * knobs.tvcEtaMul),
    },
    structure: {
      beta: clamp(knobs.weibull.structure.beta * knobs.structureBetaMul, 0.8, 3.5),
      eta: Math.max(0.5, knobs.weibull.structure.eta * knobs.structureEtaMul),
    },
    shock: {
      beta: knobs.weibull.shock.beta,
      eta: knobs.weibull.shock.eta,
    },
  };
}

function stressForFlight(stress: StressBaseline, draw: FlightDraw) {
  const jitter = 0.92 + 0.16 * draw.uJitter;
  const faulted = draw.uFault < stress.faultRate;
  const qAlpha = (faulted ? stress.faultQAlpha : stress.nominalQAlpha) * jitter;
  const gimbal = (faulted ? stress.faultGimbalRad : stress.nominalGimbalRad) * jitter;
  const unrecovered = faulted && draw.uRecover >= stress.softRate;
  return { qAlpha, gimbal, unrecovered };
}

function emptyMetrics(policy: PolicyId, maxFlights: number): PolicyMetrics {
  return {
    policy,
    survival: Array.from({ length: maxFlights }, () => 0),
    r10: 0,
    r20: 0,
    r30: 0,
    failures: { tvc: 0, structure: 0, shock: 0 },
    lovPer100Flights: 0,
    refurbsPer100Flights: 0,
    falseAlarmsPer100Flights: 0,
    costPerFlight: 0,
    flightsFlown: 0,
    lovCount: 0,
    refurbCount: 0,
    falseAlarmCount: 0,
  };
}

function survivalAt(curve: number[], flight: number): number {
  if (curve.length === 0) return 0;
  const index = Math.min(curve.length, Math.max(1, flight)) - 1;
  return finite(curve[index]);
}

function simulatePolicy(
  knobs: ReuseKnobs,
  stress: StressBaseline,
  draws: BoosterDraw[],
  policy: PolicyId,
  modes: ModeMask,
): PolicyMetrics {
  const maxFlights = knobs.maxFlights;
  const fleet = draws.length;
  const resolved = resolvedModes(knobs);
  const refQ = Math.max(1e-6, stress.nominalQAlpha);
  const refGimbal = Math.max(1e-6, stress.nominalGimbalRad);
  const aliveAfter = Array.from({ length: maxFlights }, () => 0);
  const metrics = emptyMetrics(policy, maxFlights);
  const gateThreshold = 0.92 - 0.62 * knobs.gateSensitivity;
  const falseAlarmRate = 0.012 + 0.11 * knobs.gateSensitivity;

  for (const booster of draws) {
    let tvcDamage = 0;
    let structureDamage = 0;
    let shockDamage = 0;
    let tvcLifeI = 0;
    let structureLifeI = 0;
    let tvcLife = weibullInv(booster.tvc[0], resolved.tvc.beta, resolved.tvc.eta);
    let structureLife = weibullInv(booster.structure[0], resolved.structure.beta, resolved.structure.eta);
    const shockLife = weibullInv(booster.shock[0], resolved.shock.beta, resolved.shock.eta);
    let alive = true;

    for (let flight = 1; flight <= maxFlights; flight += 1) {
      if (!alive) break;
      const draw = booster.flights[flight - 1];
      const load = stressForFlight(stress, draw);
      metrics.flightsFlown += 1;

      if (modes.tvc) tvcDamage += load.gimbal / refGimbal;
      if (modes.structure) structureDamage += (load.qAlpha / refQ) ** 2;
      if (modes.shock) shockDamage += 1;

      let failed: FailureMode | null = null;
      if (modes.tvc && tvcDamage >= tvcLife) failed = "tvc";
      else if (modes.structure && structureDamage >= structureLife) failed = "structure";
      else if (modes.shock && shockDamage >= shockLife) failed = "shock";
      else if (modes.shock && load.unrecovered) failed = "shock";

      if (failed) {
        alive = false;
        metrics.lovCount += 1;
        metrics.failures[failed] += 1;
        break;
      }

      aliveAfter[flight - 1] += 1;

      if (flight >= maxFlights) break;

      if (policy === "fixed_interval" && flight % knobs.intervalK === 0) {
        tvcDamage = 0;
        structureDamage = 0;
        tvcLifeI = Math.min(tvcLifeI + 1, booster.tvc.length - 1);
        structureLifeI = Math.min(structureLifeI + 1, booster.structure.length - 1);
        tvcLife = weibullInv(booster.tvc[tvcLifeI], resolved.tvc.beta, resolved.tvc.eta);
        structureLife = weibullInv(booster.structure[structureLifeI], resolved.structure.beta, resolved.structure.eta);
        metrics.refurbCount += 1;
      }

      if (policy === "residual_gate") {
        const tvcWear = modes.tvc ? tvcDamage / Math.max(tvcLife, 1e-9) : 0;
        const structureWear = modes.structure ? structureDamage / Math.max(structureLife, 1e-9) : 0;
        const proxy = Math.max(tvcWear, structureWear);
        if (proxy >= gateThreshold) {
          if (draw.uDetect < knobs.detectionRecall) {
            tvcDamage = 0;
            structureDamage = 0;
            tvcLifeI = Math.min(tvcLifeI + 1, booster.tvc.length - 1);
            structureLifeI = Math.min(structureLifeI + 1, booster.structure.length - 1);
            tvcLife = weibullInv(booster.tvc[tvcLifeI], resolved.tvc.beta, resolved.tvc.eta);
            structureLife = weibullInv(booster.structure[structureLifeI], resolved.structure.beta, resolved.structure.eta);
            metrics.refurbCount += 1;
          }
        } else if (draw.uFalse < falseAlarmRate) {
          metrics.falseAlarmCount += 1;
        }
      }
    }
  }

  metrics.survival = aliveAfter.map((count) => finite(fleet ? count / fleet : 0));
  metrics.r10 = survivalAt(metrics.survival, 10);
  metrics.r20 = survivalAt(metrics.survival, 20);
  metrics.r30 = survivalAt(metrics.survival, Math.min(30, maxFlights));
  const flights = Math.max(1, metrics.flightsFlown);
  metrics.lovPer100Flights = finite((100 * metrics.lovCount) / flights);
  metrics.refurbsPer100Flights = finite((100 * metrics.refurbCount) / flights);
  metrics.falseAlarmsPer100Flights = finite((100 * metrics.falseAlarmCount) / flights);
  const totalCost =
    metrics.lovCount * knobs.costs.lov +
    metrics.refurbCount * knobs.costs.plannedRefurb +
    metrics.falseAlarmCount * knobs.costs.unplannedInspect;
  metrics.costPerFlight = finite(totalCost / flights);
  return metrics;
}

export function runPolicy(
  knobsInput: Partial<ReuseKnobs>,
  stress: StressBaseline,
  policy: PolicyId,
  modes: ModeMask = ALL_MODES,
): PolicyMetrics {
  const knobs = normalizeKnobs(knobsInput);
  const draws = drawCampaign(knobs.seed, knobs.fleet, knobs.maxFlights, 16);
  return simulatePolicy(knobs, stress, draws, policy, modes);
}

export function runCampaign(
  knobsInput: Partial<ReuseKnobs> = {},
  options: {
    survival?: SurvivalFile | null;
    weibullSummary?: WeibullSummary | null;
    includePareto?: boolean;
  } = {},
): CampaignResult {
  let knobs = normalizeKnobs(knobsInput);
  const weibullSource = options.weibullSummary ? "weibull_summary" : "illustrative";
  knobs = applyWeibullSummary(knobs, options.weibullSummary ?? null);
  knobs = normalizeKnobs(knobs);
  const stress = options.survival
    ? stressFromRuns(options.survival.runs, knobs.controller)
    : fallbackStress(knobs.controller);
  const draws = drawCampaign(knobs.seed, knobs.fleet, knobs.maxFlights, 16);
  const policies = {
    run_to_failure: simulatePolicy(knobs, stress, draws, "run_to_failure", ALL_MODES),
    fixed_interval: simulatePolicy(knobs, stress, draws, "fixed_interval", ALL_MODES),
    residual_gate: simulatePolicy(knobs, stress, draws, "residual_gate", ALL_MODES),
  };

  const pareto: ParetoPoint[] = [];
  if (options.includePareto !== false) {
    for (const k of FIXED_INTERVALS) {
      const metrics = simulatePolicy({ ...knobs, intervalK: k }, stress, draws, "fixed_interval", ALL_MODES);
      pareto.push({
        kind: "fixed",
        label: `K = ${k}`,
        k,
        lovPer100Flights: metrics.lovPer100Flights,
        costPerFlight: metrics.costPerFlight,
        active: k === knobs.intervalK,
      });
    }
    for (const sensitivity of GATE_SENSITIVITIES) {
      const metrics = simulatePolicy({ ...knobs, gateSensitivity: sensitivity }, stress, draws, "residual_gate", ALL_MODES);
      pareto.push({
        kind: "residual",
        label: `gate ${sensitivity.toFixed(2)}`,
        sensitivity,
        lovPer100Flights: metrics.lovPer100Flights,
        costPerFlight: metrics.costPerFlight,
        active: Math.abs(sensitivity - knobs.gateSensitivity) < 1e-9,
      });
    }
  }

  return { knobs, stress, weibullSource, policies, pareto };
}

export function metricsAreFinite(metrics: PolicyMetrics): boolean {
  const values = [
    metrics.r10,
    metrics.r20,
    metrics.r30,
    metrics.lovPer100Flights,
    metrics.refurbsPer100Flights,
    metrics.falseAlarmsPer100Flights,
    metrics.costPerFlight,
    metrics.flightsFlown,
    ...metrics.survival,
    metrics.failures.tvc,
    metrics.failures.structure,
    metrics.failures.shock,
  ];
  return values.every((value) => Number.isFinite(value));
}
