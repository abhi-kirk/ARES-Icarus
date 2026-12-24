// Exact fault-tree PRA for a compact coherent tree.
// MOCUS builds minimal cut sets. Top-event probability is exact: recursive
// independent evaluation when every basic event is unique, otherwise
// inclusion-exclusion over those cut sets. Common-cause uses the beta-factor
// model: each member keeps independent residual (1-β)Q, and a shared event
// of probability β Q̄ fails the whole redundant group.

import type { SceneId } from "../scenes/types";

export type GateKind = "OR" | "AND" | "K_OF_N";
export type InjectionMode = "nominal" | "degraded" | "failed";

export type MishapRef = {
  launchTag: string;
  mission: string;
  url: string;
  note: string;
};

export type BasicEvent = {
  kind: "basic";
  id: string;
  name: string;
  role: string;
  mechanism: string;
  signature: string;
  p: number;
  dynamicsSceneId: SceneId;
  mishaps: MishapRef[];
};

export type GateNode = {
  kind: "gate";
  id: string;
  name: string;
  role: string;
  gate: GateKind;
  k?: number;
  children: FaultNode[];
  ccfGroup?: string;
};

export type FaultNode = BasicEvent | GateNode;

export type CutSet = {
  events: string[];
  order: number;
};

export type AnalysisOptions = {
  probabilities?: Record<string, number>;
  injections?: Record<string, InjectionMode>;
  beta?: number;
  betaByGroup?: Record<string, number>;
};

export type ImportanceRow = {
  id: string;
  name: string;
  p: number;
  birnbaum: number;
  fussellVesely: number;
  raw: number;
};

export type RankedCutSet = CutSet & {
  probability: number;
  contribution: number;
  active: boolean;
};

export type FaultTreeAnalysis = {
  pLov: number;
  cutSets: RankedCutSet[];
  importance: ImportanceRow[];
  orderOne: string[];
  failedIds: string[];
  nodeProbability: Record<string, number>;
  nodeFailed: Record<string, boolean>;
  method: "independent-recursive" | "inclusion-exclusion";
};

export const PRA_PRIOR_LABEL = "Illustrative PRA lab priors, not proprietary SpaceX data";
export const DEFAULT_CCF_BETA = 0.08;
export const CCF_BETA_MAX = 0.25;
export const DEGRADED_FACTOR = 10;

type EvalBasic = { kind: "basic"; id: string; p: number };
type EvalGate = { kind: "gate"; id: string; gate: GateKind; k?: number; children: EvalNode[] };
type EvalNode = EvalBasic | EvalGate;

function clamp01(value: number): number {
  if (!Number.isFinite(value)) return 0;
  if (value <= 0) return 0;
  if (value >= 1) return 1;
  return value;
}

function uniqueSorted(ids: string[]): string[] {
  return [...new Set(ids)].sort();
}

function cutKey(ids: string[]): string {
  return uniqueSorted(ids).join("|");
}

function isSubset(inner: string[], outer: string[]): boolean {
  if (inner.length > outer.length) return false;
  const bag = new Set(outer);
  return inner.every((id) => bag.has(id));
}

export function walkBasics(node: FaultNode): BasicEvent[] {
  if (node.kind === "basic") return [node];
  return node.children.flatMap(walkBasics);
}

export function walkGates(node: FaultNode): GateNode[] {
  if (node.kind === "basic") return [];
  return [node, ...node.children.flatMap(walkGates)];
}

export function findNode(node: FaultNode, id: string): FaultNode | null {
  if (node.id === id) return node;
  if (node.kind === "basic") return null;
  for (const child of node.children) {
    const found = findNode(child, id);
    if (found) return found;
  }
  return null;
}

export function basicEventMap(tree: FaultNode): Map<string, BasicEvent> {
  return new Map(walkBasics(tree).map((event) => [event.id, event]));
}

function injectedProbability(base: number, mode: InjectionMode | undefined): number {
  if (mode === "failed") return 1;
  if (mode === "degraded") return clamp01(base * DEGRADED_FACTOR);
  return clamp01(base);
}

export function effectiveHardwareProbabilities(tree: FaultNode, options: AnalysisOptions = {}): Record<string, number> {
  const out: Record<string, number> = {};
  for (const event of walkBasics(tree)) {
    const slider = options.probabilities?.[event.id];
    const base = slider === undefined ? event.p : slider;
    out[event.id] = injectedProbability(base, options.injections?.[event.id]);
  }
  return out;
}

function groupBeta(group: string | undefined, options: AnalysisOptions): number {
  if (!group) return 0;
  const specific = options.betaByGroup?.[group];
  if (specific !== undefined) return clamp01(specific);
  return clamp01(options.beta ?? 0);
}

function mean(values: number[]): number {
  if (values.length === 0) return 0;
  return values.reduce((sum, value) => sum + value, 0) / values.length;
}

function toEval(node: FaultNode, hardwareP: Record<string, number>, options: AnalysisOptions): EvalNode {
  if (node.kind === "basic") {
    return { kind: "basic", id: node.id, p: hardwareP[node.id] ?? node.p };
  }
  const children = node.children.map((child) => toEval(child, hardwareP, options));
  const beta = groupBeta(node.ccfGroup, options);
  const gate: EvalGate = {
    kind: "gate",
    id: node.id,
    gate: node.gate,
    k: node.k,
    children,
  };
  if (!node.ccfGroup || beta <= 0) return gate;

  const memberIds = walkEvalBasics(gate).map((event) => event.id);
  const originals = memberIds.map((id) => hardwareP[id] ?? 0);
  const independent = children.map((child) => scaleEval(child, 1 - beta));
  const ccf: EvalBasic = {
    kind: "basic",
    id: `ccf:${node.ccfGroup}`,
    p: clamp01(beta * mean(originals)),
  };
  return {
    kind: "gate",
    id: `${node.id}-ccf`,
    gate: "OR",
    children: [ccf, { ...gate, children: independent }],
  };
}

function scaleEval(node: EvalNode, factor: number): EvalNode {
  if (node.kind === "basic") {
    if (node.p >= 1) return node;
    return { ...node, p: clamp01(node.p * factor) };
  }
  return { ...node, children: node.children.map((child) => scaleEval(child, factor)) };
}

function walkEvalBasics(node: EvalNode): EvalBasic[] {
  if (node.kind === "basic") return [node];
  return node.children.flatMap(walkEvalBasics);
}

function countEvalIds(node: EvalNode): Map<string, number> {
  const counts = new Map<string, number>();
  for (const event of walkEvalBasics(node)) {
    counts.set(event.id, (counts.get(event.id) ?? 0) + 1);
  }
  return counts;
}

function hasRepeatedEvents(node: EvalNode): boolean {
  for (const count of countEvalIds(node).values()) {
    if (count > 1) return true;
  }
  return false;
}

function evalProbabilityMap(node: EvalNode): Record<string, number> {
  const out: Record<string, number> = {};
  for (const event of walkEvalBasics(node)) out[event.id] = event.p;
  return out;
}

function combinations<T>(items: T[], k: number): T[][] {
  if (k <= 0) return [[]];
  if (k > items.length) return [];
  const out: T[][] = [];
  const walk = (start: number, picked: T[]) => {
    if (picked.length === k) {
      out.push(picked.slice());
      return;
    }
    for (let i = start; i < items.length; i += 1) {
      picked.push(items[i]);
      walk(i + 1, picked);
      picked.pop();
    }
  };
  walk(0, []);
  return out;
}

function cartesian(left: string[][], right: string[][]): string[][] {
  const out: string[][] = [];
  for (const a of left) {
    for (const b of right) out.push(uniqueSorted([...a, ...b]));
  }
  return out;
}

function subsume(sets: string[][]): string[][] {
  const unique = new Map<string, string[]>();
  for (const set of sets) unique.set(cutKey(set), uniqueSorted(set));
  const ordered = [...unique.values()].sort((a, b) => a.length - b.length || cutKey(a).localeCompare(cutKey(b)));
  const kept: string[][] = [];
  for (const candidate of ordered) {
    if (kept.some((prior) => isSubset(prior, candidate))) continue;
    kept.push(candidate);
  }
  return kept;
}

function mocusEval(node: EvalNode): string[][] {
  if (node.kind === "basic") return [[node.id]];
  const childCuts = node.children.map(mocusEval);
  if (node.gate === "OR") return subsume(childCuts.flat());
  if (node.gate === "AND") {
    const product = childCuts.reduce((acc, next) => cartesian(acc, next), [[]] as string[][]);
    return subsume(product);
  }
  const k = node.k ?? node.children.length;
  const picked = combinations(childCuts, k);
  const all = picked.flatMap((group) => group.reduce((acc, next) => cartesian(acc, next), [[]] as string[][]));
  return subsume(all);
}

/** Exact MOCUS minimal cut sets with Boolean absorption and subsumption pruning. */
export function minimalCutSets(tree: FaultNode, options: AnalysisOptions = {}): CutSet[] {
  const hardwareP = effectiveHardwareProbabilities(tree, options);
  const evalTree = toEval(tree, hardwareP, options);
  return mocusEval(evalTree).map((events) => ({ events, order: events.length }));
}

function atLeastK(probabilities: number[], k: number): number {
  let dp = [1];
  for (const raw of probabilities) {
    const p = clamp01(raw);
    const next = new Array<number>(dp.length + 1).fill(0);
    for (let j = 0; j < dp.length; j += 1) {
      next[j] += dp[j] * (1 - p);
      next[j + 1] += dp[j] * p;
    }
    dp = next;
  }
  let sum = 0;
  for (let j = Math.max(0, k); j < dp.length; j += 1) sum += dp[j];
  return clamp01(sum);
}

function recursiveProbability(node: EvalNode): number {
  if (node.kind === "basic") return clamp01(node.p);
  const childP = node.children.map(recursiveProbability);
  if (node.gate === "OR") return clamp01(1 - childP.reduce((acc, p) => acc * (1 - p), 1));
  if (node.gate === "AND") return clamp01(childP.reduce((acc, p) => acc * p, 1));
  return atLeastK(childP, node.k ?? node.children.length);
}

function cutProbability(events: string[], probabilities: Record<string, number>): number {
  return events.reduce((acc, id) => acc * (probabilities[id] ?? 0), 1);
}

function inclusionExclusion(cuts: string[][], probabilities: Record<string, number>): number {
  const n = cuts.length;
  if (n === 0) return 0;
  if (n > 20) {
    throw new Error(`Inclusion-exclusion needs at most 20 cut sets for an interactive exact solve, got ${n}.`);
  }
  let total = 0;
  const limit = 1 << n;
  for (let mask = 1; mask < limit; mask += 1) {
    const union = new Set<string>();
    let bits = 0;
    for (let i = 0; i < n; i += 1) {
      if ((mask & (1 << i)) === 0) continue;
      bits += 1;
      for (const id of cuts[i]) union.add(id);
    }
    const term = cutProbability([...union], probabilities);
    total += bits % 2 === 1 ? term : -term;
  }
  return clamp01(total);
}

function probabilityOfEval(node: EvalNode): { p: number; method: FaultTreeAnalysis["method"] } {
  if (!hasRepeatedEvents(node)) {
    return { p: recursiveProbability(node), method: "independent-recursive" };
  }
  const cuts = mocusEval(node);
  return { p: inclusionExclusion(cuts, evalProbabilityMap(node)), method: "inclusion-exclusion" };
}

export function topEventProbability(tree: FaultNode, options: AnalysisOptions = {}): number {
  const hardwareP = effectiveHardwareProbabilities(tree, options);
  return probabilityOfEval(toEval(tree, hardwareP, options)).p;
}

function withForced(options: AnalysisOptions, id: string, p: number): AnalysisOptions {
  return {
    ...options,
    probabilities: { ...(options.probabilities ?? {}), [id]: p },
    injections: { ...(options.injections ?? {}), [id]: "nominal" },
  };
}

export function importanceMeasures(tree: FaultNode, options: AnalysisOptions = {}): ImportanceRow[] {
  const hardwareP = effectiveHardwareProbabilities(tree, options);
  const pLov = topEventProbability(tree, options);
  return walkBasics(tree).map((event) => {
    const pGivenFailed = topEventProbability(tree, withForced(options, event.id, 1));
    const pGivenWorking = topEventProbability(tree, withForced(options, event.id, 0));
    const birnbaum = clamp01(pGivenFailed - pGivenWorking);
    const fussellVesely = pLov <= 0 ? 0 : clamp01((pLov - pGivenWorking) / pLov);
    const raw = pLov <= 0 ? (pGivenFailed > 0 ? Number.POSITIVE_INFINITY : 1) : pGivenFailed / pLov;
    return {
      id: event.id,
      name: event.name,
      p: hardwareP[event.id] ?? event.p,
      birnbaum,
      fussellVesely,
      raw,
    };
  });
}

function nodeMaps(node: EvalNode, failed: Set<string>, probability: Record<string, number>, failedFlags: Record<string, boolean>): boolean {
  if (node.kind === "basic") {
    const isFailed = failed.has(node.id) || node.p >= 1;
    probability[node.id] = node.p;
    failedFlags[node.id] = isFailed;
    return isFailed;
  }
  const childFailed = node.children.map((child) => nodeMaps(child, failed, probability, failedFlags));
  probability[node.id] = recursiveProbability(node);
  let gateFailed = false;
  if (node.gate === "OR") gateFailed = childFailed.some(Boolean);
  else if (node.gate === "AND") gateFailed = childFailed.length > 0 && childFailed.every(Boolean);
  else gateFailed = childFailed.filter(Boolean).length >= (node.k ?? node.children.length);
  failedFlags[node.id] = gateFailed;
  return gateFailed;
}

export function betaSensitivity(
  tree: FaultNode,
  options: AnalysisOptions = {},
  betas: number[] = [0, 0.05, 0.08, 0.1, 0.15, 0.2, 0.25],
): { beta: number; pLov: number }[] {
  return betas.map((beta) => ({
    beta,
    pLov: topEventProbability(tree, { ...options, beta, betaByGroup: undefined }),
  }));
}

export function analyzeFaultTree(tree: FaultNode, options: AnalysisOptions = {}): FaultTreeAnalysis {
  const hardwareP = effectiveHardwareProbabilities(tree, options);
  const evalTree = toEval(tree, hardwareP, options);
  const { p: pLov, method } = probabilityOfEval(evalTree);
  const probabilities = evalProbabilityMap(evalTree);
  const cuts = mocusEval(evalTree).map((events) => ({ events, order: events.length }));
  const failed = new Set(
    Object.entries(hardwareP)
      .filter(([, p]) => p >= 1)
      .map(([id]) => id),
  );
  for (const event of walkEvalBasics(evalTree)) {
    if (event.p >= 1) failed.add(event.id);
  }
  const nodeProbability: Record<string, number> = {};
  const nodeFailed: Record<string, boolean> = {};
  nodeMaps(evalTree, failed, nodeProbability, nodeFailed);
  for (const [id, p] of Object.entries(hardwareP)) nodeProbability[id] = p;

  const ranked = cuts
    .map((cut) => {
      const probability = cutProbability(cut.events, probabilities);
      return {
        ...cut,
        probability,
        contribution: pLov <= 0 ? 0 : probability / pLov,
        active: cut.events.every((id) => failed.has(id) || (probabilities[id] ?? 0) >= 1),
      };
    })
    .sort((a, b) => a.order - b.order || b.contribution - a.contribution || cutKey(a.events).localeCompare(cutKey(b.events)));

  return {
    pLov,
    cutSets: ranked,
    importance: importanceMeasures(tree, options),
    orderOne: ranked.filter((cut) => cut.order === 1).map((cut) => cut.events[0]),
    failedIds: [...failed].sort(),
    nodeProbability,
    nodeFailed,
    method,
  };
}

export function formatProbability(value: number): string {
  if (!Number.isFinite(value)) return "n/a";
  if (value === 0) return "0";
  if (value >= 0.01) return value.toFixed(4);
  return value.toExponential(2);
}

export function formatPercent(value: number): string {
  if (!Number.isFinite(value)) return "n/a";
  return `${(value * 100).toFixed(2)}%`;
}
