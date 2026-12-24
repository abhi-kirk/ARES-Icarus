import type { FaultNode, FaultTreeAnalysis, GateKind, InjectionMode } from "./faultTree";

export type TreeOrientation = "ltr" | "ttb";

export type FaultTreeDatum = {
  id: string;
  name: string;
  kind: "gate" | "basic";
  gate?: GateKind;
  k?: number;
  childCount?: number;
  role: string;
  p: number;
  failed: boolean;
  degraded: boolean;
  collapsed: boolean;
  children?: FaultTreeDatum[];
};

export function gateBadge(node: Pick<FaultTreeDatum, "gate" | "k" | "childCount">): string {
  if (node.gate === "K_OF_N") return `${node.k ?? 2}-of-${node.childCount ?? 3}`;
  return node.gate ?? "OR";
}

export function lookupNodeFailed(analysis: FaultTreeAnalysis, id: string): boolean {
  return analysis.nodeFailed[id] === true || analysis.nodeFailed[`${id}-ccf`] === true;
}

export function lookupNodeProbability(analysis: FaultTreeAnalysis, id: string, fallback = 0): number {
  const direct = analysis.nodeProbability[id];
  if (direct !== undefined) return direct;
  const ccf = analysis.nodeProbability[`${id}-ccf`];
  if (ccf !== undefined) return ccf;
  return fallback;
}

export function ancestorIds(tree: FaultNode, id: string): string[] {
  const path: string[] = [];
  const walk = (node: FaultNode, trail: string[]): boolean => {
    const next = [...trail, node.id];
    if (node.id === id) {
      path.push(...next);
      return true;
    }
    if (node.kind === "basic") return false;
    return node.children.some((child) => walk(child, next));
  };
  walk(tree, []);
  return path;
}

export function affectedIds(
  tree: FaultNode,
  analysis: FaultTreeAnalysis,
  injections: Record<string, InjectionMode>,
): { failed: Set<string>; degraded: Set<string> } {
  const failed = new Set<string>();
  const degraded = new Set<string>();

  const visit = (node: FaultNode) => {
    if (lookupNodeFailed(analysis, node.id)) failed.add(node.id);
    if (node.kind === "basic") {
      const mode = injections[node.id];
      if (mode === "failed" || lookupNodeProbability(analysis, node.id, node.p) >= 1) failed.add(node.id);
      if (mode === "degraded") degraded.add(node.id);
      return;
    }
    node.children.forEach(visit);
  };
  visit(tree);

  for (const id of [...failed, ...degraded]) {
    for (const ancestor of ancestorIds(tree, id)) {
      if (failed.has(ancestor)) continue;
      if (lookupNodeFailed(analysis, ancestor)) failed.add(ancestor);
      else degraded.add(ancestor);
    }
  }
  return { failed, degraded };
}

export function toFaultTreeDatum(
  node: FaultNode,
  analysis: FaultTreeAnalysis,
  injections: Record<string, InjectionMode>,
  collapsed: Record<string, boolean>,
): FaultTreeDatum {
  const p = lookupNodeProbability(analysis, node.id, node.kind === "basic" ? node.p : 0);
  const failed = lookupNodeFailed(analysis, node.id) || (node.kind === "basic" && (injections[node.id] === "failed" || p >= 1));
  const degraded = node.kind === "basic" && injections[node.id] === "degraded";
  if (node.kind === "basic") {
    return {
      id: node.id,
      name: node.name,
      kind: "basic",
      role: node.role,
      p,
      failed,
      degraded,
      collapsed: false,
    };
  }
  const isCollapsed = collapsed[node.id] === true;
  return {
    id: node.id,
    name: node.name,
    kind: "gate",
    gate: node.gate,
    k: node.k,
    childCount: node.children.length,
    role: node.role,
    p,
    failed,
    degraded: false,
    collapsed: isCollapsed,
    children: isCollapsed
      ? undefined
      : node.children.map((child) => toFaultTreeDatum(child, analysis, injections, collapsed)),
  };
}

export function collectGateIds(node: FaultNode): string[] {
  if (node.kind === "basic") return [];
  return [node.id, ...node.children.flatMap(collectGateIds)];
}
