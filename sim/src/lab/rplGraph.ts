// Reliability Physics Library property graph.
// Pure TypeScript: zero DOM or React imports. Algorithms treat edges as
// undirected for neighborhood, shortest path, and centrality, and keep the
// stored direction for the inspector.

import type { FaultNode } from "./faultTree";
import {
  RPL_MATERIALS,
  RPL_MISHAPS,
  RPL_PROGRAMS,
  RPL_SCENES,
  RPL_STANDARDS,
  type RplMaterialRecord,
  type RplMishapRecord,
} from "./rplData";
import { ROCKET_TREE } from "./rocketTreeData";

export type RplNodeKind =
  | "subsystem"
  | "fault_event"
  | "material"
  | "mishap"
  | "standard"
  | "program"
  | "scene"
  | "launch"
  | "vehicle"
  | "family"
  | "flight"
  | "booster"
  | "qual_factor"
  | "organization"
  | "site"
  | "citation"
  | "gap_fill"
  | "failure_event"
  | "failure_mode"
  | "failure_class"
  | "regime"
  | "state";

export type RplEdgeKind =
  | "CAUSES"
  | "USES_MATERIAL"
  | "CITED_IN"
  | "GOVERNS"
  | "MODELED_BY"
  | "FLEW_IN"
  | "BELONGS_TO"
  | "FLEW_ON"
  | "PART_OF"
  | "USED_VEHICLE"
  | "IN_FAMILY"
  | "LAUNCHED_BY"
  | "FROM_SITE"
  | "IN_REGIME"
  | "HAS_CLASS"
  | "FAILED_AS"
  | "CITED"
  | "HAS_GAP_FILL"
  | "HAD_EVENT"
  | "HAS_PUBLIC_REPORT"
  | "OF_STATE";

export type RplNode = {
  id: string;
  kind: RplNodeKind;
  label: string;
  summary: string;
  aliases: string[];
  href: string | null;
  sourceUrl: string | null;
  launchTag: string | null;
  provenance?: string | null;
  degree?: number;
  degreeCentrality?: number;
  betweenness?: number;
  community?: number;
  gx?: number;
  gy?: number;
  cx?: number;
  cy?: number;
};

export type RplEdge = {
  from: string;
  to: string;
  kind: RplEdgeKind;
};

export type RplGraph = {
  nodes: RplNode[];
  edges: RplEdge[];
  nodeById: Map<string, RplNode>;
  hubs?: RplHub[];
  hubsByKind?: Record<string, RplHub[]>;
  betweennessNote?: string;
  coreNodeIds?: string[];
  countsByKind?: Record<string, number>;
};

export type RplNeighborhood = {
  focusId: string;
  depth: 1 | 2;
  nodes: RplNode[];
  edges: RplEdge[];
  totalNodes?: number;
  capped?: boolean;
};

export type RplFullFile = {
  generated: string;
  betweennessNote: string;
  nodes: RplNode[];
  edges: RplEdge[];
  topHubs: RplHub[];
  topHubsByKind: Record<string, RplHub[]>;
  coreNodeIds: string[];
  counts: { nodes: number; edges: number; byKind: Record<string, number> };
};

export type RplPath = {
  nodeIds: string[];
  edges: RplEdge[];
};

export type RplHub = {
  id: string;
  label: string;
  kind: RplNodeKind;
  degree: number;
  degreeCentrality: number;
  betweenness: number;
};

export type RplSearchHit = {
  node: RplNode;
  score: number;
  neighbors: Array<{ node: RplNode; edge: RplEdge }>;
};

const STOPWORDS = new Set([
  "the",
  "and",
  "for",
  "that",
  "this",
  "with",
  "from",
  "what",
  "which",
  "when",
  "where",
  "how",
  "why",
  "who",
  "are",
  "was",
  "were",
  "does",
  "did",
  "can",
  "into",
  "about",
  "links",
  "link",
  "connect",
  "connects",
  "real",
  "they",
  "them",
  "their",
  "have",
  "has",
  "had",
  "not",
  "but",
  "you",
  "your",
]);

const MATERIAL_FAULT_LINKS: Record<string, string[]> = {
  "304l-ss": ["cryoTankBuckle"],
  "301-ss": ["cryoTankBuckle"],
  "al-li-2195": ["cryoTankBuckle"],
  "al-2219": ["cryoTankBuckle"],
  "inconel-718": ["loxTurbopump", "ch4Turbopump", "frPreburner", "oxPreburner"],
  "grcop-84": ["chamberRegen"],
  "ti-6al-4v": ["copvStrut", "loxTurbopump"],
  "copv-carbon-epoxy": ["copvStrut"],
  "im7-8552": ["copvStrut"],
  pica: ["tpsTiles"],
  "li-900-tufroc": ["tpsTiles"],
  "ptfe-pctfe-seals": ["mainOxValve", "autogenousPress"],
};

const PROGRAM_MATERIALS: Record<string, string[]> = {
  falcon9: ["al-li-2195", "copv-carbon-epoxy", "inconel-718"],
  starship: ["304l-ss", "301-ss"],
  electron: [],
};

const PROGRAM_SUBSYSTEMS: Record<string, string[]> = {
  falcon9: ["propulsion", "tanks", "gnc", "recovery"],
  starship: ["propulsion", "tanks", "gnc", "recovery"],
  electron: ["propulsion", "gnc"],
};

const STANDARD_GOVERNS: Record<string, string[]> = {
  "NASA-STD-5012": [
    "propulsion",
    "powerhead",
    "ascentCluster",
    "loxTurbopump",
    "ch4Turbopump",
    "chamberRegen",
    "frPreburner",
    "oxPreburner",
    "inconel-718",
    "grcop-84",
    "ti-6al-4v",
  ],
  "SMC-S-016": ["falcon9", "starship", "electron", "tanks", "recovery", "gnc"],
  "NASA-STD-5001B": ["tanks", "cryoTankBuckle", "304l-ss", "301-ss", "al-li-2195", "al-2219", "im7-8552"],
  "NASA-STD-5019A": ["copvStrut", "copv-carbon-epoxy", "ti-6al-4v", "cryoTankBuckle", "im7-8552"],
};

const KIND_HREF: Record<RplNodeKind, string> = {
  subsystem: "/lab/systems",
  fault_event: "/lab/systems",
  material: "/lab/materials",
  mishap: "/lab/failures",
  standard: "/lab/materials",
  program: "/lab/demrel",
  scene: "",
  launch: "/lab/failures",
  vehicle: "/lab/failures",
  family: "/lab/failures",
  flight: "/lab",
  booster: "/lab",
  qual_factor: "/lab/materials",
  organization: "/lab/failures",
  site: "/lab/failures",
  citation: "/lab/failures",
  gap_fill: "/lab/failures",
  failure_event: "/lab/failures",
  failure_mode: "/lab/failures",
  failure_class: "/lab/failures",
  regime: "/lab/failures",
  state: "/lab/failures",
};

export const MAX_VISIBLE_NODES = 120;
const adjCache = new WeakMap<RplGraph, Map<string, Array<{ id: string; edge: RplEdge }>>>();

function tokenize(text: string): string[] {
  return text
    .toLowerCase()
    .split(/[^a-z0-9]+/g)
    .filter((token) => token.length >= 2 && !STOPWORDS.has(token));
}

function unique(values: string[]): string[] {
  return [...new Set(values.filter(Boolean))];
}

function addNode(nodes: RplNode[], seen: Set<string>, node: RplNode): void {
  if (seen.has(node.id)) throw new Error(`Duplicate RPL node id ${node.id}`);
  seen.add(node.id);
  nodes.push(node);
}

function addEdge(edges: RplEdge[], seen: Set<string>, from: string, to: string, kind: RplEdgeKind): void {
  if (from === to) return;
  const key = `${from}|${kind}|${to}`;
  if (seen.has(key)) return;
  seen.add(key);
  edges.push({ from, to, kind });
}

function mishapSource(mishap: RplMishapRecord): string {
  return mishap.sourceUrl ?? mishap.url;
}

function materialAliases(material: RplMaterialRecord): string[] {
  const aliases = [material.id, material.name];
  if (material.id.includes("copv") || material.name.toLowerCase().includes("copv")) {
    aliases.push("copv", "carbon-epoxy copv", "carbon epoxy copv");
  }
  if (material.id === "304l-ss") aliases.push("304l", "304l stainless", "stainless");
  return unique(aliases);
}

function mishapAliases(mishap: RplMishapRecord): string[] {
  const aliases = [mishap.id, mishap.launchTag, mishap.label, mishap.title];
  const hay = `${mishap.label} ${mishap.title} ${mishap.cause}`.toLowerCase();
  if (hay.includes("crs-7") || mishap.launchTag === "2015-F02") aliases.push("crs-7", "crs7");
  if (hay.includes("amos-6") || mishap.launchTag === "2016-E01") aliases.push("amos-6", "amos6");
  if (hay.includes("flight 8") || mishap.launchTag === "2025-F03") aliases.push("flight 8");
  if (hay.includes("copv")) aliases.push("copv");
  if (hay.includes("turbopump")) aliases.push("turbopump");
  return unique(aliases);
}

function walkTree(
  node: FaultNode,
  parentId: string | null,
  nodes: RplNode[],
  edges: RplEdge[],
  nodeIds: Set<string>,
  edgeIds: Set<string>,
  mishapsByTag: Map<string, RplMishapRecord[]>,
): void {
  if (node.kind === "gate") {
    addNode(nodes, nodeIds, {
      id: node.id,
      kind: "subsystem",
      label: node.name,
      summary: node.role,
      aliases: unique([node.id, node.name, node.id === "tanks" ? "cryo tank" : ""]),
      href: KIND_HREF.subsystem,
      sourceUrl: null,
      launchTag: null,
    });
    if (parentId) addEdge(edges, edgeIds, node.id, parentId, "BELONGS_TO");
    for (const child of node.children) {
      walkTree(child, node.id, nodes, edges, nodeIds, edgeIds, mishapsByTag);
    }
    return;
  }

  addNode(nodes, nodeIds, {
    id: node.id,
    kind: "fault_event",
    label: node.name,
    summary: `${node.role} ${node.mechanism}`,
    aliases: unique([
      node.id,
      node.name,
      node.id === "copvStrut" ? "copv" : "",
      node.id === "loxTurbopump" || node.id === "ch4Turbopump" ? "turbopump" : "",
      node.id === "cryoTankBuckle" ? "cryo tank" : "",
      node.id === "frPreburner" ? "fuel-rich preburner" : "",
    ]),
    href: KIND_HREF.fault_event,
    sourceUrl: node.mishaps[0]?.url ?? null,
    launchTag: node.mishaps[0]?.launchTag ?? null,
  });
  if (parentId) {
    addEdge(edges, edgeIds, node.id, parentId, "BELONGS_TO");
    addEdge(edges, edgeIds, node.id, parentId, "CAUSES");
  }
  addEdge(edges, edgeIds, node.id, node.dynamicsSceneId, "MODELED_BY");
  for (const mishap of node.mishaps) {
    for (const cited of mishapsByTag.get(mishap.launchTag) ?? []) {
      addEdge(edges, edgeIds, cited.id, node.id, "CITED_IN");
    }
  }
}

export function buildRplGraph(): RplGraph {
  const nodes: RplNode[] = [];
  const edges: RplEdge[] = [];
  const nodeIds = new Set<string>();
  const edgeIds = new Set<string>();
  const mishapsByTag = new Map<string, RplMishapRecord[]>();
  for (const mishap of RPL_MISHAPS) {
    const list = mishapsByTag.get(mishap.launchTag) ?? [];
    list.push(mishap);
    mishapsByTag.set(mishap.launchTag, list);
  }

  walkTree(ROCKET_TREE, null, nodes, edges, nodeIds, edgeIds, mishapsByTag);

  for (const scene of RPL_SCENES) {
    addNode(nodes, nodeIds, {
      id: scene.id,
      kind: "scene",
      label: scene.name,
      summary: `Rocket Dynamics scene that models the ${scene.name} plant.`,
      aliases: unique([scene.id, scene.name]),
      href: null,
      sourceUrl: null,
      launchTag: null,
    });
  }

  for (const material of RPL_MATERIALS) {
    addNode(nodes, nodeIds, {
      id: material.id,
      kind: "material",
      label: material.name,
      summary: `${material.usage.join("; ")}. Failure modes: ${material.modes.join("; ")}.`,
      aliases: materialAliases(material),
      href: KIND_HREF.material,
      sourceUrl: material.sourceUrl,
      launchTag: material.mishapTags[0] ?? null,
    });
    for (const faultId of MATERIAL_FAULT_LINKS[material.id] ?? []) {
      addEdge(edges, edgeIds, faultId, material.id, "USES_MATERIAL");
    }
    for (const tag of material.mishapTags) {
      for (const mishap of mishapsByTag.get(tag) ?? []) {
        addEdge(edges, edgeIds, mishap.id, material.id, "CITED_IN");
      }
    }
  }

  for (const standard of RPL_STANDARDS) {
    addNode(nodes, nodeIds, {
      id: standard.id,
      kind: "standard",
      label: standard.id,
      summary: `${standard.title}. ${standard.scope}`,
      aliases: unique([standard.id, standard.title, standard.id.replace("NASA-STD-", "nasa std ")]),
      href: KIND_HREF.standard,
      sourceUrl: standard.sourceUrl,
      launchTag: null,
    });
    for (const target of STANDARD_GOVERNS[standard.id] ?? []) {
      addEdge(edges, edgeIds, standard.id, target, "GOVERNS");
    }
  }

  for (const program of RPL_PROGRAMS) {
    addNode(nodes, nodeIds, {
      id: program.id,
      kind: "program",
      label: program.name,
      summary: `${program.name} reliability growth history from cited GCAT flights.`,
      aliases: unique([program.id, program.name, program.name.toLowerCase()]),
      href: KIND_HREF.program,
      sourceUrl: "https://planet4589.org/space/gcat",
      launchTag: null,
    });
    for (const materialId of PROGRAM_MATERIALS[program.id] ?? []) {
      addEdge(edges, edgeIds, program.id, materialId, "USES_MATERIAL");
    }
    for (const subsystemId of PROGRAM_SUBSYSTEMS[program.id] ?? []) {
      addEdge(edges, edgeIds, subsystemId, program.id, "BELONGS_TO");
    }
  }

  for (const mishap of RPL_MISHAPS) {
    addNode(nodes, nodeIds, {
      id: mishap.id,
      kind: "mishap",
      label: mishap.label,
      summary: mishap.cause,
      aliases: mishapAliases(mishap),
      href: KIND_HREF.mishap,
      sourceUrl: mishapSource(mishap),
      launchTag: mishap.launchTag,
    });
    if (mishap.programId) addEdge(edges, edgeIds, mishap.id, mishap.programId, "FLEW_IN");
  }

  const nodeById = new Map(nodes.map((node) => [node.id, node]));
  for (const edge of edges) {
    if (!nodeById.has(edge.from) || !nodeById.has(edge.to)) {
      throw new Error(`Dangling RPL edge ${edge.from} -[${edge.kind}]-> ${edge.to}`);
    }
  }

  return { nodes, edges, nodeById };
}

export const RPL_GRAPH: RplGraph = buildRplGraph();

function adjacency(graph: RplGraph): Map<string, Array<{ id: string; edge: RplEdge }>> {
  const cached = adjCache.get(graph);
  if (cached) return cached;
  const adj = new Map<string, Array<{ id: string; edge: RplEdge }>>();
  for (const node of graph.nodes) adj.set(node.id, []);
  for (const edge of graph.edges) {
    adj.get(edge.from)?.push({ id: edge.to, edge });
    adj.get(edge.to)?.push({ id: edge.from, edge });
  }
  adjCache.set(graph, adj);
  return adj;
}

export function resolveRplId(graph: RplGraph, raw: string): string | null {
  const needle = raw.trim().toLowerCase();
  if (!needle) return null;
  if (graph.nodeById.has(raw.trim())) return raw.trim();
  const exact: RplNode[] = [];
  for (const node of graph.nodes) {
    if (node.id.toLowerCase() === needle) return node.id;
    if (node.label.toLowerCase() === needle) exact.push(node);
    else if (node.launchTag && node.launchTag.toLowerCase() === needle) exact.push(node);
    else if (node.aliases.some((alias) => alias.toLowerCase() === needle)) exact.push(node);
  }
  if (exact.length > 0) {
    const preferred = exact.find((node) =>
      ["booster", "material", "standard", "program", "mishap", "fault_event", "qual_factor"].includes(node.kind),
    );
    return (preferred ?? exact[0]).id;
  }
  const hits = searchRplNodes(graph, raw, 1);
  return hits[0]?.node.id ?? null;
}

export function neighborhood(
  graph: RplGraph,
  nodeId: string,
  depth: 1 | 2,
  maxVisibleNodes?: number,
): RplNeighborhood {
  const focusId = nodeId;
  if (!graph.nodeById.has(focusId)) {
    return { focusId: nodeId, depth, nodes: [], edges: [], totalNodes: 0, capped: false };
  }
  const adj = adjacency(graph);
  const keep = new Set<string>([focusId]);
  let frontier = [focusId];
  for (let hop = 0; hop < depth; hop += 1) {
    const next: string[] = [];
    for (const id of frontier) {
      for (const neighbor of adj.get(id) ?? []) {
        if (keep.has(neighbor.id)) continue;
        keep.add(neighbor.id);
        next.push(neighbor.id);
      }
    }
    frontier = next;
  }
  const totalNodes = keep.size;
  if (maxVisibleNodes && keep.size > maxVisibleNodes) {
    const focus = graph.nodeById.get(focusId);
    const ranked = [...keep]
      .filter((id) => id !== focusId)
      .map((id) => {
        const node = graph.nodeById.get(id);
        const degree = node?.degree ?? new Set((adj.get(id) ?? []).map((item) => item.id)).size;
        const cross = focus && node && node.kind !== focus.kind ? 1 : 0;
        return { id, degree, cross };
      })
      .sort((a, b) => b.cross - a.cross || b.degree - a.degree || a.id.localeCompare(b.id));
    keep.clear();
    keep.add(focusId);
    for (const row of ranked) {
      if (keep.size >= maxVisibleNodes) break;
      keep.add(row.id);
    }
  }
  const nodes = graph.nodes.filter((node) => keep.has(node.id));
  const edges = graph.edges.filter((edge) => keep.has(edge.from) && keep.has(edge.to));
  return { focusId, depth, nodes, edges, totalNodes, capped: Boolean(maxVisibleNodes && totalNodes > maxVisibleNodes) };
}

export function shortestPath(graph: RplGraph, fromId: string, toId: string): RplPath | null {
  const start = resolveRplId(graph, fromId);
  const goal = resolveRplId(graph, toId);
  if (!start || !goal) return null;
  if (start === goal) return { nodeIds: [start], edges: [] };
  const adj = adjacency(graph);
  const prev = new Map<string, { id: string; edge: RplEdge }>();
  const seen = new Set<string>([start]);
  const queue = [start];
  while (queue.length > 0) {
    const current = queue.shift() as string;
    for (const neighbor of adj.get(current) ?? []) {
      if (seen.has(neighbor.id)) continue;
      seen.add(neighbor.id);
      prev.set(neighbor.id, { id: current, edge: neighbor.edge });
      if (neighbor.id === goal) {
        const nodeIds = [goal];
        const edges: RplEdge[] = [];
        let cursor = goal;
        while (cursor !== start) {
          const step = prev.get(cursor);
          if (!step) return null;
          edges.push(step.edge);
          nodeIds.push(step.id);
          cursor = step.id;
        }
        nodeIds.reverse();
        edges.reverse();
        return { nodeIds, edges };
      }
      queue.push(neighbor.id);
    }
  }
  return null;
}

function brandesBetweenness(graph: RplGraph): Map<string, number> {
  const adj = adjacency(graph);
  const score = new Map(graph.nodes.map((node) => [node.id, 0]));
  for (const source of graph.nodes) {
    const stack: string[] = [];
    const pred = new Map<string, string[]>();
    const sigma = new Map<string, number>();
    const dist = new Map<string, number>();
    for (const node of graph.nodes) {
      pred.set(node.id, []);
      sigma.set(node.id, 0);
      dist.set(node.id, -1);
    }
    sigma.set(source.id, 1);
    dist.set(source.id, 0);
    const queue = [source.id];
    while (queue.length > 0) {
      const v = queue.shift() as string;
      stack.push(v);
      for (const neighbor of adj.get(v) ?? []) {
        const w = neighbor.id;
        if ((dist.get(w) ?? -1) < 0) {
          queue.push(w);
          dist.set(w, (dist.get(v) ?? 0) + 1);
        }
        if (dist.get(w) === (dist.get(v) ?? 0) + 1) {
          sigma.set(w, (sigma.get(w) ?? 0) + (sigma.get(v) ?? 0));
          pred.get(w)?.push(v);
        }
      }
    }
    const delta = new Map(graph.nodes.map((node) => [node.id, 0]));
    while (stack.length > 0) {
      const w = stack.pop() as string;
      for (const v of pred.get(w) ?? []) {
        const share = ((sigma.get(v) ?? 0) / (sigma.get(w) || 1)) * (1 + (delta.get(w) ?? 0));
        delta.set(v, (delta.get(v) ?? 0) + share);
      }
      if (w !== source.id) score.set(w, (score.get(w) ?? 0) + (delta.get(w) ?? 0));
    }
  }
  for (const [id, value] of score) score.set(id, value / 2);
  return score;
}

export function rankRiskHubs(graph: RplGraph, limit: number, kind?: RplNodeKind | "all"): RplHub[] {
  if (graph.hubs && graph.hubs.length > 0) {
    const pool =
      kind && kind !== "all" ? (graph.hubsByKind?.[kind] ?? graph.hubs.filter((hub) => hub.kind === kind)) : graph.hubs;
    return pool.slice(0, Math.max(0, limit));
  }
  const adj = adjacency(graph);
  const betweenness = brandesBetweenness(graph);
  const n = graph.nodes.length;
  const hubs = graph.nodes.map((node) => {
    const degree = node.degree ?? new Set((adj.get(node.id) ?? []).map((item) => item.id)).size;
    const degreeCentrality = node.degreeCentrality ?? (n > 1 ? degree / (n - 1) : 0);
    return {
      id: node.id,
      label: node.label,
      kind: node.kind,
      degree,
      degreeCentrality,
      betweenness: node.betweenness ?? betweenness.get(node.id) ?? 0,
    };
  });
  hubs.sort(
    (a, b) => b.betweenness - a.betweenness || b.degree - a.degree || a.id.localeCompare(b.id),
  );
  const filtered = kind && kind !== "all" ? hubs.filter((hub) => hub.kind === kind) : hubs;
  return filtered.slice(0, Math.max(0, limit));
}

function haystack(node: RplNode): string {
  return [node.id, node.label, node.summary, node.launchTag ?? "", ...node.aliases].join(" ").toLowerCase();
}

export function searchRplNodes(graph: RplGraph, query: string, limit: number): RplSearchHit[] {
  const needle = query.trim().toLowerCase();
  if (!needle) return [];
  const tokens = tokenize(query);
  if (tokens.length === 0 && needle.length < 2) return [];
  const adj = adjacency(graph);
  const hits: RplSearchHit[] = [];
  for (const node of graph.nodes) {
    let score = 0;
    const id = node.id.toLowerCase();
    const label = node.label.toLowerCase();
    if (id === needle || label === needle) score += 120;
    if (node.launchTag && node.launchTag.toLowerCase() === needle) score += 110;
    if (node.aliases.some((alias) => alias.toLowerCase() === needle)) score += 100;
    if (id.includes(needle) || label.includes(needle)) score += 40;
    const hay = haystack(node);
    for (const token of tokens) {
      if (id === token || node.aliases.some((alias) => alias.toLowerCase() === token)) score += 24;
      else if (hay.includes(token)) score += 10;
    }
    if (score < 10) continue;
    const neighbors = (adj.get(node.id) ?? []).slice(0, 8).flatMap((item) => {
      const neighbor = graph.nodeById.get(item.id);
      return neighbor ? [{ node: neighbor, edge: item.edge }] : [];
    });
    hits.push({ node, score, neighbors });
  }
  hits.sort((a, b) => b.score - a.score || a.node.label.localeCompare(b.node.label));
  return hits.slice(0, Math.max(0, limit));
}

export function formatRplContext(graph: RplGraph, query: string, maxChars: number): string {
  const hits = searchRplNodes(graph, query, 4);
  if (hits.length === 0) return "";
  const lines = ["Launch Reliability Graph matches:"];
  for (const hit of hits) {
    lines.push(`- [${hit.node.kind}] ${hit.node.label} (${hit.node.id}): ${hit.node.summary}`);
    const bullets = hit.neighbors.slice(0, 5).map((item) => `${item.edge.kind} ${item.node.label}`);
    if (bullets.length > 0) lines.push(`  1-hop: ${bullets.join("; ")}`);
  }
  let text = lines.join("\n");
  if (text.length > maxChars) text = text.slice(0, maxChars).trimEnd();
  return text;
}

export function graphCounts(graph: RplGraph): { nodes: number; edges: number; kinds: number } {
  return {
    nodes: graph.nodes.length,
    edges: graph.edges.length,
    kinds: new Set(graph.nodes.map((node) => node.kind)).size,
  };
}

export function incidentEdges(graph: RplGraph, nodeId: string): { incoming: RplEdge[]; outgoing: RplEdge[] } {
  return {
    incoming: graph.edges.filter((edge) => edge.to === nodeId),
    outgoing: graph.edges.filter((edge) => edge.from === nodeId),
  };
}

export const RPL_NODE_KINDS: RplNodeKind[] = [
  "subsystem",
  "fault_event",
  "material",
  "mishap",
  "standard",
  "program",
  "scene",
];

export const RPL_FULL_KINDS: RplNodeKind[] = [
  ...RPL_NODE_KINDS,
  "launch",
  "vehicle",
  "family",
  "flight",
  "booster",
  "qual_factor",
  "organization",
  "site",
  "citation",
  "gap_fill",
  "failure_event",
  "failure_mode",
  "failure_class",
  "regime",
  "state",
];

export function isRplFullFile(value: unknown): value is RplFullFile {
  if (!value || typeof value !== "object") return false;
  const file = value as RplFullFile;
  return Array.isArray(file.nodes) && Array.isArray(file.edges) && file.nodes.length > 0;
}

export function hydrateRplGraph(file: RplFullFile): RplGraph {
  const standardSummaryById = new Map(
    RPL_STANDARDS.map((st) => [st.id, `${st.title}. ${st.scope}`]),
  );
  const nodes = file.nodes.map((node) => {
    if (node.kind !== "standard") return node;
    const full = standardSummaryById.get(node.id);
    if (full && full.length > (node.summary?.length ?? 0)) {
      return { ...node, summary: full };
    }
    return node;
  });
  const nodeById = new Map(nodes.map((node) => [node.id, node]));
  const graph: RplGraph = {
    nodes,
    edges: file.edges,
    nodeById,
    hubs: file.topHubs,
    hubsByKind: file.topHubsByKind,
    betweennessNote: file.betweennessNote,
    coreNodeIds: file.coreNodeIds,
    countsByKind: file.counts?.byKind,
  };
  return graph;
}

export function coreSubgraph(graph: RplGraph): RplNeighborhood {
  const ids = new Set(graph.coreNodeIds && graph.coreNodeIds.length > 0 ? graph.coreNodeIds : graph.nodes.map((node) => node.id));
  const nodes = graph.nodes.filter((node) => ids.has(node.id));
  const edges = graph.edges.filter((edge) => ids.has(edge.from) && ids.has(edge.to));
  return {
    focusId: nodes[0]?.id ?? "",
    depth: 1,
    nodes,
    edges,
    totalNodes: nodes.length,
    capped: false,
  };
}

export function kindCounts(graph: RplGraph): Record<string, number> {
  if (graph.countsByKind) return graph.countsByKind;
  const counts: Record<string, number> = {};
  for (const node of graph.nodes) counts[node.kind] = (counts[node.kind] ?? 0) + 1;
  return counts;
}

export function nodeHrefFor(node: RplNode): string | null {
  if (node.kind === "material") {
    return `/lab/materials?id=${encodeURIComponent(node.id)}`;
  }
  if (node.kind === "standard") {
    return `/lab/materials?standard=${encodeURIComponent(node.id)}`;
  }
  if (node.kind === "fault_event" || node.kind === "subsystem") {
    return `/lab/systems?event=${encodeURIComponent(node.id)}`;
  }
  if (node.kind === "booster") {
    const serial = node.label || node.id.replace(/^booster:/, "");
    return `/lab?serial=${encodeURIComponent(serial)}`;
  }
  if (node.kind === "mishap") {
    if (node.launchTag) return `/lab/failures?tag=${encodeURIComponent(node.launchTag)}`;
    return `/lab/failures?q=${encodeURIComponent(node.label)}`;
  }
  if (node.kind === "failure_event") {
    const tag = node.launchTag || node.id.replace(/^event:/, "");
    return `/lab/failures?tag=${encodeURIComponent(tag)}`;
  }
  if (node.kind === "program") {
    if (node.id === "falcon9" || node.id === "starship" || node.id === "electron") {
      return `/lab/demrel?program=${encodeURIComponent(node.id)}`;
    }
    return `/lab/failures?q=${encodeURIComponent(node.label)}`;
  }
  if (node.href) return node.href;
  return KIND_HREF[node.kind] || null;
}

