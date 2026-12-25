// Cross-domain reliability retriever for Lab chat (/api/chat in mode: "lab").
// Grounds replies across the Launch Reliability Graph (up to 5,493+ nodes),
// shortest-path chains, 2-hop cross-domain neighborhoods, DFMEA RPNs,
// Fault Tree cut sets & importance, Fleet Health reuse fatigue, DemRel growth,
// and live D1 flight catalog summaries. Zero DOM or React imports.

import { computeRpn, DFMEA_BASELINE_LABEL, DFMEA_ROWS, dfmeaSummary, rpnBand, type DfmeaRow } from "./dfmeaData";
import { analyzeFaultTree, DEFAULT_CCF_BETA, PRA_PRIOR_LABEL, type FaultTreeAnalysis } from "./faultTree";
import { ROCKET_TREE } from "./rocketTreeData";
import {
  incidentEdges,
  searchRplNodes,
  shortestPath,
  type RplGraph,
  type RplNode,
  type RplNodeKind,
} from "./rplGraph";
import type { FleetBooster, FleetHealthFile } from "./fleetHealth";

export type LabPageId = "lab" | "fleet" | "failures" | "systems" | "demrel" | "materials" | "graph";

export type D1VehicleSummary = {
  label: string;
  flights: number;
  serial?: string;
  asds?: number;
  rtls?: number;
  latestMission?: string;
  latestUtc?: string;
};

export type GroundedLink = {
  label: string;
  href: string;
};

export type LabGroundingSummary = {
  dimensions: string[];
  matchedEntities: string[];
  shortestPaths: number;
  graphNodes: number;
  links: GroundedLink[];
};

export type LabContextResult = {
  contextText: string;
  summary: LabGroundingSummary;
};

export type BuildLabContextInput = {
  query: string;
  history?: Array<{ role: "user" | "assistant"; text: string }>;
  page?: LabPageId;
  graph: RplGraph;
  fleetHealth?: FleetHealthFile | null;
  d1Summaries?: D1VehicleSummary[];
  maxChars?: number;
};

const DEFAULT_MAX_CHARS = 7600;

function clipBlock(text: string, max: number): string {
  if (text.length <= max) return text;
  return `${text.slice(0, max - 1).trimEnd()}…`;
}

const PAGE_DESCRIPTIONS: Record<LabPageId, string> = {
  lab: "Flight Records (/lab): 1 Hz webcast telemetry for 620 Falcon 9 booster returns, 16 Starship flights (IFT-1–Flight 16), 7 Electron, 3 New Glenn, 20 New Shepard, 1 Firefly Alpha, and a 549-booster Falcon landing cloud.",
  fleet: "Fleet Health (/lab/fleet): Booster reuse fatigue across 38 Falcon 9 serials (620 flights, led by B1067 at 37 flights) + 16 Starship flights, with ascent/entry dynamic pressure proxies, Sutton-Graves thermal load index, Miner cumulative damage, Weibull wear-out, and ASDS vs RTLS entry severity.",
  failures: "Failure Atlas (/lab/failures): 2,853 historical launch, pad, and recovery losses from GCAT & Launch Library 2, including 82 verified primary-source agency/operator investigation reports (NASA NTRS, FAA, ESA, JAXA, SpaceX, ULA, Rocket Lab, Blue Origin, KARI) and 336 classified hardware subsystems.",
  systems: "Fault Tree & DFMEA (/lab/systems): 32-event reusable methalox booster & engine fault tree (OR/AND/2-of-3 gates, exact minimal cut sets, Birnbaum/Fussell-Vesely/RAW importance, common-cause β) linked 1:1 to a 32-row Aerospace DFMEA (S/O/D, RPN, controls, mitigations, cited mishaps).",
  demrel: "Demonstrated Reliability (/lab/demrel): Zero-failure test sizing (Clopper-Pearson), Beta-Binomial Bayesian updating, Crow-AMSAA reliability growth on Falcon 9 (712 flights), Starship (16), and Electron (93), and a subsystem qualification readiness matrix.",
  materials: "Rocket Materials (/lab/materials): 12 aerospace alloys & composites (304L, 301, Al-Li 2195, Al 2219, Inconel 718, GRCop-84, Ti-6Al-4V, Carbon-Epoxy COPV, IM7/8552, PICA-X, LI-900/TUFROC, PTFE/PCTFE) with 60 tabulated cryo-to-hot temperature points and 4 qualification standards (NASA-STD-5012C, SMC-S-016, NASA-STD-5001B, NASA-STD-5019A).",
  graph: "Launch Reliability Graph (/lab/graph): Connected engineering network linking launches, vehicles, launch sites, boosters, telemetry flights, subsystems, fault events, materials, 82 mishap reports, and qualification standards.",
};

// Cached baseline fault tree solve (deterministic, computed once per isolate)
let cachedTreeAnalysis: FaultTreeAnalysis | null = null;
function baselineTree(): FaultTreeAnalysis {
  if (!cachedTreeAnalysis) cachedTreeAnalysis = analyzeFaultTree(ROCKET_TREE, { beta: DEFAULT_CCF_BETA });
  return cachedTreeAnalysis;
}

const ENTITY_PHRASE_PATTERNS: Array<{ pattern: RegExp; queries: string[] }> = [
  { pattern: /\bcopv\b|overwrapped|composite pressure vessel/i, queries: ["COPV", "copvStrut"] },
  { pattern: /\bcrs[- ]?7\b/i, queries: ["Falcon 9 CRS-7", "2015-F02"] },
  { pattern: /\bamos[- ]?6\b/i, queries: ["AMOS-6", "2016-E01"] },
  { pattern: /\bstarlink\s*9[- ]?3\b/i, queries: ["Starlink 9-3", "2024-129"] },
  { pattern: /\binconel(?:\s*718)?\b/i, queries: ["Inconel 718"] },
  { pattern: /\bgrcop(?:[- ]?(?:84|42))?\b/i, queries: ["GRCop-84"] },
  { pattern: /\b304l\b|stainless\s*304/i, queries: ["304L"] },
  { pattern: /\b301\b|stainless\s*301/i, queries: ["301 Stainless"] },
  { pattern: /\bal[- ]?li\s*2195\b|\b2195\b/i, queries: ["Al-Li 2195"] },
  { pattern: /\bal(?:uminum)?\s*2219\b|\b2219\b/i, queries: ["Al 2219"] },
  { pattern: /\bti[- ]?6al[- ]?4v\b|titanium/i, queries: ["Ti-6Al-4V"] },
  { pattern: /\bim7\b|8552/i, queries: ["IM7/8552"] },
  { pattern: /\bpica(?:-x)?\b/i, queries: ["PICA"] },
  { pattern: /\btufroc\b|\bli[- ]?900\b|\btps\b|heat[- ]?shield|tiles?/i, queries: ["LI-900", "tpsTiles"] },
  { pattern: /\bptfe\b|\bpctfe\b|seals?/i, queries: ["PTFE"] },
  { pattern: /\bnasa[- ]?std[- ]?5012\b|\b5012c?\b/i, queries: ["NASA-STD-5012"] },
  { pattern: /\bsmc[- ]?s[- ]?016\b|\b016\b/i, queries: ["SMC-S-016"] },
  { pattern: /\bnasa[- ]?std[- ]?5001\b|\b5001b?\b/i, queries: ["NASA-STD-5001B"] },
  { pattern: /\bnasa[- ]?std[- ]?5019\b|\b5019a?\b/i, queries: ["NASA-STD-5019A"] },
  { pattern: /\bfalcon\s*9\b|\bf9\b/i, queries: ["Falcon 9"] },
  { pattern: /\bstarship\b|\bsuper\s*heavy\b|\braptor\b/i, queries: ["Starship"] },
  { pattern: /\belectron\b|\brutherford\b|rocket\s*lab/i, queries: ["Electron"] },
  { pattern: /\bnew\s*glenn\b|\bbe[- ]?4\b/i, queries: ["New Glenn"] },
  { pattern: /\bnew\s*shepard\b|\bns[- ]?23\b/i, queries: ["New Shepard"] },
  { pattern: /\bariane\s*501\b|\bv88\b/i, queries: ["1996-F03", "Ariane 501"] },
  { pattern: /\bariane\s*5\b/i, queries: ["Ariane 5"] },
  { pattern: /\bariane\s*6\b/i, queries: ["Ariane 6"] },
  { pattern: /\bmariner\s*1\b/i, queries: ["1962-F07", "Mariner 1"] },
  { pattern: /\bvanguard\s*tv3\b|\bvanguard\b/i, queries: ["1957-F01", "Vanguard"] },
  { pattern: /\bchallenger\b|\bsts[- ]?51l\b/i, queries: ["Challenger", "1986-F01"] },
  { pattern: /\bcolumbia\b|\bsts[- ]?107\b/i, queries: ["Columbia", "2003-003"] },
  { pattern: /\bcape\s*canaveral\b|\bkennedy\b|\blc[- ]?39a\b|\bslc[- ]?40\b/i, queries: ["Cape Canaveral"] },
  { pattern: /\bbaykonur\b|\bbaikonur\b/i, queries: ["Baykonur"] },
  { pattern: /\bwhite\s*sands\b/i, queries: ["White Sands"] },
  { pattern: /\bstarbase\b|\bboca\s*chica\b/i, queries: ["Starbase", "Starship"] },
  { pattern: /\bturbopump\b/i, queries: ["LOX turbopump", "CH4 turbopump"] },
  { pattern: /\bpreburner\b/i, queries: ["Fuel-rich preburner", "Oxidizer-rich preburner"] },
  { pattern: /\bpropulsion\b|\bengine\b/i, queries: ["Propulsion Cluster"] },
  { pattern: /\bgnc\b|\bavionics\b|\bguidance\b|\bsoftware\b|\bflight computer\b/i, queries: ["GNC and Avionics"] },
  { pattern: /\btvc\b|\bgimbal\b/i, queries: ["TVC gimbal actuator"] },
  { pattern: /\bstage\s*sep|\bfairing\b|\bhot[- ]?stag/i, queries: ["Hot-staging ring separation"] },
  { pattern: /\brecovery\b|\blanding\b|\bcatch\b|\bchopstick/i, queries: ["Entry and Recovery"] },
  { pattern: /\bstarship\s*flight\s*7\b|\bflight\s*7\b/i, queries: ["Starship Flight 7", "2025-F01"] },
  { pattern: /\bstarship\s*flight\s*8\b|\bflight\s*8\b/i, queries: ["Starship Flight 8", "2025-F03"] },
  { pattern: /\bstarship\s*flight\s*2\b|\bift[- ]?2\b/i, queries: ["2023-F11", "Starship Flight 2"] },
  { pattern: /\bstarship\s*flight\s*1\b|\bift[- ]?1\b/i, queries: ["2023-F05", "IFT-1"] },
  { pattern: /\bvega\b/i, queries: ["Vega"] },
  { pattern: /\bsoyuz\b/i, queries: ["Soyuz"] },
  { pattern: /\bproton\b/i, queries: ["Proton"] },
  { pattern: /\bvulcan\b/i, queries: ["Vulcan"] },
  { pattern: /\bh3\b|\bh[- ]?ii\b/i, queries: ["H3", "H-II"] },
];

const STOPWORDS = new Set([
  "what", "which", "where", "when", "why", "how", "does", "do", "did", "can", "could", "would",
  "should", "about", "between", "from", "with", "that", "this", "these", "those", "have", "has",
  "been", "being", "into", "onto", "over", "under", "most", "more", "less", "than", "then",
  "their", "there", "they", "them", "your", "ours", "compare", "show", "tell", "explain", "link",
  "links", "connect", "connects", "connected", "connection", "connections", "relate", "related",
  "trace", "path", "across", "different", "reliability", "highest", "lowest", "risk", "failure",
  "failures", "modes", "mode", "rocket", "rockets", "launch", "launches", "flight", "flights",
  "standard", "standards", "qualification", "material", "materials", "system", "systems", "graph",
]);

export function extractBoosterSerials(text: string): string[] {
  const matches = text.match(/\bB\d{4}\b/gi) ?? [];
  return [...new Set(matches.map((m) => m.toUpperCase()))];
}

function extractLaunchTags(text: string): string[] {
  const matches = text.match(/\b(?:19|20)\d{2}-[A-Z0-9]{2,5}\b/gi) ?? [];
  return [...new Set(matches.map((m) => m.toUpperCase()))];
}

function extractSubQueries(combinedText: string): string[] {
  const queries: string[] = [];
  const seen = new Set<string>();
  const push = (q: string) => {
    const clean = q.trim();
    const key = clean.toLowerCase();
    if (!clean || seen.has(key)) return;
    seen.add(key);
    queries.push(clean);
  };

  for (const serial of extractBoosterSerials(combinedText)) push(serial);
  for (const tag of extractLaunchTags(combinedText)) push(tag);
  for (const rule of ENTITY_PHRASE_PATTERNS) {
    if (rule.pattern.test(combinedText)) {
      for (const q of rule.queries) push(q);
    }
  }

  // Also extract high-signal individual tokens (>3 chars, non-stopword) for uncovered entities
  const tokens = combinedText
    .toLowerCase()
    .split(/[^a-z0-9-]+/)
    .filter((tok) => tok.length >= 4 && !STOPWORDS.has(tok));
  for (const tok of tokens.slice(0, 8)) push(tok);

  return queries;
}

const KIND_PRIORITY: Partial<Record<RplNodeKind, number>> = {
  material: 10,
  standard: 10,
  mishap: 9,
  fault_event: 9,
  subsystem: 8,
  program: 8,
  booster: 8,
  site: 7,
  family: 6,
  vehicle: 5,
  launch: 4,
  flight: 3,
};

function findMatchedGraphNodes(graph: RplGraph, query: string, carryText: string): RplNode[] {
  const combined = carryText ? `${query} ${carryText}` : query;
  const subQueries = extractSubQueries(combined);
  const scored = new Map<string, { node: RplNode; score: number }>();

  const bump = (node: RplNode, points: number) => {
    const prev = scored.get(node.id);
    const kindBonus = KIND_PRIORITY[node.kind] ?? 2;
    const total = points + kindBonus;
    if (!prev || total > prev.score) scored.set(node.id, { node, score: total });
  };

  // Run full-query search first
  for (const hit of searchRplNodes(graph, query, 5)) {
    bump(hit.node, hit.score);
  }
  // Run each extracted entity sub-query so multi-entity questions capture EVERY entity cleanly
  for (const sub of subQueries) {
    const hits = searchRplNodes(graph, sub, 3);
    for (const hit of hits) {
      if (hit.score >= 24) bump(hit.node, hit.score + 15);
    }
  }

  // Pick diverse top nodes (prioritizing distinct kinds/entities so one domain doesn't crowd out others)
  const ranked = [...scored.values()].sort((a, b) => b.score - a.score || a.node.label.localeCompare(b.node.label));
  const picked: RplNode[] = [];
  const kindCounts = new Map<RplNodeKind, number>();
  for (const entry of ranked) {
    const count = kindCounts.get(entry.node.kind) ?? 0;
    const cap = entry.node.kind === "mishap" || entry.node.kind === "fault_event" || entry.node.kind === "material" ? 3 : 2;
    if (count >= cap) continue;
    picked.push(entry.node);
    kindCounts.set(entry.node.kind, count + 1);
    if (picked.length >= 8) break;
  }
  return picked;
}

function formatPathChain(graph: RplGraph, nodeIds: string[], edges: Array<{ from: string; to: string; kind: string }>): string {
  const parts: string[] = [];
  for (let i = 0; i < nodeIds.length; i += 1) {
    const node = graph.nodeById.get(nodeIds[i]);
    if (!node) continue;
    parts.push(`${node.label} (${node.kind})`);
    const edge = edges[i];
    if (edge) {
      const arrow = edge.from === nodeIds[i] ? `--[${edge.kind}]-->` : `<--[${edge.kind}]--`;
      parts.push(arrow);
    }
  }
  return parts.join(" ");
}

function formatNodeNeighbors(graph: RplGraph, node: RplNode): { line: string; urls: string[] } {
  const inc = incidentEdges(graph, node.id);
  const all = [
    ...inc.outgoing.map((edge) => ({ edge, other: graph.nodeById.get(edge.to) })),
    ...inc.incoming.map((edge) => ({ edge, other: graph.nodeById.get(edge.from) })),
  ].filter((item): item is { edge: (typeof inc.outgoing)[number]; other: RplNode } => Boolean(item.other));

  // Prioritize cross-domain neighbors so links span materials, mishaps, standards, fault events, programs
  all.sort((a, b) => {
    const aCross = a.other.kind !== node.kind ? 1 : 0;
    const bCross = b.other.kind !== node.kind ? 1 : 0;
    const aPrio = KIND_PRIORITY[a.other.kind] ?? 1;
    const bPrio = KIND_PRIORITY[b.other.kind] ?? 1;
    return bCross - aCross || bPrio - aPrio || a.other.label.localeCompare(b.other.label);
  });

  const seenOther = new Set<string>();
  const bullets: string[] = [];
  const urls: string[] = [];
  if (node.sourceUrl) urls.push(node.sourceUrl);

  for (const item of all) {
    if (seenOther.has(item.other.id)) continue;
    seenOther.add(item.other.id);
    const urlPart = item.other.kind === "mishap" && item.other.sourceUrl ? ` <${item.other.sourceUrl}>` : "";
    if (item.other.sourceUrl && urls.length < 4) urls.push(item.other.sourceUrl);
    bullets.push(`${item.edge.kind} ${item.other.label} [${item.other.kind}]${urlPart}`);
    if (bullets.length >= 6) break;
  }

  const headUrl = node.sourceUrl ? ` | source: ${node.sourceUrl}` : "";
  const line = `- [${node.kind}] ${node.label} (${node.id}): ${node.summary}${headUrl}${
    bullets.length > 0 ? `\n  links: ${bullets.join("; ")}` : ""
  }`;
  return { line, urls };
}

function matchDfmeaRows(query: string, matchedNodes: RplNode[], page?: LabPageId): DfmeaRow[] {
  const lower = query.toLowerCase();
  const asksTopRpn = /\bhighest\b.*\b(rpn|risk)\b|\btop\b.*\b(rpn|risk|failure)\b|\bcritical failure/i.test(query);
  const asksRiskOverview =
    asksTopRpn ||
    /\bdfmea\b|\brpn\b|single[- ]?point|cut set|fault tree|p\(lov\)|birnbaum|fussell|mitigation|severity|occurrence|detection/i.test(
      query,
    ) ||
    page === "systems";

  const wantsProp = /propulsion|engine|raptor|turbopump|preburner|nozzle|chamber/i.test(query);
  const wantsTank = /tank|copv|struct|buckl|interstage|cryo/i.test(query);
  const wantsGnc = /gnc|avionics|software|imu|guidance|sensor|tvc|gimbal/i.test(query);
  const wantsEntry = /tps|tile|flap|landing|catch|entry|recovery|reentry/i.test(query);
  const anySubFilter = wantsProp || wantsTank || wantsGnc || wantsEntry;

  if (asksTopRpn) {
    const pool = anySubFilter
      ? DFMEA_ROWS.filter(
          (row) =>
            (wantsProp && row.subsystem === "Propulsion") ||
            (wantsTank && row.subsystem === "Tanks & Structures") ||
            (wantsGnc && row.subsystem === "GNC & Avionics") ||
            (wantsEntry && row.subsystem === "Entry & Recovery"),
        )
      : DFMEA_ROWS;
    return [...pool]
      .sort((a, b) => computeRpn(b.severity, b.occurrence, b.detection) - computeRpn(a.severity, a.occurrence, a.detection))
      .slice(0, 5);
  }

  const matchedFaultIds = new Set(matchedNodes.filter((n) => n.kind === "fault_event").map((n) => n.id));
  const matchedMishapTags = new Set(
    matchedNodes
      .filter((n) => n.kind === "mishap" || n.kind === "launch")
      .map((n) => (n.launchTag ?? "").toUpperCase())
      .filter(Boolean),
  );
  const dfmeaStop = new Set([...STOPWORDS, "fault", "tree", "single", "point", "order", "dfmea", "high"]);

  const hits: Array<{ row: DfmeaRow; score: number }> = [];
  for (const row of DFMEA_ROWS) {
    let score = 0;
    if (matchedFaultIds.has(row.faultEventId)) score += 100;
    if (row.citedMishap && [...matchedMishapTags].some((tag) => row.citedMishap!.toUpperCase().includes(tag))) score += 60;
    const hay = `${row.id} ${row.subsystem} ${row.component} ${row.failureMode} ${row.potentialCause} ${row.citedMishap ?? ""}`.toLowerCase();
    for (const token of lower.split(/[^a-z0-9-]+/).filter((t) => t.length >= 4 && !dfmeaStop.has(t))) {
      if (hay.includes(token)) score += 15;
    }
    if (wantsProp && row.subsystem === "Propulsion") score += 20;
    if (wantsTank && row.subsystem === "Tanks & Structures") score += 20;
    if (wantsGnc && row.subsystem === "GNC & Avionics") score += 20;
    if (wantsEntry && row.subsystem === "Entry & Recovery") score += 20;
    if (score > 0) hits.push({ row, score: score + computeRpn(row.severity, row.occurrence, row.detection) / 100 });
  }

  hits.sort((a, b) => b.score - a.score);
  if (hits.length > 0) return hits.slice(0, 5).map((h) => h.row);

  if (asksRiskOverview) {
    return [...DFMEA_ROWS]
      .sort((a, b) => computeRpn(b.severity, b.occurrence, b.detection) - computeRpn(a.severity, a.occurrence, a.detection))
      .slice(0, 5);
  }
  return [];
}

function formatFleetSection(
  query: string,
  fleetHealth: FleetHealthFile | null | undefined,
  d1Summaries: D1VehicleSummary[] | undefined,
  page?: LabPageId,
): string | null {
  const serials = extractBoosterSerials(query);
  const mentionsFleet =
    serials.length > 0 ||
    page === "fleet" ||
    page === "lab" ||
    /\bfleet\b|\bfatigue\b|\bwear[- ]?out\b|\bweibull\b|\bminer\b|\basds\b|\brtls\b|\bpeak[- ]?q\b|\bmax[- ]?q\b|\breuse\b|\bbooster\b|\btelemetry\b|\bentry\b|\blanding rate\b/i.test(
      query,
    );
  if (!mentionsFleet) return null;

  const lines: string[] = [];
  if (fleetHealth) {
    const k = fleetHealth.kpis;
    const landingPct = k.landing_rate !== null ? (k.landing_rate * 100).toFixed(1) : "n/a";
    lines.push(
      `Fleet Health corpus (telemetry-derived load proxies, not proprietary strain gauges): ${fleetHealth.boosters.length} Falcon 9 boosters across ${k.falcon9_flights} processed flights (+ ${k.starship_flights} Starship flights). High-flight leader: ${k.leader_serial} (${k.leader_flights} flights). Median entry peak-q: ${k.median_entry_q_kpa?.toFixed(1) ?? "n/a"} kPa. Recorded fleet landing rate: ${k.landing_successes}/${k.landing_attempts} (${landingPct}%).`,
    );
    // Compute ASDS vs RTLS median entry peak-q & thermal load index
    const asdsQ = fleetHealth.flights
      .filter((f) => f.vehicle === "falcon9" && f.regime === "ASDS" && typeof f.q_entry_kpa === "number")
      .map((f) => f.q_entry_kpa as number)
      .sort((a, b) => a - b);
    const rtlsQ = fleetHealth.flights
      .filter((f) => f.vehicle === "falcon9" && f.regime === "RTLS" && typeof f.q_entry_kpa === "number")
      .map((f) => f.q_entry_kpa as number)
      .sort((a, b) => a - b);
    const asdsH = fleetHealth.flights
      .filter((f) => f.vehicle === "falcon9" && f.regime === "ASDS" && typeof f.heat_index === "number")
      .map((f) => f.heat_index as number)
      .sort((a, b) => a - b);
    const rtlsH = fleetHealth.flights
      .filter((f) => f.vehicle === "falcon9" && f.regime === "RTLS" && typeof f.heat_index === "number")
      .map((f) => f.heat_index as number)
      .sort((a, b) => a - b);
    const med = (arr: number[]) => (arr.length ? arr[Math.floor(arr.length / 2)] : null);
    if (asdsQ.length && rtlsQ.length) {
      lines.push(
        `ASDS vs RTLS entry severity (Falcon 9): ASDS median entry peak-q = ${med(asdsQ)!.toFixed(1)} kPa (n=${asdsQ.length}), thermal load index = ${med(asdsH)?.toFixed(2) ?? "n/a"} vs RTLS median entry peak-q = ${med(rtlsQ)!.toFixed(1)} kPa (n=${rtlsQ.length}), thermal load index = ${med(rtlsH)?.toFixed(2) ?? "n/a"}.`,
      );
    }

    const bySerial = new Map<string, FleetBooster>(fleetHealth.boosters.map((b) => [b.serial.toUpperCase(), b]));
    const focusSerials = serials.length > 0 ? serials : fleetHealth.boosters.slice(0, 3).map((b) => b.serial);
    for (const serial of focusSerials.slice(0, 4)) {
      const b = bySerial.get(serial.toUpperCase());
      if (!b) continue;
      lines.push(
        `- Booster ${b.serial}: ${b.flights} flights (${b.first ?? "?"} to ${b.last ?? "?"}), ASDS=${b.asds}, RTLS=${b.rtls}, landing successes=${b.success}, cumulative fatigue index (m=2.5)=${b.damage_m25?.toFixed(2) ?? "n/a"}, last outcome=${b.last_outcome}.`,
      );
    }
  }

  if (d1Summaries && d1Summaries.length > 0) {
    lines.push("Live flight catalog (D1):");
    for (const row of d1Summaries.slice(0, 5)) {
      const extra = [
        row.asds !== undefined ? `ASDS=${row.asds}` : "",
        row.rtls !== undefined ? `RTLS=${row.rtls}` : "",
        row.latestMission ? `latest=${row.latestMission} (${row.latestUtc?.slice(0, 10) ?? ""})` : "",
      ]
        .filter(Boolean)
        .join(", ");
      lines.push(`- ${row.label}: ${row.flights} flights${extra ? ` (${extra})` : ""}`);
    }
  }

  return lines.length > 0 ? lines.join("\n") : null;
}

function formatDemRelSection(query: string, page?: LabPageId): string | null {
  const relevant =
    page === "demrel" ||
    /\bdemrel\b|demonstrated reliability|crow[- ]?amsaa|clopper[- ]?pearson|zero[- ]?failure|test sizing|beta[- ]?binomial|reliability growth|confidence bound|lcb|how many tests/i.test(
      query,
    );
  if (!relevant) return null;
  return [
    "Demonstrated Reliability (/lab/demrel) reference metrics (GCAT tables updated 2026-12-22):",
    "- Zero-failure test sizing at R=0.990, C=0.90 requires N=230 zero-failure tests (at R=0.95, C=0.90: N=45; after 22/22 successes, Clopper-Pearson 90% LCB = 0.9006, Uniform Beta(1,1) LCB = 0.9047).",
    "- Crow-AMSAA growth on cited orbital flight sequences (success = GCAT LaunchCode ending in S):",
    "  * Falcon 9 orbital: 712 flights, 709 successes, 3 non-successes (CRS-1 OS85, CRS-7, Starlink 9-3), Crow-AMSAA β̂ = 0.316 (Improving).",
    "  * Starship IFT-1 through Flight 16: 16 flights, 12 successes, 4 non-successes (Flights 1, 2, 7, 8), Crow-AMSAA β̂ = 0.628 (Improving).",
    "  * Electron: 93 flights, 89 successes, 4 non-successes, Crow-AMSAA β̂ = 0.450 (Improving).",
    "- Qualification standards referenced: NASA-STD-5012C (propulsion life/hot-fire), SMC-S-016 (launch vehicle test baselines), MIL-HDBK-189C (reliability growth).",
  ].join("\n");
}

function dedupeLinks(links: GroundedLink[]): GroundedLink[] {
  const out: GroundedLink[] = [];
  const seen = new Set<string>();
  for (const link of links) {
    if (!link.href || seen.has(link.href)) continue;
    seen.add(link.href);
    out.push(link);
    if (out.length >= 6) break;
  }
  return out;
}

export function buildLabChatContext(input: BuildLabContextInput): LabContextResult {
  const maxChars = input.maxChars ?? DEFAULT_MAX_CHARS;
  const page = input.page ?? "graph";
  const graph = input.graph;

  // Carry over entity references from the last user turn so follow-ups ("what standard governs that?") resolve cleanly
  const prevUser = [...(input.history ?? [])]
    .reverse()
    .find((turn) => turn.role === "user")?.text ?? "";
  const isFollowUp =
    prevUser.length > 0 &&
    /\b(it|that|this|those|them|same|above|also|what about|how about|which standard|why does it)\b/i.test(input.query);
  const carryText = isFollowUp ? prevUser.slice(0, 300) : "";

  const matchedNodes = findMatchedGraphNodes(graph, input.query, carryText);
  const dimensions = new Set<string>();
  const links: GroundedLink[] = [];
  const sections: string[] = [];

  sections.push(`Active Lab page: ${PAGE_DESCRIPTIONS[page]}`);

  // 1. Launch Reliability Graph entities + 1-hop/cross-domain neighbors
  let pathCount = 0;
  if (matchedNodes.length > 0) {
    dimensions.add("Launch Reliability Graph");
    const nodeLines: string[] = [
      `Launch Reliability Graph matches (searched ${graph.nodes.length.toLocaleString("en-US")} entities, ${graph.edges.length.toLocaleString("en-US")} relationships):`,
    ];
    for (const node of matchedNodes.slice(0, 6)) {
      const { line } = formatNodeNeighbors(graph, node);
      nodeLines.push(line);
      if (node.kind === "material") dimensions.add("Materials");
      if (node.kind === "mishap" || node.kind === "launch") dimensions.add("Mishap Atlas");
      if (node.kind === "standard") dimensions.add("Qualification Standards");
      if (node.kind === "fault_event" || node.kind === "subsystem") dimensions.add("Fault Tree");
      if (node.kind === "booster" || node.kind === "flight") dimensions.add("Flight Records");
      if (node.href && node.href.startsWith("/")) {
        links.push({ label: `Open ${node.label}`, href: node.href });
      }
      if (node.kind === "mishap" && node.sourceUrl) {
        links.push({ label: `${node.label} report`, href: node.sourceUrl });
      }
    }
    sections.push(clipBlock(nodeLines.join("\n"), 2800));

    // 2. Automatic cross-domain shortest paths between top matched entities
    const pathLines: string[] = [];
    const triedPairs = new Set<string>();
    for (let i = 0; i < Math.min(matchedNodes.length, 5) && pathLines.length < 4; i += 1) {
      for (let j = i + 1; j < Math.min(matchedNodes.length, 6) && pathLines.length < 4; j += 1) {
        const a = matchedNodes[i];
        const b = matchedNodes[j];
        if (a.kind === b.kind && pathLines.length > 0) continue;
        const pairKey = `${a.id}|${b.id}`;
        if (triedPairs.has(pairKey)) continue;
        triedPairs.add(pairKey);
        const found = shortestPath(graph, a.id, b.id);
        if (!found || found.edges.length === 0 || found.edges.length > 6) continue;
        pathLines.push(`- ${formatPathChain(graph, found.nodeIds, found.edges)}`);
      }
    }
    if (pathLines.length > 0) {
      pathCount = pathLines.length;
      sections.push(clipBlock(`Shortest cross-domain graph paths:\n${pathLines.join("\n")}`, 1100));
    }
  }

  // 3. DFMEA + Fault Tree exact metrics
  const matchedDfmea = matchDfmeaRows(carryText ? `${input.query} ${carryText}` : input.query, matchedNodes, page);
  if (matchedDfmea.length > 0) {
    dimensions.add("DFMEA");
    dimensions.add("Fault Tree");
    const tree = baselineTree();
    const rollup = dfmeaSummary(DFMEA_ROWS);
    const impById = new Map(tree.importance.map((row) => [row.id, row]));
    const orderOneIds = new Set(tree.orderOne);
    const dfmeaLines = [
      `Fault Tree & DFMEA baseline (${PRA_PRIOR_LABEL}; ${DFMEA_BASELINE_LABEL}):`,
      `- Tree totals at β=${DEFAULT_CCF_BETA}: P(LOV)=${(tree.pLov * 100).toFixed(2)}%, ${tree.cutSets.length} minimal cut sets (${tree.orderOne.length} single-point order-1 cuts). DFMEA rollup: ${rollup.criticalCount} critical (RPN≥200), ${rollup.highCount} high, mean RPN=${rollup.meanRpn.toFixed(1)}, top subsystem=${rollup.topSubsystem?.subsystem ?? "Propulsion"} (total RPN ${rollup.topSubsystem?.totalRpn ?? 0}).`,
    ];
    for (const row of matchedDfmea) {
      const rpn = computeRpn(row.severity, row.occurrence, row.detection);
      const imp = impById.get(row.faultEventId);
      const cutNote = orderOneIds.has(row.faultEventId) ? "order-1 single-point cut" : "redundant (order-2+ cut)";
      const impNote = imp
        ? `, prior p=${imp.p.toExponential(2)}, Birnbaum=${imp.birnbaum.toFixed(3)}, FV=${imp.fussellVesely.toFixed(3)}, RAW=${imp.raw.toFixed(1)}`
        : "";
      dfmeaLines.push(
        `- ${row.id} ${row.component} [${row.subsystem}]: mode="${row.failureMode}"; RPN=${rpn} (${rpnBand(rpn)}, S=${row.severity}×O=${row.occurrence}×D=${row.detection}); ${cutNote}${impNote}; controls="${row.designControls}"; mitigation="${row.recommendedAction}"${row.citedMishap ? `; mishap=${row.citedMishap}` : ""}.`,
      );
    }
    sections.push(clipBlock(dfmeaLines.join("\n"), 1800));
    links.push({ label: "Inspect Fault Tree & DFMEA", href: "/lab/systems" });
  }

  // 4. Fleet Health & live D1 telemetry
  const fleetSection = formatFleetSection(
    carryText ? `${input.query} ${carryText}` : input.query,
    input.fleetHealth,
    input.d1Summaries,
    page,
  );
  if (fleetSection) {
    dimensions.add("Fleet Health");
    sections.push(clipBlock(fleetSection, 1100));
    links.push({ label: "Open Fleet Health", href: "/lab/fleet" });
  }

  // 5. DemRel growth & test sizing
  const demrelSection = formatDemRelSection(carryText ? `${input.query} ${carryText}` : input.query, page);
  if (demrelSection) {
    dimensions.add("DemRel");
    sections.push(clipBlock(demrelSection, 850));
    links.push({ label: "Open DemRel Planner", href: "/lab/demrel" });
  }

  // Always offer Graph link when entities matched
  if (matchedNodes.length > 0) {
    links.push({ label: "Explore in Reliability Graph", href: "/lab/graph" });
  }

  let contextText = sections.join("\n\n");
  if (contextText.length > maxChars) {
    contextText = `${contextText.slice(0, maxChars - 1).trimEnd()}…`;
  }

  return {
    contextText,
    summary: {
      dimensions: [...dimensions],
      matchedEntities: matchedNodes.map((n) => n.label),
      shortestPaths: pathCount,
      graphNodes: graph.nodes.length,
      links: dedupeLinks(links),
    },
  };
}
