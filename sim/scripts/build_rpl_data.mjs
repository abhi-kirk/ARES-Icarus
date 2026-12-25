#!/usr/bin/env node
/**
 * Deterministic RPL data generator.
 *
 * Reads the local launch-failure investigations and the materials dossier
 * (read-only) and writes the compact git-tracked module sim/src/lab/rplData.ts.
 *
 *   node scripts/build_rpl_data.mjs
 */

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { randomLcg } from "d3";
import Graph from "graphology";
import louvain from "graphology-communities-louvain";
import forceAtlas2 from "graphology-layout-forceatlas2";

const SCRIPT_DIR = path.dirname(fileURLToPath(import.meta.url));
const SIM_DIR = path.resolve(SCRIPT_DIR, "..");
const REPO_DIR = path.resolve(SIM_DIR, "..");
const OUT_PATH = path.join(SIM_DIR, "src", "lab", "rplData.ts");
const MAX_BYTES = 95 * 1024;

const INVESTIGATIONS_PATH = path.join(REPO_DIR, ".cache", "launch-failures", "investigations.json");
const PRIMARY_PATH = path.join(REPO_DIR, ".cache", "launch-failures", "primary_investigations_2000_2026.json");
const HISTORICAL_PRIMARY_PATH = path.join(REPO_DIR, ".cache", "launch-failures", "primary_investigations_historical.json");
const MATERIALS_PATH = path.join(REPO_DIR, ".cache", "materials-dossier", "materials.json");
const STANDARDS_PATH = path.join(REPO_DIR, ".cache", "materials-dossier", "qual_standards.json");
const HISTORY_PATH = path.join(SIM_DIR, "src", "lab", "demrelHistory.ts");
const CATALOG_PATH = path.join(SIM_DIR, "src", "scenes", "catalog.ts");
const TREE_PATH = path.join(SIM_DIR, "src", "lab", "rocketTreeData.ts");
const GRAPH_PATH = path.join(REPO_DIR, ".cache", "launch-failures", "graph.json");
const FLIGHT_CATALOG_PATH = "/Users/abhi/Documents/flight-telemetry/catalog.csv";
const FULL_OUT_PATH = path.join(SIM_DIR, "public", "lab-data", "rpl_full.json");

const MATERIAL_TAG_ALIASES = {
  "CRS-7": "2015-F02",
  "AMOS-6": "2016-E01",
};

const LABEL_OVERRIDES = {
  "rogers-51l": "Challenger STS-51-L",
  "caib-sts107": "Columbia STS-107",
  "nasa-oco-2009": "Taurus XL OCO",
  "nasa-glory-2011": "Taurus XL Glory",
  "nasa-taurus-root-cause-2019": "Taurus XL OCO root cause",
  "nasa-taurus-root-cause-2019-glory": "Taurus XL Glory root cause",
  "nasa-orb3-irt": "Antares Orb-3",
  "nasa-crs7-irt": "Falcon 9 CRS-7",
  "faa-amos6-chronology": "Falcon 9 Amos-6",
  "faa-ns23": "New Shepard NS-23",
  "blueorigin-ns23-findings": "New Shepard NS-23 findings",
  "faa-starship-flight1": "Starship Flight 1",
  "faa-starship-flight1-letter": "Starship Flight 1 FAA letter",
  "faa-starship-flight7": "Starship Flight 7",
  "faa-starship-flight8": "Starship Flight 8",
  "faa-starship-flight9": "Starship Flight 9",
  "faa-starship-flight12": "Starship Flight 12",
  "jaxa-ss520-4": "SS-520 No. 4",
  "spacex-f9-sl93": "Falcon 9 Starlink 9-3",
  "rocketlab-electron-f1": "Electron Flight 1",
  "rocketlab-electron-f13": "Electron Flight 13",
  "rocketlab-electron-f20": "Electron Flight 20",
  "rocketlab-electron-f41": "Electron Flight 41",
};

function readJson(filePath) {
  return JSON.parse(fs.readFileSync(filePath, "utf8"));
}

function clip(text, max) {
  const clean = String(text ?? "")
    .replace(/\s+/g, " ")
    .trim();
  if (clean.length <= max) return clean;
  const cut = clean.slice(0, max - 1);
  const space = cut.lastIndexOf(" ");
  const safe = space > max * 0.65 ? cut.slice(0, space) : cut;
  return `${safe.replace(/[,;:\s]+$/, "")}…`;
}

function assertFiniteDeep(value, trail) {
  if (typeof value === "number" && !Number.isFinite(value)) {
    throw new Error(`Non-finite number at ${trail}`);
  }
  if (Array.isArray(value)) {
    value.forEach((item, index) => assertFiniteDeep(item, `${trail}[${index}]`));
    return;
  }
  if (value && typeof value === "object") {
    for (const [key, item] of Object.entries(value)) assertFiniteDeep(item, `${trail}.${key}`);
  }
}

function httpsUrl(url, trail) {
  if (typeof url !== "string" || !url.startsWith("https://")) {
    throw new Error(`Expected https URL at ${trail}: ${url}`);
  }
  return url;
}

function extractLaunchTags(historyText, constName) {
  const start = historyText.indexOf(`const ${constName}`);
  if (start < 0) throw new Error(`Missing ${constName} in demrelHistory.ts`);
  const next = historyText.indexOf("\nconst ", start + 1);
  const exportAt = historyText.indexOf("\nexport {", start + 1);
  const endCandidates = [next, exportAt].filter((index) => index > start);
  const end = endCandidates.length ? Math.min(...endCandidates) : historyText.length;
  const block = historyText.slice(start, end);
  return [...block.matchAll(/launchTag:\s*"([^"]+)"/g)].map((match) => match[1]);
}

function extractSceneNames(catalogText) {
  const names = {};
  const re = /\{\s*id:\s*"([^"]+)",\s*name:\s*"([^"]+)"/g;
  let match;
  while ((match = re.exec(catalogText))) names[match[1]] = match[2];
  return names;
}

function extractReferencedSceneIds(treeText) {
  const ids = new Set();
  const re =
    /basic\(\s*"[^"]+",\s*"[^"]+",\s*"[^"]+",\s*"[^"]+",\s*"[^"]+",\s*[0-9.]+,\s*"([^"]+)"/g;
  let match;
  while ((match = re.exec(treeText))) ids.add(match[1]);
  return [...ids].sort();
}

function programFor(launchTag, title, vehicle, falconTags, starshipTags, electronTags) {
  const hay = `${title} ${vehicle ?? ""}`.toLowerCase();
  if (starshipTags.has(launchTag) || hay.includes("starship")) return "starship";
  if (electronTags.has(launchTag) || hay.includes("electron")) return "electron";
  if (
    falconTags.has(launchTag) ||
    hay.includes("falcon 9") ||
    hay.includes("crs-7") ||
    hay.includes("amos-6") ||
    hay.includes("starlink 9-3")
  ) {
    return "falcon9";
  }
  return null;
}

function mishapLabel(record, primary) {
  if (LABEL_OVERRIDES[record.id]) return LABEL_OVERRIDES[record.id];
  if (primary?.vehicle) return clip(`${primary.vehicle} ${record.launch_tag}`, 42);
  return clip(record.title, 42);
}

function emit(data) {
  const lines = [];
  lines.push("// Generated by sim/scripts/build_rpl_data.mjs. Do not edit by hand.");
  lines.push("// Compact Reliability Physics Library records for /lab/graph and /api/chat.");
  lines.push("// Every source_url and launch_tag from the local investigations and materials packs is preserved.");
  lines.push("");
  lines.push("export type RplMaterialRecord = {");
  lines.push("  id: string;");
  lines.push("  name: string;");
  lines.push("  category: string;");
  lines.push("  usage: string[];");
  lines.push("  modes: string[];");
  lines.push("  mishapTags: string[];");
  lines.push("  mishapUrls: string[];");
  lines.push("  sourceUrl: string;");
  lines.push("};");
  lines.push("");
  lines.push("export type RplStandardRecord = {");
  lines.push("  id: string;");
  lines.push("  title: string;");
  lines.push("  body: string;");
  lines.push("  scope: string;");
  lines.push("  sourceUrl: string;");
  lines.push("};");
  lines.push("");
  lines.push("export type RplMishapRecord = {");
  lines.push("  id: string;");
  lines.push("  launchTag: string;");
  lines.push("  label: string;");
  lines.push("  title: string;");
  lines.push("  url: string;");
  lines.push("  sourceUrl?: string;");
  lines.push("  vehicle: string | null;");
  lines.push("  subsystem: string | null;");
  lines.push("  cause: string;");
  lines.push("  programId: string | null;");
  lines.push("};");
  lines.push("");
  lines.push("export type RplProgramRecord = {");
  lines.push("  id: string;");
  lines.push("  name: string;");
  lines.push("};");
  lines.push("");
  lines.push("export type RplSceneRecord = {");
  lines.push("  id: string;");
  lines.push("  name: string;");
  lines.push("};");
  lines.push("");
  lines.push(`export const RPL_MATERIALS: RplMaterialRecord[] = ${JSON.stringify(data.materials)};`);
  lines.push("");
  lines.push(`export const RPL_STANDARDS: RplStandardRecord[] = ${JSON.stringify(data.standards)};`);
  lines.push("");
  lines.push(`export const RPL_MISHAPS: RplMishapRecord[] = ${JSON.stringify(data.mishaps)};`);
  lines.push("");
  lines.push(`export const RPL_PROGRAMS: RplProgramRecord[] = ${JSON.stringify(data.programs)};`);
  lines.push("");
  lines.push(`export const RPL_SCENES: RplSceneRecord[] = ${JSON.stringify(data.scenes)};`);
  lines.push("");
  return `${lines.join("\n")}\n`;
}

const FAMILY_TO_PROGRAM = {
  Falcon9: "falcon9",
  Starship: "starship",
  Electron: "electron",
  NewGlenn: "newglenn",
  NewShepard: "newshepard",
};

const TYPE_TO_KIND = {
  Launch: "launch",
  Vehicle: "vehicle",
  VehicleFamily: "family",
  Investigation: "mishap",
  Organization: "organization",
  Site: "site",
  Citation: "citation",
  GapFill: "gap_fill",
  FailureEvent: "failure_event",
  FailureMode: "failure_mode",
  FailureClass: "failure_class",
  Regime: "regime",
  State: "state",
};

const REL_TO_KIND = {
  CITED: "CITED",
  LAUNCHED_BY: "LAUNCHED_BY",
  OF_STATE: "OF_STATE",
  USED_VEHICLE: "USED_VEHICLE",
  IN_FAMILY: "IN_FAMILY",
  FROM_SITE: "FROM_SITE",
  IN_REGIME: "IN_REGIME",
  HAS_CLASS: "HAS_CLASS",
  FAILED_AS: "FAILED_AS",
  HAS_GAP_FILL: "HAS_GAP_FILL",
  HAD_EVENT: "HAD_EVENT",
  HAS_PUBLIC_REPORT: "HAS_PUBLIC_REPORT",
};

const MATERIAL_FAULT_LINKS = {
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

const PROGRAM_MATERIALS = {
  falcon9: ["al-li-2195", "copv-carbon-epoxy", "inconel-718"],
  starship: ["304l-ss", "301-ss"],
  electron: [],
};

const PROGRAM_SUBSYSTEMS = {
  falcon9: ["propulsion", "tanks", "gnc", "recovery"],
  starship: ["propulsion", "tanks", "gnc", "recovery"],
  electron: ["propulsion", "gnc"],
  newglenn: ["propulsion", "tanks", "gnc"],
  newshepard: ["propulsion", "recovery"],
};

const STANDARD_GOVERNS = {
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

const SCENE_SUBSYSTEM = {
  state: "gnc",
  step: "gnc",
  mass: "tanks",
  engine: "propulsion",
  loopOpen: "gnc",
  loopError: "gnc",
  loopEquil: "gnc",
  loopHover: "gnc",
  loopMode: "gnc",
  loopSample: "gnc",
  freqMargin: "gnc",
  freqDelay: "gnc",
  freqNotch: "gnc",
  turnFrames: "gnc",
  turnLock: "gnc",
  turnQuat: "gnc",
  turnSpin: "gnc",
  turnInertia: "gnc",
  turnGimbal: "propulsion",
  turnAir: "recovery",
  turnSlosh: "tanks",
  vehAscent: "propulsion",
  vehNose: "gnc",
  vehWind: "gnc",
  vehEstimate: "gnc",
  vehGuide: "gnc",
  vehAuto: "gnc",
  desCost: "gnc",
  desPath: "gnc",
  desLoss: "gnc",
  desScvx: "gnc",
  desGusto: "gnc",
  desReplan: "gnc",
  desMiss: "recovery",
  propEq: "propulsion",
  propNozzle: "propulsion",
  propStage: "tanks",
  propLoss: "propulsion",
  loadMaxQ: "tanks",
  loadQAlpha: "tanks",
  loadEnv: "recovery",
  fatSN: "tanks",
  fatMiner: "propulsion",
  fatMargin: "tanks",
  weibHazard: "lov",
  weibSurvival: "lov",
  weibCensor: "lov",
  sysSeries: "lov",
  sysParallel: "gnc",
  sysKofN: "propulsion",
  diagRes: "gnc",
  diagRoc: "gnc",
  diagDelay: "gnc",
};

function slugify(text) {
  return String(text)
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "-")
    .replace(/^-|-$/g, "")
    .slice(0, 48);
}

function parseCsv(text) {
  const rows = [];
  let row = [];
  let cell = "";
  let quoted = false;
  for (let i = 0; i < text.length; i += 1) {
    const ch = text[i];
    if (quoted) {
      if (ch === '"' && text[i + 1] === '"') {
        cell += '"';
        i += 1;
      } else if (ch === '"') quoted = false;
      else cell += ch;
    } else if (ch === '"') quoted = true;
    else if (ch === ",") {
      row.push(cell);
      cell = "";
    } else if (ch === "\n") {
      row.push(cell);
      rows.push(row);
      row = [];
      cell = "";
    } else if (ch !== "\r") cell += ch;
  }
  if (cell || row.length) {
    row.push(cell);
    rows.push(row);
  }
  const header = rows.shift() ?? [];
  return rows
    .filter((item) => item.some((value) => value))
    .map((item) => Object.fromEntries(header.map((key, index) => [key, item[index] ?? ""])));
}

function parseSerials(raw) {
  if (!raw) return [];
  return raw
    .split(";")
    .map((part) => part.replace(/\(.*?\)/g, "").trim())
    .filter(Boolean);
}

function flightProgramId(row) {
  const rocket = `${row.rocket} ${row.vehicle}`.toLowerCase();
  if (rocket.includes("starship")) return "starship";
  if (rocket.includes("electron")) return "electron";
  if (rocket.includes("new glenn") || rocket.includes("newglenn")) return "newglenn";
  if (rocket.includes("new shepard") || rocket.includes("newshepard")) return "newshepard";
  if (rocket.includes("falcon")) return "falcon9";
  return null;
}

function canonicalId(rawId, type, name) {
  if (type === "Investigation" && rawId.startsWith("investigation:")) return rawId.slice("investigation:".length);
  if (type === "VehicleFamily") {
    const key = name || rawId.replace(/^family:/, "");
    return FAMILY_TO_PROGRAM[key] ?? rawId;
  }
  return rawId;
}

function addFullNode(nodes, seen, node) {
  if (seen.has(node.id)) return;
  seen.add(node.id);
  const idLower = String(node.id).toLowerCase();
  const labelLower = String(node.label ?? "").toLowerCase();
  const uniqueAliases = [];
  const seenAlias = new Set([idLower, labelLower]);
  for (const raw of node.aliases ?? []) {
    const clean = String(raw ?? "").trim();
    if (!clean) continue;
    const key = clean.toLowerCase();
    if (seenAlias.has(key)) continue;
    seenAlias.add(key);
    uniqueAliases.push(clean);
  }
  nodes.push({ ...node, aliases: uniqueAliases });
}

function addFullEdge(edges, seen, from, to, kind) {
  if (!from || !to || from === to) return;
  const key = `${from}|${kind}|${to}`;
  if (seen.has(key)) return;
  seen.add(key);
  edges.push({ from, to, kind });
}

function brandes(nodes, edges, pivots) {
  const adj = new Map(nodes.map((node) => [node.id, []]));
  for (const edge of edges) {
    adj.get(edge.from)?.push(edge.to);
    adj.get(edge.to)?.push(edge.from);
  }
  const score = new Map(nodes.map((node) => [node.id, 0]));
  const sources = pivots ?? nodes.map((node) => node.id);
  for (const source of sources) {
    const stack = [];
    const pred = new Map(nodes.map((node) => [node.id, []]));
    const sigma = new Map(nodes.map((node) => [node.id, 0]));
    const dist = new Map(nodes.map((node) => [node.id, -1]));
    sigma.set(source, 1);
    dist.set(source, 0);
    const queue = [source];
    while (queue.length) {
      const v = queue.shift();
      stack.push(v);
      for (const w of adj.get(v) ?? []) {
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
    const delta = new Map(nodes.map((node) => [node.id, 0]));
    while (stack.length) {
      const w = stack.pop();
      for (const v of pred.get(w) ?? []) {
        const share = ((sigma.get(v) ?? 0) / (sigma.get(w) || 1)) * (1 + (delta.get(w) ?? 0));
        delta.set(v, (delta.get(v) ?? 0) + share);
      }
      if (w !== source) score.set(w, (score.get(w) ?? 0) + (delta.get(w) ?? 0));
    }
  }
  const scale = pivots ? nodes.length / Math.max(1, pivots.length) : 1;
  for (const [id, value] of score) score.set(id, (value / 2) * scale);
  return score;
}

function pickPivots(nodes, degreeOf, k = 256) {
  const ranked = [...nodes].sort((a, b) => (degreeOf.get(b.id) ?? 0) - (degreeOf.get(a.id) ?? 0) || a.id.localeCompare(b.id));
  const chosen = [];
  const seen = new Set();
  for (const node of ranked) {
    if (chosen.length >= Math.floor(k * 0.6)) break;
    chosen.push(node.id);
    seen.add(node.id);
  }
  const byKind = new Map();
  for (const node of nodes) {
    const list = byKind.get(node.kind) ?? [];
    list.push(node);
    byKind.set(node.kind, list);
  }
  for (const list of byKind.values()) {
    list.sort((a, b) => (degreeOf.get(b.id) ?? 0) - (degreeOf.get(a.id) ?? 0) || a.id.localeCompare(b.id));
    for (const node of list.slice(0, 8)) {
      if (chosen.length >= k) break;
      if (seen.has(node.id)) continue;
      chosen.push(node.id);
      seen.add(node.id);
    }
  }
  for (const node of ranked) {
    if (chosen.length >= k) break;
    if (seen.has(node.id)) continue;
    chosen.push(node.id);
    seen.add(node.id);
  }
  return chosen;
}

async function buildFullGraph(materialsFile, standardsFile) {
  const started = Date.now();
  const graph = readJson(GRAPH_PATH);
  const { ROCKET_TREE } = await import("../src/lab/rocketTreeData.ts");
  const { SCENES } = await import("../src/scenes/catalog.ts");
  const { buildRplGraph } = await import("../src/lab/rplGraph.ts");
  const core = buildRplGraph();

  const nodes = [];
  const edges = [];
  const nodeIds = new Set();
  const edgeIds = new Set();
  const idMap = new Map();

  const SKIP_META_KINDS = new Set(["citation", "gap_fill", "state", "failure_class", "regime"]);
  const SKIP_SENTINEL_IDS = new Set(["failmode:U", "failmode:?", "failmode:-", "site:UNKPL"]);

  for (const raw of graph.nodes) {
    if (raw.type === "Source") continue;
    const kind = TYPE_TO_KIND[raw.type];
    if (!kind || SKIP_META_KINDS.has(kind)) continue;
    const id = canonicalId(raw.id, raw.type, raw.name);
    if (SKIP_SENTINEL_IDS.has(id) || SKIP_SENTINEL_IDS.has(raw.id)) continue;
    idMap.set(raw.id, id);
    const label =
      raw.type === "Investigation"
        ? core.nodeById.get(id)?.label ?? raw.title ?? id
        : raw.name || raw.title || raw.launch_tag || raw.code || id;
    const summary =
      raw.public_scope ||
      raw.note ||
      raw.reference ||
      raw.gloss ||
      [raw.vehicle, raw.mission, raw.launch_date, raw.fail_mode].filter(Boolean).join(" · ") ||
      label;
    addFullNode(nodes, nodeIds, {
      id,
      kind: FAMILY_TO_PROGRAM[raw.name] && raw.type === "VehicleFamily" ? "program" : kind,
      label: FAMILY_TO_PROGRAM[raw.name] && raw.type === "VehicleFamily" ? (raw.name === "Falcon9" ? "Falcon 9" : raw.name === "NewGlenn" ? "New Glenn" : raw.name === "NewShepard" ? "New Shepard" : raw.name) : String(label).slice(0, 96),
      summary: String(summary).slice(0, 220),
      aliases: [id, raw.id, raw.launch_tag, raw.name, raw.title, raw.serial].filter(Boolean),
      href: kind === "mishap" || kind === "launch" ? "/lab/failures" : kind === "program" ? "/lab/demrel" : "/lab/failures",
      sourceUrl: raw.url || raw.gcat_url || raw.ll2_url || raw.source_url || null,
      launchTag: raw.launch_tag ?? null,
      provenance: raw.source || raw.source_id || null,
    });
  }

  for (const raw of graph.edges) {
    if (raw.rel === "FROM_SOURCE") continue;
    const kind = REL_TO_KIND[raw.rel];
    if (!kind) continue;
    const from = idMap.get(raw.source);
    const to = idMap.get(raw.target);
    if (!from || !to || !nodeIds.has(from) || !nodeIds.has(to)) continue;
    addFullEdge(edges, edgeIds, from, to, kind);
  }

  for (const raw of graph.nodes) {
    if (raw.type !== "Launch") continue;
    const launchId = idMap.get(raw.id);
    const familyId = raw.vehicle_family ? idMap.get(`family:${raw.vehicle_family}`) ?? FAMILY_TO_PROGRAM[raw.vehicle_family] : null;
    if (launchId && familyId && nodeIds.has(familyId)) addFullEdge(edges, edgeIds, launchId, familyId, "IN_FAMILY");
    const programId = FAMILY_TO_PROGRAM[raw.vehicle_family];
    if (launchId && programId) addFullEdge(edges, edgeIds, launchId, programId, "FLEW_IN");
  }
  for (const raw of graph.nodes) {
    if (raw.type !== "Vehicle") continue;
    const vehicleId = idMap.get(raw.id);
    const programId = FAMILY_TO_PROGRAM[raw.family];
    if (vehicleId && programId) addFullEdge(edges, edgeIds, vehicleId, programId, "BELONGS_TO");
    if (vehicleId && raw.manufacturer && nodeIds.has(`org:${raw.manufacturer}`)) {
      addFullEdge(edges, edgeIds, vehicleId, `org:${raw.manufacturer}`, "LAUNCHED_BY");
    }
  }
  for (const raw of graph.nodes) {
    if (raw.type === "Site" && raw.state && nodeIds.has(`state:${raw.state}`)) {
      addFullEdge(edges, edgeIds, idMap.get(raw.id), `state:${raw.state}`, "OF_STATE");
    }
    if (raw.type === "Organization" && raw.parent && nodeIds.has(`org:${raw.parent}`)) {
      addFullEdge(edges, edgeIds, idMap.get(raw.id), `org:${raw.parent}`, "BELONGS_TO");
    }
    if (raw.type === "Launch") {
      const launchId = idMap.get(raw.id);
      if (launchId && raw.vehicle_manufacturer && nodeIds.has(`org:${raw.vehicle_manufacturer}`)) {
        addFullEdge(edges, edgeIds, launchId, `org:${raw.vehicle_manufacturer}`, "LAUNCHED_BY");
      }
      if (launchId && raw.site_code) {
        const site = graph.nodes.find((node) => node.id === `site:${raw.site_code}`);
        if (site?.state && nodeIds.has(`state:${site.state}`)) {
          addFullEdge(edges, edgeIds, launchId, `state:${site.state}`, "OF_STATE");
        }
      }
    }
  }

  for (const program of [
    { id: "falcon9", name: "Falcon 9" },
    { id: "starship", name: "Starship" },
    { id: "electron", name: "Electron" },
    { id: "newglenn", name: "New Glenn" },
    { id: "newshepard", name: "New Shepard" },
  ]) {
    addFullNode(nodes, nodeIds, {
      id: program.id,
      kind: "program",
      label: program.name,
      summary: `${program.name} program node joining flights, vehicles, and mishaps.`,
      aliases: [program.id, program.name, program.name.toLowerCase()],
      href: "/lab/demrel",
      sourceUrl: "https://planet4589.org/space/gcat",
      launchTag: null,
      provenance: "gcat",
    });
  }

  function walkTree(node, parentId) {
    if (node.kind === "gate") {
      addFullNode(nodes, nodeIds, {
        id: node.id,
        kind: "subsystem",
        label: node.name,
        summary: node.role,
        aliases: [node.id, node.name],
        href: "/lab/systems",
        sourceUrl: null,
        launchTag: null,
        provenance: "fault-tree",
      });
      if (parentId) addFullEdge(edges, edgeIds, node.id, parentId, "BELONGS_TO");
      for (const child of node.children) walkTree(child, node.id);
      return;
    }
    addFullNode(nodes, nodeIds, {
      id: node.id,
      kind: "fault_event",
      label: node.name,
      summary: `${node.role} ${node.mechanism}`.slice(0, 220),
      aliases: [node.id, node.name],
      href: "/lab/systems",
      sourceUrl: node.mishaps[0]?.url ?? null,
      launchTag: node.mishaps[0]?.launchTag ?? null,
      provenance: "fault-tree",
    });
    if (parentId) {
      addFullEdge(edges, edgeIds, node.id, parentId, "BELONGS_TO");
      addFullEdge(edges, edgeIds, node.id, parentId, "CAUSES");
    }
    addFullEdge(edges, edgeIds, node.id, node.dynamicsSceneId, "MODELED_BY");
    for (const mishap of node.mishaps) {
      const launchId = `launch:${mishap.launchTag}`;
      if (nodeIds.has(launchId)) addFullEdge(edges, edgeIds, launchId, node.id, "CITED_IN");
      for (const cited of nodes.filter((item) => item.kind === "mishap" && item.launchTag === mishap.launchTag)) {
        addFullEdge(edges, edgeIds, cited.id, node.id, "CITED_IN");
      }
    }
  }
  walkTree(ROCKET_TREE, null);

  for (const scene of SCENES) {
    addFullNode(nodes, nodeIds, {
      id: scene.id,
      kind: "scene",
      label: scene.name,
      summary: `Rocket Dynamics scene: ${scene.title}.`,
      aliases: [scene.id, scene.name],
      href: null,
      sourceUrl: null,
      launchTag: null,
      provenance: "catalog",
    });
    const subsystem = SCENE_SUBSYSTEM[scene.id];
    if (subsystem && nodeIds.has(subsystem)) addFullEdge(edges, edgeIds, scene.id, subsystem, "BELONGS_TO");
  }

  for (const material of materialsFile.materials) {
    addFullNode(nodes, nodeIds, {
      id: material.id,
      kind: "material",
      label: material.name,
      summary: (material.dominant_failure_modes ?? []).slice(0, 2).join("; ").slice(0, 220),
      aliases: [material.id, material.name],
      href: "/lab/materials",
      sourceUrl: material.sources?.[0]?.url ?? null,
      launchTag: null,
      provenance: "materials-dossier",
    });
    for (const faultId of MATERIAL_FAULT_LINKS[material.id] ?? []) {
      addFullEdge(edges, edgeIds, faultId, material.id, "USES_MATERIAL");
    }
    for (const link of material.real_mishap_links ?? []) {
      const tag = MATERIAL_TAG_ALIASES[link.launch_tag] ?? link.launch_tag;
      if (nodeIds.has(`launch:${tag}`)) addFullEdge(edges, edgeIds, `launch:${tag}`, material.id, "CITED_IN");
      for (const mishap of nodes.filter((item) => item.kind === "mishap" && item.launchTag === tag)) {
        addFullEdge(edges, edgeIds, mishap.id, material.id, "CITED_IN");
      }
    }
  }

  for (const standard of standardsFile.standards) {
    addFullNode(nodes, nodeIds, {
      id: standard.id,
      kind: "standard",
      label: standard.id,
      summary: clip(`${standard.title}. ${standard.scope}`, 420),
      aliases: [standard.id, standard.title],
      href: "/lab/materials",
      sourceUrl: standard.sources?.[0]?.url ?? null,
      launchTag: null,
      provenance: "materials-dossier",
    });
    for (const target of STANDARD_GOVERNS[standard.id] ?? []) {
      addFullEdge(edges, edgeIds, standard.id, target, "GOVERNS");
    }
    (standard.test_factors ?? []).forEach((factor, factorIndex) => {
      const factorId = `qual:${standard.id}:${slugify(factor.name)}:${factorIndex + 1}`;
      addFullNode(nodes, nodeIds, {
        id: factorId,
        kind: "qual_factor",
        label: factor.name,
        summary: `${factor.value}. ${factor.context}`.slice(0, 220),
        aliases: [factorId, factor.name, standard.id],
        href: "/lab/materials",
        sourceUrl: factor.source_url ?? standard.sources?.[0]?.url ?? null,
        launchTag: null,
        provenance: "materials-dossier",
      });
      addFullEdge(edges, edgeIds, factorId, standard.id, "PART_OF");
      for (const target of STANDARD_GOVERNS[standard.id] ?? []) {
        addFullEdge(edges, edgeIds, factorId, target, "GOVERNS");
      }
    });
  }

  for (const [programId, materialIds] of Object.entries(PROGRAM_MATERIALS)) {
    for (const materialId of materialIds) addFullEdge(edges, edgeIds, programId, materialId, "USES_MATERIAL");
  }
  for (const [programId, subsystemIds] of Object.entries(PROGRAM_SUBSYSTEMS)) {
    for (const subsystemId of subsystemIds) addFullEdge(edges, edgeIds, subsystemId, programId, "BELONGS_TO");
  }

  const launchesByDate = new Map();
  for (const raw of graph.nodes) {
    if (raw.type !== "Launch" || !raw.launch_date) continue;
    const list = launchesByDate.get(raw.launch_date) ?? [];
    list.push(idMap.get(raw.id));
    launchesByDate.set(raw.launch_date, list);
  }
  const vehicleByName = new Map();
  for (const raw of graph.nodes) {
    if (raw.type === "Vehicle" && raw.name) vehicleByName.set(String(raw.name).toLowerCase(), idMap.get(raw.id));
  }

  if (fs.existsSync(FLIGHT_CATALOG_PATH)) {
    const flights = parseCsv(fs.readFileSync(FLIGHT_CATALOG_PATH, "utf8"));
    for (const row of flights) {
      const flightId = `flight:${row.flight_id}`;
      const programId = flightProgramId(row);
      addFullNode(nodes, nodeIds, {
        id: flightId,
        kind: "flight",
        label: row.mission || row.flight_id,
        summary: [row.rocket, row.landing_type, row.landing_outcome, row.status].filter(Boolean).join(" · ").slice(0, 220),
        aliases: [flightId, row.flight_id, row.mission, row.booster_serial].filter(Boolean),
        href: "/lab",
        sourceUrl: row.source_url && row.source_url.startsWith("https://") ? row.source_url : null,
        launchTag: null,
        provenance: "flight-telemetry-catalog",
      });
      if (programId) addFullEdge(edges, edgeIds, flightId, programId, "FLEW_ON");
      const vehicleId =
        vehicleByName.get(String(row.rocket || "").toLowerCase()) ??
        (String(row.rocket).toLowerCase().includes("starship") ? vehicleByName.get("starship v2") : null) ??
        (String(row.rocket).toLowerCase().includes("firefly") ? "vehicle:Firefly Alpha" : null);
      if (vehicleId && nodeIds.has(vehicleId)) addFullEdge(edges, edgeIds, flightId, vehicleId, "USED_VEHICLE");
      if (programId && nodeIds.has(programId)) addFullEdge(edges, edgeIds, flightId, programId, "IN_FAMILY");
      const date = String(row.flight_id || "").slice(0, 10);
      for (const launchId of launchesByDate.get(date) ?? []) {
        if (launchId) addFullEdge(edges, edgeIds, flightId, launchId, "CITED_IN");
      }
      for (const serial of parseSerials(row.booster_serial)) {
        const boosterId = `booster:${serial}`;
        addFullNode(nodes, nodeIds, {
          id: boosterId,
          kind: "booster",
          label: serial,
          summary: `Reusable booster serial ${serial}.`,
          aliases: [boosterId, serial],
          href: "/lab",
          sourceUrl: null,
          launchTag: null,
          provenance: "flight-telemetry-catalog",
        });
        addFullEdge(edges, edgeIds, flightId, boosterId, "FLEW_ON");
        if (programId) addFullEdge(edges, edgeIds, boosterId, programId, "BELONGS_TO");
      }
    }
  }

  const nodeById = new Map(nodes.map((node) => [node.id, node]));
  for (const edge of edges) {
    if (edge.kind !== "HAS_PUBLIC_REPORT") continue;
    const launch = nodeById.get(edge.from);
    const mishap = nodeById.get(edge.to);
    if (launch?.launchTag && mishap && !mishap.launchTag) mishap.launchTag = launch.launchTag;
    const programEdge = edges.find((item) => item.from === edge.from && item.kind === "FLEW_IN");
    if (mishap && programEdge) addFullEdge(edges, edgeIds, mishap.id, programEdge.to, "FLEW_IN");
  }

  const liveEdges = edges.filter((edge) => nodeIds.has(edge.from) && nodeIds.has(edge.to));
  const degreeOf = new Map(nodes.map((node) => [node.id, 0]));
  const neighborSets = new Map(nodes.map((node) => [node.id, new Set()]));
  for (const edge of liveEdges) {
    neighborSets.get(edge.from)?.add(edge.to);
    neighborSets.get(edge.to)?.add(edge.from);
  }
  for (const node of nodes) degreeOf.set(node.id, neighborSets.get(node.id)?.size ?? 0);

  const exactStart = Date.now();
  let betweennessNote = "exact Brandes betweenness";
  let scores;
  let exactMs = 0;
  if (nodes.length <= 1500) {
    scores = brandes(nodes, liveEdges, null);
    exactMs = Date.now() - exactStart;
    if (exactMs > 3000) {
      const pivots = pickPivots(nodes, degreeOf, 256);
      scores = brandes(nodes, liveEdges, pivots);
      betweennessNote = "approx betweenness (256 pivots)";
    }
  } else {
    const pivots = pickPivots(nodes, degreeOf, 256);
    scores = brandes(nodes, liveEdges, pivots);
    betweennessNote = "approx betweenness (256 pivots)";
    exactMs = Date.now() - exactStart;
  }

  const n = nodes.length;
  for (const node of nodes) {
    const degree = degreeOf.get(node.id) ?? 0;
    node.degree = degree;
    node.degreeCentrality = n > 1 ? degree / (n - 1) : 0;
    node.betweenness = scores.get(node.id) ?? 0;
  }

  // Precompute Louvain communities + ForceAtlas2 Galaxy + Circle coordinates so browser loads in ~0ms
  const g = new Graph({ multi: false, allowSelfLoops: false, type: "undirected" });
  const rng = randomLcg(0.1337);
  nodes.forEach((node, idx) => {
    const angle = (idx / Math.max(1, n)) * Math.PI * 2;
    const radius = 10 + Math.sqrt(idx + 1) * 2.2 + (rng() - 0.5) * 4;
    g.addNode(node.id, {
      x: Math.cos(angle) * radius,
      y: Math.sin(angle) * radius,
      degree: node.degree ?? 0,
    });
  });
  for (const edge of liveEdges) {
    if (edge.from !== edge.to && g.hasNode(edge.from) && g.hasNode(edge.to) && !g.hasEdge(edge.from, edge.to)) {
      g.addEdge(edge.from, edge.to);
    }
  }
  const communities = louvain(g, { rng });
  for (const node of nodes) {
    node.community = communities[node.id] ?? 0;
  }

  // Circle coordinates grouped by Louvain community
  const ordered = [...nodes].sort(
    (a, b) => (a.community ?? 0) - (b.community ?? 0) || (b.degree ?? 0) - (a.degree ?? 0) || a.id.localeCompare(b.id),
  );
  const circleRadius = Math.max(80, Math.sqrt(ordered.length) * 14);
  ordered.forEach((node, idx) => {
    const theta = (idx / Math.max(1, ordered.length)) * Math.PI * 2 - Math.PI / 2;
    node.cx = Number((Math.cos(theta) * circleRadius).toFixed(2));
    node.cy = Number((Math.sin(theta) * circleRadius).toFixed(2));
  });

  // ForceAtlas2 Galaxy coordinates
  const fa2Settings = forceAtlas2.inferSettings(g);
  forceAtlas2.assign(g, {
    iterations: 90,
    settings: {
      ...fa2Settings,
      barnesHutOptimize: true,
      barnesHutTheta: 0.65,
      gravity: 0.9,
      scalingRatio: 12,
      strongGravityMode: false,
    },
  });
  for (const node of nodes) {
    const attrs = g.getNodeAttributes(node.id);
    node.gx = Number((attrs.x ?? 0).toFixed(2));
    node.gy = Number((attrs.y ?? 0).toFixed(2));
  }

  const hubs = nodes
    .map((node) => ({
      id: node.id,
      label: node.label,
      kind: node.kind,
      degree: node.degree,
      degreeCentrality: node.degreeCentrality,
      betweenness: node.betweenness,
    }))
    .sort((a, b) => b.betweenness - a.betweenness || b.degree - a.degree || a.id.localeCompare(b.id));

  const byKind = {};
  const topHubsByKind = {};
  for (const node of nodes) byKind[node.kind] = (byKind[node.kind] ?? 0) + 1;
  for (const kind of Object.keys(byKind)) {
    topHubsByKind[kind] = hubs.filter((hub) => hub.kind === kind).slice(0, 12);
  }

  const payload = {
    generated: new Date().toISOString(),
    betweennessNote,
    nodes,
    edges: liveEdges,
    topHubs: hubs.slice(0, 40),
    topHubsByKind,
    coreNodeIds: core.nodes.map((node) => node.id),
    counts: { nodes: nodes.length, edges: liveEdges.length, byKind },
  };

  if (payload.nodes.some((node) => node.id === "source:gcat" || node.id === "source:ll2" || node.kind === "source")) {
    throw new Error("Full RPL still contains source hub nodes");
  }
  const ids = new Set(payload.nodes.map((node) => node.id));
  if (ids.size !== payload.nodes.length) throw new Error("Duplicate node ids in full RPL");
  for (const edge of payload.edges) {
    if (!ids.has(edge.from) || !ids.has(edge.to)) throw new Error(`Dangling edge ${edge.from} -> ${edge.to}`);
  }

  fs.mkdirSync(path.dirname(FULL_OUT_PATH), { recursive: true });
  const json = `${JSON.stringify(payload)}\n`;
  fs.writeFileSync(FULL_OUT_PATH, json);
  const elapsed = Date.now() - started;
  console.log(`Wrote ${path.relative(REPO_DIR, FULL_OUT_PATH)} (${Buffer.byteLength(json)} bytes) in ${elapsed} ms`);
  console.log(`full nodes ${payload.counts.nodes}, edges ${payload.counts.edges}, ${betweennessNote}, exactBrandesMs ${exactMs}`);
  console.log("byKind", JSON.stringify(byKind));
  return payload;
}

async function main() {
  const investigations = readJson(INVESTIGATIONS_PATH);
  const modernPrimary = readJson(PRIMARY_PATH);
  const historicalPrimary = fs.existsSync(HISTORICAL_PRIMARY_PATH) ? readJson(HISTORICAL_PRIMARY_PATH) : [];
  const primary = [
    ...(Array.isArray(modernPrimary) ? modernPrimary : []),
    ...(Array.isArray(historicalPrimary) ? historicalPrimary : []),
  ];
  const materialsFile = readJson(MATERIALS_PATH);
  const standardsFile = readJson(STANDARDS_PATH);
  if (!Array.isArray(investigations) || investigations.length < 48) {
    throw new Error(`Expected at least 48 investigations, found ${investigations?.length}`);
  }
  if (primary.length < 31) {
    throw new Error(`Expected at least 31 primary investigations, found ${primary.length}`);
  }
  if (!Array.isArray(materialsFile.materials) || materialsFile.materials.length < 12) {
    throw new Error(`Expected at least 12 materials, found ${materialsFile.materials?.length}`);
  }
  if (!Array.isArray(standardsFile.standards) || standardsFile.standards.length < 4) {
    throw new Error(`Expected at least 4 standards, found ${standardsFile.standards?.length}`);
  }

  const historyText = fs.readFileSync(HISTORY_PATH, "utf8");
  const falconTags = new Set(extractLaunchTags(historyText, "FALCON9_FLIGHTS"));
  const starshipTags = new Set(extractLaunchTags(historyText, "STARSHIP_FLIGHTS"));
  const electronTags = new Set(extractLaunchTags(historyText, "ELECTRON_FLIGHTS"));
  const sceneNames = extractSceneNames(fs.readFileSync(CATALOG_PATH, "utf8"));
  const sceneIds = extractReferencedSceneIds(fs.readFileSync(TREE_PATH, "utf8"));

  const primaryById = new Map(primary.map((row) => [row.id, row]));
  const primaryByTag = new Map();
  for (const row of primary) {
    if (!primaryByTag.has(row.launch_tag)) primaryByTag.set(row.launch_tag, row);
  }

  const mishaps = investigations.map((record) => {
    const extra = primaryById.get(record.id) ?? primaryByTag.get(record.launch_tag) ?? null;
    const url = httpsUrl(record.url, record.id);
    const sourceUrl = httpsUrl(extra?.source_url || extra?.url || record.url, `${record.id}.source`);
    const label = mishapLabel(record, extra);
    const row = {
      id: record.id,
      launchTag: record.launch_tag,
      label,
      title: clip(record.title, 88),
      url,
      vehicle: extra?.vehicle ?? null,
      subsystem: extra?.subsystem ?? null,
      cause: clip(extra?.root_cause_summary || record.public_scope, 140),
      programId: programFor(record.launch_tag, record.title, extra?.vehicle, falconTags, starshipTags, electronTags),
    };
    if (sourceUrl !== url) row.sourceUrl = sourceUrl;
    return row;
  });

  const materials = materialsFile.materials.map((material) => {
    const mishapTags = [];
    const mishapUrls = [];
    for (const link of material.real_mishap_links ?? []) {
      const tag = MATERIAL_TAG_ALIASES[link.launch_tag] ?? link.launch_tag;
      mishapTags.push(tag);
      mishapUrls.push(httpsUrl(link.source_url, `${material.id}.${link.launch_tag}`));
    }
    const sourceUrl = httpsUrl(material.sources?.[0]?.url, `${material.id}.source`);
    return {
      id: material.id,
      name: material.name,
      category: material.category,
      usage: (material.rocket_usage ?? []).slice(0, 2).map((item) => clip(item, 64)),
      modes: (material.dominant_failure_modes ?? []).slice(0, 2).map((item) => clip(item, 64)),
      mishapTags,
      mishapUrls,
      sourceUrl,
    };
  });

  const standards = standardsFile.standards.map((standard) => ({
    id: standard.id,
    title: standard.title,
    body: standard.issuing_body,
    scope: clip(standard.scope, 360),
    sourceUrl: httpsUrl(standard.sources?.[0]?.url, `${standard.id}.source`),
  }));

  const programs = [
    { id: "falcon9", name: "Falcon 9" },
    { id: "starship", name: "Starship" },
    { id: "electron", name: "Electron" },
  ];

  const scenes = sceneIds.map((id) => {
    const name = sceneNames[id];
    if (!name) throw new Error(`Scene ${id} is referenced by the fault tree but missing from catalog.ts`);
    return { id, name };
  });

  const data = { materials, standards, mishaps, programs, scenes };
  assertFiniteDeep(data, "rpl");
  const source = emit(data);
  const bytes = Buffer.byteLength(source, "utf8");
  if (bytes > MAX_BYTES) {
    throw new Error(`rplData.ts is ${bytes} bytes, over the ${MAX_BYTES} byte cap`);
  }
  if (source.includes("NaN") || source.includes("Infinity")) {
    throw new Error("Generated rplData.ts contains NaN or Infinity");
  }
  fs.writeFileSync(OUT_PATH, source);
  console.log(`Wrote ${path.relative(REPO_DIR, OUT_PATH)} (${bytes} bytes)`);
  console.log(
    `materials ${materials.length}, standards ${standards.length}, mishaps ${mishaps.length}, programs ${programs.length}, scenes ${scenes.length}`,
  );
  await buildFullGraph(materialsFile, standardsFile);
}

main().catch((error) => {
  console.error(error);
  process.exit(1);
});
