import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { describe, test } from "node:test";
import { fileURLToPath } from "node:url";
import { isFleetHealthFile, type FleetHealthFile } from "./fleetHealth.ts";
import { buildLabChatContext, extractBoosterSerials } from "./labChatContext.ts";
import { hydrateRplGraph, isRplFullFile, RPL_GRAPH, type RplGraph } from "./rplGraph.ts";

const HERE = dirname(fileURLToPath(import.meta.url));
const FULL_GRAPH_PATH = join(HERE, "../../public/lab-data/rpl_full.json");
const FLEET_HEALTH_PATH = join(HERE, "../../public/lab-data/fleet_health.json");

function loadOptionalFullGraph(): RplGraph | null {
  if (!existsSync(FULL_GRAPH_PATH)) return null;
  const raw = JSON.parse(readFileSync(FULL_GRAPH_PATH, "utf8")) as unknown;
  return isRplFullFile(raw) ? hydrateRplGraph(raw) : null;
}

function loadOptionalFleetHealth(): FleetHealthFile | null {
  if (!existsSync(FLEET_HEALTH_PATH)) return null;
  const raw = JSON.parse(readFileSync(FLEET_HEALTH_PATH, "utf8")) as unknown;
  return isFleetHealthFile(raw) ? raw : null;
}

describe("Lab cross-domain chat context (core graph + DFMEA + Fault Tree + DemRel)", () => {
  test("1. COPV → Falcon 9 CRS-7 → NASA-STD-5019A produces shortest path, DFMEA RPN, and primary URL", () => {
    const res = buildLabChatContext({
      query: "How do Carbon-Epoxy COPV failures connect to Falcon 9 CRS-7 and NASA-STD-5019A?",
      page: "graph",
      graph: RPL_GRAPH,
    });
    assert.ok(res.summary.shortestPaths >= 1, "expected at least one shortest cross-domain graph path");
    assert.match(res.contextText, /Shortest cross-domain graph paths:/);
    assert.match(res.contextText, /COPV/i);
    assert.match(res.contextText, /CRS-7/i);
    assert.match(res.contextText, /NASA-STD-5019A/);
    assert.match(res.contextText, /RPN=/);
    assert.match(res.contextText, /https:\/\//);
    assert.ok(res.summary.dimensions.includes("Launch Reliability Graph"));
    assert.ok(res.summary.dimensions.includes("DFMEA"));
    assert.ok(res.summary.dimensions.includes("Fault Tree"));
  });

  test("2. Inconel 718 → turbopump/preburner → DFMEA → Starship Flight 7/8 → NASA-STD-5012", () => {
    const res = buildLabChatContext({
      query: "How does Inconel 718 connect to turbopump and preburner DFMEA risk, Starship Flight 8, and NASA-STD-5012?",
      page: "materials",
      graph: RPL_GRAPH,
    });
    assert.ok(res.summary.shortestPaths >= 1);
    assert.match(res.contextText, /Inconel 718/);
    assert.match(res.contextText, /NASA-STD-5012/);
    assert.match(res.contextText, /LOX turbopump|Fuel-rich preburner|Oxidizer-rich preburner/);
    assert.match(res.contextText, /RPN=/);
    assert.match(res.contextText, /Birnbaum=/);
  });

  test("3. Highest DFMEA RPN & propulsion risk question surfaces TPS tiles (RPN 300) and Propulsion rollup", () => {
    const res = buildLabChatContext({
      query: "Which failure modes have the highest DFMEA RPN and single-point order-1 risk in the fault tree?",
      page: "systems",
      graph: RPL_GRAPH,
    });
    assert.match(res.contextText, /TPS heat-shield tiles/);
    assert.match(res.contextText, /RPN=300/);
    assert.match(res.contextText, /order-1 single-point cut/);
    assert.match(res.contextText, /P\(LOV\)=1\.15%/);
    assert.match(res.contextText, /total RPN 2144/);
  });

  test("4. Ariane 501 & Mariner 1 connect historical primary-source mishaps to GNC fault tree", () => {
    const res = buildLabChatContext({
      query: "What caused Ariane 501 and Mariner 1, and how do they connect to GNC fault-tree events?",
      page: "failures",
      graph: RPL_GRAPH,
    });
    assert.match(res.contextText, /1996-F03|Ariane 501/i);
    assert.match(res.contextText, /1962-F07|Mariner 1/i);
    assert.match(res.contextText, /GNC & Avionics|GNC and Avionics/);
    assert.match(res.contextText, /https:\/\//);
  });

  test("5. DemRel Crow-AMSAA & zero-failure test sizing injects exact flight growth metrics", () => {
    const res = buildLabChatContext({
      query: "Compare Crow-AMSAA reliability growth across Falcon 9, Starship, and Electron and explain 230 zero-failure tests.",
      page: "demrel",
      graph: RPL_GRAPH,
    });
    assert.ok(res.summary.dimensions.includes("DemRel"));
    assert.match(res.contextText, /712 flights/);
    assert.match(res.contextText, /0\.316/);
    assert.match(res.contextText, /0\.628/);
    assert.match(res.contextText, /N=230/);
  });

  test("6. 304L stainless vs Al-Li 2195 cryogenic tanks connect to Starship, Falcon 9, and NASA-STD-5001B", () => {
    const res = buildLabChatContext({
      query: "Compare 304L stainless steel for Starship tanks vs Al-Li 2195 for Falcon 9 tanks under NASA-STD-5001B.",
      page: "materials",
      graph: RPL_GRAPH,
    });
    assert.match(res.contextText, /304L/);
    assert.match(res.contextText, /Al-Li 2195/);
    assert.match(res.contextText, /NASA-STD-5001B/);
    assert.ok(res.summary.shortestPaths >= 1);
  });

  test("7. Multi-turn follow-up carries over entity context from the previous user turn", () => {
    const res = buildLabChatContext({
      query: "Which qualification standard governs that and what is its DFMEA RPN?",
      history: [{ role: "user", text: "Tell me about Carbon-Epoxy COPV failures on CRS-7." }],
      page: "graph",
      graph: RPL_GRAPH,
    });
    assert.match(res.contextText, /COPV/i);
    assert.match(res.contextText, /NASA-STD-5019A/);
    assert.match(res.contextText, /RPN=/);
  });

  test("8. Extracts booster serials cleanly and stays concise on unrelated greetings", () => {
    assert.deepEqual(extractBoosterSerials("Compare B1067 and b1063 against B1067"), ["B1067", "B1063"]);
    const res = buildLabChatContext({
      query: "hello",
      page: "graph",
      graph: RPL_GRAPH,
    });
    assert.equal(res.summary.matchedEntities.length, 0);
    assert.equal(res.summary.shortestPaths, 0);
    assert.ok(res.contextText.length < 600);
  });

  test("9. Never injects forbidden external brand or legacy library names", () => {
    const res = buildLabChatContext({
      query: "Explain how COPV, B1067, Starship Flight 8, and NASA-STD-5012 connect.",
      page: "graph",
      graph: RPL_GRAPH,
    });
    assert.equal(res.contextText.includes("Reliability Physics Library"), false);
    assert.equal(/\bART\b/.test(res.contextText), false);
    assert.equal(/\bRPL\b/.test(res.contextText), false);
  });
});

const FULL_GRAPH = loadOptionalFullGraph();
const FLEET_HEALTH = loadOptionalFleetHealth();

describe("Lab cross-domain chat context (full 5,493-node graph + Fleet Health corpus)", { skip: !FULL_GRAPH || !FLEET_HEALTH }, () => {
  test("10. Full-graph booster B1067 + ASDS vs RTLS fatigue + shortest path to NASA-STD-5012", () => {
    const res = buildLabChatContext({
      query: "Why does booster B1067 accumulate higher fatigue on ASDS returns than RTLS, and how does it connect to NASA-STD-5012?",
      page: "fleet",
      graph: FULL_GRAPH!,
      fleetHealth: FLEET_HEALTH!,
      d1Summaries: [{ label: "Booster B1067", serial: "B1067", flights: 37, asds: 36, rtls: 1 }],
    });
    assert.ok(res.summary.graphNodes >= 5000);
    assert.ok(res.summary.shortestPaths >= 1);
    assert.match(res.contextText, /B1067/);
    assert.match(res.contextText, /37 flights/);
    assert.match(res.contextText, /ASDS vs RTLS entry severity/);
    assert.match(res.contextText, /NASA-STD-5012/);
    assert.ok(res.summary.dimensions.includes("Fleet Health"));
    assert.ok(res.summary.dimensions.includes("Launch Reliability Graph"));
  });

  test("11. Full-graph launch site Cape Canaveral resolves with cross-domain neighbors", () => {
    const res = buildLabChatContext({
      query: "What launch families and mishaps connect to Cape Canaveral in the reliability graph?",
      page: "graph",
      graph: FULL_GRAPH!,
    });
    assert.ok(res.summary.graphNodes >= 5000);
    assert.match(res.contextText, /Cape Canaveral/i);
    assert.ok(res.summary.matchedEntities.some((label) => /Cape Canaveral/i.test(label)));
  });
});
