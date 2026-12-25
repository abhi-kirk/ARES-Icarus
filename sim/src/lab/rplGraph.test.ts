import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { describe, test } from "node:test";
import { fileURLToPath } from "node:url";
import { BASIC_EVENT_COUNT } from "./rocketTreeData.ts";
import {
  buildRplGraph,
  coreSubgraph,
  formatRplContext,
  graphCounts,
  hydrateRplGraph,
  isRplFullFile,
  MAX_VISIBLE_NODES,
  neighborhood,
  nodeHrefFor,
  rankRiskHubs,
  RPL_GRAPH,
  RPL_NODE_KINDS,
  searchRplNodes,
  shortestPath,
} from "./rplGraph.ts";
import { RPL_MATERIALS, RPL_MISHAPS, RPL_STANDARDS } from "./rplData.ts";

const FULL_PATH = join(dirname(fileURLToPath(import.meta.url)), "../../public/lab-data/rpl_full.json");

describe("rpl graph", () => {
  const graph = buildRplGraph();

  test("builds all seven node kinds with unique ids and no dangling edges", () => {
    const rebuilt = buildRplGraph();
    assert.equal(rebuilt.nodes.length, graph.nodes.length);
    const ids = graph.nodes.map((node) => node.id);
    assert.equal(new Set(ids).size, ids.length);
    const kinds = new Set(graph.nodes.map((node) => node.kind));
    for (const kind of RPL_NODE_KINDS) assert.equal(kinds.has(kind), true);
    assert.equal(kinds.size, 7);
    assert.equal(graph.nodes.filter((node) => node.kind === "fault_event").length, BASIC_EVENT_COUNT);
    assert.equal(graph.nodes.filter((node) => node.kind === "material").length, RPL_MATERIALS.length);
    assert.equal(graph.nodes.filter((node) => node.kind === "standard").length, RPL_STANDARDS.length);
    assert.equal(graph.nodes.filter((node) => node.kind === "mishap").length, RPL_MISHAPS.length);
    assert.equal(graph.nodes.filter((node) => node.kind === "program").length, 3);
    for (const edge of graph.edges) {
      assert.equal(graph.nodeById.has(edge.from), true, `missing from ${edge.from}`);
      assert.equal(graph.nodeById.has(edge.to), true, `missing to ${edge.to}`);
    }
    const counts = graphCounts(graph);
    assert.ok(counts.nodes > 80);
    assert.ok(counts.edges > counts.nodes);
    assert.equal(RPL_GRAPH.nodes.length, graph.nodes.length);
  });

  test("1-hop and 2-hop neighborhoods stay inside the graph and grow with depth", () => {
    const one = neighborhood(graph, "copv-carbon-epoxy", 1);
    const two = neighborhood(graph, "copv-carbon-epoxy", 2);
    assert.equal(one.focusId, "copv-carbon-epoxy");
    assert.ok(one.nodes.some((node) => node.id === "copv-carbon-epoxy"));
    assert.ok(one.nodes.length >= 2);
    assert.ok(two.nodes.length > one.nodes.length);
    assert.ok(two.edges.length >= one.edges.length);
    const oneIds = new Set(one.nodes.map((node) => node.id));
    for (const edge of one.edges) {
      assert.equal(oneIds.has(edge.from) && oneIds.has(edge.to), true);
    }
    const missing = neighborhood(graph, "no-such-node", 1);
    assert.equal(missing.nodes.length, 0);
  });

  test("shortestPath finds cross-domain chains", () => {
    const copvToCrs = shortestPath(graph, "copv", "crs-7");
    assert.ok(copvToCrs);
    assert.equal(copvToCrs.nodeIds[0] === "copv-carbon-epoxy" || copvToCrs.nodeIds[0] === "copvStrut", true);
    assert.equal(copvToCrs.nodeIds.at(-1), "nasa-crs7-irt");
    assert.equal(copvToCrs.edges.length, copvToCrs.nodeIds.length - 1);

    const copvToFalcon = shortestPath(graph, "copv-carbon-epoxy", "falcon9");
    assert.ok(copvToFalcon);
    assert.equal(copvToFalcon.nodeIds[0], "copv-carbon-epoxy");
    assert.equal(copvToFalcon.nodeIds.at(-1), "falcon9");

    const steelPath = shortestPath(graph, "304l-ss", "faa-starship-flight8");
    assert.ok(steelPath);
    assert.equal(steelPath.nodeIds[0], "304l-ss");
    assert.equal(steelPath.nodeIds.at(-1), "faa-starship-flight8");
    assert.ok(steelPath.nodeIds.includes("starship") || steelPath.nodeIds.includes("tanks") || steelPath.nodeIds.includes("cryoTankBuckle"));
  });

  test("rankRiskHubs returns finite non-negative centralities in descending order", () => {
    const hubs = rankRiskHubs(graph, 12);
    assert.equal(hubs.length, 12);
    for (let i = 0; i < hubs.length; i += 1) {
      const hub = hubs[i];
      assert.equal(Number.isFinite(hub.degree), true);
      assert.equal(Number.isFinite(hub.degreeCentrality), true);
      assert.equal(Number.isFinite(hub.betweenness), true);
      assert.ok(hub.degree >= 0);
      assert.ok(hub.degreeCentrality >= 0);
      assert.ok(hub.betweenness >= 0);
      if (i > 0) {
        const prev = hubs[i - 1];
        assert.ok(
          prev.betweenness > hub.betweenness ||
            (prev.betweenness === hub.betweenness && prev.degree >= hub.degree),
        );
      }
    }
  });

  test("formatRplContext grounds rocket queries and stays empty for gibberish", () => {
    const copv = formatRplContext(graph, "What links COPV failures to Falcon 9 and NASA qualification standards?", 1400);
    assert.ok(copv.length > 0);
    assert.ok(copv.length <= 1400);
    assert.match(copv, /COPV|copv|Falcon/i);
    const turbo = formatRplContext(graph, "Which real mishaps connect to turbopump failures?", 1400);
    assert.ok(turbo.length > 0);
    assert.equal(formatRplContext(graph, "xyzzy plugh qqqq", 1400), "");
    assert.equal(formatRplContext(graph, "what pulls?", 1400), "");
    const hits = searchRplNodes(graph, "NASA-STD-5012", 3);
    assert.ok(hits.length >= 1);
    assert.equal(hits[0].node.id, "NASA-STD-5012");
  });

  test("nodeHrefFor emits exact cross-lab deep-link query params", () => {
    const mat = graph.nodeById.get("inconel-718");
    const std = graph.nodeById.get("NASA-STD-5012");
    const ev = graph.nodeById.get("copvStrut");
    const prog = graph.nodeById.get("falcon9");
    assert.equal(mat ? nodeHrefFor(mat) : null, "/lab/materials?id=inconel-718");
    assert.equal(std ? nodeHrefFor(std) : null, "/lab/materials?standard=NASA-STD-5012");
    assert.equal(ev ? nodeHrefFor(ev) : null, "/lab/systems?event=copvStrut");
    assert.equal(prog ? nodeHrefFor(prog) : null, "/lab/demrel?program=falcon9");
    assert.ok(std?.summary.endsWith("qualify an engine structurally."));
  });
});

const HAS_FULL = existsSync(FULL_PATH);

describe("full rpl graph", { skip: !HAS_FULL }, () => {
  const payload = HAS_FULL ? (JSON.parse(readFileSync(FULL_PATH, "utf8")) as unknown) : null;
  const graph = payload && isRplFullFile(payload) ? hydrateRplGraph(payload) : buildRplGraph();

  test("loads the full library without source hubs or dangling edges", () => {
    assert.equal(isRplFullFile(payload), true);
    assert.ok(graph.nodes.length >= 5000);
    assert.ok(graph.edges.length >= 15000);
    assert.equal(graph.nodes.some((node) => node.kind === "site"), true);
    assert.equal(graph.nodeById.has("failmode:U"), false);
    assert.equal(graph.nodeById.has("site:UNKPL"), false);
    assert.equal(
      graph.nodes.some((node) =>
        ["citation", "gap_fill", "state", "failure_class", "regime"].includes(node.kind),
      ),
      false,
    );
    assert.equal(graph.nodes.some((node) => node.id === "source:gcat" || node.id === "source:ll2"), false);
    const ids = new Set(graph.nodes.map((node) => node.id));
    assert.equal(ids.size, graph.nodes.length);
    for (const edge of graph.edges) {
      assert.equal(graph.nodeById.has(edge.from) && graph.nodeById.has(edge.to), true);
    }
    const core = coreSubgraph(graph);
    assert.ok(core.nodes.length >= 100 && core.nodes.length <= 250);
  });

  test("caps focused neighborhoods and keeps BFS on the full graph", () => {
    const hood = neighborhood(graph, "falcon9", 1, MAX_VISIBLE_NODES);
    assert.ok((hood.totalNodes ?? 0) > MAX_VISIBLE_NODES);
    assert.equal(hood.capped, true);
    assert.ok(hood.nodes.length <= MAX_VISIBLE_NODES);
    const path = shortestPath(graph, "B1067", "NASA-STD-5012");
    assert.ok(path);
    assert.equal(path.nodeIds[0], "booster:B1067");
    assert.equal(path.nodeIds.at(-1), "NASA-STD-5012");
    assert.equal(path.nodeIds.includes("source:gcat"), false);
    const hits = searchRplNodes(graph, "B1067", 3);
    assert.equal(hits[0]?.node.id, "booster:B1067");
  });

  test("precomputed centrality stays finite and ranked", () => {
    assert.ok(graph.hubs && graph.hubs.length >= 12);
    assert.match(graph.betweennessNote ?? "", /betweenness/);
    const hubs = rankRiskHubs(graph, 12);
    for (let i = 0; i < hubs.length; i += 1) {
      assert.equal(Number.isFinite(hubs[i].degree), true);
      assert.equal(Number.isFinite(hubs[i].betweenness), true);
      assert.ok(hubs[i].degree >= 0);
      assert.ok(hubs[i].betweenness >= 0);
      if (i > 0) assert.ok(hubs[i - 1].betweenness >= hubs[i].betweenness);
    }
  });
});
