import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { chartHasNaN, rplGraphOption } from "./rplCharts.ts";
import { neighborhood, RPL_GRAPH } from "./rplGraph.ts";

describe("rpl charts", () => {
  test("force and circular graph options stay finite", () => {
    const hood = neighborhood(RPL_GRAPH, "copv-carbon-epoxy", 2);
    assert.ok(hood.nodes.length > 5);
    const force = rplGraphOption(hood, hood.focusId, "force");
    const circular = rplGraphOption(hood, hood.focusId, "circular");
    for (const option of [force, circular]) {
      assert.equal(chartHasNaN(option), false);
      const series = option.series as Array<{ type?: string; data?: unknown[]; links?: unknown[]; roam?: boolean }>;
      assert.equal(series[0]?.type, "graph");
      assert.equal(series[0]?.roam, true);
      assert.ok((series[0]?.data?.length ?? 0) > 0);
      assert.ok((series[0]?.links?.length ?? 0) > 0);
    }
  });

  test("empty neighborhood still produces a finite option", () => {
    const empty = rplGraphOption({ focusId: "missing", depth: 1, nodes: [], edges: [] }, "missing", "force");
    assert.equal(chartHasNaN(empty), false);
  });
});
