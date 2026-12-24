import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { analyzeFaultTree } from "./faultTree.ts";
import { affectedIds, collectGateIds, gateBadge, toFaultTreeDatum } from "./faultTreeLayout.ts";
import { ROCKET_TREE } from "./rocketTreeData.ts";

describe("fault tree layout helpers", () => {
  test("badges name OR, AND, and k-of-n gates", () => {
    assert.equal(gateBadge({ gate: "OR" }), "OR");
    assert.equal(gateBadge({ gate: "AND" }), "AND");
    assert.equal(gateBadge({ gate: "K_OF_N", k: 2, childCount: 3 }), "2-of-3");
  });

  test("collapsing a gate drops its children from the drawn tree", () => {
    const analysis = analyzeFaultTree(ROCKET_TREE, { beta: 0.08 });
    const open = toFaultTreeDatum(ROCKET_TREE, analysis, {}, {});
    const shut = toFaultTreeDatum(ROCKET_TREE, analysis, {}, { propulsion: true });
    assert.ok((open.children?.length ?? 0) > 0);
    const propulsionOpen = open.children?.find((child) => child.id === "propulsion");
    const propulsionShut = shut.children?.find((child) => child.id === "propulsion");
    assert.ok((propulsionOpen?.children?.length ?? 0) > 0);
    assert.equal(propulsionShut?.collapsed, true);
    assert.equal(propulsionShut?.children, undefined);
  });

  test("forcing a basic event marks the path to the top event", () => {
    const analysis = analyzeFaultTree(ROCKET_TREE, { beta: 0.08, injections: { copvStrut: "failed" } });
    const hot = affectedIds(ROCKET_TREE, analysis, { copvStrut: "failed" });
    assert.equal(hot.failed.has("copvStrut"), true);
    assert.equal(hot.failed.has("tanks"), true);
    assert.equal(hot.failed.has("lov"), true);
    assert.ok(collectGateIds(ROCKET_TREE).includes("lov"));
  });
});
