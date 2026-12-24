import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { SCENES } from "../scenes.ts";
import {
  analyzeFaultTree,
  importanceMeasures,
  minimalCutSets,
  topEventProbability,
  type FaultNode,
} from "./faultTree.ts";
import { BASIC_EVENT_COUNT, BASIC_EVENTS, ROCKET_TREE } from "./rocketTreeData.ts";

function basic(id: string, p: number): FaultNode {
  return {
    kind: "basic",
    id,
    name: id,
    role: id,
    mechanism: id,
    signature: id,
    p,
    dynamicsSceneId: "sysSeries",
    mishaps: [{ launchTag: "test", mission: "test", url: "https://example.com", note: "test" }],
  };
}

function gate(id: string, kind: "OR" | "AND" | "K_OF_N", children: FaultNode[], k?: number, ccfGroup?: string): FaultNode {
  return { kind: "gate", id, name: id, role: id, gate: kind, k, children, ccfGroup };
}

function cutKeys(tree: FaultNode, options = {}): string[] {
  return minimalCutSets(tree, options)
    .map((cut) => cut.events.join("+"))
    .sort();
}

describe("MOCUS minimal cut sets", () => {
  test("OR gate yields one singleton cut set per input", () => {
    const tree = gate("top", "OR", [basic("A", 0.1), basic("B", 0.2)]);
    assert.deepEqual(cutKeys(tree), ["A", "B"]);
  });

  test("AND gate yields the product cut set", () => {
    const tree = gate("top", "AND", [basic("A", 0.1), basic("B", 0.2)]);
    assert.deepEqual(cutKeys(tree), ["A+B"]);
  });

  test("2-of-3 gate yields the three pair cut sets", () => {
    const tree = gate("top", "K_OF_N", [basic("A", 0.1), basic("B", 0.1), basic("C", 0.1)], 2);
    assert.deepEqual(cutKeys(tree), ["A+B", "A+C", "B+C"]);
  });

  test("repeated basic events collapse and subsume", () => {
    const tree = gate("top", "OR", [basic("A", 0.1), gate("and", "AND", [basic("A", 0.1), basic("B", 0.2)])]);
    assert.deepEqual(cutKeys(tree), ["A"]);
    const both = gate("top", "OR", [
      gate("ab", "AND", [basic("A", 0.1), basic("B", 0.2)]),
      gate("ac", "AND", [basic("A", 0.1), basic("C", 0.3)]),
    ]);
    assert.deepEqual(cutKeys(both), ["A+B", "A+C"]);
    const p = topEventProbability(both);
    const expected = 0.1 * 0.2 + 0.1 * 0.3 - 0.1 * 0.2 * 0.3;
    assert.ok(Math.abs(p - expected) < 1e-12);
  });
});

describe("PRA measures", () => {
  test("Birnbaum importance stays inside [0, 1]", () => {
    const rows = importanceMeasures(ROCKET_TREE, { beta: 0.08 });
    assert.equal(rows.length, BASIC_EVENT_COUNT);
    for (const row of rows) {
      assert.ok(row.birnbaum >= 0 && row.birnbaum <= 1, `${row.id} Birnbaum ${row.birnbaum}`);
      assert.ok(row.fussellVesely >= 0 && row.fussellVesely <= 1, `${row.id} FV ${row.fussellVesely}`);
    }
  });

  test("forcing an order-1 cut set drives P(LOV) to 1", () => {
    const analysis = analyzeFaultTree(ROCKET_TREE, { beta: 0.08 });
    assert.ok(analysis.orderOne.length > 0);
    const id = analysis.orderOne.find((item) => !item.startsWith("ccf:"));
    assert.ok(id);
    const forced = topEventProbability(ROCKET_TREE, { beta: 0.08, injections: { [id]: "failed" } });
    assert.equal(forced, 1);
  });

  test("common-cause beta above 0 strictly increases P(LOV) on redundant gates", () => {
    const tree = gate("vote", "K_OF_N", [basic("A", 0.05), basic("B", 0.05), basic("C", 0.05)], 2, "vote");
    const independent = topEventProbability(tree, { beta: 0 });
    const coupled = topEventProbability(tree, { beta: 0.1 });
    assert.ok(coupled > independent, `${coupled} should exceed ${independent}`);
    const rocket0 = topEventProbability(ROCKET_TREE, { beta: 0 });
    const rocketB = topEventProbability(ROCKET_TREE, { beta: 0.1 });
    assert.ok(rocketB > rocket0, `${rocketB} should exceed ${rocket0}`);
  });
});

describe("rocket tree links", () => {
  test("keeps 25 to 35 basic events and every dynamicsSceneId exists", () => {
    assert.ok(BASIC_EVENT_COUNT >= 25 && BASIC_EVENT_COUNT <= 35, `count ${BASIC_EVENT_COUNT}`);
    const ids = new Set(SCENES.map((scene) => scene.id));
    for (const event of BASIC_EVENTS) {
      assert.equal(ids.has(event.dynamicsSceneId), true, `${event.id} -> ${event.dynamicsSceneId}`);
      assert.ok(event.role.length > 20);
      assert.ok(event.mechanism.length > 20);
      assert.ok(event.signature.length > 20);
      assert.ok(event.mishaps.length >= 1 && event.mishaps.length <= 2);
      for (const mishap of event.mishaps) {
        assert.match(mishap.url, /^https:\/\//);
      }
    }
  });
});
