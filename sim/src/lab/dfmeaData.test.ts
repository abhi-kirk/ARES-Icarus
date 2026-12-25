import assert from "node:assert/strict";
import { describe, test } from "node:test";
import {
  computeRpn,
  DFMEA_BASELINE_LABEL,
  DFMEA_ROWS,
  dfmeaSummary,
  rpnBand,
  type DfmeaRow,
} from "./dfmeaData.ts";
import { BASIC_EVENT_COUNT, BASIC_EVENTS } from "./rocketTreeData.ts";

describe("DFMEA data integrity", () => {
  test("has exact 1:1 bijection with BASIC_EVENTS (32 rows, zero duplicates, zero dangling IDs)", () => {
    const basicIds = BASIC_EVENTS.map((event) => event.id);
    const dfmeaIds = DFMEA_ROWS.map((row) => row.faultEventId);

    assert.equal(BASIC_EVENT_COUNT, 32);
    assert.equal(DFMEA_ROWS.length, BASIC_EVENT_COUNT);

    const uniqueDfmeaIds = new Set(dfmeaIds);
    const uniqueRowIds = new Set(DFMEA_ROWS.map((row) => row.id));
    assert.equal(uniqueDfmeaIds.size, DFMEA_ROWS.length, "duplicate faultEventId in DFMEA_ROWS");
    assert.equal(uniqueRowIds.size, DFMEA_ROWS.length, "duplicate row id in DFMEA_ROWS");

    const basicIdSet = new Set(basicIds);
    for (const id of dfmeaIds) {
      assert.ok(basicIdSet.has(id), `dangling faultEventId: ${id}`);
    }
    for (const id of basicIds) {
      assert.ok(uniqueDfmeaIds.has(id), `missing DFMEA row for basic event: ${id}`);
    }
  });

  test("all S/O/D ratings are integers in [1, 10] and required text fields are non-empty", () => {
    assert.ok(DFMEA_BASELINE_LABEL.trim().length > 0);
    for (const row of DFMEA_ROWS) {
      for (const [field, value] of [
        ["severity", row.severity],
        ["occurrence", row.occurrence],
        ["detection", row.detection],
      ] as const) {
        assert.ok(Number.isInteger(value), `${row.id} ${field} must be an integer, got ${value}`);
        assert.ok(value >= 1 && value <= 10, `${row.id} ${field} out of [1, 10]: ${value}`);
      }

      assert.ok(row.component.trim().length > 0, `${row.id} missing component`);
      assert.ok(row.failureMode.trim().length > 0, `${row.id} missing failureMode`);
      assert.ok(row.potentialEffect.trim().length > 0, `${row.id} missing potentialEffect`);
      assert.ok(row.potentialCause.trim().length > 0, `${row.id} missing potentialCause`);
      assert.ok(row.designControls.trim().length > 0, `${row.id} missing designControls`);
      assert.ok(row.detectionControls.trim().length > 0, `${row.id} missing detectionControls`);
      assert.ok(row.recommendedAction.trim().length > 0, `${row.id} missing recommendedAction`);
    }
  });
});

describe("DFMEA RPN helpers", () => {
  test("computeRpn multiplies severity, occurrence, and detection", () => {
    assert.equal(computeRpn(1, 1, 1), 1);
    assert.equal(computeRpn(10, 6, 5), 300);
    assert.equal(computeRpn(9, 4, 5), 180);
    assert.equal(computeRpn(10, 10, 10), 1000);
  });

  test("rpnBand classifies exact threshold boundaries", () => {
    assert.equal(rpnBand(1), "low");
    assert.equal(rpnBand(49), "low");
    assert.equal(rpnBand(50), "moderate");
    assert.equal(rpnBand(99), "moderate");
    assert.equal(rpnBand(100), "high");
    assert.equal(rpnBand(199), "high");
    assert.equal(rpnBand(200), "critical");
    assert.equal(rpnBand(1000), "critical");
  });

  test("dfmeaSummary computes counts, max, mean, and top subsystem accurately", () => {
    const empty = dfmeaSummary([]);
    assert.deepEqual(empty, {
      total: 0,
      criticalCount: 0,
      highCount: 0,
      maxRpn: 0,
      meanRpn: 0,
      topSubsystem: null,
    });

    const sample: DfmeaRow[] = [
      { ...DFMEA_ROWS[0], subsystem: "Propulsion", severity: 10, occurrence: 5, detection: 5 }, // 250 critical
      { ...DFMEA_ROWS[1], subsystem: "Propulsion", severity: 8, occurrence: 4, detection: 4 }, // 128 high
      { ...DFMEA_ROWS[13], subsystem: "Tanks & Structures", severity: 5, occurrence: 3, detection: 3 }, // 45 low
    ];
    const summary = dfmeaSummary(sample);
    assert.equal(summary.total, 3);
    assert.equal(summary.criticalCount, 1);
    assert.equal(summary.highCount, 1);
    assert.equal(summary.maxRpn, 250);
    assert.ok(Math.abs(summary.meanRpn - (250 + 128 + 45) / 3) < 1e-9);
    assert.deepEqual(summary.topSubsystem, { subsystem: "Propulsion", totalRpn: 378 });

    const full = dfmeaSummary(DFMEA_ROWS);
    assert.equal(full.total, 32);
    assert.ok(full.criticalCount > 0, "expected at least one critical RPN row in baseline DFMEA");
    assert.ok(full.highCount > 0, "expected at least one high RPN row in baseline DFMEA");
    assert.ok(full.maxRpn >= 200);
    assert.ok(full.topSubsystem !== null);
  });
});
