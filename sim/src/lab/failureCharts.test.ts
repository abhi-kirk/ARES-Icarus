import assert from "node:assert/strict";
import { describe, test } from "node:test";
import {
  chartHasNaN,
  failuresByDecadeOption,
  failuresByPhaseOption,
  failuresBySubsystemOption,
} from "./failureCharts.ts";
import {
  atlasKpis,
  DEFAULT_ATLAS_FILTERS,
  filterAtlasEvents,
  type FailureAtlasEvent,
} from "./failureTypes.ts";

function event(overrides: Partial<FailureAtlasEvent> = {}): FailureAtlasEvent {
  return {
    event_id: "gcat:2015-F02",
    launch_tag: "2015-F02",
    date: "2015-06-28",
    year: 2015,
    decade: 2010,
    vehicle: "Falcon 9",
    vehicle_family: "Falcon9",
    mission: "CRS-7",
    regime: "orbital",
    atlas_regime: "orbital",
    event_kind: "launch_outcome",
    class: "total_failure",
    gcat_launch_code: "OF",
    gcat_fail_code: "S2P",
    fail_gloss: "stage 2 propulsion failure",
    subsystem: "structures_tank_copv",
    propulsion_cycle: "gas_generator",
    flight_phase: "upper_stage",
    confidence: "high",
    root_cause_summary: "Upper-stage helium COPV strut.",
    source_url: "https://example.com/crs7",
    investigation_url: "https://example.com/crs7-report",
    caveats: ["Public summary only."],
    note: "St 2 COPV",
    ...overrides,
  };
}

describe("filterAtlasEvents", () => {
  const events = [
    event(),
    event({
      event_id: "ll2:51",
      launch_tag: "2015-001",
      atlas_regime: "recovery",
      event_kind: "recovery_failure",
      mission: "CRS-5 landing",
      subsystem: "recovery_landing",
      flight_phase: "landing_recovery",
      confidence: "medium",
      investigation_url: null,
      vehicle_family: "Falcon9",
    }),
    event({
      event_id: "gcat:1960-001",
      launch_tag: "1960-001",
      year: 1960,
      decade: 1960,
      vehicle_family: "Atlas",
      propulsion_cycle: "unknown",
      subsystem: "unknown",
      confidence: "low",
      investigation_url: null,
    }),
  ];

  test("defaults to high and medium confidence and keeps unknown subsystem rows when asked", () => {
    const gated = filterAtlasEvents(events, DEFAULT_ATLAS_FILTERS);
    assert.deepEqual(
      gated.map((row) => row.event_id).sort(),
      ["gcat:2015-F02", "ll2:51"],
    );
    const unknown = filterAtlasEvents(events, {
      ...DEFAULT_ATLAS_FILTERS,
      confidence: "all",
      subsystem: "unknown",
      includeUnknown: true,
    });
    assert.equal(unknown.length, 1);
    assert.equal(unknown[0].subsystem, "unknown");
    const hidden = filterAtlasEvents(events, { ...DEFAULT_ATLAS_FILTERS, confidence: "all", subsystem: "unknown" });
    assert.equal(hidden.length, 0);
  });

  test("filters regime, family, cycle, decade, and text", () => {
    const recovery = filterAtlasEvents(events, { ...DEFAULT_ATLAS_FILTERS, regime: "recovery" });
    assert.deepEqual(recovery.map((row) => row.event_id), ["ll2:51"]);
    const atlas = filterAtlasEvents(events, {
      ...DEFAULT_ATLAS_FILTERS,
      confidence: "all",
      includeUnknown: true,
      family: "Atlas",
      decadeFrom: 1960,
      decadeTo: 1960,
    });
    assert.equal(atlas.length, 1);
    const search = filterAtlasEvents(events, { ...DEFAULT_ATLAS_FILTERS, query: "crs-7" });
    assert.equal(search.length, 1);
    const glossSearch = filterAtlasEvents(events, { ...DEFAULT_ATLAS_FILTERS, query: "propulsion failure" });
    assert.equal(glossSearch.length, 2);
    const forensicOnly = filterAtlasEvents(
      events,
      { ...DEFAULT_ATLAS_FILTERS, hasForensic: true },
      new Set(["2015-F02"]),
    );
    assert.deepEqual(forensicOnly.map((row) => row.event_id), ["gcat:2015-F02"]);
    const cycle = filterAtlasEvents(events, { ...DEFAULT_ATLAS_FILTERS, cycle: "gas_generator" });
    assert.equal(cycle.length, 2);
  });
});

describe("atlas charts", () => {
  const events = [
    event(),
    event({
      event_id: "pad",
      decade: 2010,
      atlas_regime: "pad",
      flight_phase: "pad_static_fire",
      subsystem: "unknown",
      investigation_url: null,
    }),
    event({
      event_id: "land",
      atlas_regime: "recovery",
      flight_phase: "landing_recovery",
      subsystem: "recovery_landing",
      investigation_url: null,
    }),
    event({
      event_id: "old",
      decade: 1960,
      year: 1960,
      subsystem: "unknown",
      flight_phase: "unknown",
      investigation_url: null,
    }),
  ];

  test("stacks decades by regime and keeps unknown subsystem visible", () => {
    const decade = failuresByDecadeOption(events);
    const subsystem = failuresBySubsystemOption(events);
    const phase = failuresByPhaseOption(events);
    for (const option of [decade, subsystem, phase]) {
      assert.equal(chartHasNaN(option), false);
      assert.ok(Array.isArray(option.series));
    }
    const decadeSeries = decade.series as Array<{ name: string; data: number[] }>;
    assert.equal(decadeSeries.length, 4);
    const labels = (subsystem.yAxis as { data: string[] }).data;
    assert.equal(labels.includes("Unknown"), true);
    const unknown = (subsystem.series as Array<{ data: Array<{ subsystem: string; value: number }> }>)[0].data.find(
      (row) => row.subsystem === "unknown",
    );
    assert.equal(unknown?.value, 2);
    const phaseSeries = phase.series as Array<{ name: string; data: number[] }>;
    assert.equal(phaseSeries[1].data.some((value) => value > 0), true);
  });

  test("kpis stay finite on an empty filter", () => {
    const empty = atlasKpis([]);
    assert.equal(empty.n, 0);
    assert.equal(Number.isFinite(empty.knownSubsystemPct), true);
    const kpis = atlasKpis(events);
    assert.equal(kpis.n, 4);
    assert.equal(kpis.reports, 1);
  });
});
