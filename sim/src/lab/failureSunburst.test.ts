import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { buildSunburstTree, eventIsClassified, isUnknownToken, sunburstPathFilters } from "./failureSunburst.ts";
import type { FailureAtlasEvent } from "./failureTypes.ts";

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

describe("failure sunburst tree", () => {
  const events = [
    event(),
    event({
      event_id: "unk",
      subsystem: "unknown",
      propulsion_cycle: "unknown",
      vehicle_family: "Atlas",
    }),
    event({
      event_id: "elec",
      vehicle_family: "Electron",
      propulsion_cycle: "electric_pump",
      subsystem: "propulsion_turbopump",
    }),
  ];

  test("unknown tokens stay out of the default classified set", () => {
    assert.equal(isUnknownToken("unknown"), true);
    assert.equal(isUnknownToken("U"), true);
    assert.equal(isUnknownToken(null), true);
    assert.equal(eventIsClassified(events[0], "cycle"), true);
    assert.equal(eventIsClassified(events[1], "cycle"), false);
    const hidden = buildSunburstTree(events, false, "cycle");
    assert.equal(hidden.count, 2);
    assert.equal(hidden.children?.some((child) => child.token === "unknown"), false);
    const shown = buildSunburstTree(events, true, "cycle");
    assert.equal(shown.count, 3);
    assert.equal(shown.children?.some((child) => child.token === "unknown"), true);
  });

  test("clicking a family arc recovers cycle, subsystem, and family filters", () => {
    const tree = buildSunburstTree(events, false, "cycle");
    const cycle = tree.children?.find((child) => child.token === "gas_generator");
    const subsystem = cycle?.children?.find((child) => child.token === "structures_tank_copv");
    const family = subsystem?.children?.find((child) => child.token === "Falcon9");
    assert.ok(family);
    assert.deepEqual(sunburstPathFilters(family!), {
      cycle: "gas_generator",
      subsystem: "structures_tank_copv",
      family: "Falcon9",
    });
  });
});
