import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { allowance } from "../allowance.ts";
import { READING, readingFor } from "../content/reading.ts";
import { lessonContext, renderLessonContext } from "../lessonContext.ts";
import { follow, visit } from "../route.ts";
import { KNOBS, chartColumns, columnName, sceneById } from "../scenes.ts";
import { getKnobs, getScene, getTime, setKnob, setScene, setTime } from "../sceneStore.ts";
import { clampSplit, defaultSplit, loadSplit, saveSplit } from "../splitPane.ts";
import { flameMaterial, FLAME_LENGTH } from "./flame.ts";
import type { Sample } from "./samples.ts";
import { HARD_VZ, MISS_M, touchOf } from "./touch.ts";

function sample(overrides: Partial<Sample> = {}): Sample {
  return {
    t: 10,
    x: 0,
    y: 0,
    z: 0.2,
    vx: 0,
    vy: 0,
    vz: -0.3,
    fuel: 100,
    fx: 0,
    fy: 0,
    fz: 0,
    padX: 0,
    padY: 0,
    roll: 0,
    pitch: 0,
    yaw: 0,
    gimbalX: 0,
    gimbalY: 0,
    ...overrides,
  };
}

describe("touchOf", () => {
  test("returns null in air, on a soft landing, and classifies place and hard hits", () => {
    assert.equal(touchOf([sample({ z: 12 })]), null);
    assert.equal(touchOf([sample({ z: 0.2, vz: -0.4, x: 2 })]), null);
    const place = touchOf([sample({ z: 0.4, vz: -1.2, x: MISS_M + 3, vx: 1 })]);
    assert.equal(place?.kind, "place");
    assert.equal(place?.miss, MISS_M + 3);
    const hard = touchOf([sample({ z: 0.1, vz: -(HARD_VZ + 0.5), x: 1 })]);
    assert.equal(hard?.kind, "hard");
  });
});

describe("flameMaterial", () => {
  test("builds an additive shader with the published flame length", () => {
    const material = flameMaterial(1.5, 0.8, 0.4);
    assert.equal(FLAME_LENGTH, 14);
    assert.equal(material.transparent, true);
    assert.equal(material.uniforms.uPhase.value, 1.5);
    assert.equal(material.uniforms.uAmp.value, 0.8);
    assert.equal(material.uniforms.uHeat.value, 0.4);
    material.dispose();
  });
});

describe("allowance", () => {
  test("keeps pool, queue, and body caps consistent", () => {
    assert.equal(allowance.landingsAtOnce, allowance.landingPool + allowance.landingQueue);
    assert.equal(allowance.sessionMs, 60 * 60 * 1000);
    assert.equal(allowance.bodyBytes.session, 4096);
    assert.equal(allowance.perBrowser.asks, 20);
    assert.equal(allowance.grokCallsPerDay, 300);
  });
});

describe("splitPane", () => {
  test("clamps, defaults, and round-trips through sessionStorage", () => {
    const store = new Map<string, string>();
    const prevStorage = Object.getOwnPropertyDescriptor(globalThis, "sessionStorage");
    Object.defineProperty(globalThis, "sessionStorage", {
      configurable: true,
      writable: true,
      value: {
        getItem: (key: string) => store.get(key) ?? null,
        setItem: (key: string, val: string) => store.set(key, String(val)),
        removeItem: (key: string) => store.delete(key),
      },
    });
    try {
      sessionStorage.removeItem("icarus-reading-split");
      assert.equal(clampSplit(100, 1200), 300);
      assert.equal(clampSplit(900, 1000), 620);
      assert.equal(defaultSplit(1000), 400);
      assert.equal(loadSplit(), null);
      saveSplit(512.4);
      assert.equal(loadSplit(), 512);
      sessionStorage.removeItem("icarus-reading-split");
    } finally {
      if (prevStorage) Object.defineProperty(globalThis, "sessionStorage", prevStorage);
      else delete (globalThis as { sessionStorage?: unknown }).sessionStorage;
    }
  });
});

describe("route", () => {
  test("visit and follow update the path and notify popstate", () => {
    const listeners = new Set<() => void>();
    const location = { pathname: "/lab", search: "" };
    class FakePopStateEvent extends Event {
      constructor(type: string) {
        super(type);
      }
    }
    Object.defineProperty(globalThis, "PopStateEvent", {
      configurable: true,
      writable: true,
      value: FakePopStateEvent,
    });
    Object.defineProperty(globalThis, "window", {
      configurable: true,
      writable: true,
      value: {
        location,
        history: {
          pushState(_state: unknown, _title: string, path: string) {
            const url = new URL(path, "https://icarus.local");
            location.pathname = url.pathname;
            location.search = url.search;
          },
        },
        addEventListener(type: string, listener: () => void) {
          if (type === "popstate") listeners.add(listener);
        },
        removeEventListener(type: string, listener: () => void) {
          if (type === "popstate") listeners.delete(listener);
        },
        dispatchEvent() {
          for (const listener of listeners) listener();
          return true;
        },
      },
    });
    let seen = 0;
    const onPop = () => {
      seen += 1;
    };
    window.addEventListener("popstate", onPop);
    visit("/simulator");
    assert.equal(location.pathname, "/simulator");
    assert.equal(seen, 1);
    visit("/simulator");
    assert.equal(seen, 1);
    let prevented = false;
    follow({ preventDefault: () => { prevented = true; } }, "/lab");
    assert.equal(prevented, true);
    assert.equal(location.pathname, "/lab");
    window.removeEventListener("popstate", onPop);
  });
});

describe("sceneStore", () => {
  test("setScene, setTime, and setKnob publish the live clock", () => {
    setScene("step");
    assert.equal(getScene(), "step");
    assert.equal(getTime(), 0);
    setTime(1.25);
    assert.equal(getTime(), 1.25);
    setTime(-4);
    assert.equal(getTime(), 0);
    const before = getKnobs().thrust;
    setKnob("thrust", before + 0.2);
    assert.equal(getKnobs().thrust, before + 0.2);
    setScene("state");
    assert.equal(getTime(), 0.4);
  });
});

describe("lessonContext", () => {
  test("grounded scene strings match READING, scenes, and chartColumns", () => {
    for (const scene of ["state", "loadMaxQ", "diagRes"] as const) {
      const context = lessonContext(scene, KNOBS, 0.4, "eli5");
      const spec = sceneById(scene);
      const page = readingFor(scene);
      assert.equal(context.title, spec.title);
      assert.equal(context.lede, spec.lede);
      assert.deepEqual(
        context.columns.map((column) => column.id),
        chartColumns(scene),
      );
      assert.deepEqual(
        context.columns.map((column) => column.name),
        chartColumns(scene).map((column) => columnName(column)),
      );
      assert.equal(context.block?.id, "eli5");
      assert.equal(context.block?.title, page.threads[0].title);
      assert.equal(context.block?.plain, true);
      const rendered = renderLessonContext(context);
      assert.match(rendered, new RegExp(`Scene: ${spec.title}`));
      assert.match(rendered, /Allowed chart columns/);
      for (const column of chartColumns(scene)) {
        assert.match(rendered, new RegExp(`${column} → ${columnName(column)}`));
      }
      const look = page.threads[0].segments.find((segment) => segment.kind === "look");
      if (look && look.kind === "look") {
        const plain = look.text.replace(/\[([^\]]+)\]\((https?:\/\/(?:[^()\s]|\([^()\s]*\))+)\)/g, "$1");
        assert.equal(rendered.includes(plain), true);
      }
      assert.equal(READING[scene].threads[0].id, "eli5");
    }
  });
});
