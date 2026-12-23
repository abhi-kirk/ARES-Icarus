import assert from "node:assert/strict";
import fs from "node:fs";
import { describe, test } from "node:test";
import {
  CHAPTERS,
  defaultDynamicsPath,
  isDynamicsPath,
  nextSceneGlobal,
  prevSceneGlobal,
  redirectForPath,
  sceneIdFromPath,
} from "../catalog.ts";
import { SCENES } from "../scenes.ts";
import { READING, readingFor } from "./reading.ts";

const questions = JSON.parse(fs.readFileSync(new URL("../qa/questions.json", import.meta.url), "utf8")) as Record<
  string,
  Record<string, Partial<Record<"beginner" | "intermediate" | "advanced", string>>>
>;

describe("catalog and reading parity", () => {
  test("CHAPTERS covers every ready scene uniquely and navigation chain is contiguous", () => {
    const catalogIds = CHAPTERS.flatMap((chapter) => chapter.scenes.map((scene) => scene.sceneId));
    assert.equal(catalogIds.length, SCENES.length);
    assert.equal(new Set(catalogIds).size, SCENES.length);
    for (const scene of SCENES) {
      assert.ok(catalogIds.includes(scene.id), `missing ${scene.id} from catalog`);
    }

    assert.equal(prevSceneGlobal("state"), null);
    assert.equal(nextSceneGlobal("diagDelay"), null);
    assert.equal(nextSceneGlobal("state")?.sceneId, "step");
    assert.equal(prevSceneGlobal("step")?.sceneId, "state");
  });

  test("routing helpers resolve legacy paths and dynamic scene URLs", () => {
    assert.equal(defaultDynamicsPath(), "/dynamics/state/spring");
    assert.equal(redirectForPath("/model"), "/dynamics/state/spring");
    assert.equal(redirectForPath("/dynamics"), "/dynamics/state/spring");
    assert.equal(redirectForPath("/dynamics/spring"), "/dynamics/state/spring");
    assert.equal(redirectForPath("/dynamics/loads"), "/dynamics/loads/max-q");
    assert.equal(redirectForPath("/dynamics/loads/max-q"), null);
    assert.equal(sceneIdFromPath("/dynamics/loads/max-q"), "loadMaxQ");
    assert.equal(isDynamicsPath("/dynamics/diagnostics/detection-delay"), true);
    assert.equal(isDynamicsPath("/simulator"), false);
  });

  test("READING has eli5-first content and full Q&A seed coverage for all 53 scenes", () => {
    for (const scene of SCENES) {
      const entry = readingFor(scene.id);
      assert.ok(entry && entry.threads.length > 0, `${scene.id} reading`);
      assert.equal(entry.threads[0].id, "eli5", `${scene.id} starts with eli5`);
      assert.deepEqual(entry.threads[0].levels, ["beginner"]);

      for (const thread of entry.threads) {
        const levels = thread.levels && thread.levels.length > 0
          ? thread.levels
          : (["beginner", "intermediate", "advanced"] as const);
        for (const level of levels) {
          const seed = READING[scene.id] && questions[scene.id]?.[thread.id]?.[level]?.trim();
          assert.ok(seed && seed.length > 0, `missing Q&A seed ${scene.id}/${thread.id}/${level}`);
        }
      }
    }
  });
});
