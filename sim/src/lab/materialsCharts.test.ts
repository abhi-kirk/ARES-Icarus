import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { describe, test } from "node:test";
import { fileURLToPath } from "node:url";
import { categoryCountOrComparisonOption, chartHasNaN, strengthVsTempOption } from "./materialsCharts.ts";
import { DEFAULT_SELECTED_IDS, type MaterialsFile } from "./materialsTypes.ts";

const DATA_DIR = join(dirname(fileURLToPath(import.meta.url)), "../../public/lab-data");
const HAS_MATERIALS = existsSync(join(DATA_DIR, "materials.json"));

function loadMaterials(): MaterialsFile {
  return JSON.parse(readFileSync(join(DATA_DIR, "materials.json"), "utf8")) as MaterialsFile;
}

describe("materials charts", { skip: !HAS_MATERIALS }, () => {
  const file = HAS_MATERIALS ? loadMaterials() : ({ materials: [] } as unknown as MaterialsFile);

  test("strength and comparison builders stay finite for the default selection", () => {
    const strength = strengthVsTempOption(file.materials, "yield_mpa", [...DEFAULT_SELECTED_IDS]);
    const uts = strengthVsTempOption(file.materials, "uts_mpa", [...DEFAULT_SELECTED_IDS]);
    const modulus = strengthVsTempOption(file.materials, "modulus_gpa", [...DEFAULT_SELECTED_IDS]);
    const bars = categoryCountOrComparisonOption(file.materials, "yield_mpa");
    const barsUts = categoryCountOrComparisonOption(file.materials, "uts_mpa");
    const barsMod = categoryCountOrComparisonOption(file.materials, "modulus_gpa");
    for (const option of [strength, uts, modulus, bars, barsUts, barsMod]) {
      assert.equal(chartHasNaN(option), false);
      assert.ok(Array.isArray(option.series) && option.series.length >= 1);
    }
    assert.equal((modulus.yAxis as { name?: string }).name, "Modulus E (GPa)");
    const series = strength.series as Array<{ connectNulls?: boolean; data: Array<[number, number]> }>;
    assert.equal(series.every((row) => row.connectNulls === false), true);
    assert.ok(series.some((row) => row.data.length > 0));
  });

  test("materials with null properties still produce finite empty or partial series", () => {
    const ids = ["copv-carbon-epoxy", "pica", "im7-8552", "li-900-tufroc", "304l-ss"];
    const yieldOption = strengthVsTempOption(file.materials, "yield_mpa", ids);
    const utsOption = strengthVsTempOption(file.materials, "uts_mpa", ids);
    const bars = categoryCountOrComparisonOption(
      file.materials.filter((material) => ids.includes(material.id)),
      "uts_mpa",
    );
    for (const option of [yieldOption, utsOption, bars]) {
      assert.equal(chartHasNaN(option), false);
    }
    const yieldSeries = yieldOption.series as Array<{ name: string; data: unknown[] }>;
    const copv = yieldSeries.find((row) => row.name === "Carbon-Epoxy COPV");
    assert.ok(copv);
    assert.equal(copv.data.length, 0);
    const picaUts = (utsOption.series as Array<{ name: string; data: unknown[] }>).find(
      (row) => row.name === "PICA / PICA-X",
    );
    assert.ok(picaUts);
    assert.equal(picaUts.data.length, 1);
  });

  test("empty selection and empty material lists stay finite", () => {
    const empty = strengthVsTempOption(file.materials, "yield_mpa", []);
    const none = categoryCountOrComparisonOption([], "yield_mpa");
    assert.equal(chartHasNaN(empty), false);
    assert.equal(chartHasNaN(none), false);
    assert.equal(Array.isArray(empty.series) && empty.series.length === 0, true);
  });
});
