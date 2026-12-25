import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { describe, test } from "node:test";
import { fileURLToPath } from "node:url";
import { BASIC_EVENTS } from "./rocketTreeData.ts";
import {
  crossLinksFor,
  cryoStrengthGain,
  DEFAULT_SELECTED_IDS,
  filterMaterials,
  filterQualFactors,
  isMaterialsFile,
  isMaterialsReliabilityPropsFile,
  isQualStandardsFile,
  materialLooksValid,
  numericFieldsAreFinite,
  qualFactorCount,
  type MaterialsFile,
  type QualStandardsFile,
} from "./materialsTypes.ts";

const DATA_DIR = join(dirname(fileURLToPath(import.meta.url)), "../../public/lab-data");
const HAS_MATERIALS = existsSync(join(DATA_DIR, "materials.json"));
const HAS_STANDARDS = existsSync(join(DATA_DIR, "qual_standards.json"));

function loadMaterials(): MaterialsFile {
  const parsed = JSON.parse(readFileSync(join(DATA_DIR, "materials.json"), "utf8")) as unknown;
  assert.equal(isMaterialsFile(parsed), true);
  return parsed as MaterialsFile;
}

function loadStandards(): QualStandardsFile {
  const parsed = JSON.parse(readFileSync(join(DATA_DIR, "qual_standards.json"), "utf8")) as unknown;
  assert.equal(isQualStandardsFile(parsed), true);
  return parsed as QualStandardsFile;
}

describe("materials pack", { skip: !HAS_MATERIALS }, () => {
  const file = HAS_MATERIALS ? loadMaterials() : ({ materials: [] } as unknown as MaterialsFile);

  test("loads 24 materials and 123 tabulated temperature points", () => {
    assert.equal(file.materials.length, 24);
    const points = file.materials.reduce((sum, material) => sum + material.temperature_curve.length, 0);
    assert.equal(points, 123);
  });

  test("every material has an id, a name, https sources, and finite or null numbers", () => {
    for (const material of file.materials) {
      assert.ok(material.id);
      assert.ok(material.name);
      assert.ok(material.sources.length > 0);
      assert.equal(materialLooksValid(material), true, material.id);
      assert.equal(numericFieldsAreFinite(material), true, material.id);
      for (const source of material.sources) {
        assert.equal(source.url.startsWith("https://"), true, source.url);
      }
      for (const point of material.temperature_curve) {
        assert.equal(point.source_url.startsWith("https://"), true, point.source_url);
        for (const value of [point.temp_k, point.yield_mpa, point.uts_mpa, point.modulus_gpa]) {
          if (value === null) continue;
          assert.equal(Number.isFinite(value), true);
          assert.equal(Number.isNaN(value), false);
        }
      }
    }
  });

  test("null gaps stay null and are never filled", () => {
    const copv = file.materials.find((material) => material.id === "copv-carbon-epoxy");
    assert.ok(copv);
    assert.equal(copv.temperature_curve[0]?.yield_mpa, null);
    assert.equal(copv.temperature_curve[0]?.uts_mpa, null);
    assert.equal(copv.temperature_curve[0]?.modulus_gpa, null);
    const pica = file.materials.find((material) => material.id === "pica");
    assert.ok(pica);
    assert.equal(pica.temperature_curve[0]?.yield_mpa, null);
    assert.equal(pica.temperature_curve[0]?.modulus_gpa, null);
    const im7 = file.materials.find((material) => material.id === "im7-8552");
    assert.ok(im7);
    assert.equal(im7.temperature_curve[0]?.yield_mpa, null);
  });

  test("cryoStrengthGain returns a ratio only when both room and cryo points exist", () => {
    const steel = file.materials.find((material) => material.id === "304l-ss");
    assert.ok(steel);
    const steelGain = cryoStrengthGain(steel);
    assert.ok(steelGain.yield);
    assert.ok(steelGain.uts);
    assert.equal(steelGain.yield.roomMpa, 392.3);
    assert.equal(steelGain.yield.cryoTempK, 4);
    assert.equal(steelGain.yield.cryoMpa, 537.1);
    assert.ok(steelGain.uts.ratio > 2);

    for (const id of ["copv-carbon-epoxy", "im7-8552", "pica", "li-900-tufroc", "grcop-84"]) {
      const material = file.materials.find((row) => row.id === id);
      assert.ok(material, id);
      const gain = cryoStrengthGain(material);
      assert.equal(gain.yield, null, id);
      assert.equal(gain.uts, null, id);
    }
  });

  test("filters by category and search, and default ids exist", () => {
    for (const id of DEFAULT_SELECTED_IDS) {
      assert.ok(file.materials.some((material) => material.id === id), id);
    }
    const cryo = filterMaterials(file.materials, "cryogenic_tanks", "");
    assert.equal(cryo.length, 6);
    const search = filterMaterials(file.materials, "all", "hydrogen embrittlement");
    assert.ok(search.length >= 2);
    const none = filterMaterials(file.materials, "tps_seals", "inconel");
    assert.equal(none.length, 0);
  });

  test("cross-links name existing fault-tree events and COPV mishap tags", () => {
    const known = new Set(BASIC_EVENTS.map((event) => event.id));
    for (const material of file.materials) {
      const links = crossLinksFor(material);
      for (const id of links.faultEventIds) {
        assert.equal(known.has(id), true, `${material.id} -> ${id}`);
      }
    }
    const copv = file.materials.find((material) => material.id === "copv-carbon-epoxy");
    assert.ok(copv);
    const links = crossLinksFor(copv);
    assert.equal(links.faultEventIds.includes("copvStrut"), true);
    assert.equal(links.launchTags.includes("2015-F02"), true);
    assert.equal(links.launchTags.includes("2016-E01"), true);
    assert.equal(copv.real_mishap_links[0]?.source_url.startsWith("https://"), true);
  });
});

describe("qualification standards pack", { skip: !HAS_STANDARDS }, () => {
  const file = HAS_STANDARDS ? loadStandards() : ({ standards: [] } as unknown as QualStandardsFile);

  test("loads 7 standards and 82 published test factors", () => {
    assert.equal(file.standards.length, 7);
    assert.deepEqual(
      file.standards.map((standard) => standard.id),
      [
        "NASA-STD-5012",
        "SMC-S-016",
        "NASA-STD-5001B",
        "NASA-STD-5019A",
        "NASA-STD-6016",
        "NASA-STD-6001B",
        "NASA-STD-5009B",
      ],
    );
    assert.equal(qualFactorCount(file.standards), 82);
  });

  test("materials_reliability_props.json matches all 24 materials", () => {
    const parsed = JSON.parse(readFileSync(join(DATA_DIR, "materials_reliability_props.json"), "utf8")) as unknown;
    assert.equal(isMaterialsReliabilityPropsFile(parsed), true);
    if (isMaterialsReliabilityPropsFile(parsed)) {
      assert.equal(parsed.materials.length, 24);
    }
  });

  test("every factor keeps its published value, context, and https source", () => {
    for (const standard of file.standards) {
      assert.ok(standard.title);
      assert.ok(standard.sources.every((source) => source.url.startsWith("https://")));
      for (const factor of standard.test_factors) {
        assert.ok(factor.name);
        assert.ok(factor.context);
        assert.equal(factor.source_url.startsWith("https://"), true);
        if (typeof factor.value === "number") {
          assert.equal(Number.isFinite(factor.value), true);
        } else {
          assert.equal(typeof factor.value, "string");
          assert.ok(factor.value.length > 0);
        }
      }
    }
    const searched = filterQualFactors(file.standards, "all", "COPV");
    assert.ok(searched.length >= 1);
    const one = filterQualFactors(file.standards, "NASA-STD-5019A", "");
    assert.equal(one.length, 6);
  });
});
