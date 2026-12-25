import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { describe, test } from "node:test";
import { fileURLToPath } from "node:url";
import { NOMINAL_CASE } from "../src/flight/case.ts";
import { caseFromRequest } from "../../engine/listen/case.mjs";

const HERE = dirname(fileURLToPath(import.meta.url));
const SIM_DIR = join(HERE, "..");

function parseHeadersFile(text) {
  const globalHeaders = {};
  let inGlobal = false;
  for (const rawLine of text.split("\n")) {
    const line = rawLine.trimEnd();
    if (!line.trim()) continue;
    if (!line.startsWith(" ") && !line.startsWith("\t")) {
      inGlobal = line.trim() === "/*";
      continue;
    }
    if (!inGlobal) continue;
    const colon = line.indexOf(":");
    if (colon < 0) continue;
    const key = line.slice(0, colon).trim().toLowerCase();
    const value = line.slice(colon + 1).trim();
    globalHeaders[key] = value;
  }
  return globalHeaders;
}

describe("config & contract parity", () => {
  test("worker SECURITY_HEADERS match sim/public/_headers verbatim", async () => {
    const { default: app } = await import("./chat.ts");
    const response = await app.request("/api/session");
    const staticHeaders = parseHeadersFile(readFileSync(join(SIM_DIR, "public/_headers"), "utf8"));
    for (const key of ["content-security-policy", "referrer-policy", "x-content-type-options", "x-frame-options"]) {
      assert.ok(staticHeaders[key], `Missing ${key} in public/_headers`);
      assert.equal(response.headers.get(key), staticHeaders[key], `Header mismatch for ${key}`);
    }
  });

  test("client NOMINAL_CASE simulation defaults match engine/listen/case.mjs", () => {
    const serverCase = caseFromRequest({});
    const keys = [
      "timestep_inner",
      "timestep_outer",
      "initial_x_pos",
      "initial_y_pos",
      "initial_z_pos",
      "initial_z_velocity",
      "initial_fuel",
      "thrust_min",
      "thrust_max",
      "pointing_cone_deg",
      "glide_cone_deg",
      "gravity",
      "gimbal_max_deg",
      "Ixx",
      "Iyy",
      "controller",
      "mpc_horizon",
      "mpc_dt",
    ];
    for (const key of keys) {
      assert.equal(
        serverCase.simulation[key],
        NOMINAL_CASE.simulation[key],
        `Mismatch on simulation.${key}: server=${serverCase.simulation[key]} client=${NOMINAL_CASE.simulation[key]}`,
      );
    }
  });
});
