#!/usr/bin/env node
/**
 * Seed local D1 + R2 for the Flight Reconstruction Lab.
 *
 * Reads gitignored exports only:
 *   .cache/flight-records-export/crs35_1hz.json
 *   .cache/flight-records-export/falcon_landing_cloud.json
 *
 * Writes compact series under gitignored .cache/lab-series/ and a SQL seed
 * under gitignored .cache/lab_seed.sql, then applies them with wrangler --local.
 *
 * Default visibility is private so a forgotten flag cannot publish webcasts.
 *
 *   node scripts/seed_lab_local.mjs
 *   node scripts/seed_lab_local.mjs --visibility public
 *
 * Remote seeding is never run by this script. After Abhi creates the D1
 * database and R2 bucket, fills database_id in wrangler.jsonc, and chooses
 * visibility, the remote commands are:
 *
 *   npx wrangler d1 execute icarus-lab --remote --file=migrations/0001_lab_flights.sql
 *   npx wrangler d1 execute icarus-lab --remote --file=../.cache/lab_seed.sql
 *   npx wrangler r2 object put icarus-lab-series/series/falcon/2026-10-13_Dragon-CRS-2-SpX-35.json --file=../.cache/lab-series/2026-10-13_Dragon-CRS-2-SpX-35.json --content-type=application/json --remote
 *   npx wrangler r2 object put icarus-lab-series/series/falcon/falcon_landing_cloud.json --file=../.cache/lab-series/falcon_landing_cloud.json --content-type=application/json --remote
 */

import { spawnSync } from "node:child_process";
import { mkdir, readFile, writeFile } from "node:fs/promises";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const SCRIPT_DIR = dirname(fileURLToPath(import.meta.url));
const SIM_DIR = join(SCRIPT_DIR, "..");
const ROOT = join(SIM_DIR, "..");
const EXPORT_DIR = join(ROOT, ".cache/flight-records-export");
const SERIES_DIR = join(ROOT, ".cache/lab-series");
const SEED_SQL = join(ROOT, ".cache/lab_seed.sql");
const CRS_EXPORT = join(EXPORT_DIR, "crs35_1hz.json");
const CLOUD_EXPORT = join(EXPORT_DIR, "falcon_landing_cloud.json");
const CRS_R2_KEY = "series/falcon/2026-10-13_Dragon-CRS-2-SpX-35.json";
const CLOUD_R2_KEY = "series/falcon/falcon_landing_cloud.json";
const CLOUD_FLIGHT_ID = "falcon_landing_cloud";

function fail(message) {
  console.error(message);
  process.exit(1);
}

function parseArgs(argv) {
  let visibility = "private";
  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    if (arg === "--visibility") {
      visibility = argv[++i];
    } else if (arg === "--help" || arg === "-h") {
      console.log("Usage: node scripts/seed_lab_local.mjs [--visibility public|private]");
      process.exit(0);
    } else {
      fail(`Unknown flag: ${arg}`);
    }
  }
  if (visibility !== "public" && visibility !== "private") {
    fail('--visibility must be "public" or "private"');
  }
  return { visibility };
}

async function readJson(path) {
  try {
    return JSON.parse(await readFile(path, "utf8"));
  } catch (error) {
    fail(
      `Could not read ${path}: ${error instanceof Error ? error.message : error}\n` +
        "Stage the webcast exports first. This script never invents flight rows.",
    );
  }
}

function compactCrs(raw) {
  if (!raw || !Array.isArray(raw.series)) fail("crs35_1hz.json is missing series");
  if (typeof raw.flight_id !== "string" || !raw.flight_id) fail("crs35_1hz.json is missing flight_id");
  if (typeof raw.mission !== "string" || !raw.mission) fail("crs35_1hz.json is missing mission");
  return {
    flight_id: raw.flight_id,
    vehicle: raw.vehicle,
    rocket: raw.rocket,
    mission: raw.mission,
    launch_utc: raw.launch_utc,
    booster_serial: raw.booster_serial,
    landing_type: raw.landing_type,
    landing_site: raw.landing_site,
    landing_outcome: raw.landing_outcome,
    source_url: raw.source_url,
    booster_touchdown_t_s: raw.booster_touchdown_t_s,
    gaps_s: raw.gaps_s,
    note: raw.note,
    series: raw.series.map((row) => ({
      t_s: row.t_s,
      booster_alt_m: row.booster_alt_m,
      booster_speed_mps: row.booster_speed_mps,
      gap_booster_speed: Boolean(row.gap_booster_speed),
      gap_booster_alt: Boolean(row.gap_booster_alt),
    })),
  };
}

function compactFalcon(raw) {
  if (!raw || !Array.isArray(raw.flights)) fail("falcon_landing_cloud.json is missing flights");
  return {
    n_flights: raw.n_flights,
    percentile_method: raw.percentile_method,
    flights: raw.flights.map((flight) => ({
      flight_id: flight.flight_id,
      booster_serial: flight.booster_serial,
      landing_type: flight.landing_type,
      landing_site: flight.landing_site,
      landing_outcome: flight.landing_outcome,
      booster_touchdown_t_s: flight.booster_touchdown_t_s,
      booster_max_alt_m: flight.booster_max_alt_m,
      cov_booster_speed_pct: flight.cov_booster_speed_pct,
    })),
  };
}

function sqlString(value) {
  if (value === null || value === undefined) return "NULL";
  return `'${String(value).replace(/'/g, "''")}'`;
}

function sqlNumber(value) {
  if (value === null || value === undefined || !Number.isFinite(Number(value))) return "NULL";
  return String(Number(value));
}

function insertFlight(row) {
  return (
    "INSERT OR REPLACE INTO flights (" +
    "flight_id, vehicle, kind, rocket, mission, launch_utc, booster_serial, landing_type, " +
    "landing_site, landing_outcome, source_url, booster_touchdown_t_s, visibility, r2_key, meta_json" +
    ") VALUES (" +
    [
      sqlString(row.flight_id),
      sqlString(row.vehicle),
      sqlString(row.kind),
      sqlString(row.rocket),
      sqlString(row.mission),
      sqlString(row.launch_utc),
      sqlString(row.booster_serial),
      sqlString(row.landing_type),
      sqlString(row.landing_site),
      sqlString(row.landing_outcome),
      sqlString(row.source_url),
      sqlNumber(row.booster_touchdown_t_s),
      sqlString(row.visibility),
      sqlString(row.r2_key),
      sqlString(row.meta_json),
    ].join(", ") +
    ");"
  );
}

function runWrangler(args) {
  const result = spawnSync("npx", ["wrangler", ...args], {
    cwd: SIM_DIR,
    stdio: "inherit",
    encoding: "utf8",
  });
  if (result.status !== 0) {
    fail(`wrangler ${args.join(" ")} failed with exit ${result.status ?? "null"}`);
  }
}

const { visibility } = parseArgs(process.argv.slice(2));

const crs = compactCrs(await readJson(CRS_EXPORT));
const falcon = compactFalcon(await readJson(CLOUD_EXPORT));

await mkdir(SERIES_DIR, { recursive: true });
const crsSeriesPath = join(SERIES_DIR, "2026-10-13_Dragon-CRS-2-SpX-35.json");
const cloudSeriesPath = join(SERIES_DIR, "falcon_landing_cloud.json");
await writeFile(crsSeriesPath, JSON.stringify(crs));
await writeFile(cloudSeriesPath, JSON.stringify(falcon));

const seedSql = [
  insertFlight({
    flight_id: crs.flight_id,
    vehicle: crs.vehicle || "falcon",
    kind: "series",
    rocket: crs.rocket ?? null,
    mission: crs.mission,
    launch_utc: crs.launch_utc ?? null,
    booster_serial: crs.booster_serial ?? null,
    landing_type: crs.landing_type ?? null,
    landing_site: crs.landing_site ?? null,
    landing_outcome: crs.landing_outcome ?? null,
    source_url: crs.source_url ?? null,
    booster_touchdown_t_s: crs.booster_touchdown_t_s ?? null,
    visibility,
    r2_key: CRS_R2_KEY,
    meta_json: JSON.stringify({ gaps_s: crs.gaps_s, note: crs.note }),
  }),
  insertFlight({
    flight_id: CLOUD_FLIGHT_ID,
    vehicle: "falcon",
    kind: "cloud",
    rocket: null,
    mission: "Falcon booster landing cloud",
    launch_utc: null,
    booster_serial: null,
    landing_type: null,
    landing_site: null,
    landing_outcome: null,
    source_url: null,
    booster_touchdown_t_s: null,
    visibility,
    r2_key: CLOUD_R2_KEY,
    meta_json: JSON.stringify({
      n_flights: falcon.n_flights,
      percentile_method: falcon.percentile_method,
    }),
  }),
  "",
].join("\n");

await writeFile(SEED_SQL, seedSql);

runWrangler(["d1", "execute", "icarus-lab", "--local", "--yes", "--file", "migrations/0001_lab_flights.sql"]);
runWrangler(["d1", "execute", "icarus-lab", "--local", "--yes", "--file", SEED_SQL]);
runWrangler([
  "r2",
  "object",
  "put",
  `icarus-lab-series/${CRS_R2_KEY}`,
  "--file",
  crsSeriesPath,
  "--content-type",
  "application/json",
  "--local",
]);
runWrangler([
  "r2",
  "object",
  "put",
  `icarus-lab-series/${CLOUD_R2_KEY}`,
  "--file",
  cloudSeriesPath,
  "--content-type",
  "application/json",
  "--local",
]);

console.log(
  JSON.stringify(
    {
      visibility,
      crs_flight_id: crs.flight_id,
      crs_samples: crs.series.length,
      falcon_flights: falcon.flights.length,
      seed_sql: SEED_SQL,
      series_dir: SERIES_DIR,
      remote_never_run: [
        "npx wrangler d1 execute icarus-lab --remote --file=migrations/0001_lab_flights.sql",
        "npx wrangler d1 execute icarus-lab --remote --file=../.cache/lab_seed.sql",
        `npx wrangler r2 object put icarus-lab-series/${CRS_R2_KEY} --file=${crsSeriesPath} --content-type=application/json --remote`,
        `npx wrangler r2 object put icarus-lab-series/${CLOUD_R2_KEY} --file=${cloudSeriesPath} --content-type=application/json --remote`,
      ],
    },
    null,
    2,
  ),
);
