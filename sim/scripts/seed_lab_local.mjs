#!/usr/bin/env node
/**
 * Seed local D1 + R2 for the Flight Reconstruction Lab.
 *
 * Reads gitignored exports only:
 *   .cache/lab-series/manifest.json and compact 1 Hz JSON
 *   .cache/flight-records-export/falcon_landing_cloud.json
 *   .cache/flight-records-export/crs35_1hz.json (fallback if the fleet manifest is missing)
 *
 * Writes compact series under gitignored .cache/lab-series/ and a SQL seed
 * under gitignored .cache/lab_seed.sql, then applies them with wrangler --local.
 *
 * Default visibility is private so a forgotten flag cannot publish webcasts.
 *
 *   node scripts/seed_lab_local.mjs
 *   node scripts/seed_lab_local.mjs --all
 *   node scripts/seed_lab_local.mjs --limit 8
 *   node scripts/seed_lab_local.mjs --visibility public
 *
 * Remote seeding is never run by this script. After Abhi creates the D1
 * database and R2 bucket, fills database_id in wrangler.jsonc, and chooses
 * visibility, the remote commands stay manual.
 */

import { spawnSync } from "node:child_process";
import { mkdir, readdir, readFile, writeFile } from "node:fs/promises";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const SCRIPT_DIR = dirname(fileURLToPath(import.meta.url));
const SIM_DIR = join(SCRIPT_DIR, "..");
const ROOT = join(SIM_DIR, "..");
const EXPORT_DIR = join(ROOT, ".cache/flight-records-export");
const SERIES_DIR = join(ROOT, ".cache/lab-series");
const MANIFEST = join(SERIES_DIR, "manifest.json");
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
  let limit = null;
  let all = false;
  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    if (arg === "--visibility") {
      visibility = argv[++i];
    } else if (arg === "--limit") {
      limit = Number(argv[++i]);
    } else if (arg === "--all") {
      all = true;
    } else if (arg === "--help" || arg === "-h") {
      console.log(
        "Usage: node scripts/seed_lab_local.mjs [--visibility public|private] [--limit N] [--all]",
      );
      process.exit(0);
    } else {
      fail(`Unknown flag: ${arg}`);
    }
  }
  if (visibility !== "public" && visibility !== "private") {
    fail('--visibility must be "public" or "private"');
  }
  if (limit !== null && (!Number.isInteger(limit) || limit < 1)) {
    fail("--limit must be a positive integer");
  }
  if (all && limit !== null) fail("Use either --all or --limit, not both");
  return { visibility, limit, all };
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

async function readJsonIfPresent(path) {
  try {
    return JSON.parse(await readFile(path, "utf8"));
  } catch {
    return null;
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

function putR2(key, filePath) {
  runWrangler([
    "r2",
    "object",
    "put",
    `icarus-lab-series/${key}`,
    "--file",
    filePath,
    "--content-type",
    "application/json",
    "--local",
  ]);
}

const OTHER_VEHICLES = new Set(["electron", "newglenn", "newshepard", "alpha"]);

function byLaunch(a, b) {
  return String(a.launch_utc || a.flight_id).localeCompare(String(b.launch_utc || b.flight_id));
}

function selectFleet(manifest, limit) {
  const flights = Array.isArray(manifest?.flights) ? manifest.flights.slice() : [];
  const falcon = flights.filter((flight) => flight.vehicle === "falcon" && flight.kind !== "cloud");
  const starship = flights.filter((flight) => flight.kind === "starship" || flight.vehicle === "starship");
  const other = flights.filter((flight) => OTHER_VEHICLES.has(flight.vehicle));
  falcon.sort(byLaunch);
  starship.sort(byLaunch);
  other.sort(byLaunch);
  const chosenFalcon = limit === null ? falcon : falcon.slice(-limit);
  return [...chosenFalcon, ...starship, ...other];
}

function countByVehicle(rows) {
  const counts = {
    falcon: 0,
    starship: 0,
    electron: 0,
    newglenn: 0,
    newshepard: 0,
    alpha: 0,
    cloud: 0,
  };
  for (const row of rows) {
    if (row.kind === "cloud") counts.cloud += 1;
    else if (counts[row.vehicle] !== undefined) counts[row.vehicle] += 1;
  }
  return counts;
}

const { visibility, limit } = parseArgs(process.argv.slice(2));

const falcon = compactFalcon(await readJson(CLOUD_EXPORT));
await mkdir(SERIES_DIR, { recursive: true });
const cloudSeriesPath = join(SERIES_DIR, "falcon_landing_cloud.json");
await writeFile(cloudSeriesPath, JSON.stringify(falcon));

const manifest = await readJsonIfPresent(MANIFEST);
const seedRows = [];
const seededFlights = [];
const uploads = [];

if (manifest && Array.isArray(manifest.flights) && manifest.flights.length > 0) {
  const chosen = selectFleet(manifest, limit);
  for (const flight of chosen) {
    const seriesPath = join(ROOT, flight.series_path);
    const raw = await readJson(seriesPath);
    if (!raw || raw.flight_id !== flight.flight_id) {
      fail(`Series file ${seriesPath} does not match manifest flight ${flight.flight_id}`);
    }
    const row = {
      flight_id: flight.flight_id,
      vehicle: flight.vehicle,
      kind: flight.kind,
      rocket: flight.rocket ?? null,
      mission: flight.mission,
      launch_utc: flight.launch_utc ?? null,
      booster_serial: flight.booster_serial ?? null,
      landing_type: flight.landing_type ?? null,
      landing_site: flight.landing_site ?? null,
      landing_outcome: flight.landing_outcome ?? null,
      source_url: flight.source_url ?? null,
      booster_touchdown_t_s: flight.booster_touchdown_t_s ?? null,
      visibility,
      r2_key: flight.r2_key,
      meta_json: JSON.stringify(flight.meta ?? {}),
    };
    seedRows.push(insertFlight(row));
    seededFlights.push(row);
    uploads.push({ key: flight.r2_key, path: seriesPath });
  }
} else {
  const crs = compactCrs(await readJson(CRS_EXPORT));
  const crsSeriesPath = join(SERIES_DIR, "2026-10-13_Dragon-CRS-2-SpX-35.json");
  await writeFile(crsSeriesPath, JSON.stringify(crs));
  const row = {
    flight_id: crs.flight_id,
    vehicle: crs.vehicle || "falcon",
    kind: "flight",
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
  };
  seedRows.push(insertFlight(row));
  seededFlights.push(row);
  uploads.push({ key: CRS_R2_KEY, path: crsSeriesPath });
}

const cloudRow = {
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
};
seedRows.push(insertFlight(cloudRow));
seededFlights.push(cloudRow);
uploads.push({ key: CLOUD_R2_KEY, path: cloudSeriesPath });

const DATASET_FILES = [
  "failure_atlas.json",
  "materials.json",
  "qual_standards.json",
  "survival_runs.json",
  "weibull_summary.json",
  "fleet_health.json",
  "rpl_full.json",
];
for (const name of DATASET_FILES) {
  const datasetPath = join(SIM_DIR, "public", "lab-data", name);
  if (await readJsonIfPresent(datasetPath)) {
    uploads.push({ key: `datasets/${name}`, path: datasetPath });
  }
}

await writeFile(SEED_SQL, `DELETE FROM flights;\n${seedRows.join("\n")}\n`);

runWrangler(["d1", "execute", "icarus-lab", "--local", "--yes", "--file", "migrations/0001_lab_flights.sql"]);
runWrangler(["d1", "execute", "icarus-lab", "--local", "--yes", "--file", "migrations/0002_lab_flights_indexes.sql"]);
runWrangler(["d1", "execute", "icarus-lab", "--local", "--yes", "--file", SEED_SQL]);

let uploaded = 0;
for (const item of uploads) {
  putR2(item.key, item.path);
  uploaded += 1;
  if (uploaded % 50 === 0 || uploaded === uploads.length) {
    console.error(`Uploaded ${uploaded} / ${uploads.length} R2 objects`);
  }
}

const falconSeriesDir = join(SERIES_DIR, "falcon");
let falconFiles = 0;
try {
  falconFiles = (await readdir(falconSeriesDir)).filter((name) => name.endsWith(".json")).length;
} catch {
  falconFiles = 0;
}

const vehicleCounts = countByVehicle(seededFlights);

console.log(
  JSON.stringify(
    {
      visibility,
      limit,
      seeded_rows: seedRows.length,
      uploaded_objects: uploads.length,
      falcon_series_files: falconFiles,
      falcon_cloud_flights: falcon.flights.length,
      vehicle_counts: vehicleCounts,
      seed_sql: SEED_SQL,
      series_dir: SERIES_DIR,
      remote_never_run: true,
    },
    null,
    2,
  ),
);
