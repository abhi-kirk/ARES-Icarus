#!/usr/bin/env node
// Parallel reliability campaign against IcarusStream.
// Sweep A writes survival_runs.jsonl (controller survival envelope).
// Sweep B writes detection_runs.jsonl (residual detection corpus).
//
// Usage:
//   node scripts/fault_campaign.mjs --only survival
//   node scripts/fault_campaign.mjs --only detection
//   node scripts/fault_campaign.mjs --only all
//   node scripts/fault_campaign.mjs --only survival --limit 2 --jobs 2

import { spawn } from "node:child_process";
import { cpus } from "node:os";
import { mkdirSync, readFileSync, writeFileSync, appendFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const base = JSON.parse(readFileSync(join(root, "config.json"), "utf8"));
const OUT_DIR = join(root, "src", "results", "reliability");

const TIMEOUT_MS = 120_000;
const GROUND_M = 0.5;
const HARD_VZ = 2;
const MISS_M = 25;
const DOWNSAMPLE = 5; // 50 Hz stream -> 10 Hz series
const DEFAULT_JOBS = Math.max(1, Math.min(8, cpus().length - 1));

const SURVIVAL_CONTROLLERS = ["pid", "mpc", "scvx"];
const SURVIVAL_SEED = 42;
const SURVIVAL_FAULTS = [
  { fault_type: "thrust_drop", times: [2, 6, 10, 14], severities: [0.1, 0.2, 0.3, 0.4, 0.5] },
  { fault_type: "gimbal_stuck", times: [2, 6, 10, 14], severities: [0.1, 0.25, 0.5, 0.75] },
  { fault_type: "gimbal_rate", times: [2, 6, 10, 14], severities: [0.5, 0.75, 0.9, 0.98] },
  { fault_type: "cg_shift", times: [2, 6, 10, 14], severities: [0.1, 0.2, 0.35, 0.5] },
];

const DETECTION_CONTROLLERS = ["mpc", "scvx"];
const DETECTION_SEEDS = [101, 102, 103, 104, 105, 106, 107, 108, 109, 110];
const DETECTION_CASES = [
  { label: "none", fault_type: "none", fault_time: 0.0, fault_severity: 0.0 },
  {
    label: "alt_dropout",
    fault_type: "none",
    fault_time: 0.0,
    fault_severity: 0.0,
    alt_dropout_min_z: 0,
    alt_dropout_max_z: 50,
  },
  { label: "thrust_drop", fault_type: "thrust_drop", fault_time: 6.0, fault_severity: 0.35 },
  { label: "gimbal_stuck", fault_type: "gimbal_stuck", fault_time: 6.0, fault_severity: 0.4 },
  { label: "gimbal_rate", fault_type: "gimbal_rate", fault_time: 6.0, fault_severity: 0.9 },
  { label: "cg_shift", fault_type: "cg_shift", fault_time: 6.0, fault_severity: 0.4 },
];

const SERIES_KEYS = [
  "t",
  "z",
  "vz",
  "resAz",
  "resAx",
  "nisAlt",
  "nisPos",
  "qPa",
  "qAlpha",
  "gAxial",
  "gLateral",
  "gimbalTravel",
  "estAttErrDeg",
  "altDropped",
];

const TELEMETRY_KEYS = [
  "t",
  "x",
  "y",
  "z",
  "vx",
  "vy",
  "vz",
  "fuel",
  "qPa",
  "qAlpha",
  "gAxial",
  "gLateral",
  "gimbalTravel",
  "estPosErr",
  "estVelErr",
  "estAttErrDeg",
  "nisAlt",
  "nisPos",
  "resAx",
  "resAz",
];

function parseArgs(argv) {
  let only = "all";
  let limit = null;
  let jobs = DEFAULT_JOBS;
  let binary = join(root, "build", "IcarusStream");

  for (let i = 0; i < argv.length; i += 1) {
    const a = argv[i];
    if (a === "--only" && argv[i + 1] != null) {
      only = argv[++i];
    } else if (a === "--limit" && argv[i + 1] != null) {
      limit = Math.max(1, parseInt(argv[++i], 10) || 1);
    } else if (a === "--jobs" && argv[i + 1] != null) {
      jobs = Math.max(1, parseInt(argv[++i], 10) || jobs);
    } else if (!a.startsWith("-")) {
      binary = a;
    } else {
      console.error(`unknown flag ${a}`);
      process.exit(2);
    }
  }

  if (only !== "survival" && only !== "detection" && only !== "all") {
    console.error(`--only must be survival, detection, or all (got ${only})`);
    process.exit(2);
  }
  return { only, limit, jobs, binary };
}

function cloneBase() {
  const next = structuredClone(base);
  next.simulation.use_rerun = false;
  next.simulation.rerun_spawn_viewer = false;
  next.simulation.rerun_save_rrd = false;
  next.simulation.nav_mode = "mekf";
  next.simulation.wind_to_planner = "mean";
  next.simulation.fault_type = "none";
  next.simulation.fault_time = 0.0;
  next.simulation.fault_severity = 0.0;
  next.simulation.alt_dropout_min_z = 0.0;
  next.simulation.alt_dropout_max_z = 0.0;
  return next;
}

function survivalJobs() {
  const jobs = [];
  for (const controller of SURVIVAL_CONTROLLERS) {
    jobs.push({
      sweep: "survival",
      controller,
      fault_type: "none",
      fault_time: 0.0,
      fault_severity: 0.0,
      sensor_seed: SURVIVAL_SEED,
    });
    for (const spec of SURVIVAL_FAULTS) {
      for (const fault_time of spec.times) {
        for (const fault_severity of spec.severities) {
          jobs.push({
            sweep: "survival",
            controller,
            fault_type: spec.fault_type,
            fault_time,
            fault_severity,
            sensor_seed: SURVIVAL_SEED,
          });
        }
      }
    }
  }
  return jobs;
}

function detectionJobs() {
  const jobs = [];
  for (const controller of DETECTION_CONTROLLERS) {
    for (const spec of DETECTION_CASES) {
      for (const sensor_seed of DETECTION_SEEDS) {
        jobs.push({
          sweep: "detection",
          controller,
          label: spec.label,
          fault_type: spec.fault_type,
          fault_time: spec.fault_time,
          fault_severity: spec.fault_severity,
          sensor_seed,
          alt_dropout_min_z: spec.alt_dropout_min_z ?? 0.0,
          alt_dropout_max_z: spec.alt_dropout_max_z ?? 0.0,
        });
      }
    }
  }
  return jobs;
}

function caseFor(job) {
  const next = cloneBase();
  next.simulation.controller = job.controller;
  next.simulation.fault_type = job.fault_type;
  next.simulation.fault_time = job.fault_time;
  next.simulation.fault_severity = job.fault_severity;
  next.simulation.sensor_seed = job.sensor_seed;
  if (job.alt_dropout_min_z != null) next.simulation.alt_dropout_min_z = job.alt_dropout_min_z;
  if (job.alt_dropout_max_z != null) next.simulation.alt_dropout_max_z = job.alt_dropout_max_z;
  return next;
}

function runFlight(binary, job) {
  return new Promise((resolve) => {
    const started = Date.now();
    const child = spawn(binary, [], {
      cwd: root,
      stdio: ["pipe", "pipe", "pipe"],
    });

    let stdout = "";
    let stderr = "";
    let timedOut = false;
    child.stdout.setEncoding("utf8");
    child.stderr.setEncoding("utf8");
    child.stdout.on("data", (chunk) => {
      stdout += chunk;
    });
    child.stderr.on("data", (chunk) => {
      stderr += chunk;
    });

    let closed = false;
    const timer = setTimeout(() => {
      timedOut = true;
      child.kill("SIGTERM");
      setTimeout(() => {
        if (!closed) child.kill("SIGKILL");
      }, 2000);
    }, TIMEOUT_MS);

    child.on("error", (err) => {
      clearTimeout(timer);
      resolve({
        ok: false,
        timed_out: false,
        exit_code: null,
        detail: `spawn failed: ${err.message}`,
        wall_ms: Date.now() - started,
        samples: [],
      });
    });

    child.on("close", (code) => {
      closed = true;
      clearTimeout(timer);
      const wall_ms = Date.now() - started;
      if (timedOut) {
        resolve({
          ok: false,
          timed_out: true,
          exit_code: code,
          detail: `timed out after ${TIMEOUT_MS} ms`,
          wall_ms,
          samples: [],
        });
        return;
      }
      if (code !== 0) {
        resolve({
          ok: false,
          timed_out: false,
          exit_code: code,
          detail: `exit ${code}: ${stderr.slice(0, 200)}`,
          wall_ms,
          samples: [],
        });
        return;
      }

      const lines = stdout
        .trim()
        .split("\n")
        .filter((line) => line.length > 0);
      if (lines.length === 0) {
        resolve({
          ok: false,
          timed_out: false,
          exit_code: code,
          detail: `no samples: ${stderr.slice(0, 200)}`,
          wall_ms,
          samples: [],
        });
        return;
      }

      const samples = [];
      for (let i = 0; i < lines.length; i += 1) {
        let sample;
        try {
          sample = JSON.parse(lines[i]);
        } catch (err) {
          resolve({
            ok: false,
            timed_out: false,
            exit_code: code,
            detail: `bad sample ${i}: ${err.message}`,
            wall_ms,
            samples: [],
          });
          return;
        }
        samples.push(sample);
      }

      const bad = finiteTelemetry(samples);
      if (bad) {
        resolve({
          ok: false,
          timed_out: false,
          exit_code: code,
          detail: `non-finite telemetry: ${bad}`,
          wall_ms,
          samples,
        });
        return;
      }

      resolve({
        ok: true,
        timed_out: false,
        exit_code: code,
        detail: "",
        wall_ms,
        samples,
      });
    });

    child.stdin.write(JSON.stringify(caseFor(job)));
    child.stdin.end();
  });
}

function finiteTelemetry(samples) {
  if (samples.length === 0) return "no samples";
  for (let i = 0; i < samples.length; i += 1) {
    const sample = samples[i];
    for (const key of TELEMETRY_KEYS) {
      const value = sample[key];
      if (typeof value !== "number" || !Number.isFinite(value)) {
        return `sample ${i} ${key}=${value}`;
      }
    }
    if (typeof sample.altDropped !== "boolean") {
      return `sample ${i} altDropped=${sample.altDropped}`;
    }
  }
  return null;
}

function classify(last) {
  const miss = Math.hypot(last.x - last.padX, last.y - last.padY);
  let touch = "air";
  if (last.z <= GROUND_M) {
    const speed = Math.abs(last.vz);
    if (speed <= HARD_VZ && miss <= MISS_M) touch = "soft";
    else if (speed > HARD_VZ) touch = "hard";
    else touch = "place";
  }
  return { touch, miss };
}

function meanUpdated(samples, key) {
  let sum = 0;
  let n = 0;
  for (const sample of samples) {
    if (sample[key] !== 0) {
      sum += sample[key];
      n += 1;
    }
  }
  return n === 0 ? 0 : sum / n;
}

function summarize(job, run) {
  const row = {
    controller: job.controller,
    fault_type: job.fault_type,
    fault_time: job.fault_time,
    fault_severity: job.fault_severity,
    sensor_seed: job.sensor_seed,
    exit_code: run.exit_code,
    touch: "air",
    flight_s: null,
    miss_m: null,
    end_vz: null,
    end_fuel_kg: null,
    max_q_pa: null,
    max_q_alpha: null,
    max_g_axial: null,
    max_g_lateral: null,
    gimbal_travel_rad: null,
    max_pos_err: null,
    max_vel_err: null,
    max_att_err_deg: null,
    mean_nis_alt: null,
    mean_nis_pos: null,
    min_res_az: null,
    max_abs_res_ax: null,
    alt_drop_cnt: null,
    wall_ms: run.wall_ms,
  };

  if (run.samples.length === 0) return row;

  const last = run.samples[run.samples.length - 1];
  const { touch, miss } = classify(last);
  let max_q_pa = 0;
  let max_q_alpha = 0;
  let max_g_axial = 0;
  let max_g_lateral = 0;
  let max_pos_err = 0;
  let max_vel_err = 0;
  let max_att_err_deg = 0;
  let min_res_az = Infinity;
  let max_abs_res_ax = 0;
  let alt_drop_cnt = 0;
  for (const sample of run.samples) {
    if (sample.qPa > max_q_pa) max_q_pa = sample.qPa;
    if (sample.qAlpha > max_q_alpha) max_q_alpha = sample.qAlpha;
    if (sample.gAxial > max_g_axial) max_g_axial = sample.gAxial;
    if (sample.gLateral > max_g_lateral) max_g_lateral = sample.gLateral;
    if (sample.estPosErr > max_pos_err) max_pos_err = sample.estPosErr;
    if (sample.estVelErr > max_vel_err) max_vel_err = sample.estVelErr;
    if (sample.estAttErrDeg > max_att_err_deg) max_att_err_deg = sample.estAttErrDeg;
    if (sample.resAz < min_res_az) min_res_az = sample.resAz;
    const absAx = Math.abs(sample.resAx);
    if (absAx > max_abs_res_ax) max_abs_res_ax = absAx;
    if (sample.altDropped) alt_drop_cnt += 1;
  }

  row.touch = touch;
  row.flight_s = last.t;
  row.miss_m = miss;
  row.end_vz = last.vz;
  row.end_fuel_kg = last.fuel;
  row.max_q_pa = max_q_pa;
  row.max_q_alpha = max_q_alpha;
  row.max_g_axial = max_g_axial;
  row.max_g_lateral = max_g_lateral;
  row.gimbal_travel_rad = last.gimbalTravel;
  row.max_pos_err = max_pos_err;
  row.max_vel_err = max_vel_err;
  row.max_att_err_deg = max_att_err_deg;
  row.mean_nis_alt = meanUpdated(run.samples, "nisAlt");
  row.mean_nis_pos = meanUpdated(run.samples, "nisPos");
  row.min_res_az = min_res_az;
  row.max_abs_res_ax = max_abs_res_ax;
  row.alt_drop_cnt = alt_drop_cnt;
  return row;
}

function downsample(samples) {
  const series = {};
  for (const key of SERIES_KEYS) series[key] = [];
  for (let i = 0; i < samples.length; i += DOWNSAMPLE) {
    const sample = samples[i];
    for (const key of SERIES_KEYS) series[key].push(sample[key]);
  }
  return series;
}

async function mapPool(items, jobs, worker) {
  const results = new Array(items.length);
  let next = 0;

  async function pump() {
    while (true) {
      const i = next++;
      if (i >= items.length) return;
      results[i] = await worker(items[i], i);
    }
  }

  const runners = [];
  for (let j = 0; j < Math.min(jobs, items.length); j += 1) {
    runners.push(pump());
  }
  await Promise.all(runners);
  return results;
}

async function runSweep(name, jobs, binary, jobsN, outPath, keepSeries) {
  mkdirSync(OUT_DIR, { recursive: true });
  writeFileSync(outPath, "");

  const total = jobs.length;
  let done = 0;
  let failed = 0;
  let timedOut = 0;
  const t0 = Date.now();

  console.log(
    `${name}: ${total} flights  jobs=${jobsN}  timeout=${TIMEOUT_MS} ms  out=${outPath}`
  );

  const rows = await mapPool(jobs, jobsN, async (job) => {
    const run = await runFlight(binary, job);
    const row = summarize(job, run);
    if (keepSeries) {
      row.label = job.label;
      Object.assign(row, downsample(run.samples));
    }
    if (!run.ok) {
      failed += 1;
      if (run.timed_out) timedOut += 1;
      row.detail = run.detail;
    }
    appendFileSync(outPath, `${JSON.stringify(row)}\n`);
    done += 1;
    if (done % 10 === 0 || done === total) {
      const elapsed = ((Date.now() - t0) / 1000).toFixed(1);
      console.log(`  ${name} ${done}/${total}  failed=${failed}  timed_out=${timedOut}  ${elapsed}s`);
    }
    return { ok: run.ok, timed_out: run.timed_out, detail: run.detail, job };
  });

  const elapsed_s = (Date.now() - t0) / 1000;
  const failures = rows.filter((r) => !r.ok);
  console.log(
    `${name} done: ${total - failures.length}/${total} ok  failed=${failed}  timed_out=${timedOut}  elapsed=${elapsed_s.toFixed(1)}s`
  );
  for (const failure of failures) {
    const job = failure.job;
    const tag = job.label || job.fault_type;
    console.error(
      `  FAIL ${job.controller} ${tag} t=${job.fault_time} sev=${job.fault_severity} seed=${job.sensor_seed}: ${failure.detail}`
    );
  }
  return { total, failed, timedOut, elapsed_s, failures };
}

const { only, limit, jobs, binary } = parseArgs(process.argv.slice(2));

const sweeps = [];
if (only === "survival" || only === "all") {
  let list = survivalJobs();
  if (limit != null) list = list.slice(0, limit);
  sweeps.push({
    name: "survival",
    jobs: list,
    outPath: join(OUT_DIR, "survival_runs.jsonl"),
    keepSeries: false,
    expected: limit == null ? 207 : list.length,
  });
}
if (only === "detection" || only === "all") {
  let list = detectionJobs();
  if (limit != null) list = list.slice(0, limit);
  sweeps.push({
    name: "detection",
    jobs: list,
    outPath: join(OUT_DIR, "detection_runs.jsonl"),
    keepSeries: true,
    expected: limit == null ? 120 : list.length,
  });
}

for (const sweep of sweeps) {
  if (sweep.jobs.length !== sweep.expected) {
    console.error(
      `${sweep.name}: built ${sweep.jobs.length} jobs, expected ${sweep.expected}`
    );
    process.exit(2);
  }
}

const tAll = Date.now();
let anyFail = false;
for (const sweep of sweeps) {
  const result = await runSweep(
    sweep.name,
    sweep.jobs,
    binary,
    jobs,
    sweep.outPath,
    sweep.keepSeries
  );
  if (result.failed > 0) anyFail = true;
}

const elapsed_s = ((Date.now() - tAll) / 1000).toFixed(1);
console.log(`campaign elapsed=${elapsed_s}s`);
process.exit(anyFail ? 1 : 0);
