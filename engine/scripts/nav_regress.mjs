#!/usr/bin/env node
// Headless navigation and residual sweep against IcarusStream.
// Usage: node scripts/nav_regress.mjs [path/to/IcarusStream]

import { spawn } from "node:child_process";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const binary = process.argv[2] || join(root, "build", "IcarusStream");
const base = JSON.parse(readFileSync(join(root, "config.json"), "utf8"));

const TIMEOUT_MS = 120_000;
const GROUND_M = 0.5;
const HARD_VZ = 2;
const MISS_M = 25;
const TRAJ_DIFF_M = 0.05;
const MAX_POS_ERR_M = 10.0;
const RES_AZ_SPIKE = 2.0;

const CONTROLLERS = ["pid", "mpc", "scvx"];
const CASES = [
  { name: "truth_true_wind", overrides: {} },
  { name: "truth_mean_wind", overrides: { wind_to_planner: "mean" } },
  { name: "mekf_nominal", overrides: { nav_mode: "mekf" } },
  {
    name: "mekf_alt_dropout",
    overrides: { nav_mode: "mekf", alt_dropout_min_z: 0, alt_dropout_max_z: 50 },
  },
  {
    name: "mekf_thrust_drop",
    overrides: {
      nav_mode: "mekf",
      fault_type: "thrust_drop",
      fault_time: 4.0,
      fault_severity: 0.4,
    },
  },
  {
    name: "mekf_gimbal_stuck",
    overrides: {
      nav_mode: "mekf",
      fault_type: "gimbal_stuck",
      fault_time: 4.0,
      fault_severity: 0.5,
    },
  },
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
  "alphaRad",
  "qAlpha",
  "gAxial",
  "gLateral",
  "heatFrac",
  "gimbalTravel",
  "estPosErr",
  "estVelErr",
  "estAttErrDeg",
  "nisAlt",
  "nisPos",
  "resAx",
  "resAz",
];

function cloneCase(controller, spec) {
  const next = structuredClone(base);
  next.simulation.use_rerun = false;
  next.simulation.rerun_spawn_viewer = false;
  next.simulation.rerun_save_rrd = false;
  next.simulation.controller = controller;
  next.simulation.nav_mode = "truth";
  next.simulation.wind_to_planner = "true";
  next.simulation.fault_type = "none";
  next.simulation.fault_time = 0.0;
  next.simulation.fault_severity = 0.0;
  Object.assign(next.simulation, spec.overrides);
  return next;
}

function runFlight(controller, spec) {
  return new Promise((resolve) => {
    const started = Date.now();
    const caseJson = JSON.stringify(cloneCase(controller, spec));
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

    const timer = setTimeout(() => {
      timedOut = true;
      child.kill("SIGTERM");
    }, TIMEOUT_MS);

    child.on("close", (code) => {
      clearTimeout(timer);
      const wall_ms = Date.now() - started;
      const lines = stdout
        .trim()
        .split("\n")
        .filter((line) => line.length > 0);
      if (timedOut) {
        resolve({
          ok: false,
          detail: `timed out after ${TIMEOUT_MS} ms`,
          wall_ms,
          samples: [],
        });
        return;
      }
      if (code !== 0) {
        resolve({
          ok: false,
          detail: `exit ${code}: ${stderr.slice(0, 200)}`,
          wall_ms,
          samples: [],
        });
        return;
      }
      if (lines.length === 0) {
        resolve({
          ok: false,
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
            detail: `bad sample ${i}: ${err.message}`,
            wall_ms,
            samples: [],
          });
          return;
        }
        samples.push(sample);
      }

      resolve({ ok: true, detail: "", wall_ms, samples });
    });

    child.stdin.write(caseJson);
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
    if (typeof sample.exceedHeat !== "boolean") {
      return `sample ${i} exceedHeat=${sample.exceedHeat}`;
    }
    if (typeof sample.altDropped !== "boolean") {
      return `sample ${i} altDropped=${sample.altDropped}`;
    }
  }
  return null;
}

function maxAbsL1(a, b) {
  const n = Math.min(a.length, b.length);
  let peak = 0;
  for (let i = 0; i < n; i += 1) {
    const d =
      Math.abs(a[i].x - b[i].x) +
      Math.abs(a[i].y - b[i].y) +
      Math.abs(a[i].z - b[i].z);
    if (d > peak) peak = d;
  }
  if (a.length !== b.length) {
    const lastA = a[a.length - 1];
    const lastB = b[b.length - 1];
    const d =
      Math.abs(lastA.x - lastB.x) +
      Math.abs(lastA.y - lastB.y) +
      Math.abs(lastA.z - lastB.z);
    if (d > peak) peak = d;
  }
  return peak;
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

function summarize(controller, spec, run) {
  const last = run.samples[run.samples.length - 1];
  const { touch, miss } = classify(last);
  let max_pos_err = 0;
  let max_vel_err = 0;
  let max_att_deg = 0;
  let min_res_az = Infinity;
  let alt_drop_cnt = 0;
  for (const sample of run.samples) {
    if (sample.estPosErr > max_pos_err) max_pos_err = sample.estPosErr;
    if (sample.estVelErr > max_vel_err) max_vel_err = sample.estVelErr;
    if (sample.estAttErrDeg > max_att_deg) max_att_deg = sample.estAttErrDeg;
    if (sample.resAz < min_res_az) min_res_az = sample.resAz;
    if (sample.altDropped) alt_drop_cnt += 1;
  }
  return {
    controller,
    case: spec.name,
    touch,
    miss_m: miss,
    end_vz: last.vz,
    max_pos_err,
    max_vel_err,
    max_att_deg,
    mean_nis_alt: meanUpdated(run.samples, "nisAlt"),
    mean_nis_pos: meanUpdated(run.samples, "nisPos"),
    min_res_az,
    alt_drop_cnt,
    wall_ms: run.wall_ms,
    samples: run.samples,
  };
}

function pad(value, width) {
  return String(value).padEnd(width);
}

function fmt(value, digits, width) {
  return pad(Number(value).toFixed(digits), width);
}

function printTable(rows) {
  const header = [
    pad("controller", 12),
    pad("case", 18),
    pad("touch", 7),
    pad("miss_m", 8),
    pad("end_vz", 8),
    pad("max_pos_err", 12),
    pad("max_vel_err", 12),
    pad("max_att_deg", 12),
    pad("mean_nis_alt", 13),
    pad("mean_nis_pos", 13),
    pad("min_res_az", 11),
    pad("alt_drop_cnt", 13),
    pad("wall_ms", 8),
  ].join(" ");
  console.log(header);
  for (const row of rows) {
    console.log(
      [
        pad(row.controller, 12),
        pad(row.case, 18),
        pad(row.touch, 7),
        fmt(row.miss_m, 3, 8),
        fmt(row.end_vz, 3, 8),
        fmt(row.max_pos_err, 3, 12),
        fmt(row.max_vel_err, 3, 12),
        fmt(row.max_att_deg, 3, 12),
        fmt(row.mean_nis_alt, 3, 13),
        fmt(row.mean_nis_pos, 3, 13),
        fmt(row.min_res_az, 3, 11),
        pad(row.alt_drop_cnt, 13),
        pad(row.wall_ms, 8),
      ].join(" ")
    );
  }
}

const rows = [];
const failures = [];

for (const controller of CONTROLLERS) {
  const byName = {};
  for (const spec of CASES) {
    process.stderr.write(`running ${controller} ${spec.name}... `);
    const run = await runFlight(controller, spec);
    if (!run.ok) {
      process.stderr.write(`FAIL (${run.detail})\n`);
      failures.push(`${controller} ${spec.name}: ${run.detail}`);
      continue;
    }
    const bad = finiteTelemetry(run.samples);
    if (bad) {
      process.stderr.write(`FAIL (non-finite telemetry: ${bad})\n`);
      failures.push(`${controller} ${spec.name}: non-finite telemetry (${bad})`);
      continue;
    }
    const row = summarize(controller, spec, run);
    rows.push(row);
    byName[spec.name] = row;
    process.stderr.write(
      `ok (${row.touch}, miss=${row.miss_m.toFixed(2)} m, ${row.wall_ms} ms)\n`
    );
  }

  const dropout = byName.mekf_alt_dropout;
  if (dropout && !(dropout.alt_drop_cnt > 0)) {
    failures.push(`${controller} mekf_alt_dropout: alt_drop_cnt=${dropout.alt_drop_cnt}`);
  }

  const nominal = byName.mekf_nominal;
  const thrust = byName.mekf_thrust_drop;
  if (nominal && thrust) {
    const sharper = nominal.min_res_az - thrust.min_res_az;
    if (!(thrust.min_res_az <= nominal.min_res_az - RES_AZ_SPIKE)) {
      failures.push(
        `${controller} mekf_thrust_drop: min_res_az ${thrust.min_res_az.toFixed(3)} is only ${sharper.toFixed(3)} m/s^2 more negative than nominal ${nominal.min_res_az.toFixed(3)}`
      );
    }
  }

  const truth = byName.truth_true_wind;
  if (truth && nominal) {
    const diff = maxAbsL1(truth.samples, nominal.samples);
    if (!(diff > TRAJ_DIFF_M)) {
      failures.push(
        `${controller} mekf_nominal: trajectory delta ${diff.toFixed(4)} m <= ${TRAJ_DIFF_M} m`
      );
    }
    if (!(nominal.max_pos_err < MAX_POS_ERR_M)) {
      failures.push(
        `${controller} mekf_nominal: max_pos_err ${nominal.max_pos_err.toFixed(3)} m >= ${MAX_POS_ERR_M} m`
      );
    }
  } else if (!truth || !nominal) {
    failures.push(`${controller}: missing truth_true_wind or mekf_nominal for trajectory check`);
  }
}

console.log("");
printTable(rows);

if (failures.length > 0) {
  console.error(`\n${failures.length} assertion(s) failed`);
  for (const failure of failures) console.error(`  ${failure}`);
  process.exit(1);
}
console.log(`\n${rows.length}/18 flights finite; dropout, residual, and mekf trajectory checks passed`);
