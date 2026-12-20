#!/usr/bin/env node
// Headless mid-burn fault sweep against IcarusStream.
// Usage: node scripts/fault_regress.mjs [path/to/IcarusStream]

import { spawn } from "node:child_process";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const binary = process.argv[2] || join(root, "build", "IcarusStream");
const base = JSON.parse(readFileSync(join(root, "config.json"), "utf8"));

const TIMEOUT_MS = 120_000;
const FAULT_DIFF_M = 0.1;
const MPC_REPEAT_M = 0.05;
const EXACT_REPEAT_M = 1e-6;
const GROUND_M = 0.5;
const HARD_VZ = 2;
const MISS_M = 25;

const CONTROLLERS = ["pid", "mpc", "scvx"];
const FAULTS = [
  { fault: "none", fault_time: 0.0, fault_severity: 0.0 },
  { fault: "thrust_drop", fault_time: 4.0, fault_severity: 0.4 },
  { fault: "gimbal_stuck", fault_time: 4.0, fault_severity: 0.5 },
  { fault: "gimbal_rate", fault_time: 4.0, fault_severity: 0.9 },
  { fault: "cg_shift", fault_time: 4.0, fault_severity: 0.5 },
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
];

function cloneCase(controller, fault) {
  const next = structuredClone(base);
  next.simulation.use_rerun = false;
  next.simulation.rerun_spawn_viewer = false;
  next.simulation.rerun_save_rrd = false;
  next.simulation.controller = controller;
  next.simulation.fault_type = fault.fault;
  next.simulation.fault_time = fault.fault_time;
  next.simulation.fault_severity = fault.fault_severity;
  return next;
}

function runFlight(controller, fault) {
  return new Promise((resolve) => {
    const started = Date.now();
    const caseJson = JSON.stringify(cloneCase(controller, fault));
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

function summarize(controller, fault, run) {
  const last = run.samples[run.samples.length - 1];
  const { touch, miss } = classify(last);
  let max_q_pa = 0;
  let max_q_alpha = 0;
  let max_g_axial = 0;
  let max_g_lateral = 0;
  for (const sample of run.samples) {
    if (sample.qPa > max_q_pa) max_q_pa = sample.qPa;
    if (sample.qAlpha > max_q_alpha) max_q_alpha = sample.qAlpha;
    if (sample.gAxial > max_g_axial) max_g_axial = sample.gAxial;
    if (sample.gLateral > max_g_lateral) max_g_lateral = sample.gLateral;
  }
  return {
    controller,
    fault: fault.fault,
    severity: fault.fault_severity,
    touch,
    miss_m: miss,
    end_vz: last.vz,
    end_fuel_kg: last.fuel,
    max_q_pa,
    max_q_alpha,
    max_g_axial,
    max_g_lateral,
    gimbal_travel_rad: last.gimbalTravel,
    wall_ms: run.wall_ms,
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
    pad("fault", 13),
    pad("severity", 10),
    pad("touch", 7),
    pad("miss_m", 8),
    pad("end_vz", 8),
    pad("end_fuel_kg", 12),
    pad("max_q_pa", 10),
    pad("max_q_alpha", 12),
    pad("max_g_axial", 12),
    pad("max_g_lateral", 14),
    pad("gimbal_travel_rad", 18),
    pad("wall_ms", 8),
  ].join(" ");
  console.log(header);
  for (const row of rows) {
    console.log(
      [
        pad(row.controller, 12),
        pad(row.fault, 13),
        fmt(row.severity, 2, 10),
        pad(row.touch, 7),
        fmt(row.miss_m, 3, 8),
        fmt(row.end_vz, 3, 8),
        fmt(row.end_fuel_kg, 2, 12),
        fmt(row.max_q_pa, 1, 10),
        fmt(row.max_q_alpha, 1, 12),
        fmt(row.max_g_axial, 3, 12),
        fmt(row.max_g_lateral, 3, 14),
        fmt(row.gimbal_travel_rad, 4, 18),
        pad(row.wall_ms, 8),
      ].join(" ")
    );
  }
}

const rows = [];
const failures = [];

for (const controller of CONTROLLERS) {
  let baseline = null;
  for (const fault of FAULTS) {
    process.stderr.write(`running ${controller} ${fault.fault}... `);
    const run = await runFlight(controller, fault);
    if (!run.ok) {
      process.stderr.write(`FAIL (${run.detail})\n`);
      failures.push(`${controller} ${fault.fault}: ${run.detail}`);
      continue;
    }
    const bad = finiteTelemetry(run.samples);
    if (bad) {
      process.stderr.write(`FAIL (non-finite telemetry: ${bad})\n`);
      failures.push(`${controller} ${fault.fault}: non-finite telemetry (${bad})`);
      continue;
    }
    const row = summarize(controller, fault, run);
    rows.push(row);
    process.stderr.write(`ok (${row.touch}, miss=${row.miss_m.toFixed(2)} m, ${row.wall_ms} ms)\n`);

    if (fault.fault === "none") {
      baseline = run.samples;
      process.stderr.write(`running ${controller} none (repeat)... `);
      const repeat = await runFlight(controller, fault);
      if (!repeat.ok) {
        process.stderr.write(`FAIL (${repeat.detail})\n`);
        failures.push(`${controller} none repeat: ${repeat.detail}`);
        continue;
      }
      const repeatBad = finiteTelemetry(repeat.samples);
      if (repeatBad) {
        process.stderr.write(`FAIL (non-finite telemetry: ${repeatBad})\n`);
        failures.push(`${controller} none repeat: non-finite telemetry (${repeatBad})`);
        continue;
      }
      const drift = maxAbsL1(baseline, repeat.samples);
      const limit = controller === "mpc" ? MPC_REPEAT_M : EXACT_REPEAT_M;
      if (!(drift < limit)) {
        process.stderr.write(`FAIL (repeat drift ${drift.toFixed(6)} m >= ${limit} m)\n`);
        failures.push(
          `${controller} none: baseline drifted ${drift.toFixed(6)} m (limit ${limit} m)`
        );
      } else {
        process.stderr.write(`ok (repeat drift ${drift.toFixed(6)} m)\n`);
      }
      continue;
    }

    if (!baseline) {
      failures.push(`${controller} ${fault.fault}: missing none baseline`);
      continue;
    }
    const diff = maxAbsL1(baseline, run.samples);
    if (!(diff > FAULT_DIFF_M)) {
      failures.push(
        `${controller} ${fault.fault}: trajectory delta ${diff.toFixed(4)} m <= ${FAULT_DIFF_M} m`
      );
    }
  }
}

console.log("");
printTable(rows);

if (failures.length > 0) {
  console.error(`\n${failures.length} assertion(s) failed`);
  for (const failure of failures) console.error(`  ${failure}`);
  process.exit(1);
}
console.log(`\n${rows.length}/${rows.length} flights finite; fault deltas and none repeats passed`);
