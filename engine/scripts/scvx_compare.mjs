#!/usr/bin/env node
// One Moon hop, flown by the tracking planner and by the fuel planner.
// Usage: node scripts/scvx_compare.mjs

import { readFileSync } from "node:fs";
import { runStream } from "./lib/stream_runner.mjs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const binary = join(root, "build", "IcarusStream");
const base = JSON.parse(readFileSync(join(root, "config.json"), "utf8"));

const divert = {
  glide_cone_deg: 20,
  pointing_cone_deg: 25,
  thrust_max: 18000,
  thrust_min: 7200,
  initial_z_pos: 280,
  initial_z_velocity: -23.5,
  initial_x_velocity: 0,
  initial_y_velocity: 0,
  initial_x_pos: 70,
  initial_y_pos: -40,
  wind_x_velocity: 0,
  wind_y_velocity: 0,
  gust_magnitude: 0,
  drag_scale: 0,
  initial_fuel: 80,
  initial_pad_x_velocity: 0,
  initial_pad_y_velocity: 0,
};

function run(controller) {
  const next = structuredClone(base);
  next.simulation.use_rerun = false;
  next.simulation.rerun_spawn_viewer = false;
  next.simulation.rerun_save_rrd = false;
  Object.assign(next.simulation, divert);
  next.simulation.controller = controller;

  return runStream({
    binary,
    cwd: root,
    stdin: JSON.stringify(next),
    timeoutMs: 240_000,
    parse: "last",
  }).then((stream) => {
    if (stream.parseError) {
      return { controller, ok: false, detail: String(stream.parseError), stderr: stream.stderr };
    }
    const last = stream.last;
    const miss = Math.hypot(last.x - last.padX, last.y - last.padY);
    const fuelUsed = 80 - last.fuel;
    return {
      controller,
      code: stream.code,
      z: last.z,
      vz: last.vz,
      miss,
      fuelLeft: last.fuel,
      fuelUsed,
      t: last.t,
      stderr: stream.stderr,
    };
  });
}

const only = process.argv[2];
const mpc = only === "scvx" ? null : await run("mpc");
const scvx = only === "mpc" ? null : await run("scvx");

function line(row) {
  if (row.z === undefined) return `${row.controller} failed ${row.detail}`;
  return [
    row.controller,
    `z=${row.z.toFixed(2)}`,
    `vz=${row.vz.toFixed(2)}`,
    `miss=${row.miss.toFixed(1)}`,
    `fuel_used=${row.fuelUsed.toFixed(1)}`,
    `fuel_left=${row.fuelLeft.toFixed(1)}`,
    `t=${row.t.toFixed(1)}`,
  ].join("  ");
}

if (mpc) console.log(line(mpc));
if (scvx) console.log(line(scvx));
if (scvx && scvx.stderr) {
  const notes = scvx.stderr.trim().split("\n").filter((s) => s.startsWith("scvx ") || s.startsWith("qp "));
  for (const note of notes) console.log(note);
}
