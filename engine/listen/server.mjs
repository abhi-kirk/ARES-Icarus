// One flight at a time. A POST carries a case. The stream binary writes one
// sample per line until the landing ends, the caller hangs up, or the next
// case replaces this one. GET /health does not start a flight.
// Start, finish, and engine warnings go to this process's output. Fly keeps that.

import { spawn } from "node:child_process";
import { createServer } from "node:http";
import { timingSafeEqual } from "node:crypto";
import { caseFromRequest } from "./case.mjs";
import { sampleFromLine, summarize } from "./outcome.mjs";

const port = Number(process.env.PORT || 8080);
const binary = process.env.ICARUS_STREAM || "/app/IcarusStream";
const token = process.env.FLIGHT_TOKEN || "";
const maxBody = 64_000;
const killAfterMs = 400;
const flightCapMs = 130_000;

let active = null;

function stopActive() {
  const child = active;
  if (!child || child.exitCode !== null) return;
  child.kill("SIGTERM");
  setTimeout(() => {
    if (child.exitCode === null) child.kill("SIGKILL");
  }, killAfterMs);
}

function sendJson(res, status, error) {
  const body = JSON.stringify({ error });
  res.writeHead(status, { "content-type": "application/json", "cache-control": "no-store" });
  res.end(body);
}

function bearerOk(header) {
  if (!token) return false;
  const prefix = "Bearer ";
  if (!header || !header.startsWith(prefix)) return false;
  const got = Buffer.from(header.slice(prefix.length));
  const expect = Buffer.from(token);
  if (got.length !== expect.length) return false;
  return timingSafeEqual(got, expect);
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    let size = 0;
    req.on("data", (chunk) => {
      size += chunk.length;
      if (size > maxBody) {
        reject(new Error("case is too large"));
        req.destroy();
        return;
      }
      chunks.push(chunk);
    });
    req.on("end", () => resolve(Buffer.concat(chunks).toString("utf8")));
    req.on("error", reject);
  });
}

function note(value) {
  const text = typeof value === "string" || typeof value === "number" ? String(value) : "?";
  return text.replace(/[\r\n]/g, " ").slice(0, 40);
}

const FLIGHT_ID = /^[0-9a-f]{8}-[0-9a-f]{4}-[1-8][0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$/i;

function flightIdOf(req) {
  const raw = req.headers["x-icarus-flight"];
  return typeof raw === "string" && FLIGHT_ID.test(raw) ? raw : "";
}

async function reportRun(flightId, run) {
  if (!flightId) return false;
  const base = process.env.SUPABASE_URL || "";
  const publishable = process.env.SUPABASE_PUBLISHABLE_KEY || "";
  const key = process.env.SUPABASE_FEEDBACK_KEY || "";
  if (!base || !publishable || !key) return false;
  let endpoint;
  try {
    endpoint = new URL(base);
  } catch {
    return false;
  }
  if (endpoint.protocol !== "https:") return false;
  endpoint.pathname = "/rest/v1/icarus_flight_run";
  endpoint.search = "";
  endpoint.hash = "";
  try {
    const response = await fetch(endpoint, {
      method: "POST",
      headers: {
        apikey: publishable,
        authorization: `Bearer ${key}`,
        "content-type": "application/json",
        prefer: "return=minimal",
      },
      body: JSON.stringify({ flight_id: flightId, ...run }),
      signal: AbortSignal.timeout(4000),
    });
    return response.ok;
  } catch {
    return false;
  }
}

function fly(req, res, flight) {
  stopActive();
  const child = spawn(binary, [], { stdio: ["pipe", "pipe", "pipe"] });
  active = child;
  const sim = flight?.simulation ?? {};
  const began = Date.now();
  const flightId = flightIdOf(req);
  let lastSample = null;
  let groundSample = null;
  let sampleCarry = "";
  console.log(
    `flight start controller=${note(sim.controller)} gravity=${note(sim.gravity)} height=${note(sim.initial_z_pos)} fuel=${note(sim.initial_fuel)}`,
  );
  if (!child.stdin || !child.stdout || !child.stderr) {
    child.kill("SIGTERM");
    console.error("flight end code=none samples=false reason=spawn");
    sendJson(res, 503, "The flight program did not start.");
    return;
  }

  child.stdin.write(JSON.stringify(flight));
  child.stdin.end();

  let started = false;
  let stderr = "";
  let errCarry = "";
  const cap = setTimeout(() => {
    if (child.exitCode === null) child.kill("SIGKILL");
  }, flightCapMs);

  function takeEngine(text) {
    if (stderr.length < 4000) stderr += text.slice(0, 4000 - stderr.length);
    errCarry += text;
    let nl;
    while ((nl = errCarry.indexOf("\n")) >= 0) {
      const line = errCarry.slice(0, nl).trim();
      errCarry = errCarry.slice(nl + 1);
      if (line) console.error(`engine ${line}`);
    }
  }

  child.stderr.on("data", (chunk) => takeEngine(chunk.toString("utf8")));

  const finish = () => {
    clearTimeout(cap);
    if (active === child) active = null;
    if (!res.writableEnded) res.end();
  };

  req.on("close", () => {
    if (!res.writableEnded && child.exitCode === null) child.kill("SIGTERM");
  });

  function takeSample(line) {
    const sample = sampleFromLine(line);
    if (!sample) return;
    lastSample = sample;
    if (!groundSample && sample.z <= 0.5) groundSample = sample;
  }

  child.stdout.on("data", (chunk) => {
    const text = chunk.toString("utf8");
    sampleCarry += text;
    let nl;
    while ((nl = sampleCarry.indexOf("\n")) >= 0) {
      const line = sampleCarry.slice(0, nl);
      sampleCarry = sampleCarry.slice(nl + 1);
      takeSample(line);
    }
    if (!started) {
      started = true;
      res.writeHead(200, {
        "content-type": "application/x-ndjson",
        "cache-control": "no-store",
      });
    }
    res.write(chunk);
  });

  child.on("error", () => {
    clearTimeout(cap);
    if (!started) sendJson(res, 503, "The flight program did not start.");
    else finish();
  });

  child.on("close", (code, signal) => {
    clearTimeout(cap);
    if (sampleCarry.trim()) takeSample(sampleCarry);
    if (errCarry.trim()) console.error(`engine ${errCarry.trim()}`);
    const wall = Date.now() - began;
    const end = summarize(lastSample, groundSample);
    console.log(`flight end code=${code ?? "none"} signal=${signal ?? ""} samples=${started} ms=${wall}`);
    if (active === child) active = null;
    const run = {
      exit_code: typeof code === "number" ? code : null,
      signal: signal ? String(signal).slice(0, 16) : null,
      samples: started,
      wall_ms: wall,
      ...end,
    };
    void reportRun(flightId, run).then((stored) => {
      console.log(`flight record ${stored ? "stored" : "missed"}`);
    });
    if (!started) {
      const detail = stderr.trim() || "The flight stopped before the first sample.";
      sendJson(res, code === 0 ? 200 : 422, detail);
      return;
    }
    finish();
  });
}

const server = createServer((req, res) => {
  const url = new URL(req.url || "/", "http://localhost");
  if (req.method === "GET" && url.pathname === "/health") {
    const body = JSON.stringify({ ok: true });
    res.writeHead(200, { "content-type": "application/json", "cache-control": "no-store" });
    res.end(body);
    return;
  }
  if (req.method !== "POST" || url.pathname !== "/flight") {
    sendJson(res, 404, "Not found.");
    return;
  }
  if (!token) {
    sendJson(res, 503, "The flight program is not open.");
    return;
  }
  if (!bearerOk(req.headers.authorization)) {
    sendJson(res, 401, "Unauthorized.");
    return;
  }

  readBody(req)
    .then((text) => {
      let body;
      try {
        body = JSON.parse(text);
      } catch {
        sendJson(res, 400, "The case is not JSON.");
        return;
      }
      fly(req, res, caseFromRequest(body));
    })
    .catch(() => {
      if (!res.writableEnded) sendJson(res, 400, "The case could not be read.");
    });
});

server.listen(port, "0.0.0.0", () => {
  console.log(`flight machine listening on ${port}`);
});
