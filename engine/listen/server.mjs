// A POST carries a case. The machine runs a small pool of engines. A landing
// that arrives while the pool is full waits in line, and the page is told it
// is waiting. A caller that hangs up leaves the line, or stops only its own
// engine. GET /health does not start a flight.
// Start, finish, waits, and engine warnings go to this process's output.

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
const poolSize = Math.max(1, Number(process.env.ICARUS_POOL || 2));
const queueLimit = Math.max(0, Number(process.env.ICARUS_QUEUE || 20));
const queueWaitMs = Math.max(1_000, Number(process.env.ICARUS_QUEUE_MS || 60_000));

let running = 0;
const waiting = [];

function sendJson(res, status, error) {
  const body = JSON.stringify({ error });
  res.writeHead(status, { "content-type": "application/json", "cache-control": "no-store" });
  res.end(body);
}

function sendStatus(res, status) {
  if (!res.headersSent) {
    res.writeHead(200, {
      "content-type": "application/x-ndjson",
      "cache-control": "no-store",
    });
  }
  if (!res.writableEnded) res.write(`{"status":"${status}"}\n`);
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

function stopChild(child) {
  if (!child || child.exitCode !== null) return;
  child.kill("SIGTERM");
  setTimeout(() => {
    if (child.exitCode === null) child.kill("SIGKILL");
  }, killAfterMs);
}

function pump() {
  while (running < poolSize && waiting.length > 0) {
    const next = waiting.shift();
    clearTimeout(next.timer);
    if (next.gone || next.res.writableEnded || next.res.destroyed) {
      console.log(`flight queue skip gone=${Boolean(next.gone)} ended=${next.res.writableEnded} destroyed=${next.res.destroyed}`);
      continue;
    }
    startFlight(next.req, next.res, next.flight, next.queuedAt);
  }
}

function leaveQueue(item, reason) {
  const index = waiting.indexOf(item);
  if (index < 0) return;
  waiting.splice(index, 1);
  item.gone = true;
  clearTimeout(item.timer);
  console.log(`flight queue left reason=${reason} queued=${waiting.length} running=${running}`);
  if (reason === "timeout" && !item.res.writableEnded) {
    sendStatus(item.res, "busy");
    item.res.end();
  }
}

function accept(req, res, flight) {
  const sim = flight?.simulation ?? {};
  if (running < poolSize) {
    startFlight(req, res, flight, Date.now());
    return;
  }
  if (waiting.length >= queueLimit) {
    console.log(`flight refused queued=${waiting.length} running=${running}`);
    sendJson(res, 429, "The burn is busy. Try again in a little while.");
    return;
  }
  const item = { req, res, flight, queuedAt: Date.now(), timer: null, gone: false };
  item.timer = setTimeout(() => leaveQueue(item, "timeout"), queueWaitMs);
  waiting.push(item);
  console.log(
    `flight wait controller=${note(sim.controller)} gravity=${note(sim.gravity)} queued=${waiting.length} running=${running}`,
  );
  sendStatus(res, "waiting");
  req.on("close", () => leaveQueue(item, "hangup"));
}

function startFlight(req, res, flight, queuedAt) {
  running += 1;
  const child = spawn(binary, [], { stdio: ["pipe", "pipe", "pipe"] });
  const sim = flight?.simulation ?? {};
  const began = Date.now();
  const flightId = flightIdOf(req);
  let lastSample = null;
  let groundSample = null;
  let sampleCarry = "";
  console.log(
    `flight start controller=${note(sim.controller)} gravity=${note(sim.gravity)} height=${note(sim.initial_z_pos)} fuel=${note(sim.initial_fuel)} running=${running} queued=${waiting.length} wait_ms=${began - queuedAt}`,
  );
  if (!child.stdin || !child.stdout || !child.stderr) {
    child.kill("SIGTERM");
    console.error("flight end code=none samples=false reason=spawn");
    running -= 1;
    if (!res.headersSent) sendJson(res, 503, "The flight program did not start.");
    else {
      sendStatus(res, "failed");
      res.end();
    }
    pump();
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
    if (!res.writableEnded) res.end();
  };

  req.on("close", () => {
    if (!res.writableEnded && child.exitCode === null) stopChild(child);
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
      sendStatus(res, "running");
    }
    if (!res.writableEnded) res.write(chunk);
  });

  child.on("error", () => {
    clearTimeout(cap);
    if (!started) {
      if (!res.headersSent) sendJson(res, 503, "The flight program did not start.");
      else {
        sendStatus(res, "failed");
        res.end();
      }
    } else finish();
  });

  let closed = false;
  child.on("close", (code, signal) => {
    if (closed) return;
    closed = true;
    clearTimeout(cap);
    if (sampleCarry.trim()) takeSample(sampleCarry);
    if (errCarry.trim()) console.error(`engine ${errCarry.trim()}`);
    const wall = Date.now() - began;
    const end = summarize(lastSample, groundSample);
    running = Math.max(0, running - 1);
    console.log(
      `flight end code=${code ?? "none"} signal=${signal ?? ""} samples=${started} ms=${wall} running=${running} queued=${waiting.length}`,
    );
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
    pump();
    if (!started) {
      const detail = stderr.trim() || "The flight stopped before the first sample.";
      if (!res.headersSent) sendJson(res, code === 0 ? 200 : 422, detail);
      else if (!res.writableEnded) {
        sendStatus(res, "failed");
        res.end();
      }
      return;
    }
    finish();
  });
}

const server = createServer((req, res) => {
  const url = new URL(req.url || "/", "http://localhost");
  if (req.method === "GET" && url.pathname === "/health") {
    const body = JSON.stringify({ ok: true, running, queued: waiting.length, pool: poolSize, queue: queueLimit });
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
      accept(req, res, caseFromRequest(body));
    })
    .catch(() => {
      if (!res.writableEnded) sendJson(res, 400, "The case could not be read.");
    });
});

server.listen(port, "0.0.0.0", () => {
  console.log(`flight machine listening on ${port} pool=${poolSize} queue=${queueLimit}`);
});
