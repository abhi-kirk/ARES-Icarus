// One IcarusStream flight: case JSON on stdin, newline-delimited samples on
// stdout, stderr kept, and an optional timeout. Scores and landing gates stay
// in the caller.

import { spawn } from "node:child_process";

function emptyParsed() {
  return { samples: [], last: null, parseError: null, parseIndex: null };
}

function parseLines(lines, mode) {
  if (lines.length === 0) return emptyParsed();
  if (mode === "last") {
    try {
      const last = JSON.parse(lines[lines.length - 1]);
      return { samples: [last], last, parseError: null, parseIndex: lines.length - 1 };
    } catch (err) {
      return {
        samples: [],
        last: null,
        parseError: err,
        parseIndex: lines.length > 0 ? lines.length - 1 : 0,
      };
    }
  }

  const samples = [];
  for (let i = 0; i < lines.length; i += 1) {
    try {
      samples.push(JSON.parse(lines[i]));
    } catch (err) {
      return { samples: [], last: null, parseError: err, parseIndex: i };
    }
  }
  const last = samples.length > 0 ? samples[samples.length - 1] : null;
  return { samples, last, parseError: null, parseIndex: null };
}

export function runStream({
  binary,
  cwd,
  stdin,
  timeoutMs = 0,
  sigkillAfterMs = 0,
  captureSpawnError = false,
  parse = "all",
}) {
  return new Promise((resolve) => {
    const started = Date.now();
    const child = spawn(binary, [], {
      cwd,
      stdio: ["pipe", "pipe", "pipe"],
    });

    let stdout = "";
    let stderr = "";
    let timedOut = false;
    let settled = false;
    let timer = null;
    let killTimer = null;

    child.stdout.setEncoding("utf8");
    child.stderr.setEncoding("utf8");
    child.stdout.on("data", (chunk) => {
      stdout += chunk;
    });
    child.stderr.on("data", (chunk) => {
      stderr += chunk;
    });

    if (timeoutMs > 0) {
      timer = setTimeout(() => {
        timedOut = true;
        child.kill("SIGTERM");
        if (sigkillAfterMs > 0) {
          killTimer = setTimeout(() => {
            if (!settled) child.kill("SIGKILL");
          }, sigkillAfterMs);
        }
      }, timeoutMs);
    }

    const deliver = ({ code, spawnError, skipParse }) => {
      if (settled) return;
      settled = true;
      if (timer) clearTimeout(timer);
      if (killTimer) clearTimeout(killTimer);
      const wallMs = Date.now() - started;
      const lines = skipParse
        ? []
        : stdout.trim().split("\n").filter((line) => line.length > 0);
      const parsed = skipParse ? emptyParsed() : parseLines(lines, parse);
      resolve({
        code: code ?? null,
        timedOut,
        stderr,
        lines,
        wallMs,
        spawnError: spawnError ?? null,
        ...parsed,
      });
    };

    if (captureSpawnError) {
      child.on("error", (err) => {
        deliver({ code: null, spawnError: err, skipParse: true });
      });
    }

    child.on("close", (code) => {
      deliver({ code, spawnError: null, skipParse: false });
    });

    child.stdin.write(stdin);
    child.stdin.end();
  });
}
