#!/usr/bin/env node
/**
 * Rocket Dynamics smoke sweep.
 *
 * Discovers every ready scene from sim/src/catalog.ts, then visits those
 * routes plus /, /simulator, /simulator/coast, /simulator/faults, /simulator/reuse, /lab, /lab/failures, /lab/systems, /lab/demrel, /lab/materials, and /lab/graph. Does not depend on a
 * Playwright install inside sim/package.json.
 */

import { spawn } from "node:child_process";
import { createRequire } from "node:module";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { pathToFileURL } from "node:url";

const SCRIPT_DIR = path.dirname(new URL(import.meta.url).pathname);
const SIM_DIR = path.resolve(SCRIPT_DIR, "..");
const REPO_DIR = path.resolve(SIM_DIR, "..");
const CATALOG_PATH = path.join(SIM_DIR, "src", "catalog.ts");
const DEFAULT_URL = "http://127.0.0.1:5174";
const PREVIEW_PORT = 4179;
const SCENE_TIMEOUT_MS = 15_000;
const DESKTOP = { width: 1440, height: 900 };
const MOBILE = { width: 390, height: 844 };
const CHROME_PATH = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome";
const EXTRA_PAGES = [
  { id: "home", chapter: "site", path: "/", kind: "home" },
  { id: "simulator", chapter: "site", path: "/simulator", kind: "simulator" },
  {
    id: "simulator-matrix",
    chapter: "site",
    path: "/simulator?preset=matrix&controller=mpc&fault_type=thrust_drop&fault_time=6&fault_severity=0.3",
    kind: "simulator",
  },
  { id: "coast", chapter: "site", path: "/simulator/coast", kind: "coast" },
  { id: "faults", chapter: "site", path: "/simulator/faults", kind: "faults" },
  { id: "reuse", chapter: "site", path: "/simulator/reuse", kind: "reuse" },
  { id: "lab", chapter: "site", path: "/lab", kind: "lab" },
  { id: "fleet", chapter: "site", path: "/lab/fleet", kind: "fleet" },
  { id: "atlas", chapter: "site", path: "/lab/failures", kind: "atlas" },
  { id: "systems", chapter: "site", path: "/lab/systems", kind: "systems" },
  { id: "demrel", chapter: "site", path: "/lab/demrel", kind: "demrel" },
  { id: "materials", chapter: "site", path: "/lab/materials", kind: "materials" },
  { id: "graph", chapter: "site", path: "/lab/graph", kind: "graph" },
];

function parseArgs(argv) {
  const opts = {
    url: DEFAULT_URL,
    mobileAll: false,
    desktopOnly: false,
    only: null,
    limit: null,
    json: path.join(REPO_DIR, ".cache", "smoke-dynamics-report.json"),
  };
  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    if (arg === "--url") opts.url = argv[++i];
    else if (arg === "--mobile-all") opts.mobileAll = true;
    else if (arg === "--desktop-only") opts.desktopOnly = true;
    else if (arg === "--only") opts.only = argv[++i];
    else if (arg === "--limit") opts.limit = Number(argv[++i]);
    else if (arg === "--json") opts.json = path.resolve(argv[++i]);
    else if (arg === "--help" || arg === "-h") opts.help = true;
    else throw new Error(`Unknown flag: ${arg}`);
  }
  if (opts.limit !== null && (!Number.isFinite(opts.limit) || opts.limit < 1)) {
    throw new Error("--limit must be a positive number");
  }
  return opts;
}

function usage() {
  return [
    "Usage: node sim/scripts/smoke_dynamics.mjs [flags]",
    "  --url http://127.0.0.1:5174",
    "  --only <chapter-slug>",
    "  --limit N",
    "  --desktop-only",
    "  --mobile-all",
    "  --json <out-path>",
  ].join("\n");
}

function parseCatalog(source) {
  const marker = "export const CHAPTERS";
  const start = source.indexOf(marker);
  if (start < 0) throw new Error(`Could not find CHAPTERS in ${CATALOG_PATH}`);
  const assign = source.indexOf("=", start);
  const arrayStart = source.indexOf("[", assign);
  if (arrayStart < 0) throw new Error("CHAPTERS array is missing");

  let depth = 0;
  let arrayEnd = -1;
  for (let i = arrayStart; i < source.length; i += 1) {
    const ch = source[i];
    if (ch === "[") depth += 1;
    else if (ch === "]") {
      depth -= 1;
      if (depth === 0) {
        arrayEnd = i;
        break;
      }
    }
  }
  if (arrayEnd < 0) throw new Error("CHAPTERS array is unterminated");
  const body = source.slice(arrayStart + 1, arrayEnd);

  const chapters = [];
  const chapterRe =
    /\{\s*id:\s*"([^"]+)"\s*,\s*slug:\s*"([^"]+)"\s*,\s*title:\s*"((?:\\.|[^"\\])*)"\s*,\s*part:\s*"([^"]+)"\s*,\s*scenes:\s*\[([\s\S]*?)\]\s*,?\s*\}/g;
  let chapterMatch;
  while ((chapterMatch = chapterRe.exec(body))) {
    const scenes = [];
    const sceneRe =
      /\{\s*slug:\s*"([^"]+)"\s*,\s*name:\s*"((?:\\.|[^"\\])*)"(?:\s*,\s*sceneId:\s*"([^"]+)")?\s*,\s*ready:\s*(true|false)\s*\}/g;
    let sceneMatch;
    while ((sceneMatch = sceneRe.exec(chapterMatch[5]))) {
      scenes.push({
        slug: sceneMatch[1],
        name: sceneMatch[2],
        sceneId: sceneMatch[3] || null,
        ready: sceneMatch[4] === "true",
      });
    }
    chapters.push({
      id: chapterMatch[1],
      slug: chapterMatch[2],
      title: chapterMatch[3],
      part: chapterMatch[4],
      scenes,
    });
  }
  if (chapters.length === 0) throw new Error("Parsed zero chapters from catalog.ts");
  return chapters;
}

function discoverScenes(chapters) {
  const scenes = [];
  for (const chapter of chapters) {
    for (const scene of chapter.scenes) {
      if (!scene.ready) continue;
      scenes.push({
        id: `${chapter.slug}/${scene.slug}`,
        chapter: chapter.slug,
        slug: scene.slug,
        name: scene.name,
        path: `/dynamics/${chapter.slug}/${scene.slug}`,
        kind: "scene",
      });
    }
  }
  return scenes;
}

function findPlaywrightModule() {
  const require = createRequire(import.meta.url);
  const tried = [];
  const candidates = [];

  for (const name of ["playwright", "playwright-core"]) {
    try {
      candidates.push(require.resolve(name));
    } catch {
      tried.push(name);
    }
  }

  const npxRoot = path.join(os.homedir(), ".npm", "_npx");
  if (fs.existsSync(npxRoot)) {
    for (const entry of fs.readdirSync(npxRoot)) {
      for (const name of ["playwright", "playwright-core"]) {
        const pkg = path.join(npxRoot, entry, "node_modules", name, "package.json");
        if (fs.existsSync(pkg)) candidates.push(path.dirname(pkg));
      }
    }
  }

  const extras = [
    path.join(SIM_DIR, "node_modules", "playwright"),
    path.join(REPO_DIR, "node_modules", "playwright"),
    "/opt/homebrew/lib/node_modules/playwright",
    "/usr/local/lib/node_modules/playwright",
  ];
  for (const dir of extras) {
    if (fs.existsSync(path.join(dir, "package.json"))) candidates.push(dir);
  }

  return { candidates: [...new Set(candidates)], tried };
}

async function loadPlaywright() {
  const { candidates } = findPlaywrightModule();
  const errors = [];
  for (const candidate of candidates) {
    try {
      const href = candidate.startsWith("/")
        ? pathToFileURL(path.join(candidate, "index.mjs")).href
        : candidate;
      const mod = await import(href);
      if (mod?.chromium) return { playwright: mod, from: candidate };
      if (mod?.default?.chromium) return { playwright: mod.default, from: candidate };
    } catch (err) {
      errors.push(`${candidate}: ${err.message}`);
    }
  }
  return { playwright: null, errors };
}

function chromeAvailable() {
  return fs.existsSync(CHROME_PATH);
}

async function launchBrowser(playwright) {
  const args = ["--ignore-gpu-blocklist", "--enable-webgl", "--use-gl=angle"];
  const attempts = [];
  if (chromeAvailable()) {
    attempts.push({ channel: "chrome", headless: true, args });
    attempts.push({ executablePath: CHROME_PATH, headless: true, args });
  }
  attempts.push({ headless: true, args });

  let lastError = null;
  for (const options of attempts) {
    try {
      return await playwright.chromium.launch(options);
    } catch (err) {
      lastError = err;
    }
  }
  throw lastError || new Error("Could not launch Chromium");
}

async function urlReachable(url) {
  try {
    const response = await fetch(url, { redirect: "manual" });
    return response.status > 0 && response.status < 500;
  } catch {
    return false;
  }
}

async function waitForUrl(url, timeoutMs) {
  const start = Date.now();
  while (Date.now() - start < timeoutMs) {
    if (await urlReachable(url)) return true;
    await new Promise((resolve) => setTimeout(resolve, 150));
  }
  return false;
}

function distReady() {
  return fs.existsSync(path.join(SIM_DIR, "dist", "index.html")) || fs.existsSync(path.join(SIM_DIR, "dist", "client", "index.html"));
}

async function ensureServer(requestedUrl) {
  if (await urlReachable(requestedUrl)) {
    return { url: requestedUrl, child: null, spawned: false };
  }

  if (!distReady()) {
    throw new Error(
      `Nothing is listening at ${requestedUrl}, and sim/dist is missing. Run \`cd sim && npm run dev\` or \`cd sim && npm run build\`.`,
    );
  }

  const previewUrl = `http://127.0.0.1:${PREVIEW_PORT}`;
  const child = spawn(
    "npm",
    ["run", "preview", "--", "--port", String(PREVIEW_PORT), "--host", "127.0.0.1", "--strictPort"],
    {
      cwd: SIM_DIR,
      stdio: ["ignore", "pipe", "pipe"],
      detached: false,
    },
  );
  let output = "";
  child.stdout.on("data", (chunk) => {
    output += chunk.toString();
  });
  child.stderr.on("data", (chunk) => {
    output += chunk.toString();
  });

  const ready = await waitForUrl(previewUrl, 20_000);
  if (!ready) {
    child.kill("SIGTERM");
    throw new Error(`vite preview did not start on ${previewUrl}.\n${output.trim()}`);
  }
  return { url: previewUrl, child, spawned: true };
}

function stopChild(child) {
  if (!child || child.killed) return;
  try {
    child.kill("SIGTERM");
  } catch {
    // The preview process may already have exited.
  }
}

function isKnownBeaconError(text, locationUrl) {
  const haystack = `${text || ""} ${locationUrl || ""}`;
  return haystack.includes("cloudflareinsights.com");
}

function withTimeout(promise, ms, label) {
  let timer;
  const timeout = new Promise((_, reject) => {
    timer = setTimeout(() => reject(new Error(`${label} timed out after ${ms} ms`)), ms);
  });
  return Promise.race([promise, timeout]).finally(() => clearTimeout(timer));
}

async function inspectPage(page, target, viewport) {
  return page.evaluate(
    ({ kind, expectedPath, innerWidth }) => {
      const failures = [];
      const fallback = document.querySelector(".stage-fallback");
      const fallbackText = fallback?.textContent?.trim() || "";
      if (fallbackText === "Loading") failures.push('page still shows fallback "Loading"');

      const h1 = document.querySelector("h1")?.textContent?.trim() || "";
      const title = document.title?.trim() || "";
      if (kind === "scene" || kind === "home") {
        if (!h1) failures.push("H1 is empty");
        else if (h1 === "Loading") failures.push('H1 is the fallback "Loading"');
      } else if (!h1 && !title) {
        failures.push("H1 and document title are both empty");
      } else if (h1 === "Loading" || title === "Loading") {
        failures.push('H1 / title is the fallback "Loading"');
      }
      if (!title) failures.push("document title is empty");

      const path = window.location.pathname.replace(/\/$/, "") || "/";
      const want = (expectedPath.indexOf("?") >= 0 ? expectedPath.slice(0, expectedPath.indexOf("?")) : expectedPath).replace(/\/$/, "") || "/";
      if (path !== want) failures.push(`landed on ${path}, expected ${want}`);
      if (expectedPath.indexOf("?") >= 0) {
        const wantSearch = expectedPath.slice(expectedPath.indexOf("?"));
        if (window.location.search !== wantSearch) {
          failures.push(`landed on search ${window.location.search || "(none)"}, expected ${wantSearch}`);
        }
      }

      const chartCanvases = [...document.querySelectorAll(".chart canvas")].map((canvas) => {
        const box = canvas.getBoundingClientRect();
        return { width: box.width, height: box.height };
      });
      const needsChart = kind === "scene" || kind === "simulator";
      if (kind === "atlas") {
        const charts = [...document.querySelectorAll(".atlas-chart canvas")];
        const empty = document.querySelector(".atlas-empty");
        if (charts.length === 0 && !empty) failures.push("failure atlas has neither charts nor an empty state");
        if (!empty && !document.querySelector(".atlas-chart svg, svg[aria-label='Zoomable failure sunburst']")) {
          failures.push("failure atlas sunburst svg is missing");
        }
        for (const canvas of charts) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`atlas chart canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }
      if (kind === "systems") {
        const charts = [...document.querySelectorAll(".ft-chart canvas")];
        if (!document.querySelector(".ft-tree")) failures.push("fault tree hierarchy is missing");
        if (!document.querySelector(".ft-tree svg")) failures.push("fault tree svg is missing");
        if (!document.querySelector(".ft-table")) failures.push("minimal cut set table is missing");
        if (charts.length < 2) failures.push(`fault tree expected 2 charts, found ${charts.length}`);
        for (const canvas of charts) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`fault tree chart canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }
      if (kind === "demrel") {
        const charts = [...document.querySelectorAll(".dr-chart canvas")];
        if (!document.querySelector(".dr-qual")) failures.push("qualification readiness matrix is missing");
        if (!document.querySelector(".dr-table")) failures.push("program flight table is missing");
        if (charts.length < 3) failures.push(`demrel expected 3 charts, found ${charts.length}`);
        for (const canvas of charts) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`demrel chart canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }
      if (kind === "materials") {
        const charts = [...document.querySelectorAll(".mat-chart canvas")];
        if (!document.querySelector(".mat-inspect")) failures.push("material inspector is missing");
        if (!document.querySelector(".mat-qual")) failures.push("qualification standards table is missing");
        if (charts.length < 2) failures.push(`materials expected 2 charts, found ${charts.length}`);
        for (const canvas of charts) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`materials chart canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }
      if (kind === "fleet") {
        const charts = [...document.querySelectorAll(".chart canvas")];
        if (charts.length < 3) failures.push(`fleet health expected 3 charts, found ${charts.length}`);
        for (const canvas of charts) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`fleet health chart canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }
      if (kind === "graph") {
        const charts = [...document.querySelectorAll(".rpl-sigma-container canvas")];
        if (!document.querySelector(".rpl-inspect")) failures.push("RPL inspector is missing");
        if (!document.querySelector(".rpl-table")) failures.push("RPL risk hub table is missing");
        if (charts.length < 1) failures.push(`RPL graph expected 1 canvas, found ${charts.length}`);
        for (const canvas of charts) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`RPL graph canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }
      if (kind === "lab") {
        const tabs = [...document.querySelectorAll(".lab-tab")].map((node) => (node.textContent || "").trim());
        if (tabs.length < 4) failures.push(`lab tab bar is missing, found ${tabs.length} tabs`);
        const labCharts = [...document.querySelectorAll(".lab-chart canvas")];
        const empty = document.querySelector(".lab-empty");
        if (labCharts.length === 0 && !empty) failures.push("lab page has neither charts nor an empty state");
        for (const canvas of labCharts) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`lab chart canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }
      if (kind === "faults") {
        const heat = [...document.querySelectorAll(".fm-grid .chart canvas")];
        const empty = document.querySelector(".fm-empty");
        if (heat.length === 0 && !empty) failures.push("fault matrix has neither heatmap charts nor an empty state");
        for (const canvas of heat) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`fault heatmap canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }
      if (kind === "reuse") {
        const charts = [...document.querySelectorAll(".reuse-chart .chart canvas")];
        if (charts.length < 3) failures.push(`reuse explorer expected 3 charts, found ${charts.length}`);
        for (const canvas of charts) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 80 && box.height > 60)) {
            failures.push(`reuse chart canvas too small: ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
        if (!document.querySelector(".reuse-table")) failures.push("reuse explorer comparison table is missing");
      }
      if (needsChart) {
        const ok = chartCanvases.some((box) => box.width > 100 && box.height > 80);
        if (!ok) {
          failures.push(
            chartCanvases.length === 0
              ? "no ECharts canvas found"
              : `ECharts canvas too small: ${chartCanvases
                  .map((box) => `${Math.round(box.width)}x${Math.round(box.height)}`)
                  .join(", ")}`,
          );
        }
      }

      const stageSelector =
        kind === "scene" ? ".picture canvas" : kind === "home" ? ".landing-stage canvas" : "canvas";
      const stageCanvases = [...document.querySelectorAll(stageSelector)].filter(
        (canvas) => !canvas.closest(".chart"),
      );
      if (kind === "home") {
        if (stageCanvases.length === 0) failures.push("landing canvas is missing");
      } else if (kind !== "lab" && kind !== "faults" && kind !== "reuse" && kind !== "atlas" && kind !== "systems" && kind !== "demrel" && kind !== "materials" && kind !== "graph") {
        if (stageCanvases.length === 0) failures.push("3D stage canvas is missing");
        for (const canvas of stageCanvases) {
          const box = canvas.getBoundingClientRect();
          if (!(box.width > 0 && box.height > 0)) {
            failures.push(`3D stage canvas has empty box ${Math.round(box.width)}x${Math.round(box.height)}`);
          }
        }
      }

      if (window.__smokeWebglLost) failures.push("webglcontextlost fired");

      const hud = document.querySelector(".stage-hud");
      const hudPills = [];
      if (hud) {
        const pills = [...hud.querySelectorAll(".scene-tag")];
        if (pills.length === 0) failures.push(".stage-hud is present but has no pills");
        for (const pill of pills) {
          const box = pill.getBoundingClientRect();
          hudPills.push({
            text: pill.textContent?.trim() || "",
            left: box.left,
            right: box.right,
            width: box.width,
            height: box.height,
          });
          if (!(box.width > 0 && box.height > 0)) {
            failures.push(`HUD pill "${pill.textContent?.trim() || ""}" has an empty box`);
          }
          if (box.left < -1 || box.right > innerWidth + 1) {
            failures.push(
              `HUD pill "${pill.textContent?.trim() || ""}" clips horizontally (${Math.round(box.left)}..${Math.round(box.right)} vs ${innerWidth})`,
            );
          }
        }
      }

      const scrollWidth = document.documentElement.scrollWidth;
      return {
        h1,
        title,
        path,
        chartCanvases,
        stageCount: stageCanvases.length,
        hudPresent: Boolean(hud),
        hudPills,
        scrollWidth,
        innerWidth: window.innerWidth,
        failures,
      };
    },
    { kind: target.kind, expectedPath: target.path, innerWidth: viewport.width },
  );
}

async function visitTarget(browser, baseUrl, target, viewport, mobile) {
  const context = await browser.newContext({
    viewport,
    deviceScaleFactor: 1,
  });
  const page = await context.newPage();
  const consoleErrors = [];
  const pageErrors = [];

  await page.addInitScript(() => {
    window.__smokeWebglLost = false;
    window.addEventListener(
      "webglcontextlost",
      () => {
        window.__smokeWebglLost = true;
      },
      true,
    );
  });

  page.on("pageerror", (err) => {
    pageErrors.push(err.message || String(err));
  });
  page.on("console", (msg) => {
    if (msg.type() !== "error") return;
    const text = msg.text();
    const locationUrl = msg.location()?.url || "";
    if (isKnownBeaconError(text, locationUrl)) return;
    consoleErrors.push(locationUrl ? `${text} (${locationUrl})` : text);
  });

  const started = Date.now();
  const failures = [];
  let snapshot = null;

  try {
    await withTimeout(
      (async () => {
        const response = await page.goto(new URL(target.path, baseUrl).href, {
          waitUntil: "domcontentloaded",
          timeout: SCENE_TIMEOUT_MS,
        });
        if (!response) failures.push("navigation returned no response");
        else if (response.status() >= 400) failures.push(`HTTP ${response.status()}`);

        await page.waitForFunction(
          (kind) => {
            const fallback = document.querySelector(".stage-fallback");
            if (fallback && (fallback.textContent || "").trim() === "Loading") return false;
            if (kind === "scene") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const chart = document.querySelector(".chart canvas");
              if (!chart) return false;
              const box = chart.getBoundingClientRect();
              if (!(box.width > 100 && box.height > 80)) return false;
              const stage = document.querySelector(".picture canvas");
              if (stage) {
                const stageBox = stage.getBoundingClientRect();
                if (!(stageBox.width > 0 && stageBox.height > 0)) return false;
              }
              return true;
            }
            if (kind === "home") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              return Boolean(h1 && h1 !== "Loading" && document.querySelector(".landing-stage canvas"));
            }
            if (kind === "lab") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const loading = [...document.querySelectorAll(".lab-empty")].some((node) =>
                /^Loading/.test((node.textContent || "").trim()),
              );
              if (loading) return false;
              const charts = [...document.querySelectorAll(".lab-chart canvas")];
              const empty = document.querySelector(".lab-empty");
              if (charts.length === 0 && !empty) return false;
              return Boolean(document.querySelector(".lab-status, .lab-panel"));
            }
            if (kind === "atlas") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const loading = [...document.querySelectorAll(".atlas-empty")].some((node) =>
                /^Loading/.test((node.textContent || "").trim()),
              );
              if (loading) return false;
              const charts = [...document.querySelectorAll(".atlas-chart canvas")];
              if (charts.length > 0) {
                const sized = charts.every((chart) => {
                  const box = chart.getBoundingClientRect();
                  return box.width > 80 && box.height > 60;
                });
                return sized && Boolean(document.querySelector("svg[aria-label='Zoomable failure sunburst']"));
              }
              return Boolean(document.querySelector(".atlas-empty"));
            }
            if (kind === "systems") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const charts = [...document.querySelectorAll(".ft-chart canvas")];
              if (charts.length < 2) return false;
              if (!document.querySelector(".ft-tree svg")) return false;
              return charts.every((chart) => {
                const box = chart.getBoundingClientRect();
                return box.width > 80 && box.height > 60;
              });
            }
            if (kind === "demrel") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const charts = [...document.querySelectorAll(".dr-chart canvas")];
              if (charts.length < 3) return false;
              return charts.every((chart) => {
                const box = chart.getBoundingClientRect();
                return box.width > 80 && box.height > 60;
              });
            }
            if (kind === "materials") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const loading = [...document.querySelectorAll(".mat-empty")].some((node) =>
                /^Loading/.test((node.textContent || "").trim()),
              );
              if (loading) return false;
              const charts = [...document.querySelectorAll(".mat-chart canvas")];
              if (charts.length < 2) return false;
              return charts.every((chart) => {
                const box = chart.getBoundingClientRect();
                return box.width > 80 && box.height > 60;
              });
            }
            if (kind === "fleet") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const charts = [...document.querySelectorAll(".chart canvas")];
              if (charts.length < 3) return false;
              return charts.every((chart) => {
                const box = chart.getBoundingClientRect();
                return box.width > 80 && box.height > 60;
              });
            }
            if (kind === "graph") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const charts = [...document.querySelectorAll(".rpl-sigma-container canvas")];
              if (charts.length < 1) return false;
              return charts.every((chart) => {
                const box = chart.getBoundingClientRect();
                return box.width > 80 && box.height > 60;
              });
            }
            if (kind === "simulator") {
              const chart = document.querySelector(".chart canvas");
              const stage = [...document.querySelectorAll("canvas")].find((canvas) => !canvas.closest(".chart"));
              if (!chart || !stage) return false;
              const box = chart.getBoundingClientRect();
              const stageBox = stage.getBoundingClientRect();
              return box.width > 100 && box.height > 80 && stageBox.width > 0 && stageBox.height > 0;
            }
            if (kind === "faults") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const loading = [...document.querySelectorAll(".fm-empty")].some((node) =>
                /^Loading/.test((node.textContent || "").trim()),
              );
              if (loading) return false;
              const chart = document.querySelector(".fm-grid .chart canvas, .chart canvas");
              if (!chart) return Boolean(document.querySelector(".fm-empty"));
              const box = chart.getBoundingClientRect();
              return box.width > 80 && box.height > 80;
            }
            if (kind === "reuse") {
              const h1 = document.querySelector("h1")?.textContent?.trim() || "";
              if (!h1 || h1 === "Loading") return false;
              const charts = [...document.querySelectorAll(".reuse-chart .chart canvas")];
              if (charts.length < 3) return false;
              return charts.every((chart) => {
                const box = chart.getBoundingClientRect();
                return box.width > 80 && box.height > 60;
              });
            }
            const stage = document.querySelector("canvas");
            if (!stage) return false;
            const stageBox = stage.getBoundingClientRect();
            return stageBox.width > 0 && stageBox.height > 0;
          },
          target.kind,
          { timeout: SCENE_TIMEOUT_MS },
        );

        await page.evaluate(
          () =>
            new Promise((resolve) => {
              requestAnimationFrame(() => requestAnimationFrame(resolve));
            }),
        );

        snapshot = await inspectPage(page, target, viewport);
        failures.push(...snapshot.failures);

        if (mobile || target.kind === "lab" || target.kind === "atlas" || target.kind === "systems" || target.kind === "demrel" || target.kind === "materials" || target.kind === "graph" || target.kind === "faults" || target.kind === "reuse" || target.id === "simulator-matrix") {
          if (snapshot.scrollWidth > snapshot.innerWidth + 1) {
            failures.push(
              `horizontal overflow: scrollWidth ${snapshot.scrollWidth} > innerWidth ${snapshot.innerWidth} + 1`,
            );
          }
        }
      })(),
      SCENE_TIMEOUT_MS,
      target.path,
    );
  } catch (err) {
    failures.push(err.message || String(err));
    try {
      snapshot = await inspectPage(page, target, viewport);
      for (const item of snapshot.failures) {
        if (!failures.includes(item)) failures.push(item);
      }
    } catch {
      // The page may already be gone after a timeout.
    }
  }

  if (pageErrors.length) failures.push(...pageErrors.map((text) => `pageerror: ${text}`));
  if (consoleErrors.length) failures.push(...consoleErrors.map((text) => `console.error: ${text}`));

  await context.close();

  return {
    id: target.id,
    chapter: target.chapter,
    path: target.path,
    kind: target.kind,
    viewport: mobile ? "mobile" : "desktop",
    ok: failures.length === 0,
    ms: Date.now() - started,
    h1: snapshot?.h1 || "",
    title: snapshot?.title || "",
    failures,
  };
}

function firstScenesByChapter(scenes) {
  const seen = new Set();
  const first = [];
  for (const scene of scenes) {
    if (seen.has(scene.chapter)) continue;
    seen.add(scene.chapter);
    first.push(scene);
  }
  return first;
}

function chapterOrder(chapters, results) {
  const order = chapters.map((chapter) => chapter.slug);
  if (results.some((row) => row.chapter === "site")) order.push("site");
  return order;
}

function printTable(chapters, results) {
  const order = chapterOrder(chapters, results);
  const rows = order.map((slug) => {
    const subset = results.filter((row) => row.chapter === slug);
    const desktop = subset.filter((row) => row.viewport === "desktop");
    const mobile = subset.filter((row) => row.viewport === "mobile");
    const fail = subset.filter((row) => !row.ok).length;
    return {
      slug,
      desktop: `${desktop.filter((row) => row.ok).length}/${desktop.length}`,
      mobile: mobile.length ? `${mobile.filter((row) => row.ok).length}/${mobile.length}` : "-",
      fail,
    };
  });

  const slugWidth = Math.max(8, ...rows.map((row) => row.slug.length));
  console.log("");
  console.log(`${"chapter".padEnd(slugWidth)}  desktop  mobile  fail`);
  for (const row of rows) {
    console.log(
      `${row.slug.padEnd(slugWidth)}  ${row.desktop.padEnd(7)}  ${row.mobile.padEnd(6)}  ${row.fail}`,
    );
  }
}

async function main() {
  const opts = parseArgs(process.argv.slice(2));
  if (opts.help) {
    console.log(usage());
    return 0;
  }

  const catalogSource = fs.readFileSync(CATALOG_PATH, "utf8");
  const chapters = parseCatalog(catalogSource);
  let scenes = discoverScenes(chapters);
  console.log(`Discovered ${chapters.length} chapters and ${scenes.length} ready scenes (expected: 53).`);
  if (scenes.length !== 53) {
    console.log(`Catalog currently lists ${scenes.length} ready scenes.`);
  }

  if (opts.only) {
    scenes = scenes.filter((scene) => scene.chapter === opts.only);
    if (scenes.length === 0) throw new Error(`No ready scenes for chapter "${opts.only}"`);
  }
  if (opts.limit !== null) scenes = scenes.slice(0, opts.limit);

  const extras = opts.only ? [] : EXTRA_PAGES;
  const desktopTargets = [...scenes, ...extras];
  const mobileTargets = opts.desktopOnly
    ? []
    : opts.mobileAll
      ? [...scenes, ...extras]
      : [
          ...firstScenesByChapter(opts.only ? scenes : discoverScenes(chapters).filter((scene) => !opts.only || scene.chapter === opts.only)),
          ...(opts.only
            ? []
            : EXTRA_PAGES.filter(
                (page) =>
                  page.path === "/" ||
                  page.path === "/simulator" ||
                  page.path === "/simulator/faults" ||
                  page.path === "/simulator/reuse" ||
                  page.path === "/lab" ||
                  page.path === "/lab/failures" ||
                  page.path === "/lab/systems" ||
                  page.path === "/lab/demrel" ||
                  page.path === "/lab/materials" ||
                  page.path === "/lab/graph",
              )),
        ].filter((target) => {
          if (opts.limit === null) return true;
          if (target.kind !== "scene") return extras.length > 0;
          return scenes.some((scene) => scene.id === target.id);
        });

  const loaded = await loadPlaywright();
  if (!loaded.playwright) {
    console.error("Playwright is not available.");
    console.error("Install it with: npx playwright install chromium");
    if (chromeAvailable()) {
      console.error(`Chrome is present at ${CHROME_PATH}, but this script needs the Playwright module to drive it.`);
    }
    if (loaded.errors?.length) console.error(loaded.errors.join("\n"));
    return 2;
  }
  console.log(`Using Playwright from ${loaded.from}`);

  let server = null;
  let browser = null;
  const results = [];

  try {
    server = await ensureServer(opts.url);
    console.log(`Sweeping ${server.url}${server.spawned ? " (spawned vite preview)" : ""}`);
    browser = await launchBrowser(loaded.playwright);

    for (const target of desktopTargets) {
      const result = await visitTarget(browser, server.url, target, DESKTOP, false);
      results.push(result);
      const mark = result.ok ? "PASS" : "FAIL";
      console.log(`${mark}  desktop  ${target.path}  ${result.ms}ms${result.ok ? "" : `  ${result.failures[0]}`}`);
    }

    for (const target of mobileTargets) {
      const result = await visitTarget(browser, server.url, target, MOBILE, true);
      results.push(result);
      const mark = result.ok ? "PASS" : "FAIL";
      console.log(`${mark}  mobile   ${target.path}  ${result.ms}ms${result.ok ? "" : `  ${result.failures[0]}`}`);
    }
  } finally {
    if (browser) await browser.close().catch(() => {});
    if (server?.child) stopChild(server.child);
  }

  const failed = results.filter((row) => !row.ok);
  printTable(chapters, results);
  console.log("");
  console.log(`${results.length - failed.length}/${results.length} checks passed`);
  if (failed.length) {
    console.log("Failures:");
    for (const row of failed) {
      console.log(`- ${row.viewport} ${row.path}`);
      for (const failure of row.failures) console.log(`    ${failure}`);
    }
  }

  const report = {
    url: server?.url || opts.url,
    generatedAt: new Date().toISOString(),
    discovered: {
      chapters: chapters.map((chapter) => chapter.slug),
      readyScenes: discoverScenes(chapters).length,
    },
    results,
    passed: results.length - failed.length,
    failed: failed.length,
  };
  fs.mkdirSync(path.dirname(opts.json), { recursive: true });
  fs.writeFileSync(opts.json, `${JSON.stringify(report, null, 2)}\n`);
  console.log(`Wrote ${opts.json}`);

  return failed.length ? 1 : 0;
}

main()
  .then((code) => {
    process.exitCode = code;
  })
  .catch((err) => {
    console.error(err.message || err);
    process.exitCode = 1;
  });
