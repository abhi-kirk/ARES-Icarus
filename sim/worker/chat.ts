import { Hono } from "hono";
import { handleChat, handleTutor, type LabChatDeps } from "../src/tutor/handle";
import { browserCookie, browserId, mintSession, readSession, sessionCookie, sessionToken } from "../src/tutor/session";
import { allowance, allowanceCopy } from "../src/allowance";
import type { Kind } from "../src/tutor/admit";
import { readFeedback } from "../src/tutor/feedback";
import { turnstilePasses } from "../src/tutor/siteverify";
import { isFleetHealthFile, type FleetHealthFile } from "../src/lab/fleetHealth";
import { extractForensicRecords, type ForensicLessonRecord } from "../src/lab/failureTypes";
import { extractBoosterSerials, type D1VehicleSummary } from "../src/lab/labChatContext";
import { isMaterialsReliabilityPropsFile, type MaterialReliabilityProps } from "../src/lab/materialsTypes";
import { hydrateRplGraph, isRplFullFile, type RplGraph } from "../src/lab/rplGraph";
import { isSurvivalStudyFile, type SurvivalStudyFile } from "../src/lab/survivalStudy";
import { Gate } from "./gate";
import { mountLabRoutes, type LabBucket, type LabDatabase } from "./lab.ts";
import { errorDetail, logError, logInfo, requestIdFrom } from "./logger.ts";

type GateNamespace = {
  idFromName(name: string): unknown;
  get(id: unknown): { fetch(input: RequestInfo, init?: RequestInit): Promise<Response> };
};

type CountDataset = {
  writeDataPoint(point: { indexes?: string[]; blobs?: string[]; doubles?: number[] }): void;
};

type Env = {
  GROK_API_KEY?: string;
  ICARUS_SESSION_SECRET?: string;
  FLIGHT_TOKEN?: string;
  FLIGHT_URL?: string;
  TURNSTILE_SECRET?: string;
  TURNSTILE_SITE_KEY?: string;
  TURNSTILE_HOSTNAMES?: string;
  SUPABASE_URL?: string;
  SUPABASE_PUBLISHABLE_KEY?: string;
  SUPABASE_FEEDBACK_KEY?: string;
  GATE?: GateNamespace;
  COUNTS?: CountDataset;
  LAB_DB?: LabDatabase;
  LAB_R2?: LabBucket;
  ACCESS_TEAM_DOMAIN?: string;
  ACCESS_AUD?: string;
  LAB_DEV_BYPASS_AUTH?: string;
  ASSETS: { fetch: (request: Request) => Promise<Response> };
};

const DEFAULT_FLIGHT_URL = "https://icarus-arc-flight.fly.dev/flight";

// Pages are served as assets, so the same policy lives in public/_headers.
const SECURITY_HEADERS: Record<string, string> = {
  "content-security-policy":
    "default-src 'self'; base-uri 'self'; object-src 'none'; frame-ancestors 'none'; script-src 'self' https://challenges.cloudflare.com https://static.cloudflareinsights.com; style-src 'self' 'unsafe-inline' https://fonts.googleapis.com; font-src 'self' https://fonts.gstatic.com; img-src 'self' data: blob:; connect-src 'self' https://challenges.cloudflare.com https://cloudflareinsights.com https://static.cloudflareinsights.com; frame-src https://challenges.cloudflare.com; worker-src 'self'",
  "referrer-policy": "strict-origin-when-cross-origin",
  "x-content-type-options": "nosniff",
  "x-frame-options": "DENY",
};

const app = new Hono<{ Bindings: Env }>();

app.use("*", async (c, next) => {
  const started = Date.now();
  const requestId = requestIdFrom(c.req.raw);
  try {
    await next();
  } finally {
    for (const [name, value] of Object.entries(SECURITY_HEADERS)) c.res.headers.set(name, value);
    c.res.headers.set("x-request-id", requestId);
    const pathname = new URL(c.req.url).pathname;
    if (pathname.startsWith("/api/")) {
      logInfo("api.request", {
        requestId,
        method: c.req.method,
        route: pathname,
        status: c.res.status,
        durationMs: Date.now() - started,
      });
    }
  }
});

app.get("/api/turnstile", (c) => {
  const sitekey = c.env.TURNSTILE_SITE_KEY;
  if (!sitekey) return Response.json({ error: "check" }, { status: 503 });
  return Response.json({ sitekey }, { headers: { "Cache-Control": "no-store" } });
});

// A bare GET used to mint a cookie for any caller. Keep the path from falling
// through to the page, and mint only from the checked POST.
app.get("/api/session", () => Response.json({ error: "check" }, { status: 405 }));

app.post("/api/session", async (c) => {
  const secret = c.env.ICARUS_SESSION_SECRET;
  const turnstileSecret = c.env.TURNSTILE_SECRET;
  const hostnames = c.env.TURNSTILE_HOSTNAMES;
  if (!secret || !turnstileSecret || !hostnames) {
    return Response.json({ error: "check" }, { status: 503 });
  }

  // Keep the same browser id until the cookie expires, so a refresh does not
  // open a fresh allowance.
  const existing = sessionToken(c.req.header("Cookie"));
  const secure = requestIsSecure(c.req.raw);
  const remembered = browserCookie(browserId(c.req.header("Cookie")), secure);
  if (existing && (await readSession(secret, existing, Date.now()))) {
    return new Response(null, { status: 204, headers: cookieHeaders(remembered) });
  }

  const text = await c.req.text();
  if (text.length > allowance.bodyBytes.session) return Response.json({ error: "check" }, { status: 400 });

  let body: { token?: unknown };
  try {
    body = JSON.parse(text) as { token?: unknown };
  } catch {
    return Response.json({ error: "check" }, { status: 400 });
  }
  if (typeof body.token !== "string") return Response.json({ error: "check" }, { status: 403 });

  const passed = await turnstilePasses(turnstileSecret, body.token, hostnames, c.req.header("cf-connecting-ip"));
  if (!passed) return Response.json({ error: "check" }, { status: 403 });

  const token = await mintSession(secret, Date.now(), crypto.randomUUID());
  const headers = cookieHeaders(remembered);
  headers.append("Set-Cookie", sessionCookie(token, secure));
  return new Response(null, { status: 204, headers });
});

app.post("/api/tutor", async (c) => {
  const session = await requireSession(c.req.raw, c.env.ICARUS_SESSION_SECRET);
  if (session instanceof Response) return session;
  const text = await c.req.text();
  if (text.length > allowance.bodyBytes.ask || !jsonObject(text)) {
    return Response.json({ error: "The question could not be read." }, { status: 400 });
  }
  const limited = await admit(c.env, "tutor", session.sid, clientIp(c.req.raw), allowanceCopy.askResting);
  if (limited.response) return limited.response;
  countCall(c.env, "tutor");
  return handleTutor(jsonRequest(c.req.raw, text), c.env.GROK_API_KEY);
});

app.post("/api/chat", async (c) => {
  const session = await requireSession(c.req.raw, c.env.ICARUS_SESSION_SECRET);
  if (session instanceof Response) return session;
  const text = await c.req.text();
  if (text.length > allowance.bodyBytes.ask || !jsonObject(text)) {
    return Response.json({ error: "The question could not be read." }, { status: 400 });
  }
  const limited = await admit(c.env, "chat", session.sid, clientIp(c.req.raw), allowanceCopy.askResting);
  if (limited.response) return limited.response;
  countCall(c.env, "chat");
  let labDeps: LabChatDeps | undefined;
  try {
    const parsed = JSON.parse(text) as { mode?: unknown; text?: unknown; page?: unknown };
    if (parsed.mode === "lab") {
      const queryText = typeof parsed.text === "string" ? parsed.text : "";
      labDeps = await loadLabChatDeps(c.env, queryText);
    }
  } catch {
    // handleChat validates JSON
  }
  return handleChat(jsonRequest(c.req.raw, text), c.env.GROK_API_KEY, labDeps);
});

// The flight program runs on its own machine. This host checks the session,
// then forwards the case and streams the samples back. The token stays here.
app.post("/api/flight", async (c) => {
  const session = await requireSession(c.req.raw, c.env.ICARUS_SESSION_SECRET);
  if (session instanceof Response) return session;

  const token = c.env.FLIGHT_TOKEN;
  if (!token) {
    return Response.json({ error: "The flight program is not on this host." }, { status: 503 });
  }

  const declared = Number(c.req.header("content-length") ?? "0");
  if (Number.isFinite(declared) && declared > allowance.bodyBytes.landing) {
    return Response.json({ error: "The case could not be read." }, { status: 400 });
  }

  const text = await c.req.text();
  if (text.length > allowance.bodyBytes.landing) {
    return Response.json({ error: "The case could not be read." }, { status: 400 });
  }

  const limited = await admit(c.env, "flight", session.sid, clientIp(c.req.raw), allowanceCopy.burnBusy);
  if (limited.response) return limited.response;
  const ticket = limited.ticket;
  countCall(c.env, "flight");

  const secure = requestIsSecure(c.req.raw);
  const remembered = browserId(c.req.header("Cookie"));
  const requestId = requestIdFrom(c.req.raw);
  const flightId = crypto.randomUUID();
  const canTrack = Boolean(
    c.env.SUPABASE_URL && c.env.SUPABASE_PUBLISHABLE_KEY && c.env.SUPABASE_FEEDBACK_KEY && readFlightAsk(text),
  );
  if (canTrack) {
    const storePromise = storeFlight(c.env, flightId, remembered, session.sid, clientIp(c.req.raw), countryOf(c.req.raw), text);
    try {
      c.executionCtx.waitUntil(storePromise);
    } catch {
      void storePromise;
    }
  }
  const flightHeaders: Record<string, string> = {
    "content-type": "application/json",
    authorization: `Bearer ${token}`,
    "x-request-id": requestId,
  };
  if (canTrack) flightHeaders["x-icarus-flight"] = flightId;

  let releaseOwned = true;
  try {
    const flightUrl = c.env.FLIGHT_URL || DEFAULT_FLIGHT_URL;
    const upstream = await fetch(flightUrl, {
      method: "POST",
      headers: flightHeaders,
      body: text,
      signal: c.req.raw.signal,
    });

    const type = upstream.headers.get("content-type") ?? "application/json";
    if (!upstream.ok || !upstream.body) {
      logError("flight.upstream.http_error", { requestId, flightId, status: upstream.status });
      await release(c.env, ticket);
      releaseOwned = false;
      return withBrowser(
        new Response(upstream.body, {
          status: upstream.status,
          headers: { "content-type": type, "cache-control": "no-store" },
        }),
        remembered,
        secure,
      );
    }

    releaseOwned = false;
    return withBrowser(
      new Response(releaseOnClose(upstream.body, () => release(c.env, ticket)), {
        status: upstream.status,
        headers: { "content-type": type, "cache-control": "no-store" },
      }),
      remembered,
      secure,
    );
  } catch (error) {
    logError("flight.upstream.fetch_error", { requestId, flightId, detail: errorDetail(error) });
    if (releaseOwned) await release(c.env, ticket);
    return withBrowser(Response.json({ error: allowanceCopy.burnBusy }, { status: 503 }), remembered, secure);
  }
});

app.post("/api/feedback", async (c) => {
  const session = await requireSession(c.req.raw, c.env.ICARUS_SESSION_SECRET);
  if (session instanceof Response) return session;
  const url = c.env.SUPABASE_URL;
  const publishable = c.env.SUPABASE_PUBLISHABLE_KEY;
  const key = c.env.SUPABASE_FEEDBACK_KEY;
  if (!url || !publishable || !key) return Response.json({ error: allowanceCopy.feedbackClosed }, { status: 503 });

  const text = await c.req.text();
  if (text.length > allowance.bodyBytes.feedback) {
    return Response.json({ error: "The note could not be read." }, { status: 400 });
  }
  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch {
    return Response.json({ error: "The note could not be read." }, { status: 400 });
  }
  const note = readFeedback(parsed);
  if (!note) return Response.json({ error: "The note could not be read." }, { status: 400 });

  const limited = await admit(c.env, "feedback", session.sid, clientIp(c.req.raw), allowanceCopy.feedbackResting);
  if (limited.response) return limited.response;

  const stored = await storeFeedback(url, publishable, key, note);
  if (!stored) return Response.json({ error: allowanceCopy.feedbackFailed }, { status: 503 });
  return new Response(null, { status: 204, headers: { "cache-control": "no-store" } });
});

mountLabRoutes(app);

app.all("*", (c) => c.env.ASSETS.fetch(c.req.raw));

async function requireSession(request: Request, secret: string | undefined): Promise<Response | { sid: string }> {
  if (!secret) return Response.json({ error: "ICARUS_SESSION_SECRET is not set" }, { status: 503 });
  const token = sessionToken(request.headers.get("Cookie") ?? undefined);
  const claims = token === "" ? null : await readSession(secret, token, Date.now());
  if (!claims) return Response.json({ error: "session" }, { status: 401 });
  return claims;
}

function countCall(env: Env, route: "chat" | "tutor" | "flight") {
  try {
    env.COUNTS?.writeDataPoint({ indexes: [route], blobs: [route], doubles: [1] });
  } catch {
    // A missing counter must not fail the call.
  }
}

function clientIp(request: Request): string {
  const ip = request.headers.get("cf-connecting-ip") ?? "";
  if (ip.length === 0 || ip.length > 64) return "unknown";
  return ip;
}

function jsonObject(text: string): boolean {
  try {
    const value = JSON.parse(text) as unknown;
    return typeof value === "object" && value !== null && !Array.isArray(value);
  } catch {
    return false;
  }
}

function jsonRequest(request: Request, text: string): Request {
  return new Request(request.url, {
    method: "POST",
    headers: request.headers,
    body: text,
  });
}

async function admit(env: Env, kind: Kind, sid: string, ip: string, resting: string): Promise<{ response: Response | null; ticket: number }> {
  const gate = env.GATE;
  if (!gate) return { response: Response.json({ error: resting }, { status: 503 }), ticket: 0 };
  try {
    const stub = gate.get(gate.idFromName("icarus"));
    const response = await stub.fetch("https://gate.internal/admit", {
      method: "POST",
      body: JSON.stringify({ op: "admit", kind, sid, ip }),
    });
    const body = (await response.json()) as { ok?: boolean; reason?: string; ticket?: number };
    if (body.ok) return { response: null, ticket: typeof body.ticket === "number" ? body.ticket : 0 };
    const error = body.reason === "burn" ? allowanceCopy.burnBusy : resting;
    return { response: Response.json({ error }, { status: 429, headers: { "cache-control": "no-store" } }), ticket: 0 };
  } catch {
    return { response: Response.json({ error: resting }, { status: 503 }), ticket: 0 };
  }
}

async function release(env: Env, ticket: number): Promise<void> {
  const gate = env.GATE;
  if (!gate || ticket <= 0) return;
  try {
    const stub = gate.get(gate.idFromName("icarus"));
    await stub.fetch("https://gate.internal/release", {
      method: "POST",
      body: JSON.stringify({ op: "release", ticket }),
    });
  } catch {
    // The hold expires on its own if this call fails.
  }
}

function requestIsSecure(request: Request): boolean {
  const forwarded = request.headers.get("x-forwarded-proto");
  return forwarded === "https" || new URL(request.url).protocol === "https:";
}

function cookieHeaders(browser: string): Headers {
  const headers = new Headers({ "Cache-Control": "no-store" });
  headers.append("Set-Cookie", browser);
  return headers;
}

function withBrowser(response: Response, id: string, secure: boolean): Response {
  const headers = new Headers(response.headers);
  headers.append("Set-Cookie", browserCookie(id, secure));
  return new Response(response.body, { status: response.status, statusText: response.statusText, headers });
}

function countryOf(request: Request): string | null {
  const country = request.headers.get("cf-ipcountry") ?? "";
  if (!/^[A-Za-z]{2}$/.test(country) || country.toUpperCase() === "XX") return null;
  return country.toUpperCase();
}

function finite(value: unknown): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

function readFlightAsk(text: string): {
  controller: "pid" | "mpc" | "scvx";
  gravity: number;
  height_m: number | null;
  downrange_m: number | null;
  crossrange_m: number | null;
  descent_mps: number | null;
  fuel_kg: number | null;
} | null {
  let body: unknown;
  try {
    body = JSON.parse(text);
  } catch {
    return null;
  }
  const sim = (body as { simulation?: Record<string, unknown> } | null)?.simulation;
  if (!sim) return null;
  const controller = sim.controller;
  if (controller !== "pid" && controller !== "mpc" && controller !== "scvx") return null;
  const gravity = finite(sim.gravity);
  if (gravity === null) return null;
  return {
    controller,
    gravity,
    height_m: finite(sim.initial_z_pos),
    downrange_m: finite(sim.initial_x_pos),
    crossrange_m: finite(sim.initial_y_pos),
    descent_mps: finite(sim.initial_z_velocity),
    fuel_kg: finite(sim.initial_fuel),
  };
}

async function storeFlight(env: Env, id: string, browser: string, sid: string, ip: string, country: string | null, text: string): Promise<boolean> {
  const url = env.SUPABASE_URL;
  const publishable = env.SUPABASE_PUBLISHABLE_KEY;
  const key = env.SUPABASE_FEEDBACK_KEY;
  const ask = readFlightAsk(text);
  if (!url || !publishable || !key || !ask) return false;
  return insertRow(url, publishable, key, "icarus_flight", {
    id,
    browser_id: browser,
    sid,
    ip: ip === "unknown" ? null : ip,
    country,
    ...ask,
  });
}

async function storeFeedback(base: string, publishable: string, key: string, note: { note: string; email: string | null; path: string }): Promise<boolean> {
  return insertRow(base, publishable, key, "icarus_feedback", note);
}

async function insertRow(base: string, publishable: string, key: string, table: "icarus_feedback" | "icarus_flight", row: unknown): Promise<boolean> {
  let endpoint: URL;
  try {
    endpoint = new URL(base);
  } catch {
    return false;
  }
  if (endpoint.protocol !== "https:") return false;
  endpoint.pathname = `/rest/v1/${table}`;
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
      body: JSON.stringify(row),
      signal: AbortSignal.timeout(5_000),
    });
    if (!response.ok) {
      logError("supabase.insert.http_error", { table, status: response.status });
    }
    return response.ok;
  } catch (error) {
    logError("supabase.insert.fetch_error", { table, detail: errorDetail(error) });
    return false;
  }
}

function releaseOnClose(body: ReadableStream<Uint8Array>, done: () => Promise<void>): ReadableStream<Uint8Array> {
  const reader = body.getReader();
  let released = false;
  const finish = async () => {
    if (released) return;
    released = true;
    await done();
  };
  return new ReadableStream({
    async pull(controller) {
      try {
        const next = await reader.read();
        if (next.done) {
          controller.close();
          await finish();
          return;
        }
        controller.enqueue(next.value);
      } catch (error) {
        await finish();
        throw error;
      }
    },
    async cancel() {
      await reader.cancel();
      await finish();
    },
  });
}

// Isolate-level caches for Lab datasets loaded from R2
let cachedFullGraph: { bucket: LabBucket; graph: RplGraph | null } | null = null;
let cachedFleetHealth: { bucket: LabBucket; data: FleetHealthFile | null } | null = null;
let cachedSurvivalStudy: { bucket: LabBucket; data: SurvivalStudyFile | null } | null = null;
let cachedForensicLessons: { bucket: LabBucket; data: ForensicLessonRecord[] | null } | null = null;
let cachedMaterialsRelProps: { bucket: LabBucket; data: MaterialReliabilityProps[] | null } | null = null;

async function readR2Json(bucket: LabBucket, key: string): Promise<unknown | null> {
  try {
    const obj = await bucket.get(key);
    if (!obj?.body) return null;
    return (await new Response(obj.body).json()) as unknown;
  } catch (error) {
    logError("chat.lab.r2_read_error", { key, detail: errorDetail(error) });
    return null;
  }
}

async function loadLabChatDeps(env: Env, queryText: string): Promise<LabChatDeps> {
  let graph: RplGraph | null = null;
  let fleetHealth: FleetHealthFile | null = null;
  let survivalStudy: SurvivalStudyFile | null = null;
  let forensicLessons: ForensicLessonRecord[] | null = null;
  let materialsRelProps: MaterialReliabilityProps[] | null = null;

  if (env.LAB_R2) {
    if (cachedFullGraph && cachedFullGraph.bucket === env.LAB_R2) {
      graph = cachedFullGraph.graph;
    } else {
      const payload = await readR2Json(env.LAB_R2, "datasets/rpl_full.json");
      graph = payload && isRplFullFile(payload) ? hydrateRplGraph(payload) : null;
      cachedFullGraph = { bucket: env.LAB_R2, graph };
    }

    if (cachedFleetHealth && cachedFleetHealth.bucket === env.LAB_R2) {
      fleetHealth = cachedFleetHealth.data;
    } else {
      const payload = await readR2Json(env.LAB_R2, "datasets/fleet_health.json");
      fleetHealth = payload && isFleetHealthFile(payload) ? payload : null;
      cachedFleetHealth = { bucket: env.LAB_R2, data: fleetHealth };
    }

    if (cachedSurvivalStudy && cachedSurvivalStudy.bucket === env.LAB_R2) {
      survivalStudy = cachedSurvivalStudy.data;
    } else {
      const payload = await readR2Json(env.LAB_R2, "datasets/survival_study.json");
      survivalStudy = isSurvivalStudyFile(payload) ? payload : null;
      cachedSurvivalStudy = { bucket: env.LAB_R2, data: survivalStudy };
    }

    if (cachedForensicLessons && cachedForensicLessons.bucket === env.LAB_R2) {
      forensicLessons = cachedForensicLessons.data;
    } else {
      const payload = await readR2Json(env.LAB_R2, "datasets/forensic_lessons.json");
      const recs = extractForensicRecords(payload);
      forensicLessons = recs.length > 0 ? recs : null;
      cachedForensicLessons = { bucket: env.LAB_R2, data: forensicLessons };
    }

    if (cachedMaterialsRelProps && cachedMaterialsRelProps.bucket === env.LAB_R2) {
      materialsRelProps = cachedMaterialsRelProps.data;
    } else {
      const payload = await readR2Json(env.LAB_R2, "datasets/materials_reliability_props.json");
      materialsRelProps = isMaterialsReliabilityPropsFile(payload) ? payload.materials : null;
      cachedMaterialsRelProps = { bucket: env.LAB_R2, data: materialsRelProps };
    }
  }

  const d1Summaries: D1VehicleSummary[] = [];
  if (env.LAB_DB) {
    const serials = extractBoosterSerials(queryText);
    for (const serial of serials.slice(0, 3)) {
      try {
        const res = await env.LAB_DB.prepare(
          "SELECT mission, launch_utc, landing_type FROM flights WHERE booster_serial = ? ORDER BY launch_utc DESC",
        )
          .bind(serial)
          .all<{ mission?: string; launch_utc?: string; landing_type?: string }>();
        const rows = res.results ?? [];
        if (rows.length > 0) {
          const asds = rows.filter((r) => r.landing_type === "ASDS").length;
          const rtls = rows.filter((r) => r.landing_type === "RTLS").length;
          d1Summaries.push({
            label: `Booster ${serial}`,
            serial,
            flights: rows.length,
            asds,
            rtls,
            latestMission: rows[0]?.mission,
            latestUtc: rows[0]?.launch_utc,
          });
        }
      } catch (error) {
        logError("chat.lab.d1_serial_error", { serial, detail: errorDetail(error) });
      }
    }

    const vehicleChecks: Array<{ rx: RegExp; key: string; label: string }> = [
      { rx: /\bstarship\b|\bift[- ]?\d+\b/i, key: "starship", label: "Starship" },
      { rx: /\belectron\b/i, key: "electron", label: "Electron" },
      { rx: /\bnew\s*glenn\b/i, key: "newglenn", label: "New Glenn" },
      { rx: /\bnew\s*shepard\b/i, key: "newshepard", label: "New Shepard" },
    ];
    for (const check of vehicleChecks) {
      if (!check.rx.test(queryText)) continue;
      try {
        const res = await env.LAB_DB.prepare(
          "SELECT mission, launch_utc FROM flights WHERE vehicle = ? ORDER BY launch_utc DESC",
        )
          .bind(check.key)
          .all<{ mission?: string; launch_utc?: string }>();
        const rows = res.results ?? [];
        if (rows.length > 0) {
          d1Summaries.push({
            label: check.label,
            flights: rows.length,
            latestMission: rows[0]?.mission,
            latestUtc: rows[0]?.launch_utc,
          });
        }
      } catch (error) {
        logError("chat.lab.d1_vehicle_error", { vehicle: check.key, detail: errorDetail(error) });
      }
    }
  }

  return { graph, fleetHealth, survivalStudy, forensicLessons, materialsRelProps, d1Summaries };
}

export { Gate };
export default app;
