import { Hono } from "hono";
import { handleChat, handleTutor } from "../src/tutor/handle";
import { mintSession, readSession, sessionCookie, sessionToken } from "../src/tutor/session";
import { allowance, allowanceCopy } from "../src/allowance";
import type { Kind } from "../src/tutor/admit";
import { readFeedback } from "../src/tutor/feedback";
import { turnstilePasses } from "../src/tutor/siteverify";
import { Gate } from "./gate";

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
  TURNSTILE_SECRET?: string;
  TURNSTILE_SITE_KEY?: string;
  TURNSTILE_HOSTNAMES?: string;
  SUPABASE_URL?: string;
  SUPABASE_PUBLISHABLE_KEY?: string;
  SUPABASE_FEEDBACK_KEY?: string;
  GATE?: GateNamespace;
  COUNTS?: CountDataset;
  ASSETS: { fetch: (request: Request) => Promise<Response> };
};

const FLIGHT_URL = "https://icarus-arc-flight.fly.dev/flight";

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
  await next();
  for (const [name, value] of Object.entries(SECURITY_HEADERS)) c.res.headers.set(name, value);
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
  if (existing && (await readSession(secret, existing, Date.now()))) {
    return new Response(null, { status: 204, headers: { "Cache-Control": "no-store" } });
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
  const forwarded = c.req.header("x-forwarded-proto");
  const secure = forwarded === "https" || new URL(c.req.url).protocol === "https:";
  return new Response(null, {
    status: 204,
    headers: {
      "Cache-Control": "no-store",
      "Set-Cookie": sessionCookie(token, secure),
    },
  });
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
  return handleChat(jsonRequest(c.req.raw, text), c.env.GROK_API_KEY);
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

  let releaseOwned = true;
  try {
    const upstream = await fetch(FLIGHT_URL, {
      method: "POST",
      headers: {
        "content-type": "application/json",
        authorization: `Bearer ${token}`,
      },
      body: text,
      signal: c.req.raw.signal,
    });

    const type = upstream.headers.get("content-type") ?? "application/json";
    if (!upstream.ok || !upstream.body) {
      await release(c.env, ticket);
      releaseOwned = false;
      return new Response(upstream.body, {
        status: upstream.status,
        headers: { "content-type": type, "cache-control": "no-store" },
      });
    }

    releaseOwned = false;
    return new Response(releaseOnClose(upstream.body, () => release(c.env, ticket)), {
      status: upstream.status,
      headers: { "content-type": type, "cache-control": "no-store" },
    });
  } catch {
    if (releaseOwned) await release(c.env, ticket);
    return Response.json({ error: allowanceCopy.burnBusy }, { status: 503 });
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

async function storeFeedback(base: string, publishable: string, key: string, note: { note: string; email: string | null; path: string }): Promise<boolean> {
  let endpoint: URL;
  try {
    endpoint = new URL(base);
  } catch {
    return false;
  }
  if (endpoint.protocol !== "https:") return false;
  endpoint.pathname = "/rest/v1/icarus_feedback";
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
      body: JSON.stringify(note),
    });
    return response.ok;
  } catch {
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

export { Gate };
export default app;
