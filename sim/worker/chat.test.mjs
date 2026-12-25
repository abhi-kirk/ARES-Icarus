import assert from "node:assert/strict";
import { afterEach, describe, test } from "node:test";
import { allowance, allowanceCopy } from "../src/allowance.ts";
import { mintSession } from "../src/tutor/session.ts";
import app, { Gate } from "./chat.ts";

const SECRET = "test-session-secret-value";
const SID = "11111111-1111-4111-8111-111111111111";
const BROWSER = "22222222-2222-4222-8222-222222222222";
const originalFetch = globalThis.fetch;

afterEach(() => {
  globalThis.fetch = originalFetch;
});

function memoryStorage() {
  const data = new Map();
  return {
    async get(key) {
      return data.get(key);
    },
    async put(key, value) {
      data.set(key, structuredClone(value));
    },
  };
}

function liveGate() {
  const gate = new Gate({ storage: memoryStorage() });
  const ops = [];
  const namespace = {
    idFromName() {
      return "icarus";
    },
    get() {
      return {
        async fetch(input, init) {
          const request = new Request(input, init);
          const body = await request.clone().json();
          ops.push(body);
          return gate.fetch(request);
        },
      };
    },
  };
  return { gate, namespace, ops };
}

function stubGate(handler) {
  return {
    idFromName() {
      return "icarus";
    },
    get() {
      return {
        fetch: handler,
      };
    },
  };
}

function baseEnv(overrides = {}) {
  const live = liveGate();
  return {
    env: {
      ICARUS_SESSION_SECRET: SECRET,
      TURNSTILE_SECRET: "turnstile-secret",
      TURNSTILE_SITE_KEY: "site-key",
      TURNSTILE_HOSTNAMES: "localhost,127.0.0.1",
      GROK_API_KEY: "grok-key",
      FLIGHT_TOKEN: "flight-token",
      FLIGHT_URL: "https://flight.test/flight",
      GATE: live.namespace,
      ASSETS: {
        fetch: async () => new Response("asset"),
      },
      ...overrides,
    },
    live,
  };
}

async function sessionCookie(now = Date.now(), sid = SID) {
  const token = await mintSession(SECRET, now, sid);
  return `icarus_session=${token}; icarus_browser=${BROWSER}`;
}

function lessonContext() {
  return {
    sceneId: "state",
    title: "The spring",
    lede: "A mass on a spring.",
    model: "Hooke",
    visual: "spring",
    time: 0.4,
    readout: ["height 1"],
    columns: [{ id: "height", name: "Height" }],
  };
}

function mockFetch(handler) {
  globalThis.fetch = async (input, init) => handler(String(input), init);
}

function jsonRequest(path, body, headers = {}) {
  return {
    method: "POST",
    headers: { "content-type": "application/json", ...headers },
    body: typeof body === "string" ? body : JSON.stringify(body),
  };
}

async function waitFor(predicate, label, ms = 800) {
  const start = Date.now();
  while (Date.now() - start < ms) {
    if (predicate()) return;
    await new Promise((resolve) => setTimeout(resolve, 10));
  }
  throw new Error(`timed out waiting for ${label}`);
}

function assertSecurity(response) {
  assert.match(response.headers.get("content-security-policy") ?? "", /frame-ancestors 'none'/);
  assert.equal(response.headers.get("x-frame-options"), "DENY");
  assert.equal(response.headers.get("x-content-type-options"), "nosniff");
}

function cookieList(response) {
  if (typeof response.headers.getSetCookie === "function") return response.headers.getSetCookie();
  const single = response.headers.get("set-cookie");
  return single ? [single] : [];
}

describe("security headers", () => {
  test("API responses carry CSP, frame denial, and nosniff", async () => {
    const { env } = baseEnv();
    const response = await app.request("/api/session", { method: "GET" }, env);
    assert.equal(response.status, 405);
    assertSecurity(response);
  });
});

describe("/api/session", () => {
  test("GET returns 405 and does not mint a cookie", async () => {
    const { env } = baseEnv();
    const response = await app.request("/api/session", { method: "GET" }, env);
    assert.equal(response.status, 405);
    assert.equal(cookieList(response).length, 0);
  });

  test("POST validates Turnstile and sets HttpOnly session and browser cookies", async () => {
    const { env } = baseEnv();
    mockFetch(async (url) => {
      assert.match(url, /turnstile\/v0\/siteverify/);
      return Response.json({ success: true, action: "session", hostname: "localhost" });
    });
    const response = await app.request("/api/session", jsonRequest("/api/session", { token: "ok-token" }), env);
    assert.equal(response.status, 204);
    const cookies = cookieList(response).join("\n");
    assert.match(cookies, /icarus_session=/);
    assert.match(cookies, /icarus_browser=/);
    assert.match(cookies, /HttpOnly/);
    assertSecurity(response);
  });

  test("POST reuses a valid session cookie without calling Turnstile", async () => {
    const { env } = baseEnv();
    mockFetch(async () => {
      throw new Error("Turnstile must not run for a live cookie");
    });
    const response = await app.request(
      "/api/session",
      jsonRequest("/api/session", { token: "unused" }, { Cookie: await sessionCookie() }),
      env,
    );
    assert.equal(response.status, 204);
    const cookies = cookieList(response).join("\n");
    assert.match(cookies, /icarus_browser=/);
    assert.equal(cookies.includes("icarus_session="), false);
  });

  test("POST rejects an oversized body with 400", async () => {
    const { env } = baseEnv();
    const body = `{"token":"${"x".repeat(allowance.bodyBytes.session)}"}`;
    const response = await app.request("/api/session", jsonRequest("/api/session", body), env);
    assert.equal(response.status, 400);
  });

  test("POST rejects a bad Turnstile token with 403", async () => {
    const { env } = baseEnv();
    mockFetch(async () => Response.json({ success: false }));
    const response = await app.request("/api/session", jsonRequest("/api/session", { token: "bad" }), env);
    assert.equal(response.status, 403);
  });

  test("POST rejects a missing token string with 403", async () => {
    const { env } = baseEnv();
    const response = await app.request("/api/session", jsonRequest("/api/session", { token: 12 }), env);
    assert.equal(response.status, 403);
  });
});

describe("/api/tutor and /api/chat", () => {
  test("missing session returns 401", async () => {
    const { env } = baseEnv();
    const tutor = await app.request("/api/tutor", jsonRequest("/api/tutor", { op: "question" }), env);
    const chat = await app.request("/api/chat", jsonRequest("/api/chat", { text: "hi" }), env);
    assert.equal(tutor.status, 401);
    assert.equal(chat.status, 401);
  });

  test("expired session returns 401", async () => {
    const { env } = baseEnv();
    const cookie = await sessionCookie(Date.now() - allowance.sessionMs - 5_000);
    const response = await app.request(
      "/api/tutor",
      jsonRequest("/api/tutor", { op: "question" }, { Cookie: cookie }),
      env,
    );
    assert.equal(response.status, 401);
  });

  test("invalid JSON and oversized bodies return 400", async () => {
    const { env } = baseEnv();
    const cookie = await sessionCookie();
    const bad = await app.request("/api/tutor", jsonRequest("/api/tutor", "{", { Cookie: cookie }), env);
    const array = await app.request("/api/chat", jsonRequest("/api/chat", "[]", { Cookie: cookie }), env);
    const huge = await app.request(
      "/api/chat",
      jsonRequest("/api/chat", `{"text":"${"x".repeat(allowance.bodyBytes.ask)}"}`, { Cookie: cookie }),
      env,
    );
    assert.equal(bad.status, 400);
    assert.equal(array.status, 400);
    assert.equal(huge.status, 400);
  });

  test("Gate refusal returns 429", async () => {
    const { env } = baseEnv({
      GATE: stubGate(async () => Response.json({ ok: false, reason: "ask" })),
    });
    const cookie = await sessionCookie();
    const tutor = await app.request(
      "/api/tutor",
      jsonRequest("/api/tutor", { op: "question", level: "beginner", context: lessonContext() }, { Cookie: cookie }),
      env,
    );
    const chat = await app.request(
      "/api/chat",
      jsonRequest("/api/chat", { text: "hello", t: 0.4, context: lessonContext() }, { Cookie: cookie }),
      env,
    );
    assert.equal(tutor.status, 429);
    assert.equal(chat.status, 429);
    assert.equal((await tutor.json()).error, allowanceCopy.askResting);
  });

  test("mocked Grok success and failure for tutor and chat", async () => {
    const { env } = baseEnv();
    const cookie = await sessionCookie();
    mockFetch(async (url, init) => {
      assert.match(url, /api\.x\.ai\/v1\/responses/);
      const payload = JSON.parse(String(init?.body ?? "{}"));
      if (payload.stream) {
        const sse = 'data: {"delta":"{\\"text\\":\\"The spring pulls back.\\"}"}\n\n';
        return new Response(sse, { status: 200, headers: { "content-type": "text/event-stream" } });
      }
      return Response.json({
        output: [{ content: [{ text: '{"prompt":"How high is the mass at 0.4 s?"}' }] }],
      });
    });

    const question = await app.request(
      "/api/tutor",
      jsonRequest("/api/tutor", { op: "question", level: "beginner", context: lessonContext() }, { Cookie: cookie }),
      env,
    );
    assert.equal(question.status, 200);
    assert.equal((await question.json()).prompt, "How high is the mass at 0.4 s?");

    const chat = await app.request(
      "/api/chat",
      jsonRequest("/api/chat", { text: "what pulls?", t: 0.4, context: lessonContext() }, { Cookie: cookie }),
      env,
    );
    assert.equal(chat.status, 200);
    const stream = await chat.text();
    assert.match(stream, /The spring pulls back/);

    mockFetch(async () => new Response("nope", { status: 500 }));
    const failedTutor = await app.request(
      "/api/tutor",
      jsonRequest("/api/tutor", { op: "question", level: "beginner", context: lessonContext() }, { Cookie: cookie }),
      env,
    );
    assert.equal(failedTutor.status, 502);

    const failedChat = await app.request(
      "/api/chat",
      jsonRequest("/api/chat", { text: "what pulls?", t: 0.4, context: lessonContext() }, { Cookie: cookie }),
      env,
    );
    assert.equal(failedChat.status, 200);
    assert.match(await failedChat.text(), /Grok request failed/);
  });
});

describe("/api/flight", () => {
  const CASE = {
    simulation: {
      controller: "mpc",
      gravity: 9.81,
      initial_z_pos: 300,
      initial_x_pos: 120,
      initial_y_pos: -80,
      initial_z_velocity: -20,
      initial_fuel: 600,
    },
  };

  test("missing FLIGHT_TOKEN returns 503", async () => {
    const { env } = baseEnv({ FLIGHT_TOKEN: undefined });
    const response = await app.request(
      "/api/flight",
      jsonRequest("/api/flight", CASE, { Cookie: await sessionCookie() }),
      env,
    );
    assert.equal(response.status, 503);
  });

  test("readFlightAsk fields are stored when the case is valid", async () => {
    const { env } = baseEnv({
      SUPABASE_URL: "https://supabase.test",
      SUPABASE_PUBLISHABLE_KEY: "pub",
      SUPABASE_FEEDBACK_KEY: "writer",
    });
    let stored = null;
    mockFetch(async (url, init) => {
      if (url.includes("/rest/v1/icarus_flight")) {
        stored = JSON.parse(String(init?.body ?? "{}"));
        return new Response(null, { status: 201 });
      }
      if (url.includes("flight.test")) {
        return new Response('{"t":0}\n', { status: 200, headers: { "content-type": "application/x-ndjson" } });
      }
      throw new Error(`unexpected fetch ${url}`);
    });
    const response = await app.request(
      "/api/flight",
      jsonRequest("/api/flight", CASE, { Cookie: await sessionCookie() }),
      env,
    );
    assert.equal(response.status, 200);
    await response.text();
    assert.equal(stored.controller, "mpc");
    assert.equal(stored.gravity, 9.81);
    assert.equal(stored.height_m, 300);
    assert.equal(stored.downrange_m, 120);
    assert.equal(stored.crossrange_m, -80);
    assert.equal(stored.descent_mps, -20);
    assert.equal(stored.fuel_kg, 600);
    assert.equal(stored.browser_id, BROWSER);
    assert.equal(stored.sid, SID);
  });

  test("Gate admit happens and release runs after a finished stream", async () => {
    const { env, live } = baseEnv();
    mockFetch(async (url) => {
      assert.match(url, /flight\.test/);
      return new Response('{"t":0}\n{"t":1}\n', {
        status: 200,
        headers: { "content-type": "application/x-ndjson" },
      });
    });
    const response = await app.request(
      "/api/flight",
      jsonRequest("/api/flight", CASE, { Cookie: await sessionCookie() }),
      env,
    );
    assert.equal(response.status, 200);
    await response.text();
    await waitFor(() => live.ops.some((op) => op.op === "release"), "release after stream close");
    assert.equal(live.ops.some((op) => op.op === "admit" && op.kind === "flight"), true);
  });

  test("release runs when the upstream flight call fails", async () => {
    const { env, live } = baseEnv();
    mockFetch(async () => new Response("busy", { status: 503 }));
    const response = await app.request(
      "/api/flight",
      jsonRequest("/api/flight", CASE, { Cookie: await sessionCookie() }),
      env,
    );
    assert.equal(response.status, 503);
    await waitFor(() => live.ops.some((op) => op.op === "release"), "release after upstream error");
  });

  test("release runs when the client cancels the stream", async () => {
    const { env, live } = baseEnv();
    mockFetch(async () => {
      const stream = new ReadableStream({
        start(controller) {
          controller.enqueue(new TextEncoder().encode('{"t":0}\n'));
        },
      });
      return new Response(stream, { status: 200, headers: { "content-type": "application/x-ndjson" } });
    });
    const response = await app.request(
      "/api/flight",
      jsonRequest("/api/flight", CASE, { Cookie: await sessionCookie() }),
      env,
    );
    assert.equal(response.status, 200);
    await response.body.cancel();
    await waitFor(() => live.ops.some((op) => op.op === "release"), "release after stream cancel");
  });
});

describe("/api/feedback", () => {
  test("payload length and shape are checked by readFeedback", async () => {
    const { env } = baseEnv({
      SUPABASE_URL: "https://supabase.test",
      SUPABASE_PUBLISHABLE_KEY: "pub",
      SUPABASE_FEEDBACK_KEY: "writer",
    });
    const cookie = await sessionCookie();
    const empty = await app.request(
      "/api/feedback",
      jsonRequest("/api/feedback", { note: "  ", path: "/lab" }, { Cookie: cookie }),
      env,
    );
    const long = await app.request(
      "/api/feedback",
      jsonRequest("/api/feedback", { note: "x".repeat(2001), path: "/lab" }, { Cookie: cookie }),
      env,
    );
    const badPath = await app.request(
      "/api/feedback",
      jsonRequest("/api/feedback", { note: "ok", path: "lab" }, { Cookie: cookie }),
      env,
    );
    const huge = await app.request(
      "/api/feedback",
      jsonRequest("/api/feedback", `{"note":"${"x".repeat(allowance.bodyBytes.feedback)}","path":"/lab"}`, {
        Cookie: cookie,
      }),
      env,
    );
    assert.equal(empty.status, 400);
    assert.equal(long.status, 400);
    assert.equal(badPath.status, 400);
    assert.equal(huge.status, 400);
  });

  test("Gate rate limit returns 429", async () => {
    const { env } = baseEnv({
      SUPABASE_URL: "https://supabase.test",
      SUPABASE_PUBLISHABLE_KEY: "pub",
      SUPABASE_FEEDBACK_KEY: "writer",
      GATE: stubGate(async () => Response.json({ ok: false, reason: "ask" })),
    });
    const response = await app.request(
      "/api/feedback",
      jsonRequest("/api/feedback", { note: "The lab loaded.", path: "/lab" }, { Cookie: await sessionCookie() }),
      env,
    );
    assert.equal(response.status, 429);
    assert.equal((await response.json()).error, allowanceCopy.feedbackResting);
  });

  test("Supabase insert mock stores a valid note", async () => {
    const { env } = baseEnv({
      SUPABASE_URL: "https://supabase.test",
      SUPABASE_PUBLISHABLE_KEY: "pub",
      SUPABASE_FEEDBACK_KEY: "writer",
    });
    let stored = null;
    mockFetch(async (url, init) => {
      assert.match(url, /\/rest\/v1\/icarus_feedback/);
      stored = JSON.parse(String(init?.body ?? "{}"));
      return new Response(null, { status: 201 });
    });
    const response = await app.request(
      "/api/feedback",
      jsonRequest(
        "/api/feedback",
        { note: "The lab loaded.", email: "abhi@example.com", path: "/lab" },
        { Cookie: await sessionCookie() },
      ),
      env,
    );
    assert.equal(response.status, 204);
    assert.deepEqual(stored, { note: "The lab loaded.", email: "abhi@example.com", path: "/lab" });
  });
});

describe("Gate Durable Object", () => {
  async function call(gate, body) {
    return gate.fetch(
      new Request("https://gate.internal/admit", {
        method: "POST",
        body: JSON.stringify(body),
      }),
    );
  }

  test("slot acquire, same-browser replace, and release", async () => {
    const gate = new Gate({ storage: memoryStorage() });
    const first = await (await call(gate, { op: "admit", kind: "flight", sid: "a", ip: "1.1.1.1" })).json();
    assert.equal(first.ok, true);
    const replace = await (await call(gate, { op: "admit", kind: "flight", sid: "a", ip: "1.1.1.1" })).json();
    assert.equal(replace.ok, true);
    assert.equal(replace.ticket, first.ticket + 1);

    const others = [];
    for (let i = 0; i < allowance.landingsAtOnce - 1; i += 1) {
      const row = await (await call(gate, { op: "admit", kind: "flight", sid: `s${i}`, ip: "1.1.1.1" })).json();
      others.push(row);
      assert.equal(row.ok, true);
    }
    const blocked = await (await call(gate, { op: "admit", kind: "flight", sid: "overflow", ip: "8.8.8.8" })).json();
    assert.equal(blocked.ok, false);
    assert.equal(blocked.reason, "burn");

    await call(gate, { op: "release", ticket: replace.ticket });
    const after = await (await call(gate, { op: "admit", kind: "flight", sid: "overflow", ip: "8.8.8.8" })).json();
    assert.equal(after.ok, true);
  });

  test("session and IP cooldown windows refuse the next call", async () => {
    const gate = new Gate({ storage: memoryStorage() });
    for (let i = 0; i < allowance.perBrowser.asks; i += 1) {
      const row = await (await call(gate, { op: "admit", kind: "chat", sid: "browser", ip: "9.9.9.9" })).json();
      assert.equal(row.ok, true);
    }
    const sessionCap = await (await call(gate, { op: "admit", kind: "chat", sid: "browser", ip: "9.9.9.9" })).json();
    assert.equal(sessionCap.ok, false);
    assert.equal(sessionCap.reason, "ask");

    const ipGate = new Gate({ storage: memoryStorage() });
    for (let i = 0; i < allowance.perNetwork.asks; i += 1) {
      const row = await (
        await call(ipGate, { op: "admit", kind: "chat", sid: `sid-${i}`, ip: "3.3.3.3" })
      ).json();
      assert.equal(row.ok, true);
    }
    const ipCap = await (await call(ipGate, { op: "admit", kind: "chat", sid: "sid-new", ip: "3.3.3.3" })).json();
    assert.equal(ipCap.ok, false);
  });

  test("expired flight holds free the slot after landingLockMs", async () => {
    const realNow = Date.now;
    let now = 1_800_000_000_000;
    Date.now = () => now;
    try {
      const gate = new Gate({ storage: memoryStorage() });
      for (let i = 0; i < allowance.landingsAtOnce; i += 1) {
        const row = await (await call(gate, { op: "admit", kind: "flight", sid: `hold-${i}`, ip: "4.4.4.4" })).json();
        assert.equal(row.ok, true);
      }
      const blocked = await (await call(gate, { op: "admit", kind: "flight", sid: "later", ip: "4.4.4.4" })).json();
      assert.equal(blocked.ok, false);
      now += allowance.landingLockMs + 1;
      const opened = await (await call(gate, { op: "admit", kind: "flight", sid: "later", ip: "4.4.4.4" })).json();
      assert.equal(opened.ok, true);
    } finally {
      Date.now = realNow;
    }
  });

  test("hour buckets expire so a capped session can ask again", async () => {
    const realNow = Date.now;
    let now = 1_800_000_000_000;
    Date.now = () => now;
    try {
      const gate = new Gate({ storage: memoryStorage() });
      for (let i = 0; i < allowance.perBrowser.asks; i += 1) {
        const row = await (await call(gate, { op: "admit", kind: "chat", sid: "ttl", ip: "5.5.5.5" })).json();
        assert.equal(row.ok, true);
      }
      const blocked = await (await call(gate, { op: "admit", kind: "chat", sid: "ttl", ip: "5.5.5.5" })).json();
      assert.equal(blocked.ok, false);
      now += 2 * allowance.sessionMs + 1;
      const opened = await (await call(gate, { op: "admit", kind: "chat", sid: "ttl", ip: "5.5.5.5" })).json();
      assert.equal(opened.ok, true);
    } finally {
      Date.now = realNow;
    }
  });
});

describe("/api/chat Launch Reliability Graph grounding", () => {
  test("injects Launch Reliability Graph context for COPV and CRS-7 questions", async () => {
    const { env } = baseEnv();
    const cookie = await sessionCookie();
    let grounded = "";
    mockFetch(async (url, init) => {
      assert.match(url, /api\.x\.ai\/v1\/responses/);
      const payload = JSON.parse(String(init?.body ?? "{}"));
      grounded = String(payload.input?.[0]?.content ?? "");
      const sse = 'data: {"delta":"{\\"text\\":\\"The COPV strut failed on CRS-7.\\"}"}\n\n';
      return new Response(sse, { status: 200, headers: { "content-type": "text/event-stream" } });
    });
    const chat = await app.request(
      "/api/chat",
      jsonRequest(
        "/api/chat",
        {
          text: "What links COPV failures to Falcon 9 CRS-7 and NASA qualification standards?",
          t: 0.4,
          context: lessonContext(),
        },
        { Cookie: cookie },
      ),
      env,
    );
    assert.equal(chat.status, 200);
    assert.match(await chat.text(), /COPV strut failed/);
    assert.match(grounded, /Launch Reliability Graph context/);
    assert.match(grounded, /COPV|copv|CRS-7|Falcon/i);
  });

  test("leaves unrelated spring questions without an RPL block", async () => {
    const { env } = baseEnv();
    const cookie = await sessionCookie();
    let grounded = "";
    mockFetch(async (_url, init) => {
      const payload = JSON.parse(String(init?.body ?? "{}"));
      grounded = String(payload.input?.[0]?.content ?? "");
      const sse = 'data: {"delta":"{\\"text\\":\\"The spring pulls back.\\"}"}\n\n';
      return new Response(sse, { status: 200, headers: { "content-type": "text/event-stream" } });
    });
    const chat = await app.request(
      "/api/chat",
      jsonRequest("/api/chat", { text: "what pulls?", t: 0.4, context: lessonContext() }, { Cookie: cookie }),
      env,
    );
    assert.equal(chat.status, 200);
    assert.equal(grounded.includes("Launch Reliability Graph context"), false);
  });

  test("mode=lab uses Lab Reliability Engineer prompt, multi-turn history, D1 booster counts, and returns grounded metadata", async () => {
    const { env } = baseEnv();
    env.LAB_DB = {
      prepare() {
        return {
          bind() {
            return {
              async all() {
                return {
                  results: [
                    { mission: "Starlink Group 10-99", launch_utc: "2026-11-20T00:00:00Z", landing_type: "ASDS" },
                    { mission: "Crew-4", launch_utc: "2022-04-27T00:00:00Z", landing_type: "ASDS" },
                  ],
                };
              },
            };
          },
        };
      },
    };
    const cookie = await sessionCookie();
    let sentInstructions = "";
    let sentUser = "";
    mockFetch(async (url, init) => {
      assert.match(url, /api\.x\.ai\/v1\/responses/);
      const payload = JSON.parse(String(init?.body ?? "{}"));
      sentInstructions = String(payload.instructions ?? "");
      sentUser = String(payload.input?.[0]?.content ?? "");
      const sse = 'data: {"delta":"{\\"text\\":\\"COPV strut failure on CRS-7 links directly to NASA-STD-5019A.\\"}"}\n\n';
      return new Response(sse, { status: 200, headers: { "content-type": "text/event-stream" } });
    });

    const chat = await app.request(
      "/api/chat",
      jsonRequest(
        "/api/chat",
        {
          mode: "lab",
          page: "systems",
          text: "How does COPV connect to CRS-7, DFMEA RPN, booster B1067, and NASA-STD-5019A?",
          history: [{ role: "user", text: "Show top tank failure modes." }],
        },
        { Cookie: cookie },
      ),
      env,
    );
    assert.equal(chat.status, 200);
    const body = await chat.text();
    assert.match(body, /COPV strut failure on CRS-7/);
    assert.match(body, /"grounded":/);
    assert.match(body, /Launch Reliability Graph/);
    assert.match(sentInstructions, /Icarus-S Lab/);
    assert.equal(sentInstructions.includes("You are in Rocket Dynamics now"), false);
    assert.equal(sentInstructions.includes("Reliability Physics Library"), false);
    assert.match(sentUser, /Shortest cross-domain graph paths:/);
    assert.match(sentUser, /RPN=/);
    assert.match(sentUser, /Booster B1067: 2 flights/);
    assert.match(sentUser, /Recent conversation:/);
  });
});
