import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { Hono } from "hono";
import { verifyAccessJwt, verifyAccessRequest } from "./access.ts";
import { mountLabRoutes } from "./lab.ts";

const TEAM = "https://icarus-lab-test.cloudflareaccess.com";
const AUD = "lab-aud-tag";
const NOW_MS = 1_800_000_000_000;

function b64url(bytes) {
  const buf = Buffer.from(bytes);
  return buf.toString("base64").replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/g, "");
}

function b64urlJson(value) {
  return b64url(Buffer.from(JSON.stringify(value)));
}

async function makeRsa() {
  const pair = await crypto.subtle.generateKey(
    {
      name: "RSASSA-PKCS1-v1_5",
      modulusLength: 2048,
      publicExponent: new Uint8Array([1, 0, 1]),
      hash: "SHA-256",
    },
    true,
    ["sign", "verify"],
  );
  const jwk = await crypto.subtle.exportKey("jwk", pair.publicKey);
  return { pair, jwk };
}

async function signJwt(privateKey, { kid, claims }) {
  const header = b64urlJson({ alg: "RS256", kid, typ: "JWT" });
  const payload = b64urlJson(claims);
  const data = new TextEncoder().encode(`${header}.${payload}`);
  const signature = await crypto.subtle.sign("RSASSA-PKCS1-v1_5", privateKey, data);
  return `${header}.${payload}.${b64url(signature)}`;
}

function claims(overrides = {}) {
  return {
    aud: [AUD],
    email: "abhi@example.com",
    exp: Math.floor(NOW_MS / 1000) + 600,
    iat: Math.floor(NOW_MS / 1000) - 10,
    iss: TEAM,
    nbf: Math.floor(NOW_MS / 1000) - 10,
    sub: "user-1",
    ...overrides,
  };
}

function jwksFetch(keysByCall) {
  let calls = 0;
  const fetchImpl = async (input) => {
    const url = String(input);
    assert.equal(url, `${TEAM}/cdn-cgi/access/certs`);
    const keys = keysByCall[Math.min(calls, keysByCall.length - 1)];
    calls += 1;
    return Response.json({ keys });
  };
  fetchImpl.calls = () => calls;
  return fetchImpl;
}

function rsaJwk(jwk, kid) {
  return { kty: "RSA", kid, alg: "RS256", use: "sig", n: jwk.n, e: jwk.e };
}

function memoryDb(rows) {
  return {
    prepare(sql) {
      const statement = {
        bound: [],
        bind(...values) {
          statement.bound = values;
          return statement;
        },
        async all() {
          let results = rows.slice();
          if (sql.includes("visibility = 'public'")) {
            results = results.filter((row) => row.visibility === "public");
          }
          let bindIndex = 0;
          if (sql.includes("vehicle = ?")) {
            const vehicle = statement.bound[bindIndex++];
            results = results.filter((row) => row.vehicle === vehicle);
          }
          if (sql.includes("booster_serial = ?")) {
            const serial = statement.bound[bindIndex++];
            results = results.filter((row) => row.booster_serial === serial);
          }
          if (sql.includes("landing_type = ?")) {
            const landingType = statement.bound[bindIndex++];
            results = results.filter((row) => row.landing_type === landingType);
          }
          return { results };
        },
        async first() {
          const id = statement.bound[0];
          return rows.find((row) => row.flight_id === id) ?? null;
        },
      };
      return statement;
    },
  };
}

function memoryR2(objects) {
  return {
    async get(key) {
      const body = objects.get(key);
      if (body === undefined) return null;
      return { body: new Response(body).body, httpEtag: `"etag-${key}"` };
    },
  };
}

const PUBLIC_FLIGHT = {
  flight_id: "public-series",
  vehicle: "falcon",
  kind: "series",
  rocket: "Falcon 9",
  mission: "Public hop",
  launch_utc: "2026-01-01T00:00:00Z",
  booster_serial: "B1000",
  landing_type: "RTLS",
  landing_site: "LZ-1",
  landing_outcome: "success",
  source_url: "https://example.com/public",
  booster_touchdown_t_s: 400,
  visibility: "public",
  r2_key: "series/falcon/public-series.json",
};

const PRIVATE_FLIGHT = {
  flight_id: "private-series",
  vehicle: "falcon",
  kind: "series",
  rocket: "Falcon 9",
  mission: "Private hop",
  launch_utc: "2026-10-13T10:33:44Z",
  booster_serial: "B1096",
  landing_type: "RTLS",
  landing_site: "LZ-40",
  landing_outcome: "success",
  source_url: "https://example.com/private",
  booster_touchdown_t_s: 441.206,
  visibility: "private",
  r2_key: "series/falcon/private-series.json",
  meta_json: JSON.stringify({
    flight_index_in_catalog: 8,
    mission_class: "dragon_crew_crs",
    cov_booster_speed_pct: 90.86,
    has_ocr_glitch: false,
    flags: ["S1_TRACKED_TO_TOUCHDOWN"],
  }),
};

const STARSHIP_FLIGHT = {
  flight_id: "2026-09-28_flight-14",
  vehicle: "starship",
  kind: "starship",
  rocket: "Starship V3",
  mission: "Starship Flight 14",
  launch_utc: "2026-09-28T12:48:59Z",
  booster_serial: "Booster 21",
  landing_type: "Ocean",
  landing_site: "Gulf of Mexico",
  landing_outcome: "success",
  source_url: "https://example.com/starship-14",
  booster_touchdown_t_s: 416.034,
  visibility: "private",
  r2_key: "series/starship/2026-09-28_flight-14.json",
  meta_json: "{not-json",
};

const FALCON_B1067 = {
  flight_id: "b1067-flight",
  vehicle: "falcon",
  kind: "flight",
  rocket: "Falcon 9",
  mission: "Starlink hop",
  launch_utc: "2026-02-01T00:00:00Z",
  booster_serial: "B1067",
  landing_type: "ASDS",
  landing_site: "OCISLY",
  landing_outcome: "success",
  source_url: "https://example.com/b1067",
  booster_touchdown_t_s: 510,
  visibility: "private",
  r2_key: "series/falcon/b1067-flight.json",
  meta_json: JSON.stringify({
    flight_index_in_catalog: 12,
    mission_class: "starlink_starshield",
    cov_booster_speed_pct: 88.1,
    has_ocr_glitch: true,
    flags: "NO_S2_TRACK;S1_TRACKED_TO_TOUCHDOWN",
  }),
};

function labApp(env, options) {
  const app = new Hono();
  mountLabRoutes(app, options);
  return {
    request(path, init) {
      return app.request(path, init, env);
    },
  };
}

describe("access.ts", () => {
  test("valid JWT returns email and sub", async () => {
    const { pair, jwk } = await makeRsa();
    const token = await signJwt(pair.privateKey, { kid: "kid-a", claims: claims() });
    const fetchImpl = jwksFetch([[rsaJwk(jwk, "kid-a")]]);
    const result = await verifyAccessJwt(token, { ACCESS_TEAM_DOMAIN: `${TEAM}/`, ACCESS_AUD: AUD }, {
      fetch: fetchImpl,
      now: () => NOW_MS,
    });
    assert.deepEqual(result, { ok: true, email: "abhi@example.com", sub: "user-1" });
  });

  test("expired JWT is rejected", async () => {
    const { pair, jwk } = await makeRsa();
    const issuer = `${TEAM}-exp`;
    const token = await signJwt(pair.privateKey, {
      kid: "kid-exp",
      claims: claims({ iss: issuer, exp: Math.floor(NOW_MS / 1000) - 31 }),
    });
    const result = await verifyAccessJwt(
      token,
      { ACCESS_TEAM_DOMAIN: issuer, ACCESS_AUD: AUD },
      {
        fetch: async () => Response.json({ keys: [rsaJwk(jwk, "kid-exp")] }),
        now: () => NOW_MS,
      },
    );
    assert.equal(result.ok, false);
    assert.equal(result.status, 403);
  });

  test("clock skew of 30 s still accepts a just-expired JWT", async () => {
    const { pair, jwk } = await makeRsa();
    const issuer = `${TEAM}-skew`;
    const token = await signJwt(pair.privateKey, {
      kid: "kid-skew",
      claims: claims({ iss: issuer, exp: Math.floor(NOW_MS / 1000) - 20 }),
    });
    const result = await verifyAccessJwt(
      token,
      { ACCESS_TEAM_DOMAIN: issuer, ACCESS_AUD: AUD },
      {
        fetch: async () => Response.json({ keys: [rsaJwk(jwk, "kid-skew")] }),
        now: () => NOW_MS,
      },
    );
    assert.equal(result.ok, true);
  });

  test("wrong aud is rejected", async () => {
    const { pair, jwk } = await makeRsa();
    const issuer = `${TEAM}-aud`;
    const token = await signJwt(pair.privateKey, {
      kid: "kid-aud",
      claims: claims({ iss: issuer, aud: ["other-aud"] }),
    });
    const result = await verifyAccessJwt(
      token,
      { ACCESS_TEAM_DOMAIN: issuer, ACCESS_AUD: AUD },
      {
        fetch: async () => Response.json({ keys: [rsaJwk(jwk, "kid-aud")] }),
        now: () => NOW_MS,
      },
    );
    assert.equal(result.ok, false);
    assert.equal(result.status, 403);
  });

  test("wrong iss is rejected", async () => {
    const { pair, jwk } = await makeRsa();
    const issuer = `${TEAM}-iss`;
    const token = await signJwt(pair.privateKey, {
      kid: "kid-iss",
      claims: claims({ iss: "https://other.cloudflareaccess.com" }),
    });
    const result = await verifyAccessJwt(
      token,
      { ACCESS_TEAM_DOMAIN: issuer, ACCESS_AUD: AUD },
      {
        fetch: async () => Response.json({ keys: [rsaJwk(jwk, "kid-iss")] }),
        now: () => NOW_MS,
      },
    );
    assert.equal(result.ok, false);
    assert.equal(result.status, 403);
  });

  test("unknown kid with a failed JWKS refresh returns 503", async () => {
    const first = await makeRsa();
    const second = await makeRsa();
    const issuer = `${TEAM}-stale`;
    let calls = 0;
    const fetchImpl = async () => {
      calls += 1;
      if (calls === 1) return Response.json({ keys: [rsaJwk(first.jwk, "kid-old")] });
      throw new Error("certs unavailable");
    };
    const env = { ACCESS_TEAM_DOMAIN: issuer, ACCESS_AUD: AUD };
    const cached = await verifyAccessJwt(
      await signJwt(first.pair.privateKey, { kid: "kid-old", claims: claims({ iss: issuer }) }),
      env,
      { fetch: fetchImpl, now: () => NOW_MS },
    );
    assert.equal(cached.ok, true);
    const unknown = await verifyAccessJwt(
      await signJwt(second.pair.privateKey, { kid: "kid-new", claims: claims({ iss: issuer }) }),
      env,
      { fetch: fetchImpl, now: () => NOW_MS },
    );
    assert.equal(unknown.ok, false);
    assert.equal(unknown.status, 503);
    const later = NOW_MS + 60 * 60 * 1000 + 1;
    const staleKnown = await verifyAccessJwt(
      await signJwt(first.pair.privateKey, {
        kid: "kid-old",
        claims: claims({ iss: issuer, exp: Math.floor(later / 1000) + 600 }),
      }),
      env,
      { fetch: fetchImpl, now: () => later },
    );
    assert.equal(staleKnown.ok, true);
  });

  test("unknown kid triggers one JWKS refresh", async () => {
    const first = await makeRsa();
    const second = await makeRsa();
    const issuer = `${TEAM}-refresh`;
    const token = await signJwt(second.pair.privateKey, {
      kid: "kid-new",
      claims: claims({ iss: issuer }),
    });
    let calls = 0;
    const fetchImpl = async () => {
      calls += 1;
      if (calls === 1) return Response.json({ keys: [rsaJwk(first.jwk, "kid-old")] });
      return Response.json({ keys: [rsaJwk(first.jwk, "kid-old"), rsaJwk(second.jwk, "kid-new")] });
    };
    const env = { ACCESS_TEAM_DOMAIN: issuer, ACCESS_AUD: AUD };
    const firstMiss = await verifyAccessJwt(
      await signJwt(first.pair.privateKey, { kid: "kid-old", claims: claims({ iss: issuer }) }),
      env,
      { fetch: fetchImpl, now: () => NOW_MS },
    );
    assert.equal(firstMiss.ok, true);
    const refreshed = await verifyAccessJwt(token, env, { fetch: fetchImpl, now: () => NOW_MS });
    assert.equal(refreshed.ok, true);
    assert.equal(calls, 2);
  });

  test("missing config fails closed", async () => {
    const result = await verifyAccessJwt("a.b.c", {}, { now: () => NOW_MS });
    assert.deepEqual(result, { ok: false, status: 503, error: "Cloudflare Access is not configured" });
  });

  test("LAB_DEV_BYPASS_AUTH=1 skips JWT checks", async () => {
    const request = new Request("https://icarus.local/api/lab/flights");
    const result = await verifyAccessRequest(request, { LAB_DEV_BYPASS_AUTH: "1" });
    assert.equal(result.ok, true);
    assert.equal(result.email, "dev@localhost");
  });

  test("cookie fallback reads CF_Authorization", async () => {
    const { pair, jwk } = await makeRsa();
    const issuer = `${TEAM}-cookie`;
    const token = await signJwt(pair.privateKey, {
      kid: "kid-cookie",
      claims: claims({ iss: issuer }),
    });
    const request = new Request("https://icarus.local/api/lab/flights", {
      headers: { Cookie: `CF_Authorization=${token}` },
    });
    const result = await verifyAccessRequest(
      request,
      { ACCESS_TEAM_DOMAIN: issuer, ACCESS_AUD: AUD },
      {
        fetch: async () => Response.json({ keys: [rsaJwk(jwk, "kid-cookie")] }),
        now: () => NOW_MS,
      },
    );
    assert.equal(result.ok, true);
  });
});

describe("/api/lab", () => {
  const objects = new Map([
    ["series/falcon/public-series.json", JSON.stringify({ flight_id: "public-series", series: [] })],
    ["series/falcon/private-series.json", JSON.stringify({ flight_id: "private-series", series: [{ t_s: 1 }] })],
    ["series/starship/2026-09-28_flight-14.json", JSON.stringify({ flight_id: "2026-09-28_flight-14", series: [{ t_s: 1 }] })],
    ["series/falcon/b1067-flight.json", JSON.stringify({ flight_id: "b1067-flight", series: [{ t_s: 2 }] })],
  ]);

  test("missing LAB_DB returns 503", async () => {
    const app = labApp({});
    const response = await app.request("/api/lab/flights");
    assert.equal(response.status, 503);
  });

  test("unauthenticated caller sees only public rows", async () => {
    const app = labApp({
      LAB_DB: memoryDb([PUBLIC_FLIGHT, PRIVATE_FLIGHT]),
      LAB_R2: memoryR2(objects),
    });
    const response = await app.request("/api/lab/flights");
    assert.equal(response.status, 200);
    const body = await response.json();
    assert.equal(body.authenticated, false);
    assert.equal(body.email, null);
    assert.deepEqual(
      body.flights.map((flight) => flight.flight_id),
      ["public-series"],
    );
    assert.equal(JSON.stringify(body).includes("private-series"), false);
    assert.equal(JSON.stringify(body).includes("Private hop"), false);
  });

  test("unauthenticated caller gets 401 on private series", async () => {
    const app = labApp({
      LAB_DB: memoryDb([PUBLIC_FLIGHT, PRIVATE_FLIGHT]),
      LAB_R2: memoryR2(objects),
      ACCESS_TEAM_DOMAIN: TEAM,
      ACCESS_AUD: AUD,
    });
    const response = await app.request("/api/lab/flights/private-series/series");
    assert.equal(response.status, 401);
  });

  test("invalid JWT on private series returns 403", async () => {
    const app = labApp(
      {
        LAB_DB: memoryDb([PUBLIC_FLIGHT, PRIVATE_FLIGHT]),
        LAB_R2: memoryR2(objects),
        ACCESS_TEAM_DOMAIN: `${TEAM}-bad`,
        ACCESS_AUD: AUD,
      },
      {
        fetch: async () => Response.json({ keys: [] }),
        now: () => NOW_MS,
      },
    );
    const response = await app.request("/api/lab/flights/private-series/series", {
      headers: { "Cf-Access-Jwt-Assertion": "not-a-jwt" },
    });
    assert.equal(response.status, 403);
  });

  test("authenticated caller sees both rows and private series revalidates with ETag/304", async () => {
    const { pair, jwk } = await makeRsa();
    const issuer = `${TEAM}-api`;
    const token = await signJwt(pair.privateKey, { kid: "kid-api", claims: claims({ iss: issuer }) });
    const app = labApp(
      {
        LAB_DB: memoryDb([PUBLIC_FLIGHT, PRIVATE_FLIGHT]),
        LAB_R2: memoryR2(objects),
        ACCESS_TEAM_DOMAIN: issuer,
        ACCESS_AUD: AUD,
      },
      {
        fetch: async () => Response.json({ keys: [rsaJwk(jwk, "kid-api")] }),
        now: () => NOW_MS,
      },
    );
    const catalog = await app.request("/api/lab/flights", {
      headers: { "Cf-Access-Jwt-Assertion": token },
    });
    assert.equal(catalog.status, 200);
    const body = await catalog.json();
    assert.equal(body.authenticated, true);
    assert.equal(body.email, "abhi@example.com");
    assert.deepEqual(
      body.flights.map((flight) => flight.flight_id).sort(),
      ["private-series", "public-series"],
    );

    const series = await app.request("/api/lab/flights/private-series/series", {
      headers: { "Cf-Access-Jwt-Assertion": token },
    });
    assert.equal(series.status, 200);
    assert.equal(series.headers.get("Cache-Control"), "private, no-cache");
    assert.equal(series.headers.get("Vary"), "Cookie, Cf-Access-Jwt-Assertion");
    const etag = series.headers.get("ETag");
    assert.ok(etag);
    const payload = await series.json();
    assert.equal(payload.flight_id, "private-series");

    const notModified = await app.request("/api/lab/flights/private-series/series", {
      headers: { "Cf-Access-Jwt-Assertion": token, "If-None-Match": etag },
    });
    assert.equal(notModified.status, 304);
  });

  test("missing flight and missing object return 404", async () => {
    const app = labApp({
      LAB_DB: memoryDb([PUBLIC_FLIGHT, { ...PRIVATE_FLIGHT, r2_key: "series/falcon/missing.json" }]),
      LAB_R2: memoryR2(objects),
      LAB_DEV_BYPASS_AUTH: "1",
    });
    const unknown = await app.request("/api/lab/flights/no-such-flight/series");
    assert.equal(unknown.status, 404);
    const missingObject = await app.request("/api/lab/flights/private-series/series");
    assert.equal(missingObject.status, 404);
  });

  test("public series is readable without Access", async () => {
    const app = labApp({
      LAB_DB: memoryDb([PUBLIC_FLIGHT, PRIVATE_FLIGHT]),
      LAB_R2: memoryR2(objects),
    });
    const response = await app.request("/api/lab/flights/public-series/series");
    assert.equal(response.status, 200);
    const payload = await response.json();
    assert.equal(payload.flight_id, "public-series");
  });

  test("authenticated catalog returns parsed meta and filters by vehicle, serial, and landing type", async () => {
    const app = labApp({
      LAB_DB: memoryDb([PUBLIC_FLIGHT, PRIVATE_FLIGHT, STARSHIP_FLIGHT, FALCON_B1067]),
      LAB_R2: memoryR2(objects),
      LAB_DEV_BYPASS_AUTH: "1",
    });
    const catalog = await app.request("/api/lab/flights");
    assert.equal(catalog.status, 200);
    const body = await catalog.json();
    const crs = body.flights.find((flight) => flight.flight_id === "private-series");
    assert.deepEqual(crs.meta, {
      flight_index: 8,
      mission_class: "dragon_crew_crs",
      cov_speed_pct: 90.86,
      has_ocr_glitch: false,
      flags: ["S1_TRACKED_TO_TOUCHDOWN"],
    });
    const broken = body.flights.find((flight) => flight.flight_id === "2026-09-28_flight-14");
    assert.deepEqual(broken.meta, {
      flight_index: null,
      mission_class: null,
      cov_speed_pct: null,
      has_ocr_glitch: false,
      flags: [],
    });
    const flagged = body.flights.find((flight) => flight.flight_id === "b1067-flight");
    assert.equal(flagged.meta.has_ocr_glitch, true);
    assert.deepEqual(flagged.meta.flags, ["NO_S2_TRACK", "S1_TRACKED_TO_TOUCHDOWN"]);

    const starship = await app.request("/api/lab/flights?vehicle=starship");
    const starshipBody = await starship.json();
    assert.deepEqual(
      starshipBody.flights.map((flight) => flight.flight_id),
      ["2026-09-28_flight-14"],
    );

    const serial = await app.request("/api/lab/flights?serial=B1067");
    const serialBody = await serial.json();
    assert.deepEqual(
      serialBody.flights.map((flight) => flight.flight_id),
      ["b1067-flight"],
    );

    const rtls = await app.request("/api/lab/flights?vehicle=falcon&landing_type=RTLS");
    const rtlsBody = await rtls.json();
    assert.deepEqual(
      rtlsBody.flights.map((flight) => flight.flight_id).sort(),
      ["private-series", "public-series"],
    );
  });

  test("unauthenticated caller cannot see private Starship or Falcon rows", async () => {
    const app = labApp({
      LAB_DB: memoryDb([PUBLIC_FLIGHT, PRIVATE_FLIGHT, STARSHIP_FLIGHT, FALCON_B1067]),
      LAB_R2: memoryR2(objects),
      ACCESS_TEAM_DOMAIN: TEAM,
      ACCESS_AUD: AUD,
    });
    const catalog = await app.request("/api/lab/flights?vehicle=starship");
    assert.equal(catalog.status, 200);
    const body = await catalog.json();
    assert.equal(body.authenticated, false);
    assert.deepEqual(body.flights, []);
    assert.equal(JSON.stringify(body).includes("Starship Flight 14"), false);
    assert.equal(JSON.stringify(body).includes("b1067-flight"), false);

    const starshipSeries = await app.request("/api/lab/flights/2026-09-28_flight-14/series");
    assert.equal(starshipSeries.status, 401);
    const falconSeries = await app.request("/api/lab/flights/b1067-flight/series");
    assert.equal(falconSeries.status, 401);
  });

  test("malformed meta_json does not drop the catalog row", async () => {
    const app = labApp({
      LAB_DB: memoryDb([{ ...PRIVATE_FLIGHT, meta_json: "[]" }, { ...PUBLIC_FLIGHT, meta_json: null }]),
      LAB_R2: memoryR2(objects),
      LAB_DEV_BYPASS_AUTH: "1",
    });
    const response = await app.request("/api/lab/flights");
    assert.equal(response.status, 200);
    const body = await response.json();
    assert.equal(body.flights.length, 2);
    for (const flight of body.flights) {
      assert.deepEqual(flight.meta, {
        flight_index: null,
        mission_class: null,
        cov_speed_pct: null,
        has_ocr_glitch: false,
        flags: [],
      });
    }
  });

  test("datasets endpoint gates private datasets, serves public datasets with ETag/304, and rejects unknown names", async () => {
    const { pair, jwk } = await makeRsa();
    const datasetObjects = new Map([
      ["datasets/materials.json", JSON.stringify({ ok: "materials" })],
      ["datasets/fleet_health.json", JSON.stringify({ ok: "fleet" })],
    ]);
    const bucket = {
      async get(key) {
        const body = datasetObjects.get(key);
        if (body === undefined) return null;
        return { body: new Response(body).body, httpEtag: `"etag-${key}"` };
      },
    };
    const app = labApp(
      {
        LAB_DB: memoryDb([]),
        LAB_R2: bucket,
        ACCESS_TEAM_DOMAIN: TEAM,
        ACCESS_AUD: AUD,
      },
      { now: () => NOW_MS, fetch: jwksFetch([[rsaJwk(jwk, "k-ds")]]) },
    );

    const unknown = await app.request("/api/lab/datasets/secret.json");
    assert.equal(unknown.status, 404);

    const pub = await app.request("/api/lab/datasets/materials.json");
    assert.equal(pub.status, 200);
    assert.equal(pub.headers.get("etag"), '"etag-datasets/materials.json"');
    assert.match(pub.headers.get("cache-control") ?? "", /public/);
    assert.deepEqual(await pub.json(), { ok: "materials" });

    const notModified = await app.request("/api/lab/datasets/materials.json", {
      headers: { "If-None-Match": '"etag-datasets/materials.json"' },
    });
    assert.equal(notModified.status, 304);

    const blockedPrivate = await app.request("/api/lab/datasets/fleet_health.json");
    assert.equal(blockedPrivate.status, 401);

    const token = await signJwt(pair.privateKey, { kid: "k-ds", claims: claims() });
    const authedPrivate = await app.request("/api/lab/datasets/fleet_health.json", {
      headers: { "Cf-Access-Jwt-Assertion": token },
    });
    assert.equal(authedPrivate.status, 200);
    assert.equal(authedPrivate.headers.get("cache-control"), "private, no-cache");
    assert.deepEqual(await authedPrivate.json(), { ok: "fleet" });
  });
});
