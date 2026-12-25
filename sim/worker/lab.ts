import type { Context, Hono } from "hono";
import {
  accessBypassEnabled,
  accessTokenFromRequest,
  verifyAccessJwt,
  verifyAccessRequest,
  type AccessEnv,
  type AccessVerifyOptions,
} from "./access.ts";
import { errorDetail, logError } from "./logger.ts";

export type LabStatement = {
  bind(...values: unknown[]): LabStatement;
  all<T = Record<string, unknown>>(): Promise<{ results?: T[] }>;
  first<T = Record<string, unknown>>(): Promise<T | null>;
};

export type LabDatabase = {
  prepare(query: string): LabStatement;
};

export type LabObject = {
  body: ReadableStream<Uint8Array> | null;
  httpEtag?: string;
  etag?: string;
};

export type LabBucket = {
  get(key: string): Promise<LabObject | null>;
};

const DATASET_VISIBILITY: Record<string, "public" | "private"> = {
  "failure_atlas.json": "public",
  "forensic_lessons.json": "public",
  "materials.json": "public",
  "materials_reliability_props.json": "public",
  "qual_standards.json": "public",
  "survival_runs.json": "public",
  "survival_study.json": "public",
  "weibull_summary.json": "public",
  "fleet_health.json": "private",
  "rpl_full.json": "private",
};

function objectEtag(object: LabObject): string | null {
  if (typeof object.httpEtag === "string" && object.httpEtag.length > 0) return object.httpEtag;
  if (typeof object.etag === "string" && object.etag.length > 0) return `"${object.etag}"`;
  return null;
}

function etagMatches(header: string | null, etag: string | null): boolean {
  if (!header || !etag) return false;
  const clean = (v: string) => v.trim().replace(/^W\//, "");
  const target = clean(etag);
  return header
    .split(",")
    .map(clean)
    .some((candidate) => candidate === "*" || candidate === target);
}

export type LabBindings = AccessEnv & {
  LAB_DB?: LabDatabase;
  LAB_R2?: LabBucket;
};

type FlightRow = {
  flight_id: string;
  vehicle: string;
  kind: string;
  rocket: string | null;
  mission: string;
  launch_utc: string | null;
  booster_serial: string | null;
  landing_type: string | null;
  landing_site: string | null;
  landing_outcome: string | null;
  source_url: string | null;
  booster_touchdown_t_s: number | null;
  visibility: "public" | "private";
  r2_key: string;
  meta_json?: string | null;
};

export type LabMeta = {
  flight_index: number | null;
  mission_class: string | null;
  cov_speed_pct: number | null;
  has_ocr_glitch: boolean;
  flags: string[];
};

const CATALOG_COLUMNS =
  "flight_id, vehicle, kind, rocket, mission, launch_utc, booster_serial, landing_type, landing_site, landing_outcome, source_url, booster_touchdown_t_s, visibility, meta_json";

const NO_STORE = { "Cache-Control": "no-store" };

export function mountLabRoutes<E extends LabBindings>(
  app: Hono<{ Bindings: E }>,
  options: AccessVerifyOptions = {},
): void {
  app.get("/api/lab/flights", async (c) => {
    const db = c.env.LAB_DB;
    if (!db) return Response.json({ error: "LAB_DB is not bound" }, { status: 503, headers: NO_STORE });

    const session = await catalogSession(c.req.raw, c.env, options);
    const filters = catalogFilters(c);
    try {
      const clauses: string[] = [];
      const binds: unknown[] = [];
      if (!session.authenticated) clauses.push("visibility = 'public'");
      if (filters.vehicle) {
        clauses.push("vehicle = ?");
        binds.push(filters.vehicle);
      }
      if (filters.serial) {
        clauses.push("booster_serial = ?");
        binds.push(filters.serial);
      }
      if (filters.landing_type) {
        clauses.push("landing_type = ?");
        binds.push(filters.landing_type);
      }
      const where = clauses.length ? ` WHERE ${clauses.join(" AND ")}` : "";
      const query = `SELECT ${CATALOG_COLUMNS} FROM flights${where} ORDER BY launch_utc IS NULL, launch_utc DESC, flight_id`;
      const statement = db.prepare(query);
      const bound = binds.length ? statement.bind(...binds) : statement;
      const result = await bound.all<FlightRow>();
      const flights = (result.results ?? []).map(publicFlight);
      return Response.json(
        { authenticated: session.authenticated, email: session.email, flights },
        { headers: NO_STORE },
      );
    } catch (error) {
      logError("lab.catalog.query_error", { detail: errorDetail(error) });
      return Response.json({ error: "The flight catalog could not be read." }, { status: 503, headers: NO_STORE });
    }
  });

  app.get("/api/lab/datasets/:name", async (c) => {
    const bucket = c.env.LAB_R2;
    if (!bucket) return Response.json({ error: "LAB_R2 is not bound" }, { status: 503, headers: NO_STORE });

    const name = c.req.param("name") ?? "";
    const visibility = DATASET_VISIBILITY[name];
    if (!visibility) {
      return Response.json({ error: "Unknown dataset." }, { status: 404, headers: NO_STORE });
    }

    if (visibility === "private") {
      const gate = await verifyAccessRequest(c.req.raw, c.env, options);
      if (!gate.ok) {
        return Response.json({ error: gate.error }, { status: gate.status, headers: NO_STORE });
      }
    }

    let object: LabObject | null;
    try {
      object = await bucket.get(`datasets/${name}`);
    } catch (error) {
      logError("lab.dataset.r2_error", { dataset: name, detail: errorDetail(error) });
      return Response.json({ error: "The dataset could not be read." }, { status: 503, headers: NO_STORE });
    }
    if (!object || !object.body) {
      return Response.json({ error: "The dataset is missing." }, { status: 404, headers: NO_STORE });
    }

    const etag = objectEtag(object);
    const cacheControl =
      visibility === "private" ? "private, no-cache" : "public, max-age=300, stale-while-revalidate=86400";
    if (etagMatches(c.req.header("if-none-match") ?? null, etag)) {
      await object.body.cancel?.().catch(() => {});
      const headers = new Headers({ "Cache-Control": cacheControl, ETag: etag! });
      if (visibility === "private") headers.set("Vary", "Cookie, Cf-Access-Jwt-Assertion");
      return new Response(null, { status: 304, headers });
    }

    const headers = new Headers({
      "content-type": "application/json",
      "Cache-Control": cacheControl,
    });
    if (etag) headers.set("ETag", etag);
    if (visibility === "private") headers.set("Vary", "Cookie, Cf-Access-Jwt-Assertion");
    return new Response(object.body, { status: 200, headers });
  });

  app.get("/api/lab/flights/:flightId/series", async (c) => {
    const db = c.env.LAB_DB;
    const bucket = c.env.LAB_R2;
    if (!db) return Response.json({ error: "LAB_DB is not bound" }, { status: 503, headers: NO_STORE });
    if (!bucket) return Response.json({ error: "LAB_R2 is not bound" }, { status: 503, headers: NO_STORE });

    const flightId = c.req.param("flightId") ?? "";
    if (!flightId || flightId.length > 200) {
      return Response.json({ error: "Unknown flight." }, { status: 404, headers: NO_STORE });
    }

    let row: FlightRow | null;
    try {
      row = await db
        .prepare(
          "SELECT flight_id, visibility, r2_key, kind FROM flights WHERE flight_id = ?",
        )
        .bind(flightId)
        .first<FlightRow>();
    } catch (error) {
      logError("lab.series.db_error", { flightId, detail: errorDetail(error) });
      return Response.json({ error: "The flight catalog could not be read." }, { status: 503, headers: NO_STORE });
    }
    if (!row) return Response.json({ error: "Unknown flight." }, { status: 404, headers: NO_STORE });

    if (row.visibility === "private") {
      const gate = await verifyAccessRequest(c.req.raw, c.env, options);
      if (!gate.ok) {
        return Response.json({ error: gate.error }, { status: gate.status, headers: NO_STORE });
      }
    }

    let object: LabObject | null;
    try {
      object = await bucket.get(row.r2_key);
    } catch (error) {
      logError("lab.series.r2_error", { flightId, detail: errorDetail(error) });
      return Response.json({ error: "The series object could not be read." }, { status: 503, headers: NO_STORE });
    }
    if (!object || !object.body) {
      return Response.json({ error: "The series object is missing." }, { status: 404, headers: NO_STORE });
    }

    const etag = objectEtag(object);
    const cacheControl = row.visibility === "private" ? "private, no-cache" : "public, max-age=86400";
    if (etagMatches(c.req.header("if-none-match") ?? null, etag)) {
      await object.body.cancel?.().catch(() => {});
      const headers = new Headers({ "Cache-Control": cacheControl, ETag: etag! });
      if (row.visibility === "private") headers.set("Vary", "Cookie, Cf-Access-Jwt-Assertion");
      return new Response(null, { status: 304, headers });
    }

    const headers = new Headers({
      "content-type": "application/json",
      "Cache-Control": cacheControl,
    });
    if (etag) headers.set("ETag", etag);
    if (row.visibility === "private") headers.set("Vary", "Cookie, Cf-Access-Jwt-Assertion");
    return new Response(object.body, { status: 200, headers });
  });
}

function catalogFilters(c: Context): { vehicle: string | null; serial: string | null; landing_type: string | null } {
  return {
    vehicle: cleanQuery(c.req.query("vehicle")),
    serial: cleanQuery(c.req.query("serial")),
    landing_type: cleanQuery(c.req.query("landing_type")),
  };
}

function cleanQuery(value: string | undefined): string | null {
  if (!value) return null;
  const trimmed = value.trim();
  if (!trimmed || trimmed.length > 120) return null;
  return trimmed;
}

async function catalogSession(
  request: Request,
  env: LabBindings,
  options: AccessVerifyOptions,
): Promise<{ authenticated: boolean; email: string | null }> {
  if (accessBypassEnabled(env)) return { authenticated: true, email: "dev@localhost" };

  const token = accessTokenFromRequest(request);
  if (!token) return { authenticated: false, email: null };

  const verified = await verifyAccessJwt(token, env, options);
  if (!verified.ok) return { authenticated: false, email: null };
  return { authenticated: true, email: verified.email || null };
}

export function parseLabMeta(raw: unknown): LabMeta {
  const empty: LabMeta = {
    flight_index: null,
    mission_class: null,
    cov_speed_pct: null,
    has_ocr_glitch: false,
    flags: [],
  };
  if (raw === null || raw === undefined || raw === "") return empty;
  let parsed: unknown = raw;
  if (typeof raw === "string") {
    try {
      parsed = JSON.parse(raw);
    } catch {
      return empty;
    }
  }
  if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) return empty;
  const record = parsed as Record<string, unknown>;
  return {
    flight_index: finiteNumber(record.flight_index ?? record.flight_index_in_catalog),
    mission_class: stringOrNull(record.mission_class),
    cov_speed_pct: finiteNumber(record.cov_speed_pct ?? record.cov_booster_speed_pct),
    has_ocr_glitch: Boolean(record.has_ocr_glitch),
    flags: flagList(record.flags),
  };
}

function finiteNumber(value: unknown): number | null {
  if (typeof value === "number" && Number.isFinite(value)) return value;
  if (typeof value === "string" && value.trim()) {
    const number = Number(value);
    if (Number.isFinite(number)) return number;
  }
  return null;
}

function stringOrNull(value: unknown): string | null {
  if (typeof value !== "string") return null;
  const trimmed = value.trim();
  return trimmed || null;
}

function flagList(value: unknown): string[] {
  if (Array.isArray(value)) {
    return value.filter((item): item is string => typeof item === "string" && item.trim().length > 0);
  }
  if (typeof value === "string" && value.trim()) {
    return value
      .split(/[;,]/)
      .map((item) => item.trim())
      .filter(Boolean);
  }
  return [];
}

function publicFlight(row: FlightRow) {
  return {
    flight_id: row.flight_id,
    vehicle: row.vehicle,
    kind: row.kind,
    rocket: row.rocket,
    mission: row.mission,
    launch_utc: row.launch_utc,
    booster_serial: row.booster_serial,
    landing_type: row.landing_type,
    landing_site: row.landing_site,
    landing_outcome: row.landing_outcome,
    source_url: row.source_url,
    booster_touchdown_t_s: row.booster_touchdown_t_s,
    visibility: row.visibility,
    meta: parseLabMeta(row.meta_json),
  };
}
