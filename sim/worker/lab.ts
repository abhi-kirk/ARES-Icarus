import type { Hono } from "hono";
import {
  accessBypassEnabled,
  accessTokenFromRequest,
  verifyAccessJwt,
  verifyAccessRequest,
  type AccessEnv,
  type AccessVerifyOptions,
} from "./access.ts";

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
};

export type LabBucket = {
  get(key: string): Promise<LabObject | null>;
};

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
};

const CATALOG_COLUMNS =
  "flight_id, vehicle, kind, rocket, mission, launch_utc, booster_serial, landing_type, landing_site, landing_outcome, source_url, booster_touchdown_t_s, visibility";

const NO_STORE = { "Cache-Control": "no-store" };

export function mountLabRoutes<E extends LabBindings>(
  app: Hono<{ Bindings: E }>,
  options: AccessVerifyOptions = {},
): void {
  app.get("/api/lab/flights", async (c) => {
    const db = c.env.LAB_DB;
    if (!db) return Response.json({ error: "LAB_DB is not bound" }, { status: 503, headers: NO_STORE });

    const session = await catalogSession(c.req.raw, c.env, options);
    try {
      const query = session.authenticated
        ? `SELECT ${CATALOG_COLUMNS} FROM flights ORDER BY launch_utc IS NULL, launch_utc DESC, flight_id`
        : `SELECT ${CATALOG_COLUMNS} FROM flights WHERE visibility = 'public' ORDER BY launch_utc IS NULL, launch_utc DESC, flight_id`;
      const result = await db.prepare(query).all<FlightRow>();
      const flights = (result.results ?? []).map(publicFlight);
      return Response.json(
        { authenticated: session.authenticated, email: session.email, flights },
        { headers: NO_STORE },
      );
    } catch {
      return Response.json({ error: "The flight catalog could not be read." }, { status: 503, headers: NO_STORE });
    }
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
    } catch {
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
    } catch {
      return Response.json({ error: "The series object could not be read." }, { status: 503, headers: NO_STORE });
    }
    if (!object || !object.body) {
      return Response.json({ error: "The series object is missing." }, { status: 404, headers: NO_STORE });
    }

    const headers = new Headers({
      "content-type": "application/json",
      "Cache-Control": "no-store",
    });
    return new Response(object.body, { status: 200, headers });
  });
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
  };
}
