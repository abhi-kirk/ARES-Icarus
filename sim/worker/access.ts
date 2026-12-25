// Cloudflare Access JWT check for the private Flight Reconstruction Lab.
// The Worker verifies Cf-Access-Jwt-Assertion (or the CF_Authorization cookie)
// against the team JWKS. Missing team domain or audience fails closed unless
// LAB_DEV_BYPASS_AUTH is exactly "1" in local .dev.vars.

export type AccessEnv = {
  ACCESS_TEAM_DOMAIN?: string;
  ACCESS_AUD?: string;
  LAB_DEV_BYPASS_AUTH?: string;
};

export type AccessOk = { ok: true; email: string; sub: string };
export type AccessFail = { ok: false; status: 401 | 403 | 503; error: string };
export type AccessResult = AccessOk | AccessFail;

export type AccessVerifyOptions = {
  fetch?: typeof fetch;
  now?: () => number;
};

type JwkRsa = JsonWebKey & { kid?: string; alg?: string; kty?: string };

type JwksCacheEntry = {
  keys: JwkRsa[];
  fetchedAt: number;
};

const CLOCK_SKEW_S = 30;
const JWKS_TTL_MS = 60 * 60 * 1000;
const jwksCache = new Map<string, JwksCacheEntry>();

export function accessBypassEnabled(env: AccessEnv): boolean {
  return env.LAB_DEV_BYPASS_AUTH === "1";
}

export function accessConfigured(env: AccessEnv): boolean {
  return Boolean(normalizeIssuer(env.ACCESS_TEAM_DOMAIN) && (env.ACCESS_AUD ?? "").trim());
}

export function accessTokenFromRequest(request: Request): string {
  const header = request.headers.get("Cf-Access-Jwt-Assertion")?.trim() ?? "";
  if (header) return header;
  return cookieValue(request.headers.get("Cookie"), "CF_Authorization");
}

export async function verifyAccessRequest(
  request: Request,
  env: AccessEnv,
  options: AccessVerifyOptions = {},
): Promise<AccessResult> {
  if (accessBypassEnabled(env)) {
    return { ok: true, email: "dev@localhost", sub: "lab-dev-bypass" };
  }
  const token = accessTokenFromRequest(request);
  if (!token) return { ok: false, status: 401, error: "access token missing" };
  return verifyAccessJwt(token, env, options);
}

export async function verifyAccessJwt(
  token: string,
  env: AccessEnv,
  options: AccessVerifyOptions = {},
): Promise<AccessResult> {
  if (accessBypassEnabled(env)) {
    return { ok: true, email: "dev@localhost", sub: "lab-dev-bypass" };
  }

  const issuer = normalizeIssuer(env.ACCESS_TEAM_DOMAIN);
  const audience = (env.ACCESS_AUD ?? "").trim();
  if (!issuer || !audience) {
    return { ok: false, status: 503, error: "Cloudflare Access is not configured" };
  }

  const parts = token.split(".");
  if (parts.length !== 3 || parts.some((part) => part.length === 0)) {
    return { ok: false, status: 403, error: "access token is malformed" };
  }

  let header: { alg?: unknown; kid?: unknown };
  let payload: Record<string, unknown>;
  try {
    header = JSON.parse(utf8(b64urlToBytes(parts[0]))) as { alg?: unknown; kid?: unknown };
    payload = JSON.parse(utf8(b64urlToBytes(parts[1]))) as Record<string, unknown>;
  } catch {
    return { ok: false, status: 403, error: "access token is malformed" };
  }

  if (header.alg !== "RS256") {
    return { ok: false, status: 403, error: "access token alg is not RS256" };
  }
  if (typeof header.kid !== "string" || header.kid.length === 0) {
    return { ok: false, status: 403, error: "access token kid is missing" };
  }

  const nowMs = options.now ? options.now() : Date.now();
  const fetcher = options.fetch ?? fetch;
  const key = await resolveJwk(issuer, header.kid, fetcher, nowMs);
  if (key === "unavailable") {
    return { ok: false, status: 503, error: "Cloudflare Access certs are unavailable" };
  }
  if (!key) return { ok: false, status: 403, error: "access token kid is unknown" };

  const signed = new TextEncoder().encode(`${parts[0]}.${parts[1]}`);
  let signature: Uint8Array;
  try {
    signature = b64urlToBytes(parts[2]);
  } catch {
    return { ok: false, status: 403, error: "access token signature is malformed" };
  }

  let verified = false;
  try {
    const cryptoKey = await crypto.subtle.importKey(
      "jwk",
      { kty: "RSA", n: key.n, e: key.e, alg: "RS256", ext: true },
      { name: "RSASSA-PKCS1-v1_5", hash: "SHA-256" },
      false,
      ["verify"],
    );
    const signatureBytes = new Uint8Array(signature.byteLength);
    signatureBytes.set(signature);
    verified = await crypto.subtle.verify("RSASSA-PKCS1-v1_5", cryptoKey, signatureBytes, signed);
  } catch {
    verified = false;
  }
  if (!verified) return { ok: false, status: 403, error: "access token signature is invalid" };

  const nowS = nowMs / 1000;
  if (typeof payload.exp !== "number" || !Number.isFinite(payload.exp)) {
    return { ok: false, status: 403, error: "access token exp is missing" };
  }
  if (nowS > payload.exp + CLOCK_SKEW_S) {
    return { ok: false, status: 403, error: "access token is expired" };
  }
  if (typeof payload.nbf === "number" && Number.isFinite(payload.nbf) && nowS + CLOCK_SKEW_S < payload.nbf) {
    return { ok: false, status: 403, error: "access token is not yet valid" };
  }

  const tokenIss = typeof payload.iss === "string" ? normalizeIssuer(payload.iss) : "";
  if (tokenIss !== issuer) {
    return { ok: false, status: 403, error: "access token iss does not match" };
  }
  if (!audienceContains(payload.aud, audience)) {
    return { ok: false, status: 403, error: "access token aud does not match" };
  }

  const email = typeof payload.email === "string" ? payload.email : "";
  const sub = typeof payload.sub === "string" ? payload.sub : "";
  return { ok: true, email, sub };
}

function normalizeIssuer(value: string | undefined): string {
  return (value ?? "").trim().replace(/\/+$/, "");
}

function audienceContains(aud: unknown, expected: string): boolean {
  if (typeof aud === "string") return aud === expected;
  if (Array.isArray(aud)) return aud.some((item) => item === expected);
  return false;
}

function cookieValue(header: string | null, name: string): string {
  if (!header) return "";
  for (const part of header.split(";")) {
    const trimmed = part.trim();
    const eq = trimmed.indexOf("=");
    if (eq <= 0) continue;
    if (trimmed.slice(0, eq) !== name) continue;
    return decodeURIComponent(trimmed.slice(eq + 1).trim());
  }
  return "";
}

function b64urlToBytes(value: string): Uint8Array {
  const padded = value.replace(/-/g, "+").replace(/_/g, "/") + "===".slice((value.length + 3) % 4);
  const binary = atob(padded);
  const out = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i += 1) out[i] = binary.charCodeAt(i);
  return out;
}

function utf8(bytes: Uint8Array): string {
  return new TextDecoder().decode(bytes);
}

async function resolveJwk(
  issuer: string,
  kid: string,
  fetcher: typeof fetch,
  nowMs: number,
): Promise<JwkRsa | null | "unavailable"> {
  const cached = jwksCache.get(issuer);
  const fresh = cached && nowMs - cached.fetchedAt < JWKS_TTL_MS;
  if (fresh) {
    const hit = cached.keys.find((key) => key.kid === kid);
    if (hit) return hit;
  }

  const loaded = await fetchJwks(issuer, fetcher, nowMs);
  if (loaded === "unavailable") {
    const staleHit = cached?.keys.find((key) => key.kid === kid);
    if (staleHit) return staleHit;
    return "unavailable";
  }
  return loaded.find((key) => key.kid === kid) ?? null;
}

async function fetchJwks(
  issuer: string,
  fetcher: typeof fetch,
  nowMs: number,
): Promise<JwkRsa[] | "unavailable"> {
  try {
    const response = await fetcher(`${issuer}/cdn-cgi/access/certs`, {
      signal: AbortSignal.timeout(5_000),
    });
    if (!response.ok) {
      console.error(
        JSON.stringify({
          ts: new Date().toISOString(),
          level: "error",
          event: "access.jwks.http_error",
          status: response.status,
        }),
      );
      return "unavailable";
    }
    const body = (await response.json()) as { keys?: unknown };
    if (!body || !Array.isArray(body.keys)) return "unavailable";
    const keys = body.keys.filter((key): key is JwkRsa => {
      if (!key || typeof key !== "object") return false;
      const row = key as JwkRsa;
      return row.kty === "RSA" && typeof row.n === "string" && typeof row.e === "string";
    });
    jwksCache.set(issuer, { keys, fetchedAt: nowMs });
    return keys;
  } catch (error) {
    console.error(
      JSON.stringify({
        ts: new Date().toISOString(),
        level: "error",
        event: "access.jwks.fetch_error",
        detail: error instanceof Error ? `${error.name}: ${error.message}`.slice(0, 200) : String(error).slice(0, 200),
      }),
    );
    return "unavailable";
  }
}
