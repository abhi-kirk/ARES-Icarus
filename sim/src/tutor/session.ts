import { allowance } from "../allowance";

// An HttpOnly session cookie. It lasts allowance.sessionMs. The page never
// reads it. The browser attaches it to /api calls on its own. This is not a
// login. The Worker mints it only after Turnstile siteverify succeeds for
// action "session". A second cookie, icarus_browser, keeps one id for the
// same browser across those hours.

const COOKIE = "icarus_session";
const BROWSER = "icarus_browser";
const SESSION_SECONDS = allowance.sessionMs / 1000;
const BROWSER_SECONDS = allowance.browserMs / 1000;
const BROWSER_ID = /^[0-9a-f]{8}-[0-9a-f]{4}-[1-8][0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$/i;
const encoder = new TextEncoder();
const decoder = new TextDecoder();

export function sessionCookie(token: string, secure: boolean): string {
  const secureFlag = secure ? "; Secure" : "";
  return `${COOKIE}=${token}; HttpOnly; Path=/api; Max-Age=${SESSION_SECONDS}; SameSite=Lax${secureFlag}`;
}

export function browserToken(cookieHeader: string | undefined): string {
  return cookieValue(cookieHeader, BROWSER);
}

export function browserCookie(id: string, secure: boolean): string {
  const secureFlag = secure ? "; Secure" : "";
  return `${BROWSER}=${id}; HttpOnly; Path=/api; Max-Age=${BROWSER_SECONDS}; SameSite=Lax${secureFlag}`;
}

export function browserId(cookieHeader: string | undefined): string {
  const existing = browserToken(cookieHeader);
  return BROWSER_ID.test(existing) ? existing : crypto.randomUUID();
}

function cookieValue(cookieHeader: string | undefined, name: string): string {
  if (!cookieHeader) return "";
  for (const part of cookieHeader.split(";")) {
    const trimmed = part.trim();
    const eq = trimmed.indexOf("=");
    if (eq === -1) continue;
    if (trimmed.slice(0, eq) !== name) continue;
    return trimmed.slice(eq + 1);
  }
  return "";
}

export function sessionToken(cookieHeader: string | undefined): string {
  return cookieValue(cookieHeader, COOKIE);
}

const SID = /^[0-9a-f-]{36}$/i;

export async function mintSession(secret: string, nowMs: number, sid: string): Promise<string> {
  const header = base64Url(encoder.encode(JSON.stringify({ alg: "HS256", typ: "JWT" })));
  const exp = Math.floor(nowMs / 1000) + SESSION_SECONDS;
  const payload = base64Url(encoder.encode(JSON.stringify({ exp, sid })));
  const signingInput = `${header}.${payload}`;
  const key = await hmacKey(secret);
  const sig = new Uint8Array(await crypto.subtle.sign("HMAC", key, encoder.encode(signingInput)));
  return `${signingInput}.${base64Url(sig)}`;
}

export async function readSession(secret: string, token: string, nowMs: number): Promise<{ sid: string } | null> {
  const parts = token.split(".");
  if (parts.length !== 3) return null;
  const headerPart = parts[0];
  const payloadPart = parts[1];
  const sigPart = parts[2];

  let header: { alg?: string };
  let payload: { exp?: number; sid?: unknown };
  try {
    header = JSON.parse(decoder.decode(base64UrlDecode(headerPart))) as { alg?: string };
    payload = JSON.parse(decoder.decode(base64UrlDecode(payloadPart))) as { exp?: number; sid?: unknown };
  } catch {
    return null;
  }
  if (header.alg !== "HS256") return null;
  if (typeof payload.exp !== "number") return null;
  if (payload.exp < Math.floor(nowMs / 1000)) return null;
  if (typeof payload.sid !== "string" || !SID.test(payload.sid)) return null;

  try {
    const key = await hmacKey(secret);
    const signingInput = `${headerPart}.${payloadPart}`;
    const signature = bytesAsBuffer(base64UrlDecode(sigPart));
    const ok = await crypto.subtle.verify("HMAC", key, signature, encoder.encode(signingInput));
    return ok ? { sid: payload.sid } : null;
  } catch {
    return null;
  }
}

export async function sessionIsValid(secret: string, token: string, nowMs: number): Promise<boolean> {
  return (await readSession(secret, token, nowMs)) !== null;
}

function bytesAsBuffer(bytes: Uint8Array): ArrayBuffer {
  const copy = new ArrayBuffer(bytes.byteLength);
  new Uint8Array(copy).set(bytes);
  return copy;
}

async function hmacKey(secret: string): Promise<CryptoKey> {
  return crypto.subtle.importKey(
    "raw",
    encoder.encode(secret),
    { name: "HMAC", hash: "SHA-256" },
    false,
    ["sign", "verify"],
  );
}

function base64Url(bytes: Uint8Array): string {
  let binary = "";
  for (let i = 0; i < bytes.length; i++) {
    binary += String.fromCharCode(bytes[i]);
  }
  return btoa(binary).replaceAll("+", "-").replaceAll("/", "_").replaceAll("=", "");
}

function base64UrlDecode(value: string): Uint8Array {
  const normalized = value.replaceAll("-", "+").replaceAll("_", "/");
  const pad = normalized.length % 4 === 0 ? "" : "=".repeat(4 - (normalized.length % 4));
  const binary = atob(normalized + pad);
  const bytes = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) {
    bytes[i] = binary.charCodeAt(i);
  }
  return bytes;
}
