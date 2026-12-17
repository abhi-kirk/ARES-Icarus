// Cloudflare Turnstile, checked on the Worker before a session cookie is minted.
// Test keys report success with hostname example.com and no action. Accept that
// only when every allowed hostname is this machine, so a test key cannot mint
// a session on icarus-arc.com.

const SITEVERIFY = "https://challenges.cloudflare.com/turnstile/v0/siteverify";
const ACTION = "session";
const MAX_TOKEN = 2048;
const LOCAL = new Set(["localhost", "127.0.0.1"]);

type SiteverifyResult = {
  success?: boolean;
  action?: string;
  hostname?: string;
  metadata?: { result_with_testing_key?: boolean };
};

function allowedHosts(hostnames: string): Set<string> {
  return new Set(
    hostnames
      .split(",")
      .map((host) => host.trim())
      .filter(Boolean),
  );
}

function localOnly(allowed: Set<string>): boolean {
  if (allowed.size === 0) return false;
  for (const host of allowed) {
    if (!LOCAL.has(host)) return false;
  }
  return true;
}

export async function turnstilePasses(
  secret: string,
  token: string,
  hostnames: string,
  remoteIp: string | undefined,
): Promise<boolean> {
  const allowed = allowedHosts(hostnames);
  if (!secret || allowed.size === 0) return false;
  if (token.length === 0 || token.length > MAX_TOKEN) return false;

  let result: SiteverifyResult;
  try {
    const body = new URLSearchParams({ secret, response: token });
    if (remoteIp) body.set("remoteip", remoteIp);
    const response = await fetch(SITEVERIFY, {
      method: "POST",
      headers: { "Content-Type": "application/x-www-form-urlencoded" },
      body,
      signal: AbortSignal.timeout(10_000),
    });
    if (!response.ok) return false;
    result = (await response.json()) as SiteverifyResult;
  } catch {
    return false;
  }

  if (result.success !== true) return false;
  if (result.metadata?.result_with_testing_key === true) return localOnly(allowed);
  return result.action === ACTION && typeof result.hostname === "string" && allowed.has(result.hostname);
}
