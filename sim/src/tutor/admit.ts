import { allowance } from "../allowance";

// Allowances for one browser and for the whole site. The numbers live in
// src/allowance.ts. The Worker keeps the counts in one Durable Object so a
// new cookie cannot reset them, and so two landings cannot run on the flight
// machine at once.

export type Kind = "chat" | "tutor" | "flight" | "feedback";

export type Ledger = {
  counts: Record<string, number>;
  flightUntil: number;
};

export type Admission =
  | { ok: true; ledger: Ledger }
  | { ok: false; reason: "ask" | "burn" };

const EMPTY: Ledger = { counts: {}, flightUntil: 0 };

export function emptyLedger(): Ledger {
  return { counts: {}, flightUntil: 0 };
}

export function admit(now: number, kind: Kind, sid: string, ip: string, ledger: Ledger = EMPTY): Admission {
  const hour = Math.floor(now / allowance.sessionMs);
  const day = dayStamp(now);
  const sessionLimit = cap(allowance.perBrowser, kind);
  const ipLimit = cap(allowance.perNetwork, kind);
  const sessionKey = `s:${sid}:${kind}:${hour}`;
  const ipKey = `p:${ip}:${kind}:${hour}`;
  const dayKey = `d:${day}`;
  const counts = ledger.counts;
  const sessionCount = counts[sessionKey] ?? 0;
  const ipCount = counts[ipKey] ?? 0;
  const dayCount = counts[dayKey] ?? 0;
  const asksGrok = kind === "chat" || kind === "tutor";
  if (sessionCount >= sessionLimit || ipCount >= ipLimit || (asksGrok && dayCount >= allowance.grokCallsPerDay)) {
    return { ok: false, reason: kind === "flight" ? "burn" : "ask" };
  }
  if (kind === "flight" && ledger.flightUntil > now) {
    return { ok: false, reason: "burn" };
  }
  const next: Record<string, number> = {
    ...counts,
    [sessionKey]: sessionCount + 1,
    [ipKey]: ipCount + 1,
  };
  if (asksGrok) next[dayKey] = dayCount + 1;
  return {
    ok: true,
    ledger: {
      counts: prune(next, hour, day, yesterdayStamp(now)),
      flightUntil: kind === "flight" ? now + allowance.landingLockMs : ledger.flightUntil,
    },
  };
}

export function releaseFlight(now: number, ledger: Ledger): Ledger {
  return { counts: ledger.counts, flightUntil: now };
}

function cap(row: { asks: number; questions: number; landings: number; feedback: number }, kind: Kind): number {
  if (kind === "chat") return row.asks;
  if (kind === "tutor") return row.questions;
  if (kind === "flight") return row.landings;
  return row.feedback;
}

function dayStamp(now: number): string {
  return new Date(now).toISOString().slice(0, 10);
}

function yesterdayStamp(now: number): string {
  return dayStamp(now - 86_400_000);
}

function prune(counts: Record<string, number>, hour: number, day: string, yesterday: string): Record<string, number> {
  const kept: Record<string, number> = {};
  for (const [key, value] of Object.entries(counts)) {
    if (key.startsWith("d:")) {
      if (key === `d:${day}` || key === `d:${yesterday}`) kept[key] = value;
      continue;
    }
    const mark = key.lastIndexOf(":");
    const bucket = Number(key.slice(mark + 1));
    if (bucket >= hour - 1) kept[key] = value;
  }
  return kept;
}
