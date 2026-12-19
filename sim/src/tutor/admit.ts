import { allowance } from "../allowance";

// Allowances for one browser and for the whole site. The numbers live in
// src/allowance.ts. The Worker keeps the counts in one Durable Object so a
// new cookie cannot reset them. A browser that already holds a landing takes
// that same slot again. The machine runs a small pool and queues the rest,
// up to landingsAtOnce.

export type Kind = "chat" | "tutor" | "flight" | "feedback";

export type FlightHold = {
  ticket: number;
  sid: string;
  until: number;
};

export type Ledger = {
  counts: Record<string, number>;
  flights: FlightHold[];
  flightTicket: number;
};

export type Admission =
  | { ok: true; ledger: Ledger; ticket: number }
  | { ok: false; reason: "ask" | "burn" };

const EMPTY: Ledger = { counts: {}, flights: [], flightTicket: 0 };

export function emptyLedger(): Ledger {
  return { counts: {}, flights: [], flightTicket: 0 };
}

export function normalizeLedger(raw: Partial<Ledger> | null | undefined): Ledger {
  if (!raw) return emptyLedger();
  const flights = Array.isArray(raw.flights) ? raw.flights.filter(isHold) : [];
  return {
    counts: raw.counts && typeof raw.counts === "object" ? raw.counts : {},
    flights,
    flightTicket: typeof raw.flightTicket === "number" ? raw.flightTicket : 0,
  };
}

export function admit(now: number, kind: Kind, sid: string, ip: string, ledger: Ledger = EMPTY): Admission {
  const stored = normalizeLedger(ledger);
  const hour = Math.floor(now / allowance.sessionMs);
  const day = dayStamp(now);
  const sessionLimit = cap(allowance.perBrowser, kind);
  const ipLimit = cap(allowance.perNetwork, kind);
  const sessionKey = `s:${sid}:${kind}:${hour}`;
  const ipKey = `p:${ip}:${kind}:${hour}`;
  const dayKey = `d:${day}`;
  const counts = stored.counts;
  const sessionCount = counts[sessionKey] ?? 0;
  const ipCount = counts[ipKey] ?? 0;
  const dayCount = counts[dayKey] ?? 0;
  const asksGrok = kind === "chat" || kind === "tutor";
  if (sessionCount >= sessionLimit || ipCount >= ipLimit || (asksGrok && dayCount >= allowance.grokCallsPerDay)) {
    return { ok: false, reason: kind === "flight" ? "burn" : "ask" };
  }
  let flights = openFlights(stored.flights, now);
  let ticket = 0;
  if (kind === "flight") {
    const mine = flights.some((flight) => flight.sid === sid);
    if (!mine && flights.length >= allowance.landingsAtOnce) {
      return { ok: false, reason: "burn" };
    }
    ticket = stored.flightTicket + 1;
    const hold = { ticket, sid, until: now + allowance.landingLockMs };
    flights = mine ? flights.map((flight) => (flight.sid === sid ? hold : flight)) : [...flights, hold];
  }
  const next: Record<string, number> = {
    ...counts,
    [sessionKey]: sessionCount + 1,
    [ipKey]: ipCount + 1,
  };
  if (asksGrok) next[dayKey] = dayCount + 1;
  return {
    ok: true,
    ticket,
    ledger: {
      counts: prune(next, hour, day, yesterdayStamp(now)),
      flights,
      flightTicket: kind === "flight" ? ticket : stored.flightTicket,
    },
  };
}

export function releaseFlight(now: number, ledger: Ledger, ticket: number): Ledger {
  const stored = normalizeLedger(ledger);
  return {
    counts: stored.counts,
    flights: openFlights(stored.flights, now).filter((flight) => flight.ticket !== ticket),
    flightTicket: stored.flightTicket,
  };
}

function isHold(value: FlightHold): value is FlightHold {
  return !!value && typeof value.ticket === "number" && typeof value.sid === "string" && typeof value.until === "number";
}

function openFlights(flights: FlightHold[], now: number): FlightHold[] {
  return flights.filter((flight) => flight.until > now);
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
