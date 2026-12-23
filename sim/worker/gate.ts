import { admit, emptyLedger, normalizeLedger, releaseFlight, type Kind, type Ledger } from "../src/tutor/admit";

type Storage = {
  get<T>(key: string): Promise<T | undefined>;
  put<T>(key: string, value: T): Promise<void>;
};

const LEDGER = "ledger";

export class Gate {
  private state: { storage: Storage };

  constructor(state: { storage: Storage }) {
    this.state = state;
  }

  async fetch(request: Request): Promise<Response> {
    const body = (await request.json()) as { op?: string; kind?: Kind; sid?: string; ip?: string; ticket?: number };
    const now = Date.now();
    const ledger = normalizeLedger((await this.state.storage.get<Ledger>(LEDGER)) ?? emptyLedger());
    if (body.op === "release") {
      const ticket = typeof body.ticket === "number" ? body.ticket : 0;
      await this.state.storage.put(LEDGER, releaseFlight(now, ledger, ticket));
      return Response.json({ ok: true });
    }
    if (body.op !== "admit" || (body.kind !== "chat" && body.kind !== "tutor" && body.kind !== "flight" && body.kind !== "feedback")) {
      return Response.json({ ok: false, reason: "ask" }, { status: 400 });
    }
    const sid = typeof body.sid === "string" ? body.sid : "";
    const ip = typeof body.ip === "string" && body.ip !== "" ? body.ip : "unknown";
    const decision = admit(now, body.kind, sid, ip, ledger);
    if (decision.ok) await this.state.storage.put(LEDGER, decision.ledger);
    return Response.json(decision.ok ? { ok: true, ticket: decision.ticket } : { ok: false, reason: decision.reason });
  }
}
