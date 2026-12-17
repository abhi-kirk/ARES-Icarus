import { admit, emptyLedger, releaseFlight, type Kind, type Ledger } from "../src/tutor/admit";

type Storage = {
  get<T>(key: string): Promise<T | undefined>;
  put<T>(key: string, value: T): Promise<void>;
};

const LEDGER = "ledger";

export class Gate {
  constructor(private state: { storage: Storage }) {}

  async fetch(request: Request): Promise<Response> {
    const body = (await request.json()) as { op?: string; kind?: Kind; sid?: string; ip?: string };
    const now = Date.now();
    const ledger = (await this.state.storage.get<Ledger>(LEDGER)) ?? emptyLedger();
    if (body.op === "release") {
      await this.state.storage.put(LEDGER, releaseFlight(now, ledger));
      return Response.json({ ok: true });
    }
    if (body.op !== "admit" || (body.kind !== "chat" && body.kind !== "tutor" && body.kind !== "flight" && body.kind !== "feedback")) {
      return Response.json({ ok: false, reason: "ask" }, { status: 400 });
    }
    const sid = typeof body.sid === "string" ? body.sid : "";
    const ip = typeof body.ip === "string" && body.ip !== "" ? body.ip : "unknown";
    const decision = admit(now, body.kind, sid, ip, ledger);
    if (decision.ok) await this.state.storage.put(LEDGER, decision.ledger);
    return Response.json(decision.ok ? { ok: true } : { ok: false, reason: decision.reason });
  }
}
