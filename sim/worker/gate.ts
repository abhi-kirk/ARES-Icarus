import { admit, emptyLedger, normalizeLedger, releaseFlight, type Kind, type Ledger } from "../src/tutor/admit";

type SqlCursor = {
  toArray(): Array<Record<string, unknown>>;
};

type SqlStorage = {
  exec(query: string, ...bindings: unknown[]): SqlCursor;
};

type Storage = {
  get<T>(key: string): Promise<T | undefined>;
  put<T>(key: string, value: T): Promise<void>;
  sql?: SqlStorage;
};

const LEDGER = "ledger";

export class Gate {
  private state: { storage: Storage };
  private sqlReady = false;

  constructor(state: { storage: Storage }) {
    this.state = state;
  }

  private ensureSql(): SqlStorage | null {
    const sql = this.state.storage.sql;
    if (!sql) return null;
    if (!this.sqlReady) {
      sql.exec("CREATE TABLE IF NOT EXISTS gate_state (key TEXT PRIMARY KEY, value TEXT NOT NULL)");
      this.sqlReady = true;
    }
    return sql;
  }

  private async readLedger(): Promise<Ledger> {
    const sql = this.ensureSql();
    if (sql) {
      const rows = sql.exec("SELECT value FROM gate_state WHERE key = ?", LEDGER).toArray();
      const raw = rows[0]?.value;
      if (typeof raw === "string") {
        try {
          return normalizeLedger(JSON.parse(raw) as Ledger);
        } catch {
          return emptyLedger();
        }
      }
      // One-time seamless migration from legacy KV ledger if present
      const legacy = await this.state.storage.get<Ledger>(LEDGER);
      if (legacy) {
        const normalized = normalizeLedger(legacy);
        sql.exec(
          "INSERT OR REPLACE INTO gate_state (key, value) VALUES (?, ?)",
          LEDGER,
          JSON.stringify(normalized),
        );
        return normalized;
      }
      return emptyLedger();
    }
    return normalizeLedger((await this.state.storage.get<Ledger>(LEDGER)) ?? emptyLedger());
  }

  private async writeLedger(ledger: Ledger): Promise<void> {
    const sql = this.ensureSql();
    if (sql) {
      sql.exec("INSERT OR REPLACE INTO gate_state (key, value) VALUES (?, ?)", LEDGER, JSON.stringify(ledger));
      return;
    }
    await this.state.storage.put(LEDGER, ledger);
  }

  async admit(kind: Kind, sid: string, ip: string): Promise<{ ok: true; ticket: number } | { ok: false; reason: string }> {
    const now = Date.now();
    const ledger = await this.readLedger();
    const decision = admit(now, kind, sid, ip, ledger);
    if (decision.ok) {
      await this.writeLedger(decision.ledger);
      return { ok: true, ticket: decision.ticket };
    }
    return { ok: false, reason: decision.reason };
  }

  async release(ticket: number): Promise<{ ok: true }> {
    const now = Date.now();
    const ledger = await this.readLedger();
    await this.writeLedger(releaseFlight(now, ledger, ticket));
    return { ok: true };
  }

  async fetch(request: Request): Promise<Response> {
    const body = (await request.json()) as { op?: string; kind?: Kind; sid?: string; ip?: string; ticket?: number };
    if (body.op === "release") {
      const ticket = typeof body.ticket === "number" ? body.ticket : 0;
      return Response.json(await this.release(ticket));
    }
    if (body.op !== "admit" || (body.kind !== "chat" && body.kind !== "tutor" && body.kind !== "flight" && body.kind !== "feedback")) {
      return Response.json({ ok: false, reason: "ask" }, { status: 400 });
    }
    const sid = typeof body.sid === "string" ? body.sid : "";
    const ip = typeof body.ip === "string" && body.ip !== "" ? body.ip : "unknown";
    return Response.json(await this.admit(body.kind, sid, ip));
  }
}
