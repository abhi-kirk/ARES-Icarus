import type { ReactNode } from "react";
import { follow } from "../route";
import { CONTROLLERS, HEAT_FAULTS, STAGE_SCRIPT, type HeatFaultId } from "../lab/types";

function loadCopy(label: string, meaning: string) {
  return `${label} is ${meaning}. Each point is one run of that fault. A soft landing sits near the origin. Hover a point for the peak loads, and click it to fly that exact case live in the Simulator.`;
}

function heatCopy(label: string, meaning: string) {
  return `${label} is ${meaning}. Each square is one run at that fault time and severity. Soft is teal, place is amber, and hard or still airborne is coral. Click any cell to fly that exact fault case live in the Simulator.`;
}

function faultLabel(fault: HeatFaultId): string {
  return HEAT_FAULTS.find((item) => item.id === fault)?.label ?? fault;
}

function CopySlot({ fault, kind }: { fault: HeatFaultId; kind: "load" | "heat" }) {
  const text = kind === "load" ? loadCopy : heatCopy;
  return (
    <div className="fm-copy-slot">
      {HEAT_FAULTS.map((item) => {
        const current = item.id === fault;
        return (
          <p
            key={item.id}
            className={current ? "fm-heat-copy" : "fm-heat-copy is-ghost"}
            aria-hidden={current ? undefined : true}
          >
            {text(item.label, item.meaning)}
          </p>
        );
      })}
    </div>
  );
}

function Legend({ items }: { items: { tone: "soft" | "place" | "hard"; label: string }[] }) {
  return (
    <div className="fm-legend" aria-hidden="true">
      {items.map((item) => (
        <span key={item.label}>
          <i className={`is-${item.tone}`} /> {item.label}
        </span>
      ))}
    </div>
  );
}

function CardTitle({ id, title, fault }: { id: string; title: string; fault?: string }) {
  if (!fault) return <h2 id={id}>{title}</h2>;
  return (
    <div className="fm-heat-title-row">
      <h2 id={id}>{title}</h2>
      <p className="fm-open-fault">{fault}</p>
    </div>
  );
}

export function FaultMatrixFallback() {
  return <FaultMatrixFrame status="loading" meta="Loading survival runs" fault="thrust_drop" />;
}

export function FaultMatrixFrame({
  status,
  meta,
  fault,
  onFault,
  matrix,
  loadChart,
  heats,
}: {
  status: "loading" | "missing" | "ready";
  meta: string;
  fault: HeatFaultId;
  onFault?: (fault: HeatFaultId) => void;
  matrix?: ReactNode;
  loadChart?: ReactNode;
  heats?: ReactNode;
}) {
  const openFault = faultLabel(fault);

  return (
    <main className="fm-page" id="reading-main" aria-busy={status === "loading"}>
      <header className="fm-head">
        <div className="fm-head-bar">
          <div>
            <p className="fm-kicker">Simulator</p>
            <h1>Fault matrix</h1>
          </div>
          <div className="fm-head-links">
            <a className="fm-back" href="/simulator/reuse" onClick={(event) => follow(event, "/simulator/reuse")}>
              Reuse explorer
            </a>
            <a className="fm-back" href="/lab/systems" onClick={(event) => follow(event, "/lab/systems")}>
              Subsystem fault tree
            </a>
            <a className="fm-back" href="/simulator" onClick={(event) => follow(event, "/simulator")}>
              Back to Simulator
            </a>
          </div>
        </div>
        <p className="fm-lead">
          Each mark is one landing of the same hop under PID, MPC, or SCvx. A fault starts at a
          chosen time and severity. The survival matrix shows how often each controller still
          soft-lands, and the load chart shows the miss and the touchdown speed for the open fault.
        </p>
      </header>

      <p className="fm-meta" role={status === "loading" ? "status" : undefined}>
        {meta}
      </p>
      {status === "missing" ? (
        <p className="fm-empty" role="status">
          survival_runs.json is not staged. Run {STAGE_SCRIPT} from the repo root, then reload this
          page.
        </p>
      ) : null}

      <section className="fm-heat" aria-labelledby="matrix-title">
        <div className="fm-heat-head">
          <CardTitle id="matrix-title" title="Soft-landing rate" />
          <p className="fm-heat-copy">
            Each cell is one controller under one fault. Color runs from deep coral at no soft
            landings to deep teal when every run lands soft. The label is the soft-landing count.
            Hover a cell for the median miss, the touchdown speed, and the peak loads. Click a fault
            row to open that envelope below. The open row is marked on the axis.
          </p>
        </div>
        <Legend
          items={[
            { tone: "hard", label: "none soft" },
            { tone: "place", label: "mixed" },
            { tone: "soft", label: "all soft" },
          ]}
        />
        <div className="fm-matrix">{matrix}</div>
      </section>

      <section className="fm-heat" aria-labelledby="load-title">
        <div className="fm-heat-head">
          <CardTitle id="load-title" title="Miss and touchdown speed" fault={openFault} />
          <CopySlot fault={fault} kind="load" />
        </div>
        <div className="fm-load">{loadChart}</div>
      </section>

      <section className="fm-heat" aria-labelledby="heat-title">
        <div className="fm-heat-head">
          <CardTitle id="heat-title" title="Survival envelope" fault={openFault} />
          <CopySlot fault={fault} kind="heat" />
        </div>
        <div className="fm-tabs" role="tablist" aria-label="Fault type">
          {HEAT_FAULTS.map((item) => (
            <button
              key={item.id}
              type="button"
              role="tab"
              aria-selected={fault === item.id}
              className={fault === item.id ? "fm-tab is-current" : "fm-tab"}
              onClick={() => onFault?.(item.id)}
            >
              {item.label}
            </button>
          ))}
        </div>
        <Legend
          items={[
            { tone: "soft", label: "soft" },
            { tone: "place", label: "place" },
            { tone: "hard", label: "hard / air" },
          ]}
        />
        <div className="fm-grids">
          {heats ?? CONTROLLERS.map((controller) => <div key={controller.id} className="fm-grid" />)}
        </div>
      </section>
    </main>
  );
}
