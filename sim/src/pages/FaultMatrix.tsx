import { useEffect, useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { follow } from "../route";
import { survivalHeatmapOption } from "../lab/labCharts";
import {
  CONTROLLERS,
  FAULTS,
  HEAT_FAULTS,
  STAGE_SCRIPT,
  type ControllerId,
  type FaultId,
  type HeatFaultId,
  type SurvivalFile,
  type SurvivalRun,
} from "../lab/types";

type LoadState =
  | { status: "loading" }
  | { status: "missing" }
  | { status: "ready"; data: SurvivalFile };

function median(values: number[]): number | null {
  if (values.length === 0) return null;
  const sorted = [...values].sort((a, b) => a - b);
  const mid = Math.floor(sorted.length / 2);
  if (sorted.length % 2 === 1) return sorted[mid];
  return (sorted[mid - 1] + sorted[mid]) / 2;
}

function cellRuns(runs: SurvivalRun[], controller: ControllerId, fault: FaultId): SurvivalRun[] {
  return runs.filter((run) => run.controller === controller && run.fault_type === fault);
}

function formatMaybe(value: number | null, digits: number, unit: string): string {
  if (value === null || !Number.isFinite(value)) return "n/a";
  return `${value.toFixed(digits)} ${unit}`;
}

export function FaultMatrixPage() {
  const [load, setLoad] = useState<LoadState>({ status: "loading" });
  const [fault, setFault] = useState<HeatFaultId>("thrust_drop");

  useEffect(() => {
    let cancelled = false;
    void fetch("/lab-data/survival_runs.json")
      .then(async (response) => {
        if (!response.ok) return { status: "missing" } as const;
        const data = (await response.json()) as SurvivalFile;
        if (!data || !Array.isArray(data.runs)) return { status: "missing" } as const;
        return { status: "ready", data } as const;
      })
      .catch(() => ({ status: "missing" }) as const)
      .then((state) => {
        if (!cancelled) setLoad(state);
      });
    return () => {
      cancelled = true;
    };
  }, []);

  const runs = load.status === "ready" ? load.data.runs : [];
  const heatFault = HEAT_FAULTS.find((item) => item.id === fault) ?? HEAT_FAULTS[0];

  const heatOptions = useMemo(() => {
    if (load.status !== "ready") return null;
    return CONTROLLERS.map((controller) => ({
      id: controller.id,
      option: survivalHeatmapOption(runs, fault, controller.id, controller.label),
    }));
  }, [fault, load.status, runs]);

  return (
    <main className="fm-page" id="reading-main">
      <header className="fm-head">
        <p className="fm-back">
          <a href="/simulator" onClick={(event) => follow(event, "/simulator")}>
            Simulator
          </a>
        </p>
        <h1>Fault matrix</h1>
        <p className="fm-lead">
          Each cell is one landing of the same hop under PID, MPC, or SCvx. A fault starts at a
          chosen time and severity, and the table keeps the soft-landing count, the miss, the
          touchdown vertical speed, and the peak loads from those runs.
        </p>
      </header>

      {load.status === "loading" ? <p className="fm-empty">Loading survival runs</p> : null}
      {load.status === "missing" ? (
        <p className="fm-empty" role="status">
          survival_runs.json is not staged. Run {STAGE_SCRIPT} from the repo root, then reload this
          page.
        </p>
      ) : null}

      {load.status === "ready" ? (
        <>
          <p className="fm-meta">{load.data.n_runs} survival runs</p>
          <p className="fm-scroll-hint" aria-hidden="true">
            Scroll sideways for all columns
          </p>
          <div className="fm-table-wrap">
            <table className="fm-table">
              <thead>
                <tr>
                  <th>Controller</th>
                  <th>Fault</th>
                  <th>Soft landing</th>
                  <th>Median miss</th>
                  <th>Median end vz</th>
                  <th>Max q</th>
                  <th>Max q·α</th>
                  <th>Max lateral G</th>
                  <th>Total gimbal travel</th>
                </tr>
              </thead>
              <tbody>
                {CONTROLLERS.flatMap((controller) =>
                  FAULTS.map((faultRow) => {
                    const slice = cellRuns(runs, controller.id, faultRow.id);
                    const soft = slice.filter((run) => run.touch === "soft").length;
                    const miss = median(slice.map((run) => run.miss_m));
                    const vz = median(slice.map((run) => run.end_vz));
                    const maxQ = slice.length ? Math.max(...slice.map((run) => run.max_q_pa)) : null;
                    const maxQa = slice.length ? Math.max(...slice.map((run) => run.max_q_alpha)) : null;
                    const maxG = slice.length ? Math.max(...slice.map((run) => run.max_g_lateral)) : null;
                    const travel = slice.length
                      ? slice.reduce((sum, run) => sum + run.gimbal_travel_rad, 0)
                      : null;
                    return (
                      <tr key={`${controller.id}-${faultRow.id}`}>
                        <td>{controller.label}</td>
                        <td>{faultRow.label}</td>
                        <td>
                          {soft}/{slice.length}
                        </td>
                        <td>{formatMaybe(miss, 2, "m")}</td>
                        <td>{formatMaybe(vz, 2, "m/s")}</td>
                        <td>{formatMaybe(maxQ, 0, "Pa")}</td>
                        <td>{formatMaybe(maxQa, 0, "Pa·rad")}</td>
                        <td>{formatMaybe(maxG, 2, "g")}</td>
                        <td>{formatMaybe(travel, 2, "rad")}</td>
                      </tr>
                    );
                  }),
                )}
              </tbody>
            </table>
          </div>

          <section className="fm-heat" aria-labelledby="heat-title">
            <div className="fm-heat-head">
              <h2 id="heat-title">Survival envelope</h2>
              <p className="fm-heat-copy">
                {heatFault.label} is {heatFault.meaning}. Each square is one run at that fault time
                and severity. Soft is cyan, place is amber, and hard or still airborne is red.
              </p>
            </div>
            <div className="fm-tabs" role="tablist" aria-label="Fault type">
              {HEAT_FAULTS.map((item) => (
                <button
                  key={item.id}
                  type="button"
                  role="tab"
                  aria-selected={fault === item.id}
                  className={fault === item.id ? "fm-tab is-current" : "fm-tab"}
                  onClick={() => setFault(item.id)}
                >
                  {item.label}
                </button>
              ))}
            </div>
            <div className="fm-legend" aria-hidden="true">
              <span>
                <i className="is-soft" /> soft
              </span>
              <span>
                <i className="is-place" /> place
              </span>
              <span>
                <i className="is-hard" /> hard / air
              </span>
            </div>
            <div className="fm-grids">
              {heatOptions?.map((item) => (
                <div key={item.id} className="fm-grid">
                  <ChartView option={item.option} sceneKey={fault} />
                </div>
              ))}
            </div>
          </section>
        </>
      ) : null}
    </main>
  );
}
