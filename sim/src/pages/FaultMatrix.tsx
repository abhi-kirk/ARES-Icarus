import { useEffect, useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { visit } from "../route";
import { faultLoadOption, survivalHeatmapOption, survivalMatrixOption } from "../lab/labCharts";
import {
  CONTROLLERS,
  FAULTS,
  type ControllerId,
  type FaultId,
  type HeatFaultId,
  type SurvivalFile,
} from "../lab/types";
import { FaultMatrixFrame } from "./FaultMatrixShell";

type LoadState =
  | { status: "loading" }
  | { status: "missing" }
  | { status: "ready"; data: SurvivalFile };

function chartData(params: unknown): Record<string, unknown> | null {
  if (!params || typeof params !== "object" || !("data" in params)) return null;
  const data = (params as { data?: unknown }).data;
  if (!data || typeof data !== "object") return null;
  return data as Record<string, unknown>;
}

function isController(value: unknown): value is ControllerId {
  return value === "pid" || value === "mpc" || value === "scvx";
}

function isFault(value: unknown): value is FaultId {
  return FAULTS.some((item) => item.id === value);
}

function flyCell(controller: ControllerId, fault: HeatFaultId, time: number, severity: number) {
  const query = new URLSearchParams({
    preset: "matrix",
    controller,
    fault_type: fault,
    fault_time: String(time),
    fault_severity: String(severity),
  });
  visit(`/simulator?${query.toString()}`);
}

function flyFromChart(params: unknown, fault: HeatFaultId, controller?: ControllerId) {
  const data = chartData(params);
  if (!data) return;
  const picked = controller ?? (isController(data.controller) ? data.controller : null);
  if (!picked) return;
  if (typeof data.fault_time !== "number" || typeof data.fault_severity !== "number") return;
  if (!Number.isFinite(data.fault_time) || !Number.isFinite(data.fault_severity)) return;
  flyCell(picked, fault, data.fault_time, data.fault_severity);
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
  const ready = load.status === "ready";

  const matrixOption = useMemo(() => (ready ? survivalMatrixOption(runs, fault) : null), [fault, ready, runs]);
  const loadOption = useMemo(() => (ready ? faultLoadOption(runs, fault) : null), [fault, ready, runs]);
  const heatOptions = useMemo(
    () =>
      ready
        ? CONTROLLERS.map((controller) => ({
            id: controller.id,
            option: survivalHeatmapOption(runs, fault, controller.id, controller.label),
          }))
        : null,
    [fault, ready, runs],
  );

  const meta =
    load.status === "ready"
      ? `${load.data.n_runs} survival runs`
      : load.status === "missing"
        ? "Survival runs unavailable"
        : "Loading survival runs";

  const matrix = matrixOption ? (
    <ChartView
      option={matrixOption}
      onSelect={(params) => {
        const data = chartData(params);
        if (!data || !isFault(data.fault) || data.fault === "none") return;
        setFault(data.fault);
      }}
    />
  ) : null;

  const loadChart = loadOption ? (
    <ChartView option={loadOption} onSelect={(params) => flyFromChart(params, fault)} />
  ) : null;

  const heats = heatOptions
    ? heatOptions.map((item) => (
        <div key={item.id} className="fm-grid">
          <ChartView option={item.option} onSelect={(params) => flyFromChart(params, fault, item.id)} />
        </div>
      ))
    : undefined;

  return (
    <FaultMatrixFrame
      status={load.status}
      meta={meta}
      fault={fault}
      onFault={ready ? setFault : undefined}
      matrix={matrix}
      loadChart={loadChart}
      heats={heats}
    />
  );
}
