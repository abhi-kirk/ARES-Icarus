import type { EChartsOption } from "echarts";
import type { PointerEvent as ReactPointerEvent } from "react";
import { ChartView } from "../ChartView";
import { diagnose, kindLabel } from "./diagnostics";
import { FLIGHT_SIGNALS, flightTrace, signalSpec, type FlightSignal, type TraceBands, type TraceMarks } from "./chart";
import type { ControllerName, FlightCase } from "./case";
import type { Sample } from "./samples";
import type { CompareRun, CompareState } from "./useFlightStream";

function SignalPlot({
  label,
  signal,
  names,
  unit,
  onSignal,
  option,
  onScrub,
}: {
  label: string;
  signal?: FlightSignal;
  names?: { label: string; color: string }[];
  unit: string;
  onSignal?: (next: FlightSignal) => void;
  option: EChartsOption;
  onScrub: (time: number) => void;
}) {
  return (
    <div className="sim-plot">
      <div className="sim-plot-head">
        {signal && onSignal ? (
          <label className="sim-signal">
            <select aria-label={label} value={signal} onChange={(event) => onSignal(event.target.value as FlightSignal)}>
              {FLIGHT_SIGNALS.map((item) => (
                <option key={item.id} value={item.id}>
                  {item.label}
                </option>
              ))}
            </select>
          </label>
        ) : (
          <span className="sim-plot-names">
            {(names ?? []).map((item) => (
              <span key={item.label} className="sim-plot-key">
                <i className="sim-plot-swatch" style={{ background: item.color }} />
                {item.label}
              </span>
            ))}
          </span>
        )}
        <span className="sim-plot-unit">{unit}</span>
      </div>
      <ChartView option={option} onScrub={onScrub} />
    </div>
  );
}

function controllerName(controller: ControllerName): string {
  if (controller === "pid") return "PID";
  if (controller === "scvx") return "SCvx";
  return "MPC";
}

function controllerColor(controller: ControllerName): string {
  if (controller === "pid") return "#5cb8e4";
  if (controller === "scvx") return "#5eead4";
  return "#e2a43a";
}

function Metric({ label, value }: { label: string; value: string }) {
  return (
    <span className="sim-diag-metric">
      <span className="sim-figure-label">{label}</span>
      <span className="sim-diag-value">{value}</span>
    </span>
  );
}

export function SimulatorPlots({
  pending,
  plotsWidth,
  orbital,
  samples,
  time,
  signals,
  bands,
  flight,
  compare,
  activeController,
  onResizeDown,
  onSignal,
  onScrub,
  onPlayRun,
}: {
  pending: boolean;
  plotsWidth: number;
  orbital: boolean;
  samples: Sample[];
  time: number;
  signals: FlightSignal[];
  bands: TraceBands;
  flight: FlightCase;
  compare: CompareState;
  activeController: ControllerName;
  onResizeDown: (event: ReactPointerEvent<HTMLDivElement>) => void;
  onSignal: (index: number, next: FlightSignal) => void;
  onScrub: (time: number) => void;
  onPlayRun: (controller: ControllerName) => void;
}) {
  const marks: TraceMarks = {
    faultTime: flight.simulation.fault_time,
    faultType: flight.simulation.fault_type,
    overlays: compare.runs
      .filter((run) => run.controller !== activeController)
      .map((run) => ({ name: controllerName(run.controller), samples: run.samples })),
  };
  const pathOption = orbital
    ? flightTrace(samples, time, "altKm", bands, false, true)
    : flightTrace(samples, time, ["height", "range"], bands, false, false, marks);
  const plotOptions = signals.map((signal, index) =>
    flightTrace(samples, time, signal, bands, index === signals.length - 1, false, marks),
  );
  const diag = !pending && samples.length > 0 ? diagnose(samples) : null;
  const showNav = flight.simulation.nav_mode === "mekf" || flight.simulation.fault_type !== "none";

  return (
    <aside
      className={pending ? "sim-plots-panel is-pending" : "sim-plots-panel"}
      style={{ width: plotsWidth }}
      aria-label="Plots"
    >
      <div
        className="sim-plots-resize"
        role="separator"
        aria-orientation="vertical"
        aria-label="Plots width"
        onPointerDown={onResizeDown}
      />
      {diag ? (
        <div className="sim-diag" role="status">
          <div className="sim-diag-top">
            <span className={`sim-outcome is-${diag.kind}`}>{kindLabel(diag.kind)}</span>
          </div>
          <div className="sim-diag-grid">
            <Metric label="Miss" value={`${diag.miss_m.toFixed(1)} m`} />
            <Metric label="Touch Vz" value={`${Math.abs(diag.end_vz).toFixed(2)} m/s`} />
            <Metric label="Fuel" value={`${diag.fuel_burned_kg.toFixed(0)} kg`} />
            <Metric label="Max q" value={`${diag.max_q_pa.toFixed(0)} Pa`} />
            <Metric label="Max q·α" value={diag.max_q_alpha.toFixed(0)} />
            <Metric label="Lat G" value={`${diag.max_g_lateral.toFixed(2)} g`} />
            <Metric label="Gimbal" value={`${diag.gimbal_travel_rad.toFixed(2)} rad`} />
          </div>
          {showNav ? (
            <div className="sim-diag-grid is-mekf">
              <Metric label="Alt drops" value={String(diag.alt_drops)} />
              <Metric label="Min res Az" value={diag.min_res_az === null ? "n/a" : `${diag.min_res_az.toFixed(2)} m/s²`} />
              <Metric label="Max NIS" value={diag.max_nis === null ? "n/a" : diag.max_nis.toFixed(2)} />
              <Metric label="Att err" value={diag.max_att_err_deg === null ? "n/a" : `${diag.max_att_err_deg.toFixed(2)}°`} />
            </div>
          ) : null}
        </div>
      ) : null}
      {compare.runs.length > 0 ? (
        <div className="sim-compare-list">
          {compare.runs.map((run: CompareRun) => {
            const row = diagnose(run.samples);
            if (!row) return null;
            return (
              <button
                key={run.controller}
                type="button"
                className={run.controller === activeController ? "sim-compare-card is-current" : "sim-compare-card"}
                onClick={() => onPlayRun(run.controller)}
              >
                <span className="sim-compare-top">
                  <i className="sim-plot-swatch" style={{ background: controllerColor(run.controller) }} />
                  <span>{controllerName(run.controller)}</span>
                  <span className={`sim-outcome is-${row.kind}`}>{kindLabel(row.kind)}</span>
                </span>
                <span className="sim-compare-sub">
                  {row.miss_m.toFixed(1)} m · {Math.abs(row.end_vz).toFixed(2)} m/s
                </span>
                <span className="sim-compare-sub">
                  Fuel {row.fuel_burned_kg.toFixed(0)} kg · q·α {row.max_q_alpha.toFixed(0)} · Gimbal {row.gimbal_travel_rad.toFixed(2)} rad
                </span>
              </button>
            );
          })}
        </div>
      ) : null}
      {compare.running ? (
        <p className="sim-compare-status" role="status">
          Running {compare.step}/{compare.total} ({compare.label})...
        </p>
      ) : null}
      <div className="sim-plots">
        <SignalPlot
          label={orbital ? "Altitude" : "Altitude and range"}
          names={orbital ? [signalSpec("altKm")] : [signalSpec("height"), signalSpec("range")]}
          unit={orbital ? "km" : "m"}
          option={pathOption}
          onScrub={onScrub}
        />
        {signals.map((signal, index) => (
          <SignalPlot
            key={index}
            label={`Plot ${index + 2}`}
            signal={signal}
            unit={signalSpec(signal).unit}
            onSignal={(next) => onSignal(index, next)}
            option={plotOptions[index]}
            onScrub={onScrub}
          />
        ))}
      </div>
    </aside>
  );
}
