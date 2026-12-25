import type { EChartsOption } from "echarts";
import {
  cumulativeMiner,
  empiricalReuseSurvival,
  fitWeibullEta,
  isFiniteNumber,
  regimeValues,
  weibullSurvival,
  type FleetBooster,
  type FleetFlight,
} from "./fleetHealth";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const GRID = "#1f2933";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";
const SOFT = "#5eead4";
const NOMINAL = "#34d399";
const CRITICAL = "#f87171";

const AXIS_LABEL = {
  color: MUTED,
  fontFamily: "Fragment Mono, monospace",
  fontSize: 10,
  hideOverlap: true,
};

const TOOLTIP = {
  backgroundColor: PANEL,
  borderColor: HAIRLINE,
  textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
};

function finite(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

function boxStats(values: number[]): [number, number, number, number, number] | null {
  const sorted = values.filter(isFiniteNumber).sort((a, b) => a - b);
  if (sorted.length === 0) return null;
  const at = (p: number) => {
    const idx = (sorted.length - 1) * p;
    const lo = Math.floor(idx);
    const hi = Math.ceil(idx);
    if (lo === hi) return sorted[lo];
    return sorted[lo] * (hi - idx) + sorted[hi] * (idx - lo);
  };
  return [sorted[0], at(0.25), at(0.5), at(0.75), sorted[sorted.length - 1]];
}

export function boosterLoadOption(flights: FleetFlight[], exponent: number): EChartsOption {
  const ordered = [...flights].sort((a, b) => a.flight_n - b.flight_n);
  const labels = ordered.map((flight) => String(flight.flight_n));
  const ascent = ordered.map((flight) => (isFiniteNumber(flight.q_ascent_kpa) ? flight.q_ascent_kpa : null));
  const entry = ordered.map((flight) => (isFiniteNumber(flight.q_entry_kpa) ? flight.q_entry_kpa : null));
  const damage = cumulativeMiner(
    ordered.map((flight) => flight.s),
    exponent,
  ).map(finite);

  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      formatter: (params: unknown) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          axisValueLabel?: string;
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const header = rows[0]?.axisValueLabel ? `Flight ${rows[0].axisValueLabel}` : "";
        const lines = header ? [header] : [];
        for (const row of rows) {
          const val = Number(row.value);
          const name = String(row.seriesName ?? "");
          const marker = row.marker ?? "";
          if (row.value === null || row.value === undefined || !Number.isFinite(val)) {
            lines.push(`${marker}${name}: —`);
          } else if (name.includes("fatigue")) {
            lines.push(`${marker}${name}: ${val.toFixed(2)}`);
          } else {
            lines.push(`${marker}${name}: ${val.toFixed(1)} kPa`);
          }
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      type: "scroll",
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 52, right: 52, top: 22, bottom: 58 },
    xAxis: {
      type: "category",
      name: "Flight",
      data: labels,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      axisLine: { lineStyle: { color: GRID } },
    },
    yAxis: [
      {
        type: "value",
        name: "kPa",
        axisLabel: AXIS_LABEL,
        nameTextStyle: AXIS_LABEL,
        splitLine: { lineStyle: { color: GRID } },
      },
      {
        type: "value",
        name: "Damage",
        axisLabel: AXIS_LABEL,
        nameTextStyle: AXIS_LABEL,
        splitLine: { show: false },
      },
    ],
    series: [
      {
        name: "Ascent max-q",
        type: "line",
        showSymbol: ordered.length <= 24,
        connectNulls: false,
        data: ascent,
        lineStyle: { color: SKY, width: 2 },
        itemStyle: { color: SKY },
      },
      {
        name: "Entry peak-q",
        type: "line",
        showSymbol: ordered.length <= 24,
        connectNulls: false,
        data: entry,
        lineStyle: { color: AMBER, width: 2 },
        itemStyle: { color: AMBER },
      },
      {
        name: "Cumulative fatigue index",
        type: "line",
        yAxisIndex: 1,
        showSymbol: false,
        data: damage,
        lineStyle: { color: SOFT, width: 2 },
        itemStyle: { color: SOFT },
      },
    ],
  };
}

export function fleetWearOption(boosters: FleetBooster[], beta: number): EChartsOption {
  const empirical = empiricalReuseSurvival(boosters);
  const eta = fitWeibullEta(boosters, beta);
  const maxN = Math.max(empirical.length, 1);
  const weibull: Array<[number, number]> = [];
  for (let n = 1; n <= maxN; n += 1) {
    weibull.push([n, finite(weibullSurvival(n, beta, eta))]);
  }
  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      formatter: (params: unknown) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const first = rows[0]?.value;
        const n = Array.isArray(first) ? Math.round(Number(first[0])) : 0;
        const lines = [`Flight ${n}`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? Number(row.value[1]) : Number(row.value);
          if (!Number.isFinite(val)) continue;
          lines.push(`${row.marker ?? ""}${row.seriesName ?? ""}: ${(val * 100).toFixed(1)}%`);
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 48, right: 20, top: 18, bottom: 52 },
    xAxis: {
      type: "value",
      name: "Flights",
      min: 1,
      max: maxN,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      name: "Share still flying",
      min: 0,
      max: 1,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      {
        name: "Empirical reuse survival",
        type: "line",
        showSymbol: empirical.length <= 20,
        data: empirical.map((point) => [point.n, finite(point.survival)]),
        lineStyle: { color: SKY, width: 2 },
        itemStyle: { color: SKY },
      },
      {
        name: "Weibull wear-out",
        type: "line",
        showSymbol: false,
        data: weibull,
        lineStyle: { color: AMBER, width: 2 },
        itemStyle: { color: AMBER },
      },
    ],
  };
}

export function entrySeverityOption(flights: FleetFlight[]): EChartsOption {
  const asdsQ = boxStats(regimeValues(flights, "ASDS", "q_entry_kpa"));
  const rtlsQ = boxStats(regimeValues(flights, "RTLS", "q_entry_kpa"));
  const asdsHeat = boxStats(regimeValues(flights, "ASDS", "heat_index"));
  const rtlsHeat = boxStats(regimeValues(flights, "RTLS", "heat_index"));
  const qData = [asdsQ, rtlsQ].map((row) => row ?? [0, 0, 0, 0, 0]);
  const heatData = [asdsHeat, rtlsHeat].map((row) => row ?? [0, 0, 0, 0, 0]);

  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "item",
      confine: true,
      formatter: (params: unknown) => {
        const item = params as {
          seriesName?: string;
          name?: string;
          value?: unknown;
          marker?: string;
        };
        const raw = Array.isArray(item.value) ? item.value.map(Number) : [];
        // ECharts boxplot item.value is [index, min, q1, median, q3, max]
        const stats = raw.length === 6 ? raw.slice(1) : raw;
        if (stats.length < 5) return "";
        const isPressure = String(item.seriesName ?? "").toLowerCase().includes("pressure");
        const fmt = (v: number) => (isPressure ? `${v.toFixed(1)} kPa` : v.toFixed(2));
        return [
          `${item.marker ?? ""}${item.name ?? ""} · ${item.seriesName ?? ""}`,
          `Max: ${fmt(stats[4])}`,
          `Q3: ${fmt(stats[3])}`,
          `Median: ${fmt(stats[2])}`,
          `Q1: ${fmt(stats[1])}`,
          `Min: ${fmt(stats[0])}`,
        ].join("<br/>");
      },
    },
    legend: {
      type: "scroll",
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 54, right: 54, top: 26, bottom: 56 },
    xAxis: {
      type: "category",
      data: ["ASDS", "RTLS"],
      axisLabel: AXIS_LABEL,
      axisLine: { lineStyle: { color: GRID } },
    },
    yAxis: [
      {
        type: "value",
        name: "kPa",
        nameGap: 10,
        axisLabel: AXIS_LABEL,
        nameTextStyle: { ...AXIS_LABEL, align: "right" },
        splitLine: { lineStyle: { color: GRID } },
      },
      {
        type: "value",
        name: "Heat index",
        nameGap: 10,
        axisLabel: AXIS_LABEL,
        nameTextStyle: { ...AXIS_LABEL, align: "left" },
        splitLine: { show: false },
      },
    ],
    series: [
      {
        name: "Entry dynamic pressure",
        type: "boxplot",
        data: qData,
        itemStyle: { color: "rgba(92, 184, 228, 0.28)", borderColor: SKY },
      },
      {
        name: "Thermal load index",
        type: "boxplot",
        yAxisIndex: 1,
        data: heatData,
        itemStyle: { color: "rgba(226, 164, 58, 0.28)", borderColor: AMBER },
      },
    ],
  };
}

export function regimeColor(regime: string): string {
  if (regime === "ASDS") return SKY;
  if (regime === "RTLS") return AMBER;
  return CRITICAL;
}

export function chartHasNaN(option: EChartsOption): boolean {
  const series = Array.isArray(option.series) ? option.series : [];
  for (const item of series) {
    const data = (item as { data?: unknown }).data;
    if (!Array.isArray(data)) continue;
    for (const point of data) {
      if (typeof point === "number" && !Number.isFinite(point)) return true;
      if (Array.isArray(point) && point.some((value) => typeof value === "number" && !Number.isFinite(value))) {
        return true;
      }
    }
  }
  return false;
}

export const FLEET_CHART_COLORS = { SKY, AMBER, SOFT, NOMINAL, CRITICAL, MUTED };
