import type { EChartsOption } from "echarts";
import {
  betaPosterior,
  empiricalCumulativeSuccess,
  fitCrowAmsaa,
  priorPdf,
  requiredTests,
  type CrowAmsaaFit,
  type ProgramFlight,
} from "./demrel";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const GRID = "#1f2933";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";
const SOFT = "#5eead4";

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

function finitePair(point: [number, number]): [number, number] {
  return [finite(point[0]), finite(point[1])];
}

export function testSizingOption(reliability: number, confidence: number): EChartsOption {
  const xs: number[] = [];
  for (let i = 0; i <= 40; i += 1) {
    xs.push(0.8 + (0.199 * i) / 40);
  }
  const seriesFor = (k: number) => xs.map((r) => [finite(r), finite(requiredTests(r, confidence, k))] as [number, number]);
  const markR = finite(reliability);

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
        const r = Array.isArray(first) ? Number(first[0]) : 0;
        const lines = [`Target R = ${(r * 100).toFixed(2)}%`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? Number(row.value[1]) : Number(row.value);
          if (!Number.isFinite(val)) continue;
          lines.push(`${row.marker ?? ""}${row.seriesName ?? ""}: ${Math.round(val).toLocaleString("en-US")} tests`);
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 52, right: 28, top: 18, bottom: 52 },
    xAxis: {
      type: "value",
      name: "R",
      min: 0.8,
      max: 1,
      splitNumber: 4,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "log",
      name: "n",
      min: 1,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      {
        name: "k = 0",
        type: "line",
        showSymbol: false,
        data: seriesFor(0),
        lineStyle: { color: SKY, width: 2 },
        itemStyle: { color: SKY },
        markLine: {
          symbol: "none",
          label: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
          data: [{ xAxis: markR }],
          lineStyle: { color: AMBER, type: "dashed" },
        },
      },
      {
        name: "k = 1",
        type: "line",
        showSymbol: false,
        data: seriesFor(1),
        lineStyle: { color: AMBER, width: 2 },
        itemStyle: { color: AMBER },
      },
      {
        name: "k = 2",
        type: "line",
        showSymbol: false,
        data: seriesFor(2),
        lineStyle: { color: SOFT, width: 2 },
        itemStyle: { color: SOFT },
      },
    ],
  };
}

export function bayesianPosteriorOption(
  alpha0: number,
  beta0: number,
  successes: number,
  failures: number,
  reliability: number,
  confidence: number,
  frequentistLower: number,
): EChartsOption {
  const posterior = betaPosterior(alpha0, beta0, successes, failures, confidence);
  const prior = priorPdf(alpha0, beta0);
  const markers = [
    { name: "target R", x: reliability, color: AMBER },
    { name: "Bayes LCB", x: posterior.lowerCredibleBound, color: SKY },
    { name: "Clopper-Pearson", x: frequentistLower, color: SOFT },
  ];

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
        const r = Array.isArray(first) ? Number(first[0]) : 0;
        const lines = [`Reliability R = ${(r * 100).toFixed(2)}%`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? Number(row.value[1]) : Number(row.value);
          if (!Number.isFinite(val)) continue;
          lines.push(`${row.marker ?? ""}${row.seriesName ?? ""}: ${val.toFixed(2)}`);
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 52, right: 28, top: 18, bottom: 52 },
    xAxis: {
      type: "value",
      name: "R",
      min: 0,
      max: 1,
      splitNumber: 4,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      name: "density",
      min: 0,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      {
        name: "Prior",
        type: "line",
        showSymbol: false,
        data: prior.map(finitePair),
        lineStyle: { color: MUTED, width: 1.5, type: "dashed" },
        itemStyle: { color: MUTED },
      },
      {
        name: "Posterior",
        type: "line",
        showSymbol: false,
        data: posterior.pdf.map(finitePair),
        lineStyle: { color: SKY, width: 2 },
        itemStyle: { color: SKY },
        markLine: {
          symbol: "none",
          label: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
          data: markers.map((marker) => ({
            name: marker.name,
            xAxis: finite(marker.x),
            lineStyle: { color: marker.color, type: "dashed" },
          })),
        },
      },
    ],
  };
}

export function growthCurveOption(flights: ProgramFlight[], fit: CrowAmsaaFit = fitCrowAmsaa(
  flights.filter((flight) => !flight.success).map((flight) => flight.n),
  flights.length,
)): EChartsOption {
  const empirical = empiricalCumulativeSuccess(flights).map(finitePair);
  const model = fit.cumulativeReliability.map(finitePair);
  const intensity = fit.intensity.map(finitePair);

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
        const lines = [`Flight #${n}`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? Number(row.value[1]) : Number(row.value);
          if (!Number.isFinite(val)) continue;
          const name = String(row.seriesName ?? "");
          if (name.toLowerCase().includes("intensity")) {
            lines.push(`${row.marker ?? ""}${name}: ${val.toFixed(4)} / flight`);
          } else {
            lines.push(`${row.marker ?? ""}${name}: ${(val * 100).toFixed(2)}%`);
          }
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 52, right: 56, top: 24, bottom: 58 },
    xAxis: {
      type: "value",
      name: "Flight #",
      nameLocation: "middle",
      nameGap: 24,
      min: 1,
      max: Math.max(1, flights.length),
      axisLabel: { ...AXIS_LABEL, hideOverlap: true },
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: [
      {
        type: "value",
        name: "success",
        min: 0,
        max: 1,
        axisLabel: AXIS_LABEL,
        nameTextStyle: AXIS_LABEL,
        splitLine: { lineStyle: { color: GRID } },
      },
      {
        type: "value",
        name: "intensity",
        min: 0,
        axisLabel: AXIS_LABEL,
        nameTextStyle: AXIS_LABEL,
        splitLine: { show: false },
      },
    ],
    series: [
      {
        name: "Empirical cumulative success",
        type: "line",
        showSymbol: flights.length <= 24,
        data: empirical,
        lineStyle: { color: SKY, width: 2 },
        itemStyle: { color: SKY },
      },
      {
        name: "Crow-AMSAA cumulative success",
        type: "line",
        showSymbol: false,
        data: model,
        lineStyle: { color: AMBER, width: 2 },
        itemStyle: { color: AMBER },
      },
      {
        name: "Failure intensity",
        type: "line",
        yAxisIndex: 1,
        showSymbol: false,
        data: intensity,
        lineStyle: { color: SOFT, width: 1.5 },
        itemStyle: { color: SOFT },
      },
    ],
  };
}

export function chartHasNaN(option: EChartsOption): boolean {
  const series = Array.isArray(option.series) ? option.series : [];
  for (const item of series) {
    const data = (item as { data?: unknown }).data;
    if (!Array.isArray(data)) continue;
    for (const point of data) {
      if (typeof point === "number" && !Number.isFinite(point)) return true;
      if (Array.isArray(point) && point.some((value) => typeof value === "number" && !Number.isFinite(value))) return true;
    }
  }
  return false;
}
