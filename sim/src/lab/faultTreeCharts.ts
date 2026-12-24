import type { EChartsOption } from "echarts";
import type { ImportanceRow } from "./faultTree";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const GRID = "#1f2933";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";

const AXIS_LABEL = {
  color: MUTED,
  fontFamily: "Fragment Mono, monospace",
  fontSize: 10,
};

const TOOLTIP = {
  backgroundColor: PANEL,
  borderColor: HAIRLINE,
  textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
};

function finite(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

export function importanceBarOption(rows: ImportanceRow[], limit = 12): EChartsOption {
  const ranked = rows
    .slice()
    .sort((a, b) => b.birnbaum - a.birnbaum || b.fussellVesely - a.fussellVesely || a.name.localeCompare(b.name))
    .slice(0, limit)
    .reverse();

  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      axisPointer: { type: "shadow" },
    },
    legend: {
      top: 4,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 118, right: 16, top: 32, bottom: 24 },
    xAxis: {
      type: "value",
      min: 0,
      max: 1,
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "category",
      data: ranked.map((row) => row.name),
      axisLabel: { ...AXIS_LABEL, width: 110, overflow: "truncate" },
    },
    series: [
      {
        name: "Birnbaum",
        type: "bar",
        data: ranked.map((row) => finite(row.birnbaum)),
        itemStyle: { color: SKY },
      },
      {
        name: "Fussell-Vesely",
        type: "bar",
        data: ranked.map((row) => finite(row.fussellVesely)),
        itemStyle: { color: AMBER },
      },
    ],
  };
}

export function betaSensitivityOption(points: { beta: number; pLov: number }[]): EChartsOption {
  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
    },
    grid: { left: 52, right: 16, top: 24, bottom: 32 },
    xAxis: {
      type: "value",
      name: "β",
      min: 0,
      max: 0.25,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      name: "P(LOV)",
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      {
        name: "P(LOV)",
        type: "line",
        showSymbol: true,
        data: points.map((point) => [finite(point.beta), finite(point.pLov)]),
        lineStyle: { color: SKY, width: 2 },
        itemStyle: { color: SKY },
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
