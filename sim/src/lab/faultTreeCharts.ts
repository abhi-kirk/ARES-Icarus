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
  hideOverlap: true,
};

const TOOLTIP = {
  backgroundColor: PANEL,
  borderColor: HAIRLINE,
  textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
};

export type ImportanceMetric = "birnbaum" | "fussellVesely";

function finite(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

function shortName(name: string): string {
  if (name.length <= 30) return name;
  return `${name.slice(0, 29)}…`;
}

export function importanceBarOption(
  rows: ImportanceRow[],
  limit = 12,
  metric: ImportanceMetric = "birnbaum",
): EChartsOption {
  const ranked = rows
    .slice()
    .sort((a, b) => {
      const delta = metric === "birnbaum" ? b.birnbaum - a.birnbaum : b.fussellVesely - a.fussellVesely;
      return delta || b.birnbaum - a.birnbaum || a.name.localeCompare(b.name);
    })
    .slice(0, limit)
    .reverse();

  const values = ranked.map((row) => finite(metric === "birnbaum" ? row.birnbaum : row.fussellVesely));
  const maxValue = Math.max(0.05, ...values);

  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      axisPointer: { type: "shadow" },
      formatter: (params: unknown) => {
        const items = Array.isArray(params) ? params : [params];
        const first = items[0] as { name?: string; value?: number };
        const row = ranked.find((item) => shortName(item.name) === first.name || item.name === first.name);
        if (!row) return String(first.name ?? "");
        return `${row.name}<br/>Birnbaum ${row.birnbaum.toFixed(3)}<br/>Fussell-Vesely ${row.fussellVesely.toFixed(3)}`;
      },
    },
    legend: { show: false },
    grid: { left: 196, right: 18, top: 16, bottom: 28 },
    xAxis: {
      type: "value",
      min: 0,
      max: metric === "birnbaum" ? 1 : Math.min(1, Math.ceil(maxValue * 20) / 20),
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "category",
      data: ranked.map((row) => shortName(row.name)),
      axisLabel: { ...AXIS_LABEL, width: 184, overflow: "truncate", interval: 0 },
    },
    series: [
      {
        name: metric === "birnbaum" ? "Birnbaum" : "Fussell-Vesely",
        type: "bar",
        data: values,
        itemStyle: { color: metric === "birnbaum" ? SKY : AMBER },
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
      confine: true,
      formatter: (params: unknown) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          marker?: string;
          value?: unknown;
        }>;
        const first = rows[0]?.value;
        const b = Array.isArray(first) ? Number(first[0]) : 0;
        const p = Array.isArray(first) ? Number(first[1]) : 0;
        return `Common-cause β = ${b.toFixed(3)}<br/>${rows[0]?.marker ?? ""}P(LOV): ${(p * 100).toFixed(2)}%`;
      },
    },
    grid: { left: 56, right: 18, top: 28, bottom: 36 },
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
