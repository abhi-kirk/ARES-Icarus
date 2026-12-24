import type { EChartsOption } from "echarts";
import {
  cryoStrengthGain,
  materialsWithCryoComparison,
  shortName,
  tabulatedPoints,
  type MaterialRecord,
  type StrengthMetric,
} from "./materialsTypes";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const GRID = "#1f2933";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";
const SOFT = "#5eead4";

const SERIES_COLORS = [
  SKY,
  AMBER,
  SOFT,
  "#f472b6",
  "#a78bfa",
  "#fb7185",
  "#34d399",
  "#fbbf24",
  "#60a5fa",
  "#f97316",
  "#c084fc",
  "#94a3b8",
];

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

const TEMP_MARKS = [
  { name: "LH2", xAxis: 20 },
  { name: "LOX", xAxis: 90 },
  { name: "LCH4", xAxis: 112 },
  { name: "Room", xAxis: 295 },
];

function finite(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

function metricLabel(metric: StrengthMetric): string {
  return metric === "yield_mpa" ? "Yield (MPa)" : "UTS (MPa)";
}

function selectedMaterials(materials: MaterialRecord[], selectedIds: string[]): MaterialRecord[] {
  const wanted = new Set(selectedIds);
  return materials.filter((material) => wanted.has(material.id));
}

export function strengthVsTempOption(
  materials: MaterialRecord[],
  metric: StrengthMetric,
  selectedIds: string[],
): EChartsOption {
  const chosen = selectedMaterials(materials, selectedIds);
  const series = chosen.map((material, index) => {
    const color = SERIES_COLORS[index % SERIES_COLORS.length];
    const data = tabulatedPoints(material, metric).map(([temp, value]) => [finite(temp), finite(value)] as [number, number]);
    return {
      name: shortName(material),
      type: "line" as const,
      connectNulls: false,
      showSymbol: true,
      symbolSize: 7,
      data,
      lineStyle: { color, width: 2 },
      itemStyle: { color },
    };
  });

  if (series[0]) {
    series[0] = {
      ...series[0],
      markLine: {
        silent: true,
        symbol: "none",
        label: {
          color: MUTED,
          fontFamily: "Fragment Mono, monospace",
          fontSize: 10,
          formatter: "{b}",
        },
        lineStyle: { color: HAIRLINE, type: "dashed", width: 1 },
        data: TEMP_MARKS,
      },
    } as (typeof series)[0];
  }

  return {
    backgroundColor: "transparent",
    tooltip: { ...TOOLTIP, trigger: "axis" },
    legend: {
      top: 4,
      type: "scroll",
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 52, right: 16, top: 36, bottom: 36 },
    xAxis: {
      type: "value",
      name: "Temperature (K)",
      min: 0,
      max: 1200,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      name: metricLabel(metric),
      min: 0,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series,
  };
}

export function categoryCountOrComparisonOption(
  materials: MaterialRecord[],
  metric: StrengthMetric,
): EChartsOption {
  const comparable = materialsWithCryoComparison(materials, metric);
  const labels = comparable.map((material) => shortName(material));
  const room = comparable.map((material) => {
    const gain = cryoStrengthGain(material);
    const row = metric === "yield_mpa" ? gain.yield : gain.uts;
    return finite(row?.roomMpa ?? 0);
  });
  const cryo = comparable.map((material) => {
    const gain = cryoStrengthGain(material);
    const row = metric === "yield_mpa" ? gain.yield : gain.uts;
    return finite(row?.cryoMpa ?? 0);
  });

  return {
    backgroundColor: "transparent",
    tooltip: { ...TOOLTIP, trigger: "axis", axisPointer: { type: "shadow" } },
    legend: {
      top: 4,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 52, right: 16, top: 36, bottom: 48 },
    xAxis: {
      type: "category",
      data: labels,
      axisLabel: { ...AXIS_LABEL, rotate: labels.length > 6 ? 30 : 0 },
      splitLine: { show: false },
    },
    yAxis: {
      type: "value",
      name: metricLabel(metric),
      min: 0,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      {
        name: "Room",
        type: "bar",
        data: room,
        itemStyle: { color: SKY },
      },
      {
        name: "Cryogenic",
        type: "bar",
        data: cryo,
        itemStyle: { color: AMBER },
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
      if (Array.isArray(point) && point.some((value) => typeof value === "number" && !Number.isFinite(value))) {
        return true;
      }
    }
  }
  const xAxis = option.xAxis;
  if (xAxis && !Array.isArray(xAxis) && Array.isArray((xAxis as { data?: unknown }).data)) {
    for (const label of (xAxis as { data: unknown[] }).data) {
      if (typeof label === "number" && !Number.isFinite(label)) return true;
    }
  }
  return false;
}
