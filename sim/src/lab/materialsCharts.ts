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
  hideOverlap: true,
};

const TOOLTIP = {
  backgroundColor: PANEL,
  borderColor: HAIRLINE,
  textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
};

const TEMP_MARKS = [
  { name: "LH2", xAxis: 20, label: { position: "end" as const, distance: 4, rotate: 0, align: "right" as const } },
  { name: "LOX 90K", xAxis: 90, label: { position: "end" as const, distance: 18, rotate: 0, align: "center" as const } },
  { name: "CH4 112K", xAxis: 112, label: { position: "end" as const, distance: 4, rotate: 0, align: "left" as const } },
  { name: "Room", xAxis: 295, label: { position: "end" as const, distance: 4, rotate: 0, align: "center" as const } },
];

function finite(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

function metricLabel(metric: StrengthMetric): string {
  if (metric === "yield_mpa") return "Yield (MPa)";
  if (metric === "uts_mpa") return "UTS (MPa)";
  return "Modulus E (GPa)";
}

function metricUnit(metric: StrengthMetric): string {
  return metric === "modulus_gpa" ? "GPa" : "MPa";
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
          distance: 8,
        },
        lineStyle: { color: HAIRLINE, type: "dashed", width: 1 },
        data: TEMP_MARKS,
      },
    } as (typeof series)[0];
  }

  const unit = metricUnit(metric);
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
        const temp = Array.isArray(first) ? Number(first[0]) : 0;
        const lines = [`T = ${Math.round(temp)} K`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? Number(row.value[1]) : Number(row.value);
          if (!Number.isFinite(val)) continue;
          lines.push(`${row.marker ?? ""}${row.seriesName ?? ""}: ${val.toFixed(1)} ${unit}`);
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      bottom: 0,
      type: "scroll",
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 66, right: 18, top: 44, bottom: 52 },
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
      nameLocation: "middle",
      nameGap: 48,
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
  const unit = metricUnit(metric);
  const pickGain = (material: MaterialRecord) => {
    const gain = cryoStrengthGain(material);
    if (metric === "yield_mpa") return gain.yield;
    if (metric === "uts_mpa") return gain.uts;
    return gain.modulus;
  };
  const room = comparable.map((material) => finite(pickGain(material)?.roomMpa ?? 0));
  const cryo = comparable.map((material) => finite(pickGain(material)?.cryoMpa ?? 0));

  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      axisPointer: { type: "shadow" },
      formatter: (params: unknown) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          axisValueLabel?: string;
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const lines = [rows[0]?.axisValueLabel ?? ""].filter(Boolean);
        let roomVal: number | null = null;
        let cryoVal: number | null = null;
        for (const row of rows) {
          const val = Number(row.value);
          if (!Number.isFinite(val)) continue;
          if (row.seriesName === "Room") roomVal = val;
          if (row.seriesName === "Cryogenic") cryoVal = val;
          lines.push(`${row.marker ?? ""}${row.seriesName ?? ""}: ${val.toFixed(1)} ${unit}`);
        }
        if (roomVal && cryoVal && roomVal > 0) {
          lines.push(`Cryo ratio: ${(cryoVal / roomVal).toFixed(2)}×`);
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      top: 4,
      right: 12,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 58, right: 18, top: 44, bottom: 58 },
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
