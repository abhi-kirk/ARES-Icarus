import type { EChartsOption } from "echarts";
import {
  PHASE_LABELS,
  SUBSYSTEM_LABELS,
  type FailureAtlasEvent,
} from "./failureTypes";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const GRID = "#1f2933";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";
const SOFT = "#5eead4";
const OTHER = "#7f8b96";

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

function finiteCount(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

function decadeLabel(decade: number): string {
  return `${decade}s`;
}

export function failuresByDecadeOption(events: FailureAtlasEvent[]): EChartsOption {
  const decades = [...new Set(events.map((event) => event.decade).filter((value): value is number => value !== null))].sort(
    (a, b) => a - b,
  );
  const regimes = [
    { id: "orbital", label: "Ascent orbital", color: SKY },
    { id: "pad", label: "Pad", color: AMBER },
    { id: "recovery", label: "Landing / recovery", color: SOFT },
    { id: "suborbital", label: "Suborbital", color: OTHER },
  ] as const;

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      type: "scroll",
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 48, right: 18, top: 18, bottom: 58 },
    tooltip: { ...TOOLTIP, trigger: "axis", confine: true },
    xAxis: {
      type: "category",
      data: decades.map(decadeLabel),
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: { ...AXIS_LABEL, hideOverlap: true },
    },
    yAxis: {
      type: "value",
      minInterval: 1,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: { ...AXIS_LABEL, hideOverlap: true },
      splitLine: { lineStyle: { color: GRID } },
    },
    series: regimes.map((regime) => ({
      name: regime.label,
      type: "bar" as const,
      stack: "failures",
      itemStyle: { color: regime.color },
      data: decades.map((decade) =>
        finiteCount(events.filter((event) => event.decade === decade && event.atlas_regime === regime.id).length),
      ),
    })),
  };
}

export function failuresBySubsystemOption(events: FailureAtlasEvent[]): EChartsOption {
  const counts = new Map<string, number>();
  for (const event of events) {
    const key = event.subsystem || "unknown";
    counts.set(key, (counts.get(key) ?? 0) + 1);
  }
  const keys = [...counts.keys()].sort((a, b) => {
    if (a === "unknown") return 1;
    if (b === "unknown") return -1;
    return (counts.get(b) ?? 0) - (counts.get(a) ?? 0) || a.localeCompare(b);
  });

  return {
    backgroundColor: "transparent",
    animation: false,
    grid: { left: 132, right: 18, top: 18, bottom: 28 },
    tooltip: { ...TOOLTIP, trigger: "axis", confine: true },
    xAxis: {
      type: "value",
      minInterval: 1,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "category",
      data: keys.map((key) => SUBSYSTEM_LABELS[key] ?? key),
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
    },
    series: [
      {
        name: "Failures",
        type: "bar",
        itemStyle: { color: SKY },
        data: keys.map((key) => ({
          value: finiteCount(counts.get(key) ?? 0),
          subsystem: key,
        })),
      },
    ],
  };
}

export function failuresByPhaseOption(events: FailureAtlasEvent[]): EChartsOption {
  const phases = [
    "pad_static_fire",
    "liftoff_ascent",
    "max_q",
    "stage_sep",
    "upper_stage",
    "reentry_tps",
    "landing_recovery",
    "unknown",
  ];
  const reusable = events.filter((event) => event.atlas_regime === "recovery");
  const expendable = events.filter((event) => event.atlas_regime !== "recovery");

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      top: 0,
      right: 8,
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
    },
    grid: { left: 48, right: 16, top: 32, bottom: 48 },
    tooltip: { ...TOOLTIP, trigger: "axis", confine: true },
    xAxis: {
      type: "category",
      data: phases.map((phase) => PHASE_LABELS[phase] ?? phase),
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: { ...AXIS_LABEL, rotate: 20 },
    },
    yAxis: {
      type: "value",
      minInterval: 1,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      {
        name: "Ascent / pad",
        type: "bar",
        itemStyle: { color: SKY },
        data: phases.map((phase) => finiteCount(expendable.filter((event) => event.flight_phase === phase).length)),
      },
      {
        name: "Landing / recovery",
        type: "bar",
        itemStyle: { color: AMBER },
        data: phases.map((phase) => finiteCount(reusable.filter((event) => event.flight_phase === phase).length)),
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
      const value = typeof point === "number" ? point : point && typeof point === "object" && "value" in point ? (point as { value: unknown }).value : point;
      if (typeof value === "number" && !Number.isFinite(value)) return true;
    }
  }
  return false;
}
