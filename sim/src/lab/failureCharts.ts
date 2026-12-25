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

function formatStackedTooltip(params: unknown, unit = "events"): string {
  const rows = (Array.isArray(params) ? params : [params]) as Array<{
    axisValueLabel?: string;
    marker?: string;
    seriesName?: string;
    value?: unknown;
  }>;
  const header = rows[0]?.axisValueLabel ?? "";
  let total = 0;
  const lines: string[] = [];
  for (const row of rows) {
    const raw =
      row.value && typeof row.value === "object" && "value" in row.value
        ? Number((row.value as { value: unknown }).value)
        : Number(row.value);
    if (!Number.isFinite(raw)) continue;
    total += raw;
    if (raw > 0) {
      lines.push(`${row.marker ?? ""}${row.seriesName ?? ""}: ${Math.round(raw).toLocaleString("en-US")}`);
    }
  }
  const summary =
    rows.length > 1
      ? `${header} · ${Math.round(total).toLocaleString("en-US")} ${unit}`
      : header;
  return [summary, ...lines].join("<br/>");
}

export function failuresByDecadeOption(
  events: FailureAtlasEvent[],
  activeDecade: number | null = null,
): EChartsOption {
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
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      axisPointer: { type: "shadow" },
      confine: true,
      formatter: (params: unknown) => formatStackedTooltip(params, "losses"),
    },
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
      cursor: "pointer",
      itemStyle: { color: regime.color },
      data: decades.map((decade) => ({
        value: finiteCount(
          events.filter((event) => event.decade === decade && event.atlas_regime === regime.id).length,
        ),
        decade,
        itemStyle:
          activeDecade !== null && decade !== activeDecade
            ? { color: regime.color, opacity: 0.3 }
            : { color: regime.color, opacity: 1 },
      })),
    })),
  };
}

export function failuresBySubsystemOption(
  events: FailureAtlasEvent[],
  activeSubsystem: string | null = null,
): EChartsOption {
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
    grid: { left: 136, right: 20, top: 18, bottom: 32 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      axisPointer: { type: "shadow" },
      confine: true,
      formatter: (params: unknown) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          axisValueLabel?: string;
          marker?: string;
          value?: unknown;
        }>;
        const row = rows[0];
        if (!row) return "";
        const raw =
          row.value && typeof row.value === "object" && "value" in row.value
            ? Number((row.value as { value: unknown }).value)
            : Number(row.value);
        return `${row.marker ?? ""}${row.axisValueLabel ?? ""}: ${Math.round(raw).toLocaleString("en-US")} losses`;
      },
    },
    xAxis: {
      type: "value",
      minInterval: 1,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: { ...AXIS_LABEL, hideOverlap: true },
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "category",
      inverse: true,
      data: keys.map((key) => SUBSYSTEM_LABELS[key] ?? key),
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
    },
    series: [
      {
        name: "Failures",
        type: "bar",
        cursor: "pointer",
        itemStyle: { color: SKY },
        data: keys.map((key) => ({
          value: finiteCount(counts.get(key) ?? 0),
          subsystem: key,
          itemStyle:
            activeSubsystem && activeSubsystem !== "all" && key !== activeSubsystem
              ? { color: SKY, opacity: 0.32 }
              : { color: SKY, opacity: 1 },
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
      type: "scroll",
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 48, right: 16, top: 18, bottom: 76 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      axisPointer: { type: "shadow" },
      confine: true,
      formatter: (params: unknown) => formatStackedTooltip(params, "losses"),
    },
    xAxis: {
      type: "category",
      data: phases.map((phase) => PHASE_LABELS[phase] ?? phase),
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: { ...AXIS_LABEL, rotate: 24, interval: 0 },
    },
    yAxis: {
      type: "value",
      minInterval: 1,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: { ...AXIS_LABEL, hideOverlap: true },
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
