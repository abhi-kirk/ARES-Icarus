import type { EChartsOption } from "echarts";
import type { CampaignResult, ParetoPoint, PolicyId, PolicyMetrics } from "./reuseSim";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const TEAL = "#5eead4";
const CORAL = "#d46a6a";
const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const GRID = "#1f2933";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";

const AXIS_LABEL = {
  color: MUTED,
  fontFamily: "Fragment Mono, monospace",
  fontSize: 11,
};

const TOOLTIP = {
  backgroundColor: PANEL,
  borderColor: HAIRLINE,
  textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
};

export const POLICY_LABEL: Record<PolicyId, string> = {
  run_to_failure: "Run to failure",
  fixed_interval: "Fixed interval",
  residual_gate: "Residual gate",
};

const POLICY_COLOR: Record<PolicyId, string> = {
  run_to_failure: CORAL,
  fixed_interval: SKY,
  residual_gate: TEAL,
};

const POLICY_ORDER: PolicyId[] = ["run_to_failure", "fixed_interval", "residual_gate"];

function finite(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

export function reuseSurvivalOption(campaign: CampaignResult): EChartsOption {
  const flights = campaign.policies.run_to_failure.survival.map((_, index) => index + 1);
  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      top: 2,
      right: 8,
      textStyle: { color: "#c5d0d8", fontFamily: "Fragment Mono, monospace", fontSize: 12 },
      itemWidth: 11,
      itemHeight: 11,
    },
    grid: { left: 52, right: 18, top: 36, bottom: 40 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      formatter: (params) => {
        const rows = Array.isArray(params) ? params : [params];
        const first = rows[0];
        const raw = first && "value" in first ? first.value : undefined;
        const flight = Array.isArray(raw) ? Number(raw[0]) : 0;
        const lines = [`Flight ${flight}`];
        for (const row of rows) {
          const value = row && "value" in row && Array.isArray(row.value) ? Number(row.value[1]) : 0;
          const name = row && "seriesName" in row ? String(row.seriesName) : "";
          lines.push(`${name}  ${(finite(value) * 100).toFixed(1)}%`);
        }
        return lines.join("<br/>");
      },
    },
    xAxis: {
      type: "value",
      min: 1,
      max: Math.max(1, flights.length),
      interval: 1,
      name: "flight",
      nameLocation: "middle",
      nameGap: 24,
      nameTextStyle: AXIS_LABEL,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      min: 0,
      max: 1,
      name: "R(flight)",
      nameTextStyle: AXIS_LABEL,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: {
        ...AXIS_LABEL,
        formatter: (value: number) => `${Math.round(value * 100)}%`,
      },
      splitLine: { lineStyle: { color: GRID } },
    },
    series: POLICY_ORDER.map((policy) => ({
      name: POLICY_LABEL[policy],
      type: "line" as const,
      showSymbol: false,
      color: POLICY_COLOR[policy],
      lineStyle: { color: POLICY_COLOR[policy], width: 2 },
      data: campaign.policies[policy].survival.map((value, index) => [index + 1, finite(value)]),
      markLine:
        policy === "run_to_failure"
          ? {
              silent: true,
              symbol: "none",
              label: {
                formatter: "90% / B10",
                color: AMBER,
                fontFamily: "Fragment Mono, monospace",
                fontSize: 11,
              },
              lineStyle: { color: AMBER, type: "dashed" as const, width: 1 },
              data: [{ yAxis: 0.9 }],
            }
          : undefined,
    })),
  };
}

export function reuseFailureModeOption(campaign: CampaignResult): EChartsOption {
  const modes = [
    { key: "tvc" as const, label: "TVC wear" },
    { key: "structure" as const, label: "Structure fatigue" },
    { key: "shock" as const, label: "Shock / unrecovered fault" },
  ];
  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      top: 2,
      right: 8,
      textStyle: { color: "#c5d0d8", fontFamily: "Fragment Mono, monospace", fontSize: 12 },
      itemWidth: 11,
      itemHeight: 11,
    },
    grid: { left: 52, right: 18, top: 36, bottom: 48 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
    },
    xAxis: {
      type: "category",
      data: modes.map((mode) => mode.label),
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: { ...AXIS_LABEL, interval: 0 },
      splitLine: { show: false },
    },
    yAxis: {
      type: "value",
      min: 0,
      name: "LOV count",
      nameTextStyle: AXIS_LABEL,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: POLICY_ORDER.map((policy) => ({
      name: POLICY_LABEL[policy],
      type: "bar" as const,
      color: POLICY_COLOR[policy],
      barMaxWidth: 28,
      data: modes.map((mode) => finite(campaign.policies[policy].failures[mode.key])),
    })),
  };
}

function paretoSeries(points: ParetoPoint[], kind: ParetoPoint["kind"], name: string, color: string) {
  const slice = points.filter((point) => point.kind === kind);
  return {
    name,
    type: "scatter" as const,
    color,
    symbolSize: 10,
    itemStyle: { color },
    data: slice.map((point) => ({
      kind: point.kind,
      tick: point.label,
      k: point.k,
      sensitivity: point.sensitivity,
      lovPer100Flights: point.lovPer100Flights,
      costPerFlight: point.costPerFlight,
      active: point.active,
      value: [finite(point.lovPer100Flights), finite(point.costPerFlight)],
      symbolSize: point.active ? 16 : 10,
      itemStyle: {
        color,
        borderColor: point.active ? "#f5f5f5" : color,
        borderWidth: point.active ? 2 : 0,
      },
    })),
  };
}

export function reuseParetoOption(campaign: CampaignResult): EChartsOption {
  const current: { policy: PolicyId; metrics: PolicyMetrics }[] = POLICY_ORDER.map((policy) => ({
    policy,
    metrics: campaign.policies[policy],
  }));
  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      top: 2,
      right: 8,
      textStyle: { color: "#c5d0d8", fontFamily: "Fragment Mono, monospace", fontSize: 12 },
      itemWidth: 11,
      itemHeight: 11,
    },
    grid: { left: 58, right: 18, top: 36, bottom: 44 },
    tooltip: {
      ...TOOLTIP,
      trigger: "item",
      confine: true,
      formatter: (params) => {
        const item = Array.isArray(params) ? params[0] : params;
        const data = item && "data" in item ? (item.data as ParetoPoint & { policy?: string; tick?: string }) : null;
        if (!data) return "";
        const title = data.tick ?? data.label ?? data.policy ?? "";
        return [
          title,
          `LOV / 100  ${finite(data.lovPer100Flights).toFixed(2)}`,
          `Cost / flight  ${finite(data.costPerFlight).toFixed(2)}`,
        ].join("<br/>");
      },
    },
    xAxis: {
      type: "value",
      min: 0,
      name: "LOV / 100 flights",
      nameLocation: "middle",
      nameGap: 26,
      nameTextStyle: AXIS_LABEL,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      min: 0,
      name: "cost / flight",
      nameTextStyle: AXIS_LABEL,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      paretoSeries(campaign.pareto, "fixed", "Fixed K sweep", SKY),
      paretoSeries(campaign.pareto, "residual", "Residual-gate sweep", TEAL),
      {
        name: "Active policies",
        type: "scatter" as const,
        symbol: "diamond",
        symbolSize: 14,
        data: current.map(({ policy, metrics }) => ({
          tick: POLICY_LABEL[policy],
          policy: POLICY_LABEL[policy],
          lovPer100Flights: metrics.lovPer100Flights,
          costPerFlight: metrics.costPerFlight,
          value: [finite(metrics.lovPer100Flights), finite(metrics.costPerFlight)],
          itemStyle: { color: POLICY_COLOR[policy] },
        })),
      },
    ],
  };
}

export function optionLooksValid(option: EChartsOption): boolean {
  if (!option || typeof option !== "object") return false;
  if (!Array.isArray(option.series) || option.series.length === 0) return false;
  const walk = (value: unknown): boolean => {
    if (typeof value === "number") return Number.isFinite(value);
    if (Array.isArray(value)) return value.every(walk);
    if (value && typeof value === "object") return Object.values(value).every(walk);
    return true;
  };
  return walk(option.series);
}
