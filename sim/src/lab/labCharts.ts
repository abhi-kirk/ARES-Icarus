import type { EChartsOption } from "echarts";
import type {
  CrsFlight,
  FalconFlight,
  HeatFaultId,
  LandingFilter,
  SurvivalRun,
  TouchKind,
} from "./types";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const GRID = "#1f2933";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";
const SOFT = "#5eead4";
const HARD = "#f07178";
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

function speedGaps(flight: CrsFlight): [number, number][] {
  const spans = flight.gaps_s?.booster?.speed ?? [];
  return spans
    .filter((span) => Number.isFinite(span[0]) && Number.isFinite(span[1]))
    .map((span) => [span[0], span[1]]);
}

function boosterWindow(flight: CrsFlight): { min: number; max: number } {
  const times = flight.series
    .filter((row) => row.booster_alt_m !== null || row.booster_speed_mps !== null)
    .map((row) => row.t_s);
  const min = times.length ? Math.max(0, Math.min(...times)) : 0;
  const touch = Number.isFinite(flight.booster_touchdown_t_s) ? flight.booster_touchdown_t_s : 450;
  const max = Math.ceil(touch + 8);
  return { min, max: Math.max(max, min + 1) };
}

function gapAreas(flight: CrsFlight): [{ xAxis: number; itemStyle: { color: string } }, { xAxis: number }][] {
  return speedGaps(flight).map(([start, end]) => [
    { xAxis: start, itemStyle: { color: "rgba(226, 164, 58, 0.12)" } },
    { xAxis: end },
  ]);
}

function crsLineOption(
  flight: CrsFlight,
  kind: "alt" | "speed",
): EChartsOption {
  const window = boosterWindow(flight);
  const color = kind === "alt" ? SKY : AMBER;
  const unit = kind === "alt" ? "km" : "m/s";
  const name = kind === "alt" ? "Altitude" : "Speed";
  const data = flight.series
    .filter((row) => row.t_s >= window.min && row.t_s <= window.max)
    .map((row) => {
      const value = kind === "alt" ? row.booster_alt_m : row.booster_speed_mps;
      if (value === null || !Number.isFinite(value)) return [row.t_s, null];
      return [row.t_s, kind === "alt" ? value / 1000 : value];
    });

  return {
    backgroundColor: "transparent",
    animation: false,
    grid: { left: 52, right: 16, top: 18, bottom: 28 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      axisPointer: { type: "line", lineStyle: { color: "#d5e4ec", width: 1 } },
      formatter: (params) => {
        const rows = Array.isArray(params) ? params : [params];
        const first = rows[0];
        const raw = first && "value" in first ? first.value : undefined;
        const t = Array.isArray(raw) ? Number(raw[0]) : 0;
        const value = Array.isArray(raw) ? raw[1] : undefined;
        if (value === null || value === undefined || !Number.isFinite(Number(value))) {
          return `T+ ${t.toFixed(0)} s<br/>${name} gap`;
        }
        const shown = kind === "alt" ? Number(value).toFixed(1) : Number(value).toFixed(0);
        return `T+ ${t.toFixed(0)} s<br/>${name}  ${shown} ${unit}`;
      },
    },
    xAxis: {
      type: "value",
      min: window.min,
      max: window.max,
      name: "t (s)",
      nameLocation: "middle",
      nameGap: 18,
      nameTextStyle: AXIS_LABEL,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      name: unit,
      nameTextStyle: AXIS_LABEL,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      {
        name,
        type: "line",
        showSymbol: false,
        connectNulls: false,
        data,
        color,
        lineStyle: { color, width: 2 },
        markArea: {
          silent: true,
          data: gapAreas(flight),
        },
      },
    ],
  };
}

export function crsAltitudeOption(flight: CrsFlight): EChartsOption {
  return crsLineOption(flight, "alt");
}

export function crsSpeedOption(flight: CrsFlight): EChartsOption {
  return crsLineOption(flight, "speed");
}

function landingColor(kind: string): string {
  if (kind === "ASDS") return SKY;
  if (kind === "RTLS") return AMBER;
  return OTHER;
}

export function falconCloudOption(flights: FalconFlight[], filter: LandingFilter): EChartsOption {
  const visible = flights.filter((flight) => {
    if (flight.booster_touchdown_t_s === null || flight.booster_max_alt_m === null) return false;
    if (filter === "all") return true;
    return flight.landing_type === filter;
  });

  const groups = ["ASDS", "RTLS", "other"] as const;
  const series = groups
    .map((group) => {
      const rows = visible.filter((flight) =>
        group === "other" ? flight.landing_type !== "ASDS" && flight.landing_type !== "RTLS" : flight.landing_type === group,
      );
      return {
        name: group === "other" ? "Other" : group,
        type: "scatter" as const,
        symbolSize: 8,
        itemStyle: { color: landingColor(group === "other" ? "other" : group), opacity: 0.82 },
        data: rows.map((flight) => ({
          value: [flight.booster_touchdown_t_s, (flight.booster_max_alt_m as number) / 1000],
          flight,
        })),
      };
    })
    .filter((item) => item.data.length > 0);

  const xs = visible.map((flight) => flight.booster_touchdown_t_s as number);
  const ys = visible.map((flight) => (flight.booster_max_alt_m as number) / 1000);
  const xMin = xs.length ? Math.floor((Math.min(...xs) - 10) / 20) * 20 : undefined;
  const xMax = xs.length ? Math.ceil((Math.max(...xs) + 10) / 20) * 20 : undefined;
  const yMin = ys.length ? Math.floor((Math.min(...ys) - 8) / 20) * 20 : undefined;
  const yMax = ys.length ? Math.ceil((Math.max(...ys) + 8) / 20) * 20 : undefined;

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
    grid: { left: 52, right: 18, top: 28, bottom: 40 },
    tooltip: {
      ...TOOLTIP,
      trigger: "item",
      confine: true,
      formatter: (params) => {
        const item = Array.isArray(params) ? params[0] : params;
        const data = item && "data" in item ? (item.data as { flight?: FalconFlight }) : undefined;
        const flight = data?.flight;
        if (!flight) return "";
        const cov =
          flight.cov_booster_speed_pct === null || flight.cov_booster_speed_pct === undefined
            ? "n/a"
            : `${flight.cov_booster_speed_pct.toFixed(1)}%`;
        return [
          flight.flight_id,
          `booster  ${flight.booster_serial ?? "n/a"}`,
          `site  ${flight.landing_site ?? "n/a"}`,
          `outcome  ${flight.landing_outcome ?? "n/a"}`,
          `speed coverage  ${cov}`,
        ].join("<br/>");
      },
    },
    xAxis: {
      type: "value",
      min: xMin,
      max: xMax,
      name: "touchdown t (s)",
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
      min: yMin,
      max: yMax,
      name: "max alt (km)",
      nameTextStyle: AXIS_LABEL,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series,
  };
}

const TOUCH_CODE: Record<TouchKind, number> = {
  soft: 0,
  place: 1,
  hard: 2,
  air: 3,
};

export function survivalHeatmapOption(
  runs: SurvivalRun[],
  fault: HeatFaultId,
  controller: SurvivalRun["controller"],
  controllerLabel: string,
): EChartsOption {
  const slice = runs.filter((run) => run.fault_type === fault && run.controller === controller);
  const times = [...new Set(slice.map((run) => run.fault_time))].sort((a, b) => a - b);
  const severities = [...new Set(slice.map((run) => run.fault_severity))].sort((a, b) => a - b);
  const data = slice.map((run) => ({
    value: [times.indexOf(run.fault_time), severities.indexOf(run.fault_severity), TOUCH_CODE[run.touch] ?? 2],
    touch: run.touch,
    end_vz: run.end_vz,
    miss_m: run.miss_m,
    fault_time: run.fault_time,
    fault_severity: run.fault_severity,
  }));

  return {
    backgroundColor: "transparent",
    animation: false,
    title: {
      text: controllerLabel,
      left: 8,
      top: 0,
      textStyle: { color: INK, fontFamily: "Barlow, sans-serif", fontSize: 13, fontWeight: 500 },
    },
    grid: { left: 48, right: 12, top: 28, bottom: 32 },
    tooltip: {
      ...TOOLTIP,
      trigger: "item",
      confine: true,
      formatter: (params) => {
        const item = Array.isArray(params) ? params[0] : params;
        const data =
          item && "data" in item
            ? (item.data as {
                touch?: string;
                end_vz?: number;
                miss_m?: number;
                fault_time?: number;
                fault_severity?: number;
              })
            : undefined;
        if (!data || data.end_vz === undefined || data.miss_m === undefined) return "";
        return [
          `${controllerLabel}  ${data.touch ?? ""}`,
          `fault t  ${data.fault_time} s`,
          `severity  ${data.fault_severity}`,
          `end vz  ${data.end_vz.toFixed(2)} m/s`,
          `miss  ${data.miss_m.toFixed(2)} m`,
        ].join("<br/>");
      },
    },
    xAxis: {
      type: "category",
      data: times.map((time) => String(time)),
      name: "fault t (s)",
      nameLocation: "middle",
      nameGap: 20,
      nameTextStyle: AXIS_LABEL,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitArea: { show: false },
    },
    yAxis: {
      type: "category",
      data: severities.map((severity) => String(severity)),
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitArea: { show: false },
    },
    visualMap: {
      show: false,
      type: "piecewise",
      pieces: [
        { min: 0, max: 0, color: SOFT },
        { min: 1, max: 1, color: AMBER },
        { min: 2, max: 3, color: HARD },
      ],
    },
    series: [
      {
        type: "heatmap",
        data,
        itemStyle: { borderColor: "#090b0e", borderWidth: 2 },
        emphasis: { itemStyle: { borderColor: INK, borderWidth: 1 } },
      },
    ],
  };
}
