import type { EChartsOption } from "echarts";
import {
  CONTROLLERS,
  FAULTS,
  type CrsFlight,
  type ControllerId,
  type FalconFlight,
  type FaultId,
  type FleetFlight,
  type HeatFaultId,
  type LandingFilter,
  type OverlayFlight,
  type StarshipStage,
  type StarshipWindow,
  type SurvivalRun,
  type TouchKind,
} from "./types";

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
  hideOverlap: true,
};

function roundedAxisMax(value: number): number {
  if (!Number.isFinite(value) || value <= 0) return 10;
  const step = value >= 400 ? 50 : value >= 80 ? 20 : 10;
  return Math.ceil(value / step) * step;
}

const TOOLTIP = {
  backgroundColor: PANEL,
  borderColor: HAIRLINE,
  textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
};

const FAULT_HARD = "#8f3a42";
const FAULT_MIXED = "#8a5a1e";
const FAULT_SOFT = "#1f6b64";
const FAULT_INK = "#f5f5f5";

const FAULT_AXIS = {
  color: "#c5d0d8",
  fontFamily: "Fragment Mono, monospace",
  fontSize: 12,
};

const FAULT_TOOLTIP = {
  backgroundColor: "rgba(18, 21, 26, 0.98)",
  borderColor: "rgba(180, 206, 216, 0.45)",
  borderWidth: 1,
  padding: [10, 12],
  extraCssText: "border-radius: 8px; box-shadow: 0 12px 28px rgba(0, 0, 0, 0.38);",
  textStyle: { color: FAULT_INK, fontFamily: "Barlow, sans-serif", fontSize: 13 },
};

function escapeHtml(value: string): string {
  return value
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;");
}

function touchLabel(touch: string | undefined): string {
  if (touch === "soft") return "Soft landing";
  if (touch === "place") return "Place";
  if (touch === "hard") return "Hard landing";
  if (touch === "air") return "Still airborne";
  return touch ?? "";
}

function faultTip(title: string, rows: [string, string][], hint?: string): string {
  const body = rows
    .map(
      ([label, value]) =>
        `<div class="fm-tip-row"><span>${escapeHtml(label)}</span><strong>${escapeHtml(value)}</strong></div>`,
    )
    .join("");
  const foot = hint ? `<p class="fm-tip-hint">${escapeHtml(hint)}</p>` : "";
  return `<div class="fm-tip"><p class="fm-tip-title">${escapeHtml(title)}</p>${body}${foot}</div>`;
}

function chartDatum<T>(params: unknown): T | null {
  const item = Array.isArray(params) ? params[0] : params;
  if (!item || typeof item !== "object" || !("data" in item)) return null;
  return (item as { data: T }).data;
}

function labelOf(items: { id: string; label: string }[], id: string): string {
  return items.find((item) => item.id === id)?.label ?? id;
}

const FAULT_AXIS_RICH = {
  fontFamily: "Fragment Mono, monospace",
  fontSize: 12,
  padding: [3, 6] as [number, number],
};

const LOAD_MISS_MAX = 250;
const LOAD_VZ_MAX = 110;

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
  const max = roundedAxisMax(touch + 8);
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
    grid: { left: 52, right: 36, top: 18, bottom: 32 },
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

const OVERLAY_COLORS = [SKY, AMBER, SOFT, OTHER];

function overlayWindow(flights: OverlayFlight[]): { min: number; max: number } {
  const times: number[] = [];
  let touch = 0;
  for (const item of flights) {
    for (const row of item.flight.series) {
      if (row.booster_alt_m !== null || row.booster_speed_mps !== null) times.push(row.t_s);
    }
    if (item.flight.booster_touchdown_t_s !== null && Number.isFinite(item.flight.booster_touchdown_t_s)) {
      touch = Math.max(touch, item.flight.booster_touchdown_t_s);
    }
  }
  const min = times.length ? Math.max(0, Math.min(...times)) : 0;
  const raw = (touch || (times.length ? Math.max(...times) : 450)) + 8;
  const max = roundedAxisMax(raw);
  return { min, max: Math.max(max, min + 1) };
}

function overlayGaps(flights: OverlayFlight[]): [{ xAxis: number; itemStyle: { color: string } }, { xAxis: number }][] {
  const bands: [{ xAxis: number; itemStyle: { color: string } }, { xAxis: number }][] = [];
  for (const item of flights) {
    const spans = item.flight.gaps_s?.booster?.speed ?? [];
    for (const span of spans) {
      if (Number.isFinite(span[0]) && Number.isFinite(span[1])) {
        bands.push([{ xAxis: span[0], itemStyle: { color: "rgba(226, 164, 58, 0.10)" } }, { xAxis: span[1] }]);
      }
    }
  }
  return bands;
}

function overlayLineData(flight: FleetFlight, kind: "alt" | "speed", window: { min: number; max: number }) {
  return flight.series
    .filter((row) => row.t_s >= window.min && row.t_s <= window.max)
    .map((row) => {
      const value = kind === "alt" ? row.booster_alt_m : row.booster_speed_mps;
      if (value === null || !Number.isFinite(value)) return [row.t_s, null];
      return [row.t_s, kind === "alt" ? value / 1000 : value];
    });
}

function glitchPoints(item: OverlayFlight, kind: "alt" | "speed", window: { min: number; max: number }) {
  const field = kind === "alt" ? "alt" : "speed";
  const glitches = (item.flight.ocr_glitches ?? []).filter(
    (glitch) => glitch.field === field && (glitch.stream === "booster" || glitch.stream === "stack"),
  );
  const points: [number, number][] = [];
  for (const glitch of glitches) {
    if (glitch.t_s < window.min || glitch.t_s > window.max) continue;
    const nearest = item.flight.series.reduce<(typeof item.flight.series)[0] | null>((best, row) => {
      if (!best) return row;
      return Math.abs(row.t_s - glitch.t_s) < Math.abs(best.t_s - glitch.t_s) ? row : best;
    }, null);
    if (!nearest) continue;
    const value = kind === "alt" ? nearest.booster_alt_m : nearest.booster_speed_mps;
    if (value === null || !Number.isFinite(value)) continue;
    points.push([nearest.t_s, kind === "alt" ? value / 1000 : value]);
  }
  return points;
}

function overlayOption(flights: OverlayFlight[], kind: "alt" | "speed"): EChartsOption {
  const window = overlayWindow(flights);
  const unit = kind === "alt" ? "km" : "m/s";
  const series: Record<string, unknown>[] = flights.map((item, index) => {
    const color = OVERLAY_COLORS[index % OVERLAY_COLORS.length];
    return {
      name: item.label,
      type: "line",
      showSymbol: false,
      connectNulls: false,
      data: overlayLineData(item.flight, kind, window),
      color,
      lineStyle: { color, width: 2 },
      markArea:
        index === 0
          ? {
              silent: true,
              data: overlayGaps(flights),
            }
          : undefined,
    };
  });
  flights.forEach((item, index) => {
    const color = OVERLAY_COLORS[index % OVERLAY_COLORS.length];
    const points = glitchPoints(item, kind, window);
    if (points.length === 0) return;
    series.push({
      name: `${item.label} OCR`,
      type: "scatter",
      symbol: "diamond",
      symbolSize: 11,
      data: points,
      itemStyle: {
        color: "transparent",
        borderColor: color,
        borderWidth: 2,
      },
      tooltip: { show: true },
    });
  });

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      type: "scroll",
      bottom: 0,
      left: "center",
      width: "94%",
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 52, right: 24, top: 22, bottom: 54 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      axisPointer: { type: "line", lineStyle: { color: "#d5e4ec", width: 1 } },
      formatter: (params) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const firstVal = rows[0]?.value;
        const t = Array.isArray(firstVal) ? Number(firstVal[0]) : 0;
        const lines = [`T+ ${t.toFixed(0)} s`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? row.value[1] : row.value;
          const marker = row.marker ?? "";
          const name = escapeHtml(String(row.seriesName ?? ""));
          if (val === null || val === undefined || !Number.isFinite(Number(val))) {
            lines.push(`${marker}${name}: gap`);
          } else {
            const shown = kind === "alt" ? Number(val).toFixed(1) : Number(val).toFixed(0);
            lines.push(`${marker}${name}: ${shown} ${unit}`);
          }
        }
        return lines.join("<br/>");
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
    series,
  };
}

export function isaDensityKgM3(altM: number): number {
  if (!Number.isFinite(altM)) return 0;
  const h = Math.max(0, altM);
  if (h > 180_000) return 0;
  // US Standard Atmosphere 1976 piecewise geopotential layers (0–86 km) + exponential tail
  const g0 = 9.80665;
  const R = 287.05287;
  const layers: Array<[number, number, number, number]> = [
    [0, 288.15, 1.225, -0.0065],
    [11_000, 216.65, 0.363918, 0],
    [20_000, 216.65, 0.088035, 0.001],
    [32_000, 228.65, 0.013225, 0.0028],
    [47_000, 270.65, 0.0014275, 0],
    [51_000, 270.65, 0.0008616, -0.0028],
    [71_000, 214.65, 0.0000642, -0.002],
  ];
  if (h >= 86_000) {
    const rho86 = 6.958e-6;
    return rho86 * Math.exp(-(h - 86_000) / 5_800);
  }
  let idx = 0;
  for (let i = layers.length - 1; i >= 0; i -= 1) {
    if (h >= layers[i][0]) {
      idx = i;
      break;
    }
  }
  const [hb, Tb, rhob, L] = layers[idx];
  const dh = h - hb;
  if (L === 0) {
    return rhob * Math.exp((-g0 * dh) / (R * Tb));
  }
  const T = Tb + L * dh;
  return rhob * (T / Tb) ** (-g0 / (R * L) - 1);
}

export function formatMissionTime(seconds: number | null | undefined): string {
  if (seconds === null || seconds === undefined || !Number.isFinite(seconds)) return "—";
  const abs = Math.abs(seconds);
  const sign = seconds < 0 ? "-" : "+";
  if (abs < 3600) return `T${sign}${abs.toFixed(1)} s`;
  const totalSec = Math.round(abs);
  const hrs = Math.floor(totalSec / 3600);
  const mins = Math.floor((totalSec % 3600) / 60);
  const secs = totalSec % 60;
  return `T${sign}${hrs}h ${String(mins).padStart(2, "0")}m ${String(secs).padStart(2, "0")}s`;
}

export function overlayAltitudeOption(flights: OverlayFlight[]): EChartsOption {
  return overlayOption(flights, "alt");
}

export function overlaySpeedOption(flights: OverlayFlight[]): EChartsOption {
  return overlayOption(flights, "speed");
}

export function overlayDynamicPressureOption(flights: OverlayFlight[]): EChartsOption {
  const window = overlayWindow(flights);
  const series = flights.map((item, index) => {
    const color = OVERLAY_COLORS[index % OVERLAY_COLORS.length];
    const data: Array<[number, number | null]> = item.flight.series
      .filter((row) => row.t_s >= window.min && row.t_s <= window.max)
      .map((row) => {
        if (
          row.booster_alt_m === null ||
          row.booster_speed_mps === null ||
          !Number.isFinite(row.booster_alt_m) ||
          !Number.isFinite(row.booster_speed_mps)
        ) {
          return [row.t_s, null];
        }
        const rho = isaDensityKgM3(row.booster_alt_m);
        const qKpa = (0.5 * rho * row.booster_speed_mps * row.booster_speed_mps) / 1000;
        if (!Number.isFinite(qKpa) || qKpa > 350) return [row.t_s, null];
        return [row.t_s, Number(qKpa.toFixed(2))];
      });
    return {
      name: item.label,
      type: "line" as const,
      showSymbol: false,
      connectNulls: false,
      data,
      color,
      lineStyle: { color, width: 2 },
      markArea: index === 0 ? { silent: true, data: overlayGaps(flights) } : undefined,
    };
  });

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      type: "scroll",
      bottom: 0,
      left: "center",
      width: "94%",
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 56, right: 24, top: 22, bottom: 54 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      axisPointer: { type: "line", lineStyle: { color: "#d5e4ec", width: 1 } },
      formatter: (params) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const firstVal = rows[0]?.value;
        const t = Array.isArray(firstVal) ? Number(firstVal[0]) : 0;
        const lines = [`T+ ${t.toFixed(0)} s`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? row.value[1] : row.value;
          const name = escapeHtml(String(row.seriesName ?? ""));
          if (val === null || val === undefined || !Number.isFinite(Number(val))) {
            lines.push(`${row.marker ?? ""}${name}: gap`);
          } else {
            lines.push(`${row.marker ?? ""}${name}: ${Number(val).toFixed(1)} kPa`);
          }
        }
        return lines.join("<br/>");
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
      name: "q (kPa)",
      min: 0,
      nameTextStyle: AXIS_LABEL,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series,
  };
}

export function overlayAxialAccelOption(flights: OverlayFlight[]): EChartsOption {
  const window = overlayWindow(flights);
  const g0 = 9.80665;
  const series = flights.map((item, index) => {
    const color = OVERLAY_COLORS[index % OVERLAY_COLORS.length];
    const rows = item.flight.series.filter((row) => row.t_s >= window.min && row.t_s <= window.max);
    const data: Array<[number, number | null]> = rows.map((row, i) => {
      const prev = i > 0 ? rows[i - 1] : null;
      const next = i < rows.length - 1 ? rows[i + 1] : null;
      const vPrev = prev?.booster_speed_mps;
      const vNext = next?.booster_speed_mps;
      const vCur = row.booster_speed_mps;
      let dvdt: number | null = null;
      if (
        prev &&
        next &&
        vPrev !== null &&
        vPrev !== undefined &&
        vNext !== null &&
        vNext !== undefined &&
        Number.isFinite(vPrev) &&
        Number.isFinite(vNext)
      ) {
        const dt = next.t_s - prev.t_s;
        if (dt >= 0.5 && dt <= 4.5) dvdt = (vNext - vPrev) / dt;
      } else if (
        prev &&
        vPrev !== null &&
        vPrev !== undefined &&
        vCur !== null &&
        vCur !== undefined &&
        Number.isFinite(vPrev) &&
        Number.isFinite(vCur)
      ) {
        const dt = row.t_s - prev.t_s;
        if (dt >= 0.5 && dt <= 2.5) dvdt = (vCur - vPrev) / dt;
      }
      if (dvdt === null || !Number.isFinite(dvdt)) return [row.t_s, null];
      const accelG = dvdt / g0;
      if (Math.abs(accelG) > 14) return [row.t_s, null];
      return [row.t_s, Number(accelG.toFixed(2))];
    });
    return {
      name: item.label,
      type: "line" as const,
      showSymbol: false,
      connectNulls: false,
      data,
      color,
      lineStyle: { color, width: 2 },
      markArea: index === 0 ? { silent: true, data: overlayGaps(flights) } : undefined,
    };
  });

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      type: "scroll",
      bottom: 0,
      left: "center",
      width: "94%",
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 56, right: 24, top: 22, bottom: 54 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      axisPointer: { type: "line", lineStyle: { color: "#d5e4ec", width: 1 } },
      formatter: (params) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const firstVal = rows[0]?.value;
        const t = Array.isArray(firstVal) ? Number(firstVal[0]) : 0;
        const lines = [`T+ ${t.toFixed(0)} s`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? row.value[1] : row.value;
          const name = escapeHtml(String(row.seriesName ?? ""));
          if (val === null || val === undefined || !Number.isFinite(Number(val))) {
            lines.push(`${row.marker ?? ""}${name}: gap`);
          } else {
            const num = Number(val);
            lines.push(`${row.marker ?? ""}${name}: ${num >= 0 ? "+" : ""}${num.toFixed(2)} g`);
          }
        }
        return lines.join("<br/>");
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
      name: "dv/dt (g)",
      nameTextStyle: AXIS_LABEL,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series,
  };
}

export function overlayAltSpeedEnvelopeOption(flights: OverlayFlight[]): EChartsOption {
  let maxSpeed = 2400;
  let maxAltKm = 120;
  for (const item of flights) {
    for (const row of item.flight.series) {
      if (row.booster_speed_mps !== null && Number.isFinite(row.booster_speed_mps)) {
        maxSpeed = Math.max(maxSpeed, Math.min(3500, row.booster_speed_mps));
      }
      if (row.booster_alt_m !== null && Number.isFinite(row.booster_alt_m)) {
        maxAltKm = Math.max(maxAltKm, Math.min(260, row.booster_alt_m / 1000));
      }
    }
  }
  const xMax = roundedAxisMax(maxSpeed + 100);
  const yMax = roundedAxisMax(maxAltKm + 10);

  const isoQLevels = [20, 40, 80, 120];
  const isoSeries: Record<string, unknown>[] = isoQLevels.map((qKpa) => {
    const pts: Array<[number, number]> = [];
    for (let hKm = 0; hKm <= Math.min(yMax, 50); hKm += 1) {
      const rho = isaDensityKgM3(hKm * 1000);
      if (rho <= 1e-8) break;
      const v = Math.sqrt((2 * qKpa * 1000) / rho);
      if (v > xMax) break;
      pts.push([Number(v.toFixed(1)), hKm]);
    }
    return {
      name: `q = ${qKpa} kPa`,
      type: "line",
      showSymbol: false,
      silent: true,
      data: pts,
      lineStyle: { color: "rgba(148, 163, 184, 0.35)", width: 1, type: "dashed" },
      endLabel: {
        show: pts.length > 2,
        formatter: `${qKpa} kPa`,
        color: MUTED,
        fontFamily: "Fragment Mono, monospace",
        fontSize: 9,
      },
      tooltip: { show: false },
    };
  });

  const flightSeries: Record<string, unknown>[] = flights.map((item, index) => {
    const color = OVERLAY_COLORS[index % OVERLAY_COLORS.length];
    const data: Array<[number, number] | [null, null]> = [];
    for (const row of item.flight.series) {
      if (
        row.booster_alt_m === null ||
        row.booster_speed_mps === null ||
        !Number.isFinite(row.booster_alt_m) ||
        !Number.isFinite(row.booster_speed_mps)
      ) {
        data.push([null, null]);
      } else {
        data.push([Number(row.booster_speed_mps.toFixed(1)), Number((row.booster_alt_m / 1000).toFixed(2))]);
      }
    }
    return {
      name: item.label,
      type: "line",
      showSymbol: false,
      connectNulls: false,
      data,
      color,
      lineStyle: { color, width: 2 },
    };
  });

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      type: "scroll",
      bottom: 0,
      left: "center",
      width: "94%",
      data: flights.map((f) => f.label),
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 56, right: 44, top: 22, bottom: 54 },
    tooltip: {
      ...TOOLTIP,
      trigger: "item",
      confine: true,
      formatter: (params) => {
        const item = params as { marker?: string; seriesName?: string; value?: unknown };
        const val = item.value;
        if (!Array.isArray(val) || val.length < 2) return "";
        const v = Number(val[0]);
        const hKm = Number(val[1]);
        if (!Number.isFinite(v) || !Number.isFinite(hKm)) return "";
        const qKpa = (0.5 * isaDensityKgM3(hKm * 1000) * v * v) / 1000;
        return [
          `${item.marker ?? ""}${escapeHtml(String(item.seriesName ?? ""))}`,
          `Speed: ${v.toFixed(0)} m/s`,
          `Altitude: ${hKm.toFixed(1)} km`,
          `Dynamic pressure q: ${qKpa.toFixed(1)} kPa`,
        ].join("<br/>");
      },
    },
    xAxis: {
      type: "value",
      min: 0,
      max: xMax,
      name: "Speed (m/s)",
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
      min: 0,
      max: yMax,
      name: "Alt (km)",
      nameTextStyle: AXIS_LABEL,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [...isoSeries, ...flightSeries],
  };
}

function finiteOrNull(value: number | null | undefined): number | null {
  if (value === null || value === undefined || !Number.isFinite(value)) return null;
  return value;
}

export function ascentValue(flight: FleetFlight, row: FleetFlight["series"][0], kind: "alt" | "speed"): number | null {
  const stack = finiteOrNull(kind === "alt" ? row.stack_alt_m : row.stack_speed_mps);
  const upper = finiteOrNull(
    kind === "alt" ? (row.upper_alt_m ?? row.ship_alt_m) : (row.upper_speed_mps ?? row.ship_speed_mps),
  );
  const booster = finiteOrNull(kind === "alt" ? row.booster_alt_m : row.booster_speed_mps);
  if (stack !== null) return stack;
  if (flight.vehicle === "newshepard") {
    if (booster !== null) return booster;
    return upper;
  }
  if (flight.vehicle === "starship") {
    if (upper !== null) return upper;
    return booster;
  }
  if (upper !== null) return upper;
  return booster;
}

function firstPassSeries(flight: FleetFlight): FleetFlight["series"] {
  const rows = flight.series;
  for (let i = 1; i < rows.length; i += 1) {
    if (rows[i].t_s - rows[i - 1].t_s > 1000) return rows.slice(0, i);
  }
  return rows;
}

export function ascentPeakTimeS(flight: FleetFlight): number | null {
  let peakAlt: number | null = null;
  let peakT: number | null = null;
  for (const row of firstPassSeries(flight)) {
    const alt = ascentValue(flight, row, "alt");
    if (alt === null) continue;
    if (peakAlt === null || alt >= peakAlt) {
      peakAlt = alt;
      peakT = row.t_s;
    }
  }
  return peakT;
}

function vehicleOverlayWindow(flights: OverlayFlight[]): { min: number; max: number } {
  const times: number[] = [];
  for (const item of flights) {
    const peakT = ascentPeakTimeS(item.flight);
    for (const row of firstPassSeries(item.flight)) {
      if (peakT !== null && row.t_s > peakT) continue;
      if (ascentValue(item.flight, row, "alt") !== null || ascentValue(item.flight, row, "speed") !== null) {
        times.push(row.t_s);
      }
    }
  }
  const min = times.length ? Math.max(0, Math.min(...times)) : 0;
  const raw = (times.length ? Math.max(...times) : 450) + 8;
  const max = roundedAxisMax(raw);
  return { min, max: Math.max(max, min + 1) };
}

function vehicleOverlayLineData(flight: FleetFlight, kind: "alt" | "speed", window: { min: number; max: number }) {
  const peakT = ascentPeakTimeS(flight);
  return firstPassSeries(flight)
    .filter((row) => row.t_s >= window.min && row.t_s <= window.max && (peakT === null || row.t_s <= peakT))
    .map((row) => {
      const value = ascentValue(flight, row, kind);
      if (value === null) return [row.t_s, null];
      return [row.t_s, kind === "alt" ? value / 1000 : value];
    });
}

function vehicleOverlayOption(flights: OverlayFlight[], kind: "alt" | "speed"): EChartsOption {
  const window = vehicleOverlayWindow(flights);
  const unit = kind === "alt" ? "km" : "m/s";
  const series = flights.map((item, index) => {
    const color = OVERLAY_COLORS[index % OVERLAY_COLORS.length];
    return {
      name: item.label,
      type: "line" as const,
      showSymbol: false,
      connectNulls: false,
      data: vehicleOverlayLineData(item.flight, kind, window),
      color,
      lineStyle: { color, width: 2 },
    };
  });

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      type: "scroll",
      bottom: 0,
      left: "center",
      width: "92%",
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 56, right: 28, top: 18, bottom: 52 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      axisPointer: { type: "line", lineStyle: { color: "#d5e4ec", width: 1 } },
      formatter: (params) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const firstVal = rows[0]?.value;
        const t = Array.isArray(firstVal) ? Number(firstVal[0]) : 0;
        const lines = [`T+ ${t.toFixed(0)} s`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? row.value[1] : row.value;
          const marker = row.marker ?? "";
          const name = escapeHtml(String(row.seriesName ?? ""));
          if (val === null || val === undefined || !Number.isFinite(Number(val))) {
            lines.push(`${marker}${name}: gap`);
          } else {
            const shown = kind === "alt" ? Number(val).toFixed(1) : Number(val).toFixed(0);
            lines.push(`${marker}${name}: ${shown} ${unit}`);
          }
        }
        return lines.join("<br/>");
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
    series,
  };
}

export function vehicleOverlayAltitudeOption(flights: OverlayFlight[]): EChartsOption {
  return vehicleOverlayOption(flights, "alt");
}

export function vehicleOverlaySpeedOption(flights: OverlayFlight[]): EChartsOption {
  return vehicleOverlayOption(flights, "speed");
}

export function peakAscent(flight: FleetFlight): { alt_m: number | null; speed_mps: number | null } {
  let alt: number | null = null;
  let speed: number | null = null;
  const peakT = ascentPeakTimeS(flight);
  for (const row of firstPassSeries(flight)) {
    if (peakT !== null && row.t_s > peakT) continue;
    const nextAlt = ascentValue(flight, row, "alt");
    const nextSpeed = ascentValue(flight, row, "speed");
    if (nextAlt !== null) alt = alt === null ? nextAlt : Math.max(alt, nextAlt);
    if (nextSpeed !== null) speed = speed === null ? nextSpeed : Math.max(speed, nextSpeed);
  }
  return { alt_m: alt, speed_mps: speed };
}

export function trackDurationS(flight: FleetFlight): number | null {
  if (flight.t_end_s !== null && flight.t_end_s !== undefined && Number.isFinite(flight.t_end_s)) {
    return flight.t_end_s;
  }
  const times = flight.series.map((row) => row.t_s).filter((value) => Number.isFinite(value));
  if (times.length === 0) return null;
  return Math.max(...times);
}

function starshipValue(row: FleetFlight["series"][0], stage: StarshipStage, kind: "alt" | "speed") {
  if (stage === "ship") return kind === "alt" ? (row.ship_alt_m ?? null) : (row.ship_speed_mps ?? null);
  return kind === "alt" ? row.booster_alt_m : row.booster_speed_mps;
}

function starshipGaps(flight: FleetFlight, stage: StarshipStage, kind: "alt" | "speed") {
  const block = stage === "ship" ? flight.gaps_s?.ship ?? flight.gaps_s?.upper : flight.gaps_s?.booster;
  const spans = kind === "alt" ? (block?.alt ?? []) : (block?.speed ?? []);
  return spans
    .filter((span) => Number.isFinite(span[0]) && Number.isFinite(span[1]))
    .map((span) => [{ xAxis: span[0], itemStyle: { color: "rgba(226, 164, 58, 0.12)" } }, { xAxis: span[1] }]);
}

function starshipWindow(flight: FleetFlight, stage: StarshipStage, window: StarshipWindow): { min: number; max: number } {
  if (window) return window;
  const times = flight.series
    .filter((row) => {
      const alt = starshipValue(row, stage, "alt");
      const speed = starshipValue(row, stage, "speed");
      return (alt !== null && Number.isFinite(alt)) || (speed !== null && Number.isFinite(speed));
    })
    .map((row) => row.t_s);
  const min = times.length ? Math.max(0, Math.min(...times)) : 0;
  const end = flight.t_end_s && Number.isFinite(flight.t_end_s) ? flight.t_end_s : times.length ? Math.max(...times) : 450;
  const raw = Math.min(end, times.length ? Math.max(...times) : end) + 8;
  const max = roundedAxisMax(raw);
  return { min, max: Math.max(max, min + 1) };
}

function starshipOption(
  flight: FleetFlight,
  stage: StarshipStage,
  kind: "alt" | "speed",
  window: StarshipWindow = null,
): EChartsOption {
  const range = starshipWindow(flight, stage, window);
  const color = kind === "alt" ? SKY : AMBER;
  const unit = kind === "alt" ? "km" : "m/s";
  const name = `${stage === "ship" ? "Ship" : "Booster"} ${kind === "alt" ? "altitude" : "speed"}`;
  const data = flight.series
    .filter((row) => row.t_s >= range.min && row.t_s <= range.max)
    .map((row) => {
      const value = starshipValue(row, stage, kind);
      if (value === null || !Number.isFinite(value)) return [row.t_s, null];
      return [row.t_s, kind === "alt" ? value / 1000 : value];
    });
  const glitches = (flight.ocr_glitches ?? []).filter((glitch) => {
    if (glitch.field !== (kind === "alt" ? "alt" : "speed")) return false;
    if (stage === "ship") return glitch.stream === "ship";
    return glitch.stream === "booster" || glitch.stream === "stack";
  });
  const diamonds: [number, number][] = [];
  for (const glitch of glitches) {
    if (glitch.t_s < range.min || glitch.t_s > range.max) continue;
    const nearest = flight.series.reduce<(typeof flight.series)[0] | null>((best, row) => {
      if (!best) return row;
      return Math.abs(row.t_s - glitch.t_s) < Math.abs(best.t_s - glitch.t_s) ? row : best;
    }, null);
    if (!nearest) continue;
    const value = starshipValue(nearest, stage, kind);
    if (value === null || !Number.isFinite(value)) continue;
    diamonds.push([nearest.t_s, kind === "alt" ? value / 1000 : value]);
  }

  const markLine =
    flight.cutoff_t_s && Number.isFinite(flight.cutoff_t_s)
      ? {
          silent: true,
          symbol: "none",
          label: { formatter: `T+${flight.cutoff_t_s.toFixed(1)} s cutoff`, color: AMBER, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
          lineStyle: { color: AMBER, type: "dashed" as const },
          data: [{ xAxis: flight.cutoff_t_s }],
        }
      : undefined;

  const series: Record<string, unknown>[] = [
    {
      name,
      type: "line",
      showSymbol: false,
      connectNulls: false,
      data,
      color,
      lineStyle: { color, width: 2 },
      markArea: { silent: true, data: starshipGaps(flight, stage, kind) },
      markLine,
    },
  ];
  if (diamonds.length > 0) {
    series.push({
      name: "OCR glitch",
      type: "scatter",
      symbol: "diamond",
      symbolSize: 11,
      data: diamonds,
      itemStyle: { color: "transparent", borderColor: AMBER, borderWidth: 2 },
    });
  }

  return {
    backgroundColor: "transparent",
    animation: false,
    grid: { left: 52, right: 36, top: 18, bottom: 32 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      axisPointer: { type: "line", lineStyle: { color: "#d5e4ec", width: 1 } },
      formatter: (params) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const firstVal = rows[0]?.value;
        const t = Array.isArray(firstVal) ? Number(firstVal[0]) : 0;
        const lines = [`T+ ${t.toFixed(0)} s`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? row.value[1] : row.value;
          const marker = row.marker ?? "";
          const name = escapeHtml(String(row.seriesName ?? ""));
          if (val === null || val === undefined || !Number.isFinite(Number(val))) {
            lines.push(`${marker}${name}: gap`);
          } else {
            const shown = kind === "alt" ? Number(val).toFixed(1) : Number(val).toFixed(0);
            lines.push(`${marker}${name}: ${shown} ${unit}`);
          }
        }
        return lines.join("<br/>");
      },
    },
    xAxis: {
      type: "value",
      min: range.min,
      max: range.max,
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
    series,
  };
}

export function starshipAltitudeOption(
  flight: FleetFlight,
  stage: StarshipStage,
  window: StarshipWindow = null,
): EChartsOption {
  return starshipOption(flight, stage, "alt", window);
}

export function starshipSpeedOption(
  flight: FleetFlight,
  stage: StarshipStage,
  window: StarshipWindow = null,
): EChartsOption {
  return starshipOption(flight, stage, "speed", window);
}

export function starshipOverlayOption(
  flights: OverlayFlight[],
  stage: StarshipStage,
  kind: "alt" | "speed",
): EChartsOption {
  const unit = kind === "alt" ? "km" : "m/s";
  const times: number[] = [];
  for (const item of flights) {
    for (const row of firstPassSeries(item.flight)) {
      const v = starshipValue(row, stage, kind);
      if (v !== null && Number.isFinite(v)) times.push(row.t_s);
    }
  }
  const min = times.length ? Math.max(0, Math.min(...times)) : 0;
  const max = Math.max(roundedAxisMax((times.length ? Math.max(...times) : 450) + 8), min + 1);

  const series = flights.map((item, index) => {
    const color = OVERLAY_COLORS[index % OVERLAY_COLORS.length];
    const data = firstPassSeries(item.flight)
      .filter((row) => row.t_s >= min && row.t_s <= max)
      .map((row) => {
        const val = starshipValue(row, stage, kind);
        if (val === null || !Number.isFinite(val)) return [row.t_s, null];
        return [row.t_s, kind === "alt" ? val / 1000 : val];
      });
    return {
      name: item.label,
      type: "line" as const,
      showSymbol: false,
      connectNulls: false,
      data,
      color,
      lineStyle: { color, width: 2 },
    };
  });

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: {
      type: "scroll",
      bottom: 0,
      left: "center",
      width: "94%",
      textStyle: { color: MUTED, fontFamily: "Barlow, sans-serif", fontSize: 12 },
      itemWidth: 10,
      itemHeight: 10,
      pageIconColor: SKY,
      pageTextStyle: { color: MUTED },
    },
    grid: { left: 54, right: 24, top: 20, bottom: 54 },
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      axisPointer: { type: "line", lineStyle: { color: "#d5e4ec", width: 1 } },
      formatter: (params) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const firstVal = rows[0]?.value;
        const t = Array.isArray(firstVal) ? Number(firstVal[0]) : 0;
        const lines = [`T+ ${t.toFixed(0)} s`];
        for (const row of rows) {
          const val = Array.isArray(row.value) ? row.value[1] : row.value;
          const name = escapeHtml(String(row.seriesName ?? ""));
          if (val === null || val === undefined || !Number.isFinite(Number(val))) {
            lines.push(`${row.marker ?? ""}${name}: gap`);
          } else {
            const shown = kind === "alt" ? Number(val).toFixed(1) : Number(val).toFixed(0);
            lines.push(`${row.marker ?? ""}${name}: ${shown} ${unit}`);
          }
        }
        return lines.join("<br/>");
      },
    },
    xAxis: {
      type: "value",
      min,
      max,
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
    series,
  };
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
        cursor: "pointer",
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
    grid: { left: 52, right: 36, top: 28, bottom: 44 },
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

const CONTROLLER_COLOR: Record<ControllerId, string> = {
  pid: SKY,
  mpc: AMBER,
  scvx: SOFT,
};

function median(values: number[]): number | null {
  if (values.length === 0) return null;
  const sorted = [...values].sort((a, b) => a - b);
  const mid = Math.floor(sorted.length / 2);
  if (sorted.length % 2 === 1) return sorted[mid];
  return (sorted[mid - 1] + sorted[mid]) / 2;
}

function sliceOf(runs: SurvivalRun[], controller: ControllerId, fault: FaultId): SurvivalRun[] {
  return runs.filter((run) => run.controller === controller && run.fault_type === fault);
}

export type SurvivalCell = {
  controller: ControllerId;
  fault: FaultId;
  soft: number;
  n: number;
  rate: number;
  miss: number | null;
  vz: number | null;
  maxQ: number | null;
  maxQa: number | null;
  maxG: number | null;
  travel: number | null;
};

export function survivalCells(runs: SurvivalRun[]): SurvivalCell[] {
  const cells: SurvivalCell[] = [];
  for (const fault of FAULTS) {
    for (const controller of CONTROLLERS) {
      const slice = sliceOf(runs, controller.id, fault.id);
      const soft = slice.filter((run) => run.touch === "soft").length;
      cells.push({
        controller: controller.id,
        fault: fault.id,
        soft,
        n: slice.length,
        rate: slice.length ? soft / slice.length : 0,
        miss: median(slice.map((run) => run.miss_m)),
        vz: median(slice.map((run) => run.end_vz)),
        maxQ: slice.length ? Math.max(...slice.map((run) => run.max_q_pa)) : null,
        maxQa: slice.length ? Math.max(...slice.map((run) => run.max_q_alpha)) : null,
        maxG: slice.length ? Math.max(...slice.map((run) => run.max_g_lateral)) : null,
        travel: slice.length ? slice.reduce((sum, run) => sum + run.gimbal_travel_rad, 0) : null,
      });
    }
  }
  return cells;
}

function fmt(value: number | null, digits: number, unit: string): string {
  if (value === null || !Number.isFinite(value)) return "n/a";
  return `${value.toFixed(digits)} ${unit}`;
}

export function survivalMatrixOption(runs: SurvivalRun[], selectedFault: HeatFaultId): EChartsOption {
  const cells = survivalCells(runs);
  const data = cells.map((cell) => ({
    value: [
      CONTROLLERS.findIndex((item) => item.id === cell.controller),
      FAULTS.findIndex((item) => item.id === cell.fault),
      cell.rate,
    ],
    ...cell,
    itemStyle: {
      borderColor: "#090b0e",
      borderWidth: 3,
    },
  }));

  return {
    backgroundColor: "transparent",
    animation: false,
    grid: { left: 118, right: 18, top: 32, bottom: 34 },
    tooltip: {
      ...FAULT_TOOLTIP,
      trigger: "item",
      confine: true,
      formatter: (params) => {
        const cell = chartDatum<SurvivalCell>(params);
        if (!cell || cell.n === 0) return "";
        const hint =
          cell.fault === "none"
            ? "The nominal hop has no fault envelope."
            : "Click the row to open this fault below.";
        return faultTip(
          `${labelOf(CONTROLLERS, cell.controller)} · ${labelOf(FAULTS, cell.fault)}`,
          [
            ["Soft landings", `${cell.soft} of ${cell.n}`],
            ["Median miss", fmt(cell.miss, 2, "m")],
            ["Median end vz", fmt(cell.vz, 2, "m/s")],
            ["Max q", fmt(cell.maxQ, 0, "Pa")],
            ["Max q·α", fmt(cell.maxQa, 0, "Pa·rad")],
            ["Max lateral G", fmt(cell.maxG, 2, "g")],
            ["Gimbal travel", fmt(cell.travel, 2, "rad")],
          ],
          hint,
        );
      },
    },
    xAxis: {
      type: "category",
      data: CONTROLLERS.map((item) => item.label),
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: { ...FAULT_AXIS, fontSize: 13 },
      splitArea: { show: false },
    },
    yAxis: {
      type: "category",
      data: FAULTS.map((item) => item.label),
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: {
        ...FAULT_AXIS,
        formatter: (label: string) => {
          const fault = FAULTS.find((item) => item.label === label);
          return fault?.id === selectedFault ? `{open|${label}}` : `{idle|${label}}`;
        },
        rich: {
          idle: {
            ...FAULT_AXIS_RICH,
            color: "#c5d0d8",
          },
          open: {
            ...FAULT_AXIS_RICH,
            color: "#5cb8e4",
            backgroundColor: "rgba(92, 184, 228, 0.14)",
            borderRadius: 4,
          },
        },
      },
      splitArea: { show: false },
    },
    visualMap: {
      show: false,
      type: "continuous",
      min: 0,
      max: 1,
      dimension: 2,
      inRange: { color: [FAULT_HARD, FAULT_MIXED, FAULT_SOFT] },
    },
    series: [
      {
        type: "heatmap",
        data,
        label: {
          show: true,
          color: FAULT_INK,
          fontFamily: "Fragment Mono, monospace",
          fontSize: 13,
          formatter: (params) => {
            const cell = params.data as SurvivalCell;
            return cell.n ? `${cell.soft}/${cell.n}` : "n/a";
          },
        },
        emphasis: { itemStyle: { borderColor: "#090b0e", borderWidth: 3 } },
      },
    ],
  };
}

export function faultLoadOption(runs: SurvivalRun[], fault: HeatFaultId): EChartsOption {
  const series = CONTROLLERS.map((controller) => {
    const slice = sliceOf(runs, controller.id, fault);
    return {
      name: controller.label,
      type: "scatter" as const,
      symbolSize: 11,
      itemStyle: { color: CONTROLLER_COLOR[controller.id] },
      data: slice.map((run) => ({
        value: [run.miss_m, Math.abs(run.end_vz)],
        controller: run.controller,
        fault_time: run.fault_time,
        fault_severity: run.fault_severity,
        touch: run.touch,
        miss_m: run.miss_m,
        end_vz: run.end_vz,
        max_q_alpha: run.max_q_alpha,
        max_g_lateral: run.max_g_lateral,
        gimbal_travel_rad: run.gimbal_travel_rad,
      })),
    };
  });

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
    grid: { left: 62, right: 18, top: 42, bottom: 44 },
    tooltip: {
      ...FAULT_TOOLTIP,
      trigger: "item",
      confine: true,
      formatter: (params) => {
        const data = chartDatum<{
          controller?: string;
          touch?: string;
          fault_time?: number;
          fault_severity?: number;
          miss_m?: number;
          end_vz?: number;
          max_q_alpha?: number;
          max_g_lateral?: number;
          gimbal_travel_rad?: number;
        }>(params);
        if (!data || data.miss_m === undefined || data.end_vz === undefined) return "";
        return faultTip(
          `${labelOf(CONTROLLERS, data.controller ?? "")} · ${touchLabel(data.touch)}`,
          [
            ["Fault time", `${data.fault_time} s`],
            ["Severity", String(data.fault_severity ?? "")],
            ["Miss", `${data.miss_m.toFixed(2)} m`],
            ["End vz", `${data.end_vz.toFixed(2)} m/s`],
            ["Max q·α", `${(data.max_q_alpha ?? 0).toFixed(0)} Pa·rad`],
            ["Max lateral G", `${(data.max_g_lateral ?? 0).toFixed(2)} g`],
            ["Gimbal travel", `${(data.gimbal_travel_rad ?? 0).toFixed(2)} rad`],
          ],
          "Click to fly this case in the Simulator.",
        );
      },
    },
    xAxis: {
      type: "value",
      min: 0,
      max: LOAD_MISS_MAX,
      name: "miss (m)",
      nameLocation: "middle",
      nameGap: 26,
      nameTextStyle: FAULT_AXIS,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: FAULT_AXIS,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      min: 0,
      max: LOAD_VZ_MAX,
      name: "|vz| (m/s)",
      nameGap: 34,
      nameTextStyle: FAULT_AXIS,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: FAULT_AXIS,
      splitLine: { lineStyle: { color: GRID } },
    },
    series,
  };
}

export function survivalHeatmapOption(
  runs: SurvivalRun[],
  fault: HeatFaultId,
  controller: SurvivalRun["controller"],
  controllerLabel: string,
): EChartsOption {
  const slice = sliceOf(runs, controller, fault);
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
      textStyle: { color: FAULT_INK, fontFamily: "Barlow, sans-serif", fontSize: 14, fontWeight: 500 },
    },
    grid: { left: 54, right: 12, top: 32, bottom: 40 },
    tooltip: {
      ...FAULT_TOOLTIP,
      trigger: "item",
      confine: true,
      formatter: (params) => {
        const data = chartDatum<{
          touch?: string;
          end_vz?: number;
          miss_m?: number;
          fault_time?: number;
          fault_severity?: number;
        }>(params);
        if (!data || data.end_vz === undefined || data.miss_m === undefined) return "";
        return faultTip(
          `${controllerLabel} · ${touchLabel(data.touch)}`,
          [
            ["Fault time", `${data.fault_time} s`],
            ["Severity", String(data.fault_severity ?? "")],
            ["End vz", `${data.end_vz.toFixed(2)} m/s`],
            ["Miss", `${data.miss_m.toFixed(2)} m`],
          ],
          "Click to fly this case in the Simulator.",
        );
      },
    },
    xAxis: {
      type: "category",
      data: times.map((time) => String(time)),
      name: "fault t (s)",
      nameLocation: "middle",
      nameGap: 24,
      nameTextStyle: FAULT_AXIS,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: FAULT_AXIS,
      splitArea: { show: false },
    },
    yAxis: {
      type: "category",
      data: severities.map((severity) => String(severity)),
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: FAULT_AXIS,
      splitArea: { show: false },
    },
    visualMap: {
      show: false,
      type: "piecewise",
      pieces: [
        { min: 0, max: 0, color: FAULT_SOFT },
        { min: 1, max: 1, color: FAULT_MIXED },
        { min: 2, max: 3, color: FAULT_HARD },
      ],
    },
    series: [
      {
        type: "heatmap",
        data,
        itemStyle: { borderColor: "#090b0e", borderWidth: 2 },
        emphasis: { itemStyle: { borderColor: FAULT_INK, borderWidth: 1 } },
      },
    ],
  };
}
