import type { EChartsOption } from "echarts";
import type { Sample } from "./samples.ts";

/** Same trace colors as STAGE_DATA_COLORS, kept here so Node tests can load this file. */
const STAGE_DATA_COLORS = ["#5cb8e4", "#e2a43a", "#5eead4", "#a78bfa", "#f472b6", "#cbd5e1"] as const;

const GRID = "#1c2a32";
const MUTED = "#7f97a3";
const FAULT = "#e2a43a";
const NIS_ALT_GATE = 3.84;
const NIS_POS_GATE = 7.81;

export type FlightSignal =
  | "height"
  | "altKm"
  | "rate"
  | "speed"
  | "range"
  | "fuel"
  | "thrust"
  | "side"
  | "gimbal"
  | "heat"
  | "qPa"
  | "qAlpha"
  | "gAxial"
  | "gLateral"
  | "gimbalTravel"
  | "resAz"
  | "resAx"
  | "nisAlt"
  | "nisPos"
  | "estAttErrDeg";

export const FLIGHT_SIGNALS: { id: FlightSignal; label: string; unit: string }[] = [
  { id: "height", label: "Altitude", unit: "m" },
  { id: "altKm", label: "Altitude", unit: "km" },
  { id: "rate", label: "Velocity", unit: "m/s" },
  { id: "speed", label: "Speed", unit: "m/s" },
  { id: "range", label: "Range", unit: "m" },
  { id: "fuel", label: "Fuel", unit: "kg" },
  { id: "thrust", label: "Thrust", unit: "kN" },
  { id: "side", label: "Side", unit: "kN" },
  { id: "gimbal", label: "Gimbal", unit: "°" },
  { id: "heat", label: "Heat rate", unit: "" },
  { id: "qPa", label: "Dyn pressure", unit: "Pa" },
  { id: "qAlpha", label: "Aero bending q·α", unit: "Pa·rad" },
  { id: "gAxial", label: "Axial load", unit: "g" },
  { id: "gLateral", label: "Lateral load", unit: "g" },
  { id: "gimbalTravel", label: "Gimbal travel", unit: "rad" },
  { id: "resAz", label: "Thrust residual az", unit: "m/s²" },
  { id: "resAx", label: "Lateral residual ax", unit: "m/s²" },
  { id: "nisAlt", label: "Altimeter NIS", unit: "" },
  { id: "nisPos", label: "Position NIS", unit: "" },
  { id: "estAttErrDeg", label: "Attitude err", unit: "°" },
];

export type TraceBands = {
  floorKn: number;
  ceilingKn: number;
  gimbalDeg: number;
};

export type TraceOverlay = {
  name: string;
  samples: Sample[];
};

export type TraceMarks = {
  faultTime?: number;
  faultType?: string;
  overlays?: TraceOverlay[];
};

const GIMBAL_COLOR = "#7dd3fc";
const OVERLAY_COLORS = ["#8aa0ab", "#c5d0d6", "#7f97a3"];

export function signalSpec(id: FlightSignal): { label: string; unit: string; color: string } {
  const index = FLIGHT_SIGNALS.findIndex((item) => item.id === id);
  const spec = FLIGHT_SIGNALS[index] ?? FLIGHT_SIGNALS[0];
  const color = id === "gimbal" ? GIMBAL_COLOR : (STAGE_DATA_COLORS[index % STAGE_DATA_COLORS.length] ?? STAGE_DATA_COLORS[0]);
  return { label: spec.label, unit: spec.unit, color };
}

function sampleValue(sample: Sample, id: FlightSignal): number {
  if (id === "height") return sample.z;
  if (id === "altKm") return sample.z / 1000;
  if (id === "rate") return sample.vz;
  if (id === "speed") return Math.hypot(sample.vx, Math.hypot(sample.vy, sample.vz));
  if (id === "range") return Math.hypot(sample.x - sample.padX, sample.y - sample.padY);
  if (id === "fuel") return sample.fuel;
  if (id === "thrust") return Math.hypot(sample.fx, sample.fy, sample.fz) / 1000;
  if (id === "gimbal") return Math.hypot(sample.gimbalX, sample.gimbalY) * (180 / Math.PI);
  if (id === "heat") {
    const speed = Math.hypot(sample.vx, Math.hypot(sample.vy, sample.vz));
    const rho = sample.rho ?? 0;
    return Math.sqrt(Math.max(rho, 0)) * speed * speed * speed;
  }
  if (id === "qPa") return sample.qPa ?? 0;
  if (id === "qAlpha") return sample.qAlpha ?? 0;
  if (id === "gAxial") return sample.gAxial ?? 0;
  if (id === "gLateral") return sample.gLateral ?? 0;
  if (id === "gimbalTravel") return sample.gimbalTravel ?? 0;
  if (id === "resAz") return sample.resAz ?? 0;
  if (id === "resAx") return sample.resAx ?? 0;
  if (id === "nisAlt") return sample.nisAlt ?? 0;
  if (id === "nisPos") return sample.nisPos ?? 0;
  if (id === "estAttErrDeg") return sample.estAttErrDeg ?? 0;
  return Math.hypot(sample.fx, sample.fy) / 1000;
}

function formatReading(id: FlightSignal, value: number): string {
  if (id === "heat") return value.toExponential(2);
  if (id === "thrust" || id === "side" || id === "gimbal" || id === "gimbalTravel") return value.toFixed(2);
  if (id === "fuel" || id === "speed") return value.toFixed(0);
  if (id === "altKm") return value.toFixed(1);
  if (id === "qPa" || id === "qAlpha") return value.toFixed(0);
  if (id === "gAxial" || id === "gLateral" || id === "resAz" || id === "resAx" || id === "nisAlt" || id === "nisPos" || id === "estAttErrDeg") {
    return value.toFixed(2);
  }
  return value.toFixed(1);
}

function readingOf(name: string, value: number): string {
  if (name === "Plan") return `${value.toFixed(1)} m`;
  const found = FLIGHT_SIGNALS.find((item) => item.label === name || name.endsWith(` ${item.label}`));
  if (!found) return value.toFixed(1);
  const unit = found.unit ? ` ${found.unit}` : "";
  return `${formatReading(found.id, value)}${unit}`;
}

function dropoutAreas(samples: Sample[]): [{ xAxis: number }, { xAxis: number }][] {
  const areas: [{ xAxis: number }, { xAxis: number }][] = [];
  let start: number | null = null;
  for (let i = 0; i < samples.length; i += 1) {
    const dropped = samples[i].altDropped === true;
    if (dropped && start === null) start = samples[i].t;
    const last = i === samples.length - 1;
    if (start !== null && (!dropped || last)) {
      const end = dropped && last ? samples[i].t : samples[Math.max(0, i - 1)].t;
      areas.push([{ xAxis: start }, { xAxis: end }]);
      start = null;
    }
  }
  return areas;
}

// One plot can carry several signals when they share a unit. Altitude and range
// are both meters. A single id keeps the old one-trace plot.
export function flightTrace(
  samples: Sample[],
  time: number,
  id: FlightSignal | FlightSignal[],
  bands?: TraceBands,
  timeLabels = true,
  log = false,
  marks?: TraceMarks,
): EChartsOption {
  const ids = Array.isArray(id) ? id : [id];
  const shown = samples.filter((sample) => sample.t <= time + 1e-6);
  const primary = signalSpec(ids[0] ?? "height");
  const label = { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 };

  let yMin: number | undefined;
  let yMax: number | undefined;
  const guides: { y: number; name: string }[] = [];
  if (ids.length === 1 && ids[0] === "thrust" && bands) {
    let peak = 0;
    for (const sample of shown) peak = Math.max(peak, sampleValue(sample, "thrust"));
    yMin = 0;
    yMax = Math.ceil(Math.max(peak, bands.ceilingKn, 1) / 5) * 5;
    if (bands.floorKn > 0.05) guides.push({ y: bands.floorKn, name: "floor" });
    if (bands.ceilingKn > bands.floorKn + 0.05) guides.push({ y: bands.ceilingKn, name: "ceiling" });
  }
  if (ids.length === 1 && ids[0] === "gimbal" && bands) {
    let peak = 0;
    for (const sample of shown) peak = Math.max(peak, sampleValue(sample, "gimbal"));
    yMin = 0;
    yMax = Math.ceil(Math.max(peak, bands.gimbalDeg, 1) / 5) * 5;
    if (bands.gimbalDeg > 0.5) guides.push({ y: bands.gimbalDeg, name: "max" });
  }
  if (ids.length === 1 && ids[0] === "nisAlt") guides.push({ y: NIS_ALT_GATE, name: "χ² 3.84" });
  if (ids.length === 1 && ids[0] === "nisPos") guides.push({ y: NIS_POS_GATE, name: "χ² 7.81" });

  const faultOn = Boolean(marks?.faultType && marks.faultType !== "none" && (marks.faultTime ?? 0) > 0);
  const dropAreas = ids.length === 1 && (ids[0] === "nisAlt" || ids[0] === "resAz" || ids[0] === "resAx")
    ? dropoutAreas(shown)
    : [];
  const overlays = marks?.overlays ?? [];
  const overlayEnd = overlays.reduce((best, overlay) => {
    const last = overlay.samples[overlay.samples.length - 1];
    return last ? Math.max(best, last.t) : best;
  }, 0);
  const end = Math.max(samples.length > 0 ? samples[samples.length - 1].t : 1, overlayEnd);
  const xStep = end > 200 ? 60 : 10;
  const xMax = Math.max(xStep, Math.ceil(end / xStep) * xStep);
  const faultVisible = faultOn && shown.length > 0 && (marks?.faultTime ?? 0) <= xMax;
  const topPad = faultVisible || guides.length > 0 ? 26 : 12;

  const series: EChartsOption["series"] = ids.map((item, index) => {
    const spec = signalSpec(item);
    const data = shown.map((sample) => {
      const value = sampleValue(sample, item);
      return [sample.t, log ? Math.max(value, 0.05) : value];
    });
    const guideLines =
      index === 0
        ? guides.map((guide) => ({
            yAxis: guide.y,
            lineStyle: { color: "#c5d0d6", width: 1, type: "dashed" as const },
            label: {
              show: true,
              formatter: guide.name,
              color: MUTED,
              fontFamily: "Fragment Mono, monospace",
              fontSize: 10,
              position: "insideStartTop" as const,
              rotate: 0,
              padding: [2, 4],
            },
          }))
        : [];
    const faultLine =
      index === 0 && faultVisible
        ? [
            {
              xAxis: marks?.faultTime,
              lineStyle: { color: FAULT, width: 1, type: "dashed" as const },
              label: {
                show: true,
                formatter: "fault",
                color: FAULT,
                fontFamily: "Fragment Mono, monospace",
                fontSize: 10,
                position: "insideEndTop" as const,
                rotate: 0,
                padding: [4, 6],
              },
            },
          ]
        : [];
    return {
      name: spec.label,
      type: "line" as const,
      showSymbol: false,
      data,
      color: spec.color,
      lineStyle: { color: spec.color, width: 2 },
      areaStyle:
        index === 0 && ids.length === 1 && shown.length > 0
          ? {
              color: {
                type: "linear" as const,
                x: 0,
                y: 0,
                x2: 0,
                y2: 1,
                colorStops: [
                  { offset: 0, color: `${spec.color}33` },
                  { offset: 1, color: `${spec.color}00` },
                ],
              },
            }
          : undefined,
      markArea:
        index === 0 && dropAreas.length > 0
          ? {
              silent: true,
              itemStyle: { color: "rgba(226, 164, 58, 0.12)" },
              data: dropAreas,
            }
          : undefined,
      markLine:
        index === 0
          ? {
              silent: true,
              symbol: "none",
              data: [
                {
                  xAxis: time,
                  lineStyle: { color: "#d5e4ec", width: 1, opacity: 0.7 },
                  label: { show: false },
                },
                ...guideLines,
                ...faultLine,
              ],
            }
          : undefined,
    };
  });

  if (ids.includes("height")) {
    const planData = shown
      .filter((sample) => typeof sample.planZ === "number")
      .map((sample) => [sample.t, sample.planZ as number]);
    if (planData.length > 1) {
      series.push({
        name: "Plan",
        type: "line",
        showSymbol: false,
        data: planData,
        color: "#f2c14e",
        lineStyle: { color: "#f2c14e", width: 1.5, type: "dashed" },
      });
    }
  }

  if (ids.length === 1 && overlays.length > 0) {
    overlays.forEach((overlay, overlayIndex) => {
      const spec = signalSpec(ids[0]);
      const color = OVERLAY_COLORS[overlayIndex % OVERLAY_COLORS.length];
      const data = overlay.samples
        .filter((sample) => sample.t <= time + 1e-6)
        .map((sample) => [sample.t, sampleValue(sample, ids[0])]);
      if (data.length === 0) return;
      series.push({
        name: `${overlay.name} ${spec.label}`,
        type: "line",
        showSymbol: false,
        data,
        color,
        lineStyle: { color, width: 1.4, type: "dashed" },
      });
    });
  }

  const several = series.length > 1;

  return {
    backgroundColor: "transparent",
    animation: false,
    legend: { show: false },
    grid: { left: 48, right: 18, top: topPad, bottom: timeLabels ? 22 : 8 },
    tooltip: {
      trigger: "axis",
      confine: true,
      backgroundColor: "#12181e",
      borderColor: "rgba(180, 206, 216, 0.4)",
      textStyle: { color: "#e7eef2", fontFamily: "Fragment Mono, monospace", fontSize: 11 },
      axisPointer: { type: "line", lineStyle: { color: "#d5e4ec", width: 1 } },
      formatter: (params) => {
        const rows = Array.isArray(params) ? params : [params];
        const first = rows[0];
        const raw = first && "value" in first ? first.value : undefined;
        const t = Array.isArray(raw) ? Number(raw[0]) : 0;
        const lines = [`T+ ${t.toFixed(1)} s`];
        for (const row of rows) {
          if (!row || !("value" in row)) continue;
          const value = Array.isArray(row.value) ? Number(row.value[1]) : Number(row.value);
          if (!Number.isFinite(value)) continue;
          const marker = "marker" in row && typeof row.marker === "string" ? row.marker : "";
          const name = "seriesName" in row && typeof row.seriesName === "string" ? row.seriesName : primary.label;
          lines.push(`${marker}${name}  ${readingOf(name, value)}`);
        }
        return lines.join("<br/>");
      },
    },
    xAxis: {
      type: "value",
      min: 0,
      max: xMax,
      interval: xStep,
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel: {
        ...label,
        show: timeLabels,
        showMinLabel: false,
        formatter: (value: number) => String(Math.round(value)),
      },
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: log ? "log" : "value",
      logBase: log ? 10 : undefined,
      min: log ? 0.05 : undefined,
      splitNumber: 4,
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel: {
        ...label,
        color: several ? MUTED : primary.color,
        formatter: (value: number) => {
          if (Math.abs(value) >= 1e5) return value.toExponential(0);
          return Math.abs(value) >= 10 || Number.isInteger(value) ? String(Math.round(value)) : value.toFixed(1);
        },
      },
      splitLine: { lineStyle: { color: GRID } },
      ...(yMin !== undefined && yMax !== undefined ? { min: yMin, max: yMax } : {}),
    },
    series,
  };
}
