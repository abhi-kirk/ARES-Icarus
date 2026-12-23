import type { EChartsOption } from "echarts";
import {
  columnLabel,
  durationOf,
  springHeight,
  springRate,
  type Column,
  type Knobs,
  type SceneId,
} from "../scenes";
import {
  ACCENT,
  DATA_LINE_WIDTH,
  GRID,
  MUTED,
  MUTED_LINE_WIDTH,
  STAGE_DATA_COLORS,
  axisLabelConfig,
  cachedRows,
  chartLegendConfig,
  chartTitleConfig,
  chartTooltipChrome,
  padValues,
  seriesLook,
} from "./theme";

export function phaseOption(
  scene: SceneId,
  knobs: Knobs,
  x: Column,
  columns: Column[],
  title: string,
  mark: number,
): EChartsOption {
  const rows = cachedRows(scene, knobs);
  const selected: Column[] = columns.length ? columns : ["rate"];
  const current = rows.reduce((chosen, row) => (row.t <= mark + 1e-9 ? row : chosen), rows[0]);
  const xValues = rows.map((row) => row[x]);
  const yValues = selected.flatMap((column) => rows.map((row) => row[column]));
  const xAxis = padValues(xValues);
  const yAxis = padValues(yValues);
  const axisLabel = axisLabelConfig();

  return {
    animation: false,
    backgroundColor: "transparent",
    title: chartTitleConfig(title),
    legend: chartLegendConfig(),
    grid: { left: 52, right: 24, top: 48, bottom: 36 },
    tooltip: {
      trigger: "item",
      ...chartTooltipChrome(),
    },
    xAxis: {
      type: "value",
      min: xAxis[0],
      max: xAxis[1],
      name: columnLabel(x),
      nameLocation: "middle",
      nameGap: 24,
      nameTextStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      min: yAxis[0],
      max: yAxis[1],
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel,
      splitLine: { lineStyle: { color: GRID } },
    },
    color: [...STAGE_DATA_COLORS],
    series: [
      ...selected.map((column, index) => {
        const look = seriesLook(selected, index);
        return {
          name: columnLabel(column),
          type: "line" as const,
          showSymbol: false,
          data: rows.map((row) => [row[x], row[column]]),
          color: look.color,
          itemStyle: { color: look.color },
          lineStyle: { color: look.color, width: look.width, type: look.kind },
        };
      }),
      {
        name: "Current state",
        type: "scatter" as const,
        z: 10,
        symbolSize: 13,
        data: selected.slice(0, 1).map((column) => [current[x], current[column]]),
        color: "#f8fafc",
        itemStyle: {
          color: "#f8fafc",
          borderColor: ACCENT,
          borderWidth: 2.5,
          shadowBlur: 12,
          shadowColor: "rgba(92, 184, 228, 0.75)",
        },
      },
    ],
  };
}

export function stepPhaseOption(knobs: Knobs, title: string, mark: number): EChartsOption {
  const rows = cachedRows("step", knobs);
  const current = rows.reduce((chosen, row) => (row.t <= mark + 1e-9 ? row : chosen), rows[0]);
  const truth: [number, number][] = [];
  const end = durationOf("step");
  for (let t = 0; t <= end + 1e-9; t += 0.02) {
    truth.push([springHeight(t), springRate(t)]);
  }
  const stepped = rows.map((row) => [row.height, row.rate] as [number, number]);
  const xValues = [...truth.map((point) => point[0]), ...stepped.map((point) => point[0])];
  const yValues = [...truth.map((point) => point[1]), ...stepped.map((point) => point[1])];
  const xAxis = padValues(xValues);
  const yAxis = padValues(yValues);
  const axisLabel = axisLabelConfig();

  return {
    animation: false,
    backgroundColor: "transparent",
    title: chartTitleConfig(title),
    legend: chartLegendConfig(),
    grid: { left: 52, right: 24, top: 48, bottom: 36 },
    tooltip: {
      trigger: "item",
      ...chartTooltipChrome(),
    },
    xAxis: {
      type: "value",
      min: xAxis[0],
      max: xAxis[1],
      name: "Height (m)",
      nameLocation: "middle",
      nameGap: 24,
      nameTextStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      min: yAxis[0],
      max: yAxis[1],
      name: "Rate (m/s)",
      nameLocation: "middle",
      nameGap: 36,
      nameTextStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel,
      splitLine: { lineStyle: { color: GRID } },
    },
    color: [...STAGE_DATA_COLORS],
    series: [
      {
        name: "True ellipse",
        type: "line" as const,
        showSymbol: false,
        data: truth,
        color: MUTED,
        itemStyle: { color: MUTED },
        lineStyle: { color: MUTED, width: MUTED_LINE_WIDTH, type: "dashed" },
      },
      {
        name: "Step orbit",
        type: "line" as const,
        showSymbol: false,
        data: stepped,
        color: ACCENT,
        itemStyle: { color: ACCENT },
        lineStyle: { color: ACCENT, width: DATA_LINE_WIDTH, type: "solid" },
      },
      {
        name: "Current state",
        type: "scatter" as const,
        z: 10,
        symbolSize: 13,
        data: [[current.height, current.rate]],
        color: "#f8fafc",
        itemStyle: {
          color: "#f8fafc",
          borderColor: ACCENT,
          borderWidth: 2.5,
          shadowBlur: 12,
          shadowColor: "rgba(92, 184, 228, 0.75)",
        },
      },
    ],
  };
}
