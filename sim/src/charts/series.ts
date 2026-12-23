import type { EChartsOption } from "echarts";
import { weibullHazard } from "../reliabilityPlant2";
import {
  axisOf,
  chartMarkers,
  columnUnit,
  durationOf,
  isFrequencyScene,
  isStaticChart,
  plotOf,
  sceneById,
  type Column,
  type Knobs,
  type SceneId,
} from "../scenes";
import { liveBodeOption } from "./bode";
import { phaseOption, stepPhaseOption } from "./phase";
import {
  GOLD,
  GRID,
  INK,
  LABEL_FONT,
  MUTED,
  PANEL,
  STAGE_DATA_COLORS,
  axisLabelConfig,
  chartLegendConfig,
  chartTitleConfig,
  chartTooltipChrome,
  formatAxisValue,
  liveDomain,
  seriesLook,
  xAxisMin,
  xAxisName,
} from "./theme";

export function liveOption(scene: SceneId, knobs: Knobs, time: number): EChartsOption {
  const spec = sceneById(scene);
  // Spring and step: phase loops. The step scene overlays the numerical orbit
  // (spiraling under explicit Euler) on the true ellipse.
  if (scene === "state") {
    return phaseOption(scene, knobs, "height", ["rate"], spec.chartTitle, time);
  }
  if (scene === "step") {
    return stepPhaseOption(knobs, spec.chartTitle, time);
  }
  if (isFrequencyScene(scene)) return liveBodeOption(scene, knobs);
  // Static full-domain charts are not a clock. Show the whole horizontal axis at once.
  if (isStaticChart(scene)) {
    return option(scene, spec.live, knobs, durationOf(scene), spec.chartTitle, -1, true, durationOf(scene), false);
  }
  // Hazard keeps the moving time cursor for the fleet rack, but draws the full 0..30 curve at once.
  if (scene === "weibHazard") {
    return option(scene, spec.live, knobs, durationOf(scene), spec.chartTitle, time, true, durationOf(scene), true);
  }
  return option(scene, spec.live, knobs, time, spec.chartTitle, time, true, liveDomain(scene, time), true);
}

export function chartOption(scene: SceneId, knobs: Knobs, columns: Column[], title: string, mark: number, x?: Column): EChartsOption {
  if (x) return phaseOption(scene, knobs, x, columns, title, mark);
  return option(scene, columns, knobs, durationOf(scene), title, mark);
}

function axisUnit(series: { column: Column; axis: number }[], axisIndex: number, scene?: SceneId): string {
  const units = new Set<string>();
  const reliability = Boolean(
    scene && (scene.startsWith("load") || scene.startsWith("fat") || scene.startsWith("weib") || scene.startsWith("sys") || scene.startsWith("diag")),
  );
  for (const item of series) {
    if (item.axis !== axisIndex) continue;
    if (reliability && item.column === "reference") continue;
    const unit = columnUnit(item.column);
    if (unit === "unitless") continue;
    if (unit === "m/s2") units.add("m/s²");
    else units.add(unit);
  }
  if (units.size !== 1) return "";
  return [...units][0];
}

export function option(
  scene: SceneId,
  columns: Column[],
  knobs: Knobs,
  until: number,
  title: string,
  mark: number,
  interactive = true,
  xMax = durationOf(scene),
  tip = false,
): EChartsOption {
  const series = plotOf(scene, columns, knobs, until);
  const axis = axisOf(scene, columns, knobs);
  const hasSecond = series.some((item) => item.axis === 1);
  const leftUnit = axisUnit(series, 0, scene);
  const rightUnit = axisUnit(series, 1, scene);
  const markers = chartMarkers(scene, knobs).filter((item) => item.y !== undefined || item.t <= xMax + 1e-9);
  const verticalMarks = markers.filter((item) => item.y === undefined);
  const horizontalMarks = markers.filter((item) => item.y !== undefined);
  const labelFont = LABEL_FONT;
  const axisLabel = axisLabelConfig();
  // A hidden 0-to-1 axis sticks around and steals the series, so only the
  // scales a series actually uses go into the chart.
  const yAxis: EChartsOption["yAxis"] = [
    {
      id: "y",
      type: "value",
      min: axis.y[0],
      max: axis.y[1],
      // Keep left/right zero lines aligned when both are linear.
      alignTicks: true,
      name: leftUnit,
      nameLocation: "middle",
      nameGap: 40,
      nameTextStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel,
      splitLine: { lineStyle: { color: GRID } },
    },
  ];
  if (hasSecond && axis.y2) {
    const logRight = Boolean(axis.y2Log);
    yAxis.push({
      id: "y2",
      type: logRight ? "log" : "value",
      min: axis.y2[0],
      max: axis.y2[1],
      alignTicks: !logRight,
      name: rightUnit,
      nameLocation: "middle",
      nameGap: 40,
      nameTextStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
      axisLine: { show: false },
      axisTick: { show: false },
      axisLabel,
      splitLine: { show: false },
      ...(logRight ? { logBase: 10 } : {}),
    });
  }

  return {
    animation: false,
    backgroundColor: "transparent",
    title: chartTitleConfig(title),
    legend: chartLegendConfig(),
    grid: {
      left: leftUnit ? 64 : 52,
      right: hasSecond ? (rightUnit ? 64 : 52) : 16,
      top: 56,
      bottom: 36,
    },
    tooltip: interactive ? {
      show: true,
      trigger: "axis",
      ...chartTooltipChrome(),
      axisPointer: {
        type: "line",
        lineStyle: { color: GOLD, width: 1 },
        label: {
          show: true,
          backgroundColor: PANEL,
          borderColor: GRID,
          borderWidth: 1,
          color: INK,
          fontFamily: "Fragment Mono, monospace",
          fontSize: 10,
          formatter: (params) => {
            const value = typeof params.value === "number" ? params.value : Number(params.value);
            if (scene === "fatSN" || scene === "fatMiner" || scene === "weibHazard" || scene === "weibSurvival") return `n = ${formatAxisValue(value)}`;
            if (scene === "fatMargin") return `S = ${formatAxisValue(value)} MPa`;
            if (scene === "weibCensor") return `c = ${formatAxisValue(value)}`;
            if (scene === "sysSeries") return `n = ${formatAxisValue(value)}`;
            if (scene === "sysParallel") return `m = ${formatAxisValue(value)}`;
            if (scene === "sysKofN") return `p = ${formatAxisValue(value)}`;
            if (scene === "diagRoc") return `τ = ${formatAxisValue(value)} σ`;
            return `t = ${formatAxisValue(value)} s`;
          },
        },
      },
      formatter: (raw) => {
        const items = (Array.isArray(raw) ? raw : [raw]).filter(Boolean);
        if (!items.length) return "";
        const head = items[0];
        const axisT = (head as { axisValue?: number }).axisValue;
        const t =
          typeof axisT === "number"
            ? axisT
            : Array.isArray(head.data)
              ? (head.data as [number, number])[0]
              : 0;
        const axisName =
          scene === "fatSN" || scene === "fatMiner" || scene === "weibHazard" || scene === "weibSurvival" || scene === "sysSeries"
            ? "n"
            : scene === "fatMargin"
              ? "S"
              : scene === "weibCensor"
                ? "c"
                : scene === "sysParallel"
                  ? "m"
                  : scene === "sysKofN"
                    ? "p"
                    : scene === "diagRoc"
                      ? "τ"
                      : "t";
        const axisUnit =
          scene === "fatSN" || scene === "fatMiner" || scene === "weibHazard" || scene === "weibSurvival" || scene === "sysSeries" || scene === "sysParallel" || scene === "sysKofN"
            ? ""
            : scene === "fatMargin"
              ? " MPa"
              : scene === "weibCensor"
                ? " flights"
                : scene === "diagRoc"
                  ? " σ"
                  : " s";
        const lines = [`<span style="color:${MUTED}">${axisName}</span> = ${formatAxisValue(t)}${axisUnit}`];
        for (const item of items) {
          const pair = item.data as [number, number] | number;
          const y = Array.isArray(pair) ? pair[1] : Number(pair);
          lines.push(`${item.marker}<span style="color:${INK}">${item.seriesName}</span>: ${formatAxisValue(y)}`);
        }
        return lines.join("<br/>");
      },
    } : { show: false },
    xAxis: {
      id: "t",
      type: "value",
      min: xAxisMin(scene),
      max: xMax,
      name: xAxisName(scene),
      nameLocation: "middle",
      nameGap: 22,
      nameTextStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
      axisLine: { lineStyle: { color: GRID } },
      axisTick: { show: false },
      axisLabel,
      splitLine: { lineStyle: { color: GRID } },
    },
    yAxis,
    color: [...STAGE_DATA_COLORS],
    series: drawnSeries(scene, knobs, columns, series, tip, mark, verticalMarks, horizontalMarks, labelFont),
  };
}

function drawnSeries(
  scene: SceneId,
  knobs: Knobs,
  columns: Column[],
  series: ReturnType<typeof plotOf>,
  tip: boolean,
  mark: number,
  verticalMarks: { t: number; label: string; y?: number }[],
  horizontalMarks: { t: number; label: string; y?: number }[],
  labelFont: { color: string; fontFamily: string; fontSize: number },
) {
  const drawn = series.map((item, index) => {
    const look = seriesLook(columns, index);
    return {
      name: item.name,
      type: "line" as const,
      yAxisIndex: item.axis,
      showSymbol: false,
      data: item.points,
      color: look.color,
      itemStyle: { color: look.color },
      lineStyle: { color: look.color, width: look.width, type: look.kind },
      markPoint:
        tip && item.points.length
          ? {
              silent: true,
              symbol: "circle",
              symbolSize: 8,
              itemStyle: { color: look.color },
              label: { show: false },
              data: [{ name: "", coord: item.points[item.points.length - 1] }],
            }
          : undefined,
      markLine:
        index === 0
          ? {
              silent: true,
              symbol: "none",
              lineStyle: { color: GOLD, type: "solid" as const, width: 1 },
              label: { ...labelFont, show: false },
              data: [
                ...(mark >= 0
                  ? [
                      {
                        xAxis: mark,
                        label: {
                          show: true,
                          formatter:
                            scene === "fatSN" ||
                            scene === "fatMiner" ||
                            scene === "weibHazard" ||
                            scene === "weibSurvival" ||
                            scene === "weibCensor" ||
                            scene === "sysSeries" ||
                            scene === "sysParallel" ||
                            scene === "sysKofN" ||
                            scene === "diagRoc"
                              ? `${formatAxisValue(mark)}`
                              : `${formatAxisValue(mark)} s`,
                          position: "insideEndTop" as const,
                          color: GOLD,
                          fontFamily: "Fragment Mono, monospace",
                          fontSize: 10,
                        },
                      },
                    ]
                  : []),
                ...verticalMarks.map((marker, markerIndex) => ({
                  xAxis: marker.t,
                  name: marker.label,
                  lineStyle: { color: GRID, type: "dashed" as const, width: 1 },
                  label: {
                    // Sit above the plot so labels do not collide with x-axis ticks.
                    show: marker.label !== "sample",
                    formatter: marker.label,
                    position: "insideEndTop" as const,
                    distance: 4 + (markerIndex % 3) * 12,
                    ...labelFont,
                  },
                })),
                ...horizontalMarks.map((marker) => ({
                  yAxis: marker.y,
                  name: marker.label,
                  lineStyle: { color: MUTED, type: "dashed" as const, width: 1 },
                  label: {
                    show: true,
                    formatter: marker.label,
                    position: "insideEndTop" as const,
                    color: MUTED,
                    fontFamily: "Fragment Mono, monospace",
                    fontSize: 10,
                  },
                })),
              ],
            }
          : undefined,
    };
  });
  if (scene === "weibHazard") {
    const infant: [number, number][] = [];
    for (let i = 0; i < 201; i++) {
      const t = 0.5 + (i / 200) * 29.5;
      infant.push([t, weibullHazard(t, 0.6, knobs.weibEta)]);
    }
    drawn.push({
      name: "β = 0.6 infant",
      type: "line" as const,
      yAxisIndex: 0,
      showSymbol: false,
      data: infant,
      color: MUTED,
      itemStyle: { color: MUTED },
      lineStyle: { color: MUTED, width: 2, type: "dashed" as const },
      markPoint: undefined,
      markLine: undefined,
    });
  }
  return drawn;
}
