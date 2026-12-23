import {
  durationOf,
  rowsFor,
  sceneById,
  type Column,
  type Knobs,
  type Row,
  type SceneId,
} from "../scenes";

export const ACCENT = "#5cb8e4";
export const AMBER = "#e2a43a";
export const GOLD = AMBER;
export const INK = "#e2e8f0";
export const GRID = "#1f2933";
export const MUTED = "#94a3b8";
export const PANEL = "rgba(18, 21, 26, 0.96)";

/** Data traces on #090b0e: cool primary blue, amber secondary, spaced hues thereafter. */
export const STAGE_DATA_COLORS = ["#5cb8e4", "#e2a43a", "#5eead4", "#a78bfa", "#f472b6", "#cbd5e1"] as const;

const MUTED_COLUMNS = new Set<Column>(["reference", "truth", "command"]);

export const DATA_LINE_WIDTH = 3;
export const MUTED_LINE_WIDTH = 2;

export type LineKind = "solid" | "dashed";

export const LABEL_FONT = { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 };

export function axisLabelConfig() {
  return { ...LABEL_FONT, hideOverlap: true, formatter: (value: number) => formatAxisValue(value) };
}

export function chartTitleConfig(title: string) {
  return {
    text: title,
    left: 8,
    top: 4,
    textStyle: { color: INK, fontSize: 13, fontWeight: 500, fontFamily: "Barlow, Helvetica Neue, sans-serif" },
  };
}

export function chartLegendConfig() {
  return {
    left: 8,
    top: 26,
    textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11, fontWeight: 400 },
    itemWidth: 26,
    itemHeight: 5,
    itemGap: 18,
  };
}

export function chartTooltipChrome() {
  return {
    confine: true,
    backgroundColor: PANEL,
    borderColor: GRID,
    borderWidth: 1,
    padding: [8, 10] as [number, number],
    textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
  };
}

function dataColorIndex(columns: Column[], index: number): number {
  let slot = 0;
  for (let i = 0; i < index; i++) {
    if (!MUTED_COLUMNS.has(columns[i])) slot += 1;
  }
  return slot;
}

export function liveSeriesColor(scene: SceneId, column: Column): string | null {
  const columns = sceneById(scene).live;
  const index = columns.indexOf(column);
  if (index < 0) return null;
  return seriesLook(columns, index).color;
}

export function seriesLook(columns: Column[], index: number): { color: string; width: number; kind: LineKind } {
  const column = columns[index];
  if (MUTED_COLUMNS.has(column)) {
    return { color: MUTED, width: MUTED_LINE_WIDTH, kind: "dashed" };
  }
  const slot = dataColorIndex(columns, index);
  return {
    color: STAGE_DATA_COLORS[slot % STAGE_DATA_COLORS.length],
    width: DATA_LINE_WIDTH,
    kind: "solid",
  };
}

export function formatAxisValue(value: number): string {
  const abs = Math.abs(value);
  if (abs < 5e-4) return "0";
  // Long digit strings on runaway axes; keep ticks short.
  if (abs >= 1e5) return value.toExponential(1).replace(/e\+?/, "e");
  if (abs >= 100) return value.toFixed(0);
  if (abs >= 10) return value.toFixed(1);
  if (abs >= 1) return value.toFixed(2);
  return value.toFixed(3);
}

const LIVE_WINDOW_S = 1;

/** One-entry memo so playback can reuse the last (scene, knobs) rows. */
let rowMemo: { scene: SceneId; knobs: Knobs; rows: Row[] } | null = null;

export function cachedRows(scene: SceneId, knobs: Knobs): Row[] {
  if (rowMemo && rowMemo.scene === scene && rowMemo.knobs === knobs) return rowMemo.rows;
  const rows = rowsFor(scene, knobs);
  rowMemo = { scene, knobs, rows };
  return rows;
}

export function liveDomain(scene: SceneId, time: number): number {
  const duration = durationOf(scene);
  const minimum = Math.min(duration, LIVE_WINDOW_S);
  if (time <= minimum) return minimum;
  return Math.min(duration, time);
}

export function xAxisName(scene: SceneId): string {
  if (scene === "fatSN" || scene === "fatMiner" || scene === "weibHazard" || scene === "weibSurvival") return "Flights";
  if (scene === "fatMargin") return "Stress (MPa)";
  if (scene === "weibCensor") return "Cutoff (flights)";
  if (scene === "sysSeries") return "Parts (n)";
  if (scene === "sysParallel") return "Branches (m)";
  if (scene === "sysKofN") return "Engine R (p)";
  if (scene === "diagRoc") return "Gate τ (σ)";
  return "t (s)";
}

export function xAxisMin(scene: SceneId): number {
  if (scene === "fatMargin") return 50;
  if (scene === "weibHazard") return 0;
  if (scene === "weibCensor") return 6;
  if (scene === "sysSeries" || scene === "sysParallel") return 1;
  if (scene === "sysKofN") return 0.85;
  return 0;
}

export function padValues(values: number[]): [number, number] {
  let lo = Math.min(...values);
  let hi = Math.max(...values);
  const span = hi - lo || 1;
  lo -= span * 0.08;
  hi += span * 0.08;
  return [lo, hi];
}
