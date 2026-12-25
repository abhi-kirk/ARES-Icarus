// Typed schema and ECharts builders for the empirical Falcon 9 Block 5
// booster reuse survival and turnaround cadence study (survival_study.json).
// Zero DOM or React imports.

import type { EChartsOption } from "echarts";

export type KmPoint = {
  flight: number;
  at_risk: number;
  events: number;
  censored: number;
  survival: number;
  greenwood_se: number;
  ci95_low: number;
  ci95_high: number;
};

export type KmSeries = {
  n_boosters: number;
  n_events: number;
  curve: KmPoint[];
};

export type TurnaroundCompressionPoint = {
  year: string;
  n_turnarounds: number;
  median_days: number;
  p10_days: number;
  p25_days: number;
  min_days: number;
};

export type SurvivalStudyFile = {
  title: string;
  coverage: {
    ledger_rows_total: number;
    launches_total: number;
    block5_flight_rows: number;
    block5_boosters_primary: number;
    unintended_failure_events_primary: number;
    unintended_failure_serials_primary: string[];
    right_censored_primary: number;
    telemetry_matched_rows_total: number;
    max_flights_primary: number;
    first_launch_utc?: string;
    cutoff_last_launch_utc?: string;
  };
  kaplan_meier: {
    overall: KmSeries;
    by_cohort?: {
      early_2018_2021?: KmSeries;
      mature_2022_2026?: KmSeries;
      logrank_early_vs_mature?: {
        chi2: number;
        p_value: number;
      };
    };
  };
  weibull: {
    n_boosters: number;
    n_events: number;
    n_censored: number;
    shape_beta: number;
    shape_beta_ci95: [number, number];
    scale_eta_flights: number;
    scale_eta_ci95: [number, number];
    median_life_flights: number;
    interpretation?: string;
    caveat?: string;
  };
  turnaround: {
    n_turnarounds_primary: number;
    compression_curve: TurnaroundCompressionPoint[];
    pre_failure_vs_nominal_mann_whitney?: {
      p_value?: number;
      pre_failure_median?: number;
      nominal_median?: number;
    };
  };
  fleet_health_cross_validation?: {
    matched_rows_total?: number;
    asds_load_s_vs_next_turnaround?: { spearman_rho?: number; spearman_p?: number };
    asds_load_s_vs_next_turnaround_year_adjusted?: {
      n?: number;
      spearman_rho?: number;
      spearman_p?: number;
    };
  };
};

export function isSurvivalStudyFile(value: unknown): value is SurvivalStudyFile {
  if (!value || typeof value !== "object") return false;
  const v = value as Record<string, unknown>;
  const cov = v.coverage as Record<string, unknown> | undefined;
  const km = v.kaplan_meier as Record<string, unknown> | undefined;
  const overall = km?.overall as Record<string, unknown> | undefined;
  const weibull = v.weibull as Record<string, unknown> | undefined;
  const turn = v.turnaround as Record<string, unknown> | undefined;
  return Boolean(
    cov &&
      typeof cov.block5_boosters_primary === "number" &&
      overall &&
      Array.isArray(overall.curve) &&
      weibull &&
      typeof weibull.shape_beta === "number" &&
      turn &&
      Array.isArray(turn.compression_curve),
  );
}

export function kmAtFlight(curve: KmPoint[], flight: number): KmPoint | null {
  let match: KmPoint | null = null;
  for (const pt of curve) {
    if (pt.flight <= flight) match = pt;
    else break;
  }
  return match;
}

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const NOMINAL = "#34d399";
const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const GRID = "#1f2933";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";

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

export function empiricalSurvivalOption(study: SurvivalStudyFile): EChartsOption {
  const overall = study.kaplan_meier.overall.curve;
  const maxFlight = Math.max(30, ...overall.map((p) => p.flight));
  const flights = Array.from({ length: maxFlight }, (_, idx) => idx + 1);

  const mapSeries = (curve: KmPoint[] | undefined, field: "survival" | "ci95_low" | "ci95_high") => {
    if (!curve || curve.length === 0) return [];
    const byFlight = new Map(curve.map((pt) => [pt.flight, pt]));
    const lastFlight = curve[curve.length - 1].flight;
    return flights.map((k) => {
      if (k > lastFlight) return null;
      const pt = byFlight.get(k);
      return pt ? Number((pt[field] * 100).toFixed(1)) : null;
    });
  };

  const beta = study.weibull.shape_beta;
  const eta = Math.max(1, study.weibull.scale_eta_flights);
  const weibullPct = flights.map((k) => Number((Math.exp(-Math.pow(k / eta, beta)) * 100).toFixed(1)));

  const earlyCurve = study.kaplan_meier.by_cohort?.early_2018_2021?.curve;
  const matureCurve = study.kaplan_meier.by_cohort?.mature_2022_2026?.curve;

  const series: NonNullable<EChartsOption["series"]> = [
    {
      name: "KM 95% CI low",
      type: "line",
      step: "end",
      symbol: "none",
      itemStyle: { color: "rgba(92, 184, 228, 0.55)" },
      lineStyle: { color: "rgba(92, 184, 228, 0.35)", width: 1, type: "dotted" },
      data: mapSeries(overall, "ci95_low"),
    },
    {
      name: "Block 5 KM",
      type: "line",
      step: "end",
      symbol: "none",
      itemStyle: { color: SKY },
      lineStyle: { color: SKY, width: 2.2 },
      data: mapSeries(overall, "survival"),
    },
    {
      name: `Weibull MLE (β=${beta.toFixed(2)})`,
      type: "line",
      smooth: true,
      symbol: "none",
      itemStyle: { color: "#e2e8f0" },
      lineStyle: { color: "#e2e8f0", width: 1.5, type: "dashed" },
      data: weibullPct,
    },
  ];

  if (earlyCurve?.length) {
    series.push({
      name: "Early (2018–21)",
      type: "line",
      step: "end",
      symbol: "none",
      itemStyle: { color: AMBER },
      lineStyle: { color: AMBER, width: 1.6 },
      data: mapSeries(earlyCurve, "survival"),
    });
  }
  if (matureCurve?.length) {
    series.push({
      name: "Mature (2022–26)",
      type: "line",
      step: "end",
      symbol: "none",
      itemStyle: { color: NOMINAL },
      lineStyle: { color: NOMINAL, width: 1.8 },
      data: mapSeries(matureCurve, "survival"),
    });
  }

  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      formatter: (params: unknown) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          axisValueLabel?: string;
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const lines = [rows[0]?.axisValueLabel ? `Flight ${rows[0].axisValueLabel}` : ""].filter(Boolean);
        for (const row of rows) {
          if (row.value === null || row.value === undefined) continue;
          const val = Number(row.value);
          if (!Number.isFinite(val)) continue;
          lines.push(`${row.marker ?? ""}${row.seriesName ?? ""}: ${val.toFixed(1)}%`);
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 48, right: 18, top: 18, bottom: 54 },
    xAxis: {
      type: "category",
      name: "Flight",
      data: flights.map(String),
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      axisLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      name: "%",
      min: 30,
      max: 100,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series,
  };
}

export function turnaroundCadenceOption(study: SurvivalStudyFile): EChartsOption {
  const pts = study.turnaround.compression_curve;
  const years = pts.map((p) => p.year);

  return {
    backgroundColor: "transparent",
    tooltip: {
      ...TOOLTIP,
      trigger: "axis",
      confine: true,
      formatter: (params: unknown) => {
        const rows = (Array.isArray(params) ? params : [params]) as Array<{
          axisValueLabel?: string;
          marker?: string;
          seriesName?: string;
          value?: unknown;
        }>;
        const lines = [rows[0]?.axisValueLabel ? `Year ${rows[0].axisValueLabel}` : ""].filter(Boolean);
        for (const row of rows) {
          if (row.value === null || row.value === undefined) continue;
          const val = Number(row.value);
          if (!Number.isFinite(val)) continue;
          lines.push(`${row.marker ?? ""}${row.seriesName ?? ""}: ${val.toFixed(1)} days`);
        }
        return lines.join("<br/>");
      },
    },
    legend: {
      bottom: 0,
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
    },
    grid: { left: 48, right: 18, top: 18, bottom: 54 },
    xAxis: {
      type: "category",
      data: years,
      axisLabel: AXIS_LABEL,
      axisLine: { lineStyle: { color: GRID } },
    },
    yAxis: {
      type: "value",
      name: "Days",
      min: 0,
      axisLabel: AXIS_LABEL,
      nameTextStyle: AXIS_LABEL,
      splitLine: { lineStyle: { color: GRID } },
    },
    series: [
      {
        name: "Median",
        type: "line",
        smooth: true,
        symbol: "circle",
        symbolSize: 6,
        itemStyle: { color: SKY },
        lineStyle: { color: SKY, width: 2.4 },
        data: pts.map((p) => Number(p.median_days.toFixed(1))),
      },
      {
        name: "P25",
        type: "line",
        smooth: true,
        symbol: "none",
        itemStyle: { color: AMBER },
        lineStyle: { color: AMBER, width: 1.5, type: "dashed" },
        data: pts.map((p) => Number(p.p25_days.toFixed(1))),
      },
      {
        name: "P10",
        type: "line",
        smooth: true,
        symbol: "none",
        itemStyle: { color: NOMINAL },
        lineStyle: { color: NOMINAL, width: 1.6 },
        data: pts.map((p) => Number(p.p10_days.toFixed(1))),
      },
      {
        name: "Fastest",
        type: "scatter",
        symbolSize: 6,
        itemStyle: { color: "#c084fc" },
        data: pts.map((p) => Number(p.min_days.toFixed(1))),
      },
    ],
  };
}
