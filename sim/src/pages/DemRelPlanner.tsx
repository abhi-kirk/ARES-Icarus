import { useEffect, useMemo, useRef, useState } from "react";
import { useQuery } from "@tanstack/react-query";
import { ChartView } from "../ChartView";
import { pathForSceneId } from "../catalog";
import {
  betaPosterior,
  clopperPearsonLower,
  DEFAULT_QUAL_SUBSYSTEMS,
  failureTrialsOf,
  fitCrowAmsaa,
  formatPercent,
  formatReliability,
  MIL_HDBK_189C_URL,
  NASA_STD_5012_URL,
  PRIOR_PRESETS,
  priorById,
  programCounts,
  requiredTests,
  seriesReliability,
  SMC_S_016_URL,
  type PriorPresetId,
  type ProgramFlight,
  type ProgramHistory,
  type QualSubsystem,
} from "../lab/demrel";

const EMPTY_PROGRAMS: ProgramHistory[] = [
  { id: "falcon9", name: "Falcon 9", shortName: "Falcon 9", flights: [], sourceNote: "", scopeNote: "" },
  { id: "starship", name: "Starship IFT-1 through Flight 16", shortName: "Starship", flights: [], sourceNote: "", scopeNote: "" },
  { id: "electron", name: "Electron", shortName: "Electron", flights: [], sourceNote: "", scopeNote: "" },
];

async function fetchDemRelHistories(): Promise<ProgramHistory[]> {
  const response = await fetch("/data/demrel_history.json");
  if (!response.ok) return EMPTY_PROGRAMS;
  const data = (await response.json()) as unknown;
  return Array.isArray(data) && data.length > 0 ? (data as ProgramHistory[]) : EMPTY_PROGRAMS;
}
import { bayesianPosteriorOption, growthCurveOption, testSizingOption } from "../lab/demrelCharts";
import { Badge, humanizeToken, InfoTip, KpiTile, LabShell, LabSlider, SegmentedControl } from "../lab/ui";
import { LabDataGrid, type LabGridColumn } from "../lab/ui/LabDataGrid";
import { follow, readSearchParam, useSearch } from "../route";
import type { CustomCellRendererProps } from "ag-grid-react";

const DEFAULT_R = 0.99;
const DEFAULT_C = 0.9;
const DEFAULT_SUCCESSES = 22;
const DEFAULT_FAILURES = 0;

const AEROSPACE_PRESETS = [
  { id: "human", label: "Human-Rated (99.5% / 90%)", r: 0.995, c: 0.9 },
  { id: "cargo", label: "Cargo (98% / 90%)", r: 0.98, c: 0.9 },
  { id: "demo", label: "Demo (90% / 80%)", r: 0.9, c: 0.8 },
] as const;

const NUM_INPUT =
  "h-7 w-[74px] rounded border border-[#5e6b7e] bg-[#161b24] px-1.5 text-right font-mono text-[16px] tabular-nums text-[#f5f5f5] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5] md:text-[12px]";

type QualGridRow = QualSubsystem & {
  done: number;
  lcb: number;
  ready: boolean;
  pct: number;
};

function missingNote(value: string | null | undefined): string {
  if (value === null || value === undefined || String(value).trim() === "") return "—";
  return value;
}

function lcbText(value: number): string {
  const formatted = formatReliability(value);
  return formatted === "n/a" ? "—" : formatted;
}

function growthTone(badge: string): "nominal" | "warn" | "critical" | "neutral" {
  if (badge === "Improving") return "nominal";
  if (badge === "Degrading") return "critical";
  if (badge === "Flat") return "warn";
  return "neutral";
}

function growthSentence(program: ProgramHistory, beta: number, badge: string): string {
  if (badge === "No failures") {
    return `${program.shortName} has no unsuccessful flights in this cited sequence, so Crow-AMSAA has no failure times to fit and the growth shape stays undefined.`;
  }
  if (badge === "Improving") {
    return `${program.shortName} has Crow-AMSAA β = ${beta.toFixed(3)}. A growth shape below 1 means failures arrived more often early in the sequence, which is the test-analyze-and-fix pattern.`;
  }
  if (badge === "Degrading") {
    return `${program.shortName} has Crow-AMSAA β = ${beta.toFixed(3)}. A growth shape above 1 means failures bunched toward the later flights.`;
  }
  return `${program.shortName} has Crow-AMSAA β = ${beta.toFixed(3)}. A growth shape near 1 means the failure intensity stayed roughly flat across the cited flights.`;
}

export function DemRelPlannerPage() {
  const search = useSearch();
  const [reliability, setReliability] = useState(DEFAULT_R);
  const [confidence, setConfidence] = useState(DEFAULT_C);
  const [successes, setSuccesses] = useState(DEFAULT_SUCCESSES);
  const [failures, setFailures] = useState(DEFAULT_FAILURES);
  const [priorId, setPriorId] = useState<PriorPresetId>("uniform");
  const [qualPriorMode, setQualPriorMode] = useState<"frequentist" | "heritage">("frequentist");
  const topStageRef = useRef<HTMLElement>(null);
  const [programId, setProgramId] = useState<ProgramHistory["id"]>(() => {
    const p = readSearchParam(search, "program");
    if (p === "falcon9" || p === "starship" || p === "electron") return p;
    return "falcon9";
  });

  useEffect(() => {
    const p = readSearchParam(search, "program");
    if (p === "falcon9" || p === "starship" || p === "electron") setProgramId(p);
  }, [search]);
  const [completed, setCompleted] = useState<Record<string, number>>(() =>
    Object.fromEntries(DEFAULT_QUAL_SUBSYSTEMS.map((row) => [row.id, row.defaultCompleted])),
  );

  const historyQuery = useQuery({
    queryKey: ["demrel-histories"],
    queryFn: fetchDemRelHistories,
  });
  const programs = historyQuery.data ?? EMPTY_PROGRAMS;

  const prior = priorById(priorId);
  const program = programs.find((item) => item.id === programId) ?? programs[0];
  const counts = programCounts(program.flights);
  const nZero = requiredTests(reliability, confidence, 0);
  const nOne = requiredTests(reliability, confidence, 1);
  const nTwo = requiredTests(reliability, confidence, 2);
  const trials = successes + failures;
  const frequentist = clopperPearsonLower(successes, trials, confidence);
  const posterior = betaPosterior(prior.alpha0, prior.beta0, successes, failures, confidence);
  const fit = useMemo(
    () => fitCrowAmsaa(failureTrialsOf(program.flights), program.flights.length),
    [program],
  );
  const sizingOption = useMemo(() => testSizingOption(reliability, confidence), [reliability, confidence]);
  const posteriorOption = useMemo(
    () =>
      bayesianPosteriorOption(
        prior.alpha0,
        prior.beta0,
        successes,
        failures,
        reliability,
        confidence,
        frequentist,
      ),
    [prior.alpha0, prior.beta0, successes, failures, reliability, confidence, frequentist],
  );
  const growthOption = useMemo(() => growthCurveOption(program.flights, fit), [program.flights, fit]);

  const qualRows = useMemo<QualGridRow[]>(
    () =>
      DEFAULT_QUAL_SUBSYSTEMS.map((row) => {
        const done = Math.max(0, Math.floor(completed[row.id] ?? row.defaultCompleted));
        const lcb =
          qualPriorMode === "heritage"
            ? betaPosterior(18, 2, done, 0, confidence).lowerCredibleBound
            : clopperPearsonLower(done, done, confidence);
        return {
          ...row,
          done,
          lcb,
          ready: done >= row.target,
          pct: Math.max(0, Math.min(100, (done / Math.max(1, row.target)) * 100)),
        };
      }),
    [completed, confidence, qualPriorMode],
  );
  const latestMtbf = fit.cumulativeMtbf.at(-1)?.[1] ?? null;
  const latestIntensity = fit.intensity.at(-1)?.[1] ?? null;
  const latestInstReliability =
    latestIntensity !== null && Number.isFinite(latestIntensity) ? Math.exp(-latestIntensity) : null;
  const systemLcb = seriesReliability(qualRows.map((row) => row.lcb));
  const readyCount = qualRows.filter((row) => row.ready).length;
  const flightColumns = useMemo<LabGridColumn<ProgramFlight>[]>(
    () => [
      { headerName: "n", field: "n", minWidth: 80, cellClass: "ls-num", filter: "agNumberColumnFilter" },
      {
        headerName: "Date",
        field: "date",
        minWidth: 120,
        cellClass: "ls-num",
        valueGetter: (params) => missingNote(params.data?.date),
      },
      {
        headerName: "Flight",
        field: "flight",
        minWidth: 200,
        valueGetter: (params) => missingNote(params.data?.flight),
      },
      {
        headerName: "GCAT",
        field: "launchTag",
        minWidth: 120,
        cellClass: "ls-num",
        valueGetter: (params) => missingNote(params.data?.launchTag),
      },
      {
        headerName: "Launch code",
        field: "launchCode",
        minWidth: 120,
        cellClass: "ls-num",
        valueGetter: (params) => missingNote(params.data?.launchCode),
      },
      {
        headerName: "Outcome",
        minWidth: 140,
        valueGetter: (params) => (params.data ? (params.data.success ? "Success" : "Non-success") : "—"),
        cellRenderer: (params: CustomCellRendererProps<ProgramFlight>) =>
          params.data ? (
            <Badge tone={params.data.success ? "nominal" : "critical"}>
              {params.data.success ? "Success" : "Non-success"}
            </Badge>
          ) : (
            "—"
          ),
      },
      {
        headerName: "Note",
        field: "note",
        minWidth: 280,
        flex: 2,
        valueGetter: (params) => missingNote(params.data?.note),
      },
    ],
    [],
  );
  const qualColumns = useMemo<LabGridColumn<QualGridRow>[]>(
    () => [
      {
        headerName: "Subsystem",
        field: "name",
        minWidth: 220,
        wrapText: true,
        autoHeight: true,
        cellRenderer: (params: CustomCellRendererProps<QualGridRow>) => {
          const row = params.data;
          if (!row) return "—";
          return (
            <div className="flex items-center gap-1.5">
              <span>{row.name}</span>
              <InfoTip label={`About ${row.name}`} title={row.name}>
                <p>{row.explanation}</p>
                <p>{row.standardNote}</p>
              </InfoTip>
            </div>
          );
        },
      },
      {
        headerName: "Test",
        minWidth: 200,
        wrapText: true,
        autoHeight: true,
        valueGetter: (params) => humanizeToken(params.data?.testType),
      },
      {
        headerName: "Completed",
        minWidth: 240,
        autoHeight: true,
        sortable: false,
        filter: false,
        cellRenderer: (params: CustomCellRendererProps<QualGridRow>) => {
          const row = params.data;
          if (!row) return "—";
          return (
            <div
              className="w-full py-1"
              onClick={(event) => event.stopPropagation()}
              onMouseDown={(event) => event.stopPropagation()}
            >
              <LabSlider
                label={row.unit}
                valueText={`${row.done}/${row.target}`}
                value={row.done}
                min={0}
                max={Math.max(row.target * 2, 12)}
                step={1}
                ariaLabel={`${row.name} completed tests`}
                onChange={(value) => setCompleted((current) => ({ ...current, [row.id]: value }))}
              />
            </div>
          );
        },
      },
      {
        headerName: "Progress",
        minWidth: 140,
        cellClass: "ls-num",
        valueGetter: (params) => (params.data ? `${Math.round(params.data.pct)}%` : "—"),
        cellRenderer: (params: CustomCellRendererProps<QualGridRow>) => {
          const row = params.data;
          if (!row) return "—";
          return (
            <div className="h-2 w-full min-w-[96px] overflow-hidden rounded-full bg-[rgba(245,245,245,0.08)]">
              <div
                className={row.ready ? "h-full bg-[#34d399]" : "h-full bg-[#e2a43a]"}
                style={{ width: `${row.pct}%` }}
              />
            </div>
          );
        },
      },
      {
        headerName: "LCB",
        minWidth: 100,
        cellClass: "ls-num",
        valueGetter: (params) => (params.data ? lcbText(params.data.lcb) : "—"),
      },
      {
        headerName: "Links",
        minWidth: 140,
        sortable: false,
        filter: false,
        autoHeight: true,
        cellRenderer: (params: CustomCellRendererProps<QualGridRow>) => {
          const row = params.data;
          if (!row) return "—";
          const scenePath = pathForSceneId(row.dynamicsSceneId);
          return (
            <div className="flex flex-col gap-1 py-1">
              <a
                className="text-[12px] text-[#5cb8e4] no-underline"
                href={scenePath}
                onClick={(event) => follow(event, scenePath)}
              >
                Dynamics scene
              </a>
              <a
                className="text-[12px] text-[#5cb8e4] no-underline"
                href={row.labPath}
                onClick={(event) => follow(event, row.labPath)}
              >
                Fault tree
              </a>
            </div>
          );
        },
      },
    ],
    [],
  );

  function resetPlanner() {
    setReliability(DEFAULT_R);
    setConfidence(DEFAULT_C);
    setSuccesses(DEFAULT_SUCCESSES);
    setFailures(DEFAULT_FAILURES);
    setPriorId("uniform");
    setProgramId("falcon9");
    setCompleted(Object.fromEntries(DEFAULT_QUAL_SUBSYSTEMS.map((row) => [row.id, row.defaultCompleted])));
  }

  return (
    <LabShell
      active="demrel"
      title="Demonstrated Reliability"
      subtitle="Zero-failure test sizing, Beta-Binomial updating, and Crow-AMSAA growth on cited flights."
      infoTitle="Demonstrated reliability methods"
      infoBody={
        <>
          <p>
            Demonstrated reliability is the reliability a test campaign has actually shown, at a stated confidence. With
            zero failures, the smallest n is the ceiling of ln(1 − C) / ln(R). Clopper-Pearson is the exact frequentist
            lower bound. The Beta-Binomial update starts from a Uniform, Skeptical, or Heritage prior.
          </p>
          <p>
            Crow-AMSAA fits a growth shape β from the flight numbers of unsuccessful flights. Flight outcomes come from
            GCAT LaunchCode. Qualification targets are labeled lab defaults. NASA-STD-5012 and MIL-HDBK-189C are the
            public standards cited on this page.
          </p>
        </>
      }
      kpis={
        <>
          <KpiTile label="Zero-failure tests (n₀)" value={String(nZero)} sub={`R ${reliability.toFixed(3)} · C ${confidence.toFixed(2)}`} tone="accent" />
          <KpiTile label="Frequentist LCB" value={formatReliability(frequentist)} sub="Clopper-Pearson" />
          <KpiTile label="Bayesian LCB" value={formatReliability(posterior.lowerCredibleBound)} sub={prior.label} tone="nominal" />
          <KpiTile
            label="Crow-AMSAA β̂"
            value={fit.failures === 0 ? "—" : fit.beta.toFixed(3)}
            sub={fit.badge}
            tone={growthTone(fit.badge)}
          />
        </>
      }
    >
      <section ref={topStageRef} className="grid scroll-mt-16 grid-cols-1 gap-3 lg:grid-cols-[300px_minmax(0,1fr)]" aria-label="Test sizing and Bayesian stage">
        <aside className="flex flex-col gap-3 rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-3">
          <div>
            <span className="mb-1.5 block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
              Mission presets
            </span>
            <div className="flex flex-wrap gap-1.5">
              {AEROSPACE_PRESETS.map((preset) => {
                const active =
                  Math.abs(reliability - preset.r) < 0.0005 && Math.abs(confidence - preset.c) < 0.005;
                return (
                  <button
                    key={preset.id}
                    type="button"
                    aria-pressed={active}
                    onClick={() => {
                      setReliability(preset.r);
                      setConfidence(preset.c);
                    }}
                    className={
                      active
                        ? "rounded-md border border-[rgba(92,184,228,0.48)] bg-[rgba(92,184,228,0.14)] px-2 py-1 font-mono text-[10.5px] text-[#e0f2fe]"
                        : "rounded-md border border-[rgba(245,245,245,0.12)] bg-[#161b24] px-2 py-1 font-mono text-[10.5px] text-[#cbd5e1] hover:border-[rgba(245,245,245,0.25)]"
                    }
                  >
                    {preset.label}
                  </button>
                );
              })}
            </div>
          </div>
          <div className="flex items-end gap-2">
            <div className="min-w-0 flex-1">
              <LabSlider
                label="Target R"
                valueText={reliability.toFixed(3)}
                value={reliability}
                min={0.8}
                max={0.999}
                step={0.001}
                ariaLabel="Target reliability"
                onChange={setReliability}
              />
            </div>
            <input
              type="number"
              className={NUM_INPUT}
              aria-label="Target reliability value"
              min={0.8}
              max={0.999}
              step={0.001}
              value={Number(reliability.toFixed(3))}
              onChange={(e) => {
                const v = Number(e.target.value);
                if (Number.isFinite(v)) setReliability(Math.min(0.999, Math.max(0.8, v)));
              }}
            />
          </div>
          <div className="flex items-end gap-2">
            <div className="min-w-0 flex-1">
              <LabSlider
                label="Confidence C"
                valueText={confidence.toFixed(2)}
                value={confidence}
                min={0.5}
                max={0.99}
                step={0.01}
                ariaLabel="Confidence"
                onChange={setConfidence}
              />
            </div>
            <input
              type="number"
              className={NUM_INPUT}
              aria-label="Confidence value"
              min={0.5}
              max={0.99}
              step={0.01}
              value={Number(confidence.toFixed(2))}
              onChange={(e) => {
                const v = Number(e.target.value);
                if (Number.isFinite(v)) setConfidence(Math.min(0.99, Math.max(0.5, v)));
              }}
            />
          </div>
          <div className="flex items-end gap-2">
            <div className="min-w-0 flex-1">
              <LabSlider
                label="Successes"
                valueText={String(successes)}
                value={successes}
                min={0}
                max={Math.max(400, successes)}
                step={1}
                ariaLabel="Observed successes"
                onChange={setSuccesses}
              />
            </div>
            <input
              type="number"
              className={NUM_INPUT}
              aria-label="Observed successes value"
              min={0}
              max={2000}
              step={1}
              value={successes}
              onChange={(e) => {
                const v = Math.round(Number(e.target.value));
                if (Number.isFinite(v)) setSuccesses(Math.min(2000, Math.max(0, v)));
              }}
            />
          </div>
          <div className="flex items-end gap-2">
            <div className="min-w-0 flex-1">
              <LabSlider
                label="Failures"
                valueText={String(failures)}
                value={failures}
                min={0}
                max={Math.max(40, failures)}
                step={1}
                ariaLabel="Observed failures"
                onChange={setFailures}
              />
            </div>
            <input
              type="number"
              className={NUM_INPUT}
              aria-label="Observed failures value"
              min={0}
              max={200}
              step={1}
              value={failures}
              onChange={(e) => {
                const v = Math.round(Number(e.target.value));
                if (Number.isFinite(v)) setFailures(Math.min(200, Math.max(0, v)));
              }}
            />
          </div>
          <SegmentedControl
            ariaLabel="Prior preset"
            compact
            value={priorId}
            options={PRIOR_PRESETS.map((preset) => ({
              value: preset.id,
              label: preset.id === "uniform" ? "Uniform" : preset.id === "skeptical" ? "Skeptical" : "Heritage",
            }))}
            onChange={setPriorId}
          />
          <button
            type="button"
            className="h-9 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#e2e8f0]"
            onClick={resetPlanner}
          >
            Reset
          </button>
          <p className="m-0 text-[12px] leading-relaxed text-[#94a3b8]">
            Needs {nZero} / {nOne} / {nTwo} tests for k = 0 / 1 / 2. Posterior mean {formatPercent(posterior.mean)}.
          </p>
        </aside>
        <div className="grid min-w-0 grid-cols-1 gap-3 md:grid-cols-2">
          <div className="dr-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
            <p className="dr-chart-label">Test sizing</p>
            <ChartView option={sizingOption} />
          </div>
          <div className="dr-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
            <p className="dr-chart-label">Bayesian posterior</p>
            <ChartView option={posteriorOption} />
          </div>
        </div>
      </section>

      <section aria-label="Crow-AMSAA growth">
        <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-1.5">
            <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">Reliability growth</h2>
            <InfoTip label="About Crow-AMSAA growth" title="Crow-AMSAA growth">
              <p>{growthSentence(program, fit.beta, fit.badge)}</p>
              <p>
                {program.shortName} in this extract: {counts.trials} flights, {counts.successes} successes, {counts.failures}{" "}
                non-successes. {program.scopeNote}
              </p>
              <p>
                {program.sourceNote}{" "}
                <a href={MIL_HDBK_189C_URL} target="_blank" rel="noreferrer">
                  MIL-HDBK-189C
                </a>
              </p>
            </InfoTip>
          </div>
          <div className="flex flex-wrap items-center gap-2">
            <button
              type="button"
              onClick={() => {
                setSuccesses(counts.successes);
                setFailures(counts.failures);
                const reduced =
                  typeof window !== "undefined" &&
                  window.matchMedia?.("(prefers-reduced-motion: reduce)").matches;
                topStageRef.current?.scrollIntoView({ behavior: reduced ? "auto" : "smooth", block: "start" });
              }}
              className="h-8 rounded-md border border-[rgba(92,184,228,0.42)] bg-[rgba(92,184,228,0.12)] px-2.5 font-mono text-[11px] text-[#bfe3f7] hover:bg-[rgba(92,184,228,0.2)]"
            >
              Load {program.shortName} ({counts.successes}S / {counts.failures}F) into Bayesian updater ↑
            </button>
            <SegmentedControl
              ariaLabel="Rocket program"
              compact
              value={programId}
              options={programs.map((item) => ({
                value: item.id,
                label: `${item.shortName} (${item.flights.length})`,
              }))}
              onChange={setProgramId}
            />
          </div>
        </div>
        <div
          className="mb-2.5 grid grid-cols-2 gap-2 rounded-[10px] border border-[rgba(245,245,245,0.09)] bg-[#10141b] px-3 py-2 font-mono text-[11.5px] tabular-nums sm:grid-cols-4"
          aria-label="Crow-AMSAA growth summary"
        >
          <div>
            <span className="block text-[9.5px] uppercase tracking-[0.06em] text-[#94a3b8]">
              Growth shape <span className="normal-case">β̂</span>
            </span>
            <span className="text-[#f5f5f5]">
              {fit.failures === 0 ? "—" : fit.beta.toFixed(3)} ({fit.badge})
            </span>
          </div>
          <div>
            <span className="block text-[9.5px] uppercase tracking-[0.06em] text-[#94a3b8]">Cumulative MFBF</span>
            <span className="text-[#5cb8e4]">
              {latestMtbf !== null && Number.isFinite(latestMtbf) ? `${latestMtbf.toFixed(1)} flt/fail` : "—"}
            </span>
          </div>
          <div>
            <span className="block text-[9.5px] uppercase tracking-[0.06em] text-[#94a3b8]">
              Instantaneous <span className="normal-case">λ(N)</span>
            </span>
            <span className="text-[#e2a43a]">
              {latestIntensity !== null && Number.isFinite(latestIntensity) ? `${latestIntensity.toFixed(4)} /flt` : "—"}
            </span>
          </div>
          <div>
            <span className="block text-[9.5px] uppercase tracking-[0.06em] text-[#94a3b8]">
              Instantaneous <span className="normal-case">R(N)</span>
            </span>
            <span className="text-[#34d399]">
              {latestInstReliability !== null ? `${(latestInstReliability * 100).toFixed(2)}%` : "—"}
            </span>
          </div>
        </div>
        <div className="dr-chart dr-chart-wide overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
          <p className="dr-chart-label">Cumulative success and Crow-AMSAA intensity (red markers = non-success flights)</p>
          <ChartView option={growthOption} />
        </div>
        <div className="mt-3">
          <LabDataGrid
            className="dr-table"
            rowData={program.flights}
            columnDefs={flightColumns}
            floatingFilters
            quickFilter
            csvExport
            csvFileName={`${program.id}-flight-history.csv`}
            ariaLabel="Program flight histories"
            getRowId={(flight) => `${program.id}-${flight.launchTag}-${flight.n}`}
            getRowClass={(flight) => (flight.success ? undefined : "is-fail")}
          />
        </div>
      </section>

      <section aria-label="Qualification readiness">
        <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-1.5">
            <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">Qualification readiness</h2>
            <InfoTip label="About qualification readiness" title="Qualification readiness">
              <p>
                Each row is one rocket subsystem and the qualification test that stands in for its flight life. Completed
                tests are treated as successful demonstrations with zero failures, so the demonstrated lower bound is the
                Clopper-Pearson bound after that many successes. The program roll-up is the series product of those
                bounds.
              </p>
              <p>
                Public standards:{" "}
                <a href={NASA_STD_5012_URL} target="_blank" rel="noreferrer">
                  NASA-STD-5012
                </a>
                {", "}
                <a href={SMC_S_016_URL} target="_blank" rel="noreferrer">
                  SMC-S-016
                </a>
                {", "}
                <a href={MIL_HDBK_189C_URL} target="_blank" rel="noreferrer">
                  MIL-HDBK-189C
                </a>
                .
              </p>
            </InfoTip>
          </div>
          <div className="flex flex-wrap items-center gap-2">
            <SegmentedControl
              ariaLabel="Qualification LCB estimator"
              compact
              value={qualPriorMode}
              options={[
                { value: "frequentist", label: "Zero-prior (Clopper-Pearson)" },
                { value: "heritage", label: "Include Heritage Beta(18,2) prior" },
              ]}
              onChange={setQualPriorMode}
            />
            <Badge tone={readyCount === qualRows.length ? "nominal" : "warn"}>
              {readyCount}/{qualRows.length} at target
            </Badge>
            <Badge tone="accent">Series LCB {formatReliability(systemLcb)}</Badge>
          </div>
        </div>
        <p className="mb-2 mt-0 text-[12px] leading-snug text-[#94a3b8]">
          {qualPriorMode === "frequentist"
            ? "Why Series LCB starts low: multiplying 5 conservative zero-prior Clopper-Pearson bounds compounds small-sample uncertainty (for example, 0.50⁵ = 0.03). Toggle the Heritage prior to credit flight-proven subsystem lineage."
            : "Heritage Beta(18,2) prior credits flight-proven subsystem lineage (mean 0.90 before stand tests), raising the series roll-up as qualification tests complete."}
        </p>
        <div className="mb-3 h-2 overflow-hidden rounded-full bg-[rgba(245,245,245,0.08)]" aria-hidden="true">
          <div
            className="h-full rounded-full bg-[#34d399]"
            style={{ width: `${Math.max(0, Math.min(100, systemLcb * 100))}%` }}
          />
        </div>
        <LabDataGrid
          className="dr-qual"
          rowData={qualRows}
          columnDefs={qualColumns}
          ariaLabel="Qualification readiness matrix"
          getRowId={(row) => row.id}
          getRowClass={(row) => (row.ready ? "is-selected" : undefined)}
          rowHeight={78}
        />
      </section>
    </LabShell>
  );
}
