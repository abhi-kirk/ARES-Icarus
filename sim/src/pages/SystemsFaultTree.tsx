import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { ICellRendererParams } from "ag-grid-community";
import { ArrowUpRight, RotateCcw, X } from "lucide-react";
import { ChartView } from "../ChartView";
import { pathForSceneId } from "../catalog";
import { FaultTreeCanvas } from "../lab/FaultTreeCanvas";
import {
  computeRpn,
  DFMEA_BASELINE_LABEL,
  DFMEA_ROWS,
  dfmeaSummary,
  rpnBand,
  type DfmeaRow,
  type DfmeaSubsystem,
  type RpnBand,
} from "../lab/dfmeaData";
import {
  analyzeFaultTree,
  betaSensitivity,
  CCF_BETA_MAX,
  DEFAULT_CCF_BETA,
  findNode,
  formatPercent,
  formatProbability,
  PRA_PRIOR_LABEL,
  type FaultNode,
  type FaultTreeAnalysis,
  type InjectionMode,
} from "../lab/faultTree";
import { betaSensitivityOption, importanceBarOption, type ImportanceMetric } from "../lab/faultTreeCharts";
import { ancestorIds, collectGateIds, gateBadge } from "../lab/faultTreeLayout";
import { BASIC_EVENT_COUNT, BASIC_EVENTS, ROCKET_TREE, TOP_EVENT_NAME, TREE_TITLE } from "../lab/rocketTreeData";
import {
  Badge,
  InfoTip,
  KpiTile,
  LabDataGrid,
  LabShell,
  LabSlider,
  SegmentedControl,
  useDrawerFocus,
  type LabGridColumn,
  type LabTone,
} from "../lab/ui";
import { follow, readSearchParam, useSearch } from "../route";
import { sceneById } from "../scenes";

const BETA_SWEEP = [0, 0.025, 0.05, 0.08, 0.1, 0.15, 0.2, 0.25];

type SodOverride = {
  severity: number;
  occurrence: number;
  detection: number;
};

type DfmeaGridRow = DfmeaRow & {
  baselineRpn: number;
  rpn: number;
  soScore: number;
  band: RpnBand;
  mitigated: boolean;
  controlsSummary: string;
  forcedFailed: boolean;
};

type DfmeaRiskMode = "rpn" | "so";
type CutSetFilter = "all" | "order1" | "order2" | "active";

type CutSetGridRow = {
  key: string;
  order: number;
  events: string[];
  eventsLabel: string;
  probability: number;
  contribution: number;
  active: boolean;
};

function eventName(id: string): string {
  if (id.startsWith("ccf:")) {
    const group = id.slice(4);
    if (group === "imu-cluster") return "Shared IMU cluster";
    if (group === "flight-computers") return "Shared flight-computer bus";
    if (group === "ascent-engines") return "Shared ascent-engine feed";
    return `Shared ${group.replace(/-/g, " ")}`;
  }
  return BASIC_EVENTS.find((event) => event.id === id)?.name ?? id;
}

function rpnTone(band: RpnBand): LabTone {
  if (band === "critical") return "critical";
  if (band === "high") return "warn";
  if (band === "moderate") return "accent";
  return "nominal";
}

function rpnBarColor(band: RpnBand): string {
  if (band === "critical") return "#f87171";
  if (band === "high") return "#e2a43a";
  if (band === "moderate") return "#5cb8e4";
  return "#34d399";
}

function subsystemTone(subsystem: DfmeaSubsystem): LabTone {
  if (subsystem === "Propulsion") return "warn";
  if (subsystem === "Tanks & Structures") return "accent";
  if (subsystem === "GNC & Avionics") return "nominal";
  return "neutral";
}

export function SystemsFaultTreePage() {
  const search = useSearch();
  const faultTreeRef = useRef<HTMLElement | null>(null);
  const [selectedId, setSelectedId] = useState("lov");
  const [beta, setBeta] = useState(DEFAULT_CCF_BETA);
  const [probabilities, setProbabilities] = useState<Record<string, number>>({});
  const [injections, setInjections] = useState<Record<string, InjectionMode>>({});
  const [collapsed, setCollapsed] = useState<Record<string, boolean>>(() =>
    Object.fromEntries(collectGateIds(ROCKET_TREE).filter((id) => id !== "lov").map((id) => [id, true])),
  );
  const [orientation, setOrientation] = useState<"ltr" | "ttb">("ltr");
  const [metric, setMetric] = useState<ImportanceMetric>("birnbaum");
  const [activeDfmeaId, setActiveDfmeaId] = useState<string | null>(null);
  const [dfmeaOverrides, setDfmeaOverrides] = useState<Record<string, SodOverride>>({});
  const [dfmeaRiskMode, setDfmeaRiskMode] = useState<DfmeaRiskMode>("rpn");
  const [syncOccurrenceToPra, setSyncOccurrenceToPra] = useState(false);
  const [cutSetFilter, setCutSetFilter] = useState<CutSetFilter>("all");

  const options = useMemo(() => ({ probabilities, injections, beta }), [probabilities, injections, beta]);
  const analysis = useMemo(() => analyzeFaultTree(ROCKET_TREE, options), [options]);
  const selected = findNode(ROCKET_TREE, selectedId);
  const importanceOption = useMemo(() => importanceBarOption(analysis.importance, 12, metric), [analysis.importance, metric]);
  const betaOption = useMemo(
    () => betaSensitivityOption(betaSensitivity(ROCKET_TREE, { probabilities, injections }, BETA_SWEEP)),
    [probabilities, injections],
  );

  const setInjection = useCallback((id: string, mode: InjectionMode) => {
    setInjections((current) => ({ ...current, [id]: mode }));
  }, []);

  const focusBasicEvent = useCallback((eventId: string, scrollToTree: boolean) => {
    const ancestors = ancestorIds(ROCKET_TREE, eventId);
    if (ancestors.length > 0) {
      setCollapsed((current) => {
        const next = { ...current };
        for (const id of ancestors) {
          if (id !== eventId) next[id] = false;
        }
        return next;
      });
    }
    setSelectedId(eventId);
    if (scrollToTree) {
      faultTreeRef.current?.scrollIntoView({ behavior: "smooth", block: "start" });
    }
  }, []);

  useEffect(() => {
    const eventParam = readSearchParam(search, "event");
    if (!eventParam) return;
    if (findNode(ROCKET_TREE, eventParam)) {
      focusBasicEvent(eventParam, false);
    }
  }, [search, focusBasicEvent]);

  useEffect(() => {
    if (!activeDfmeaId) return;
    function onKeyDown(event: KeyboardEvent) {
      if (event.key === "Escape") setActiveDfmeaId(null);
    }
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [activeDfmeaId]);

  const dfmeaGridRows = useMemo<DfmeaGridRow[]>(
    () =>
      DFMEA_ROWS.map((row) => {
        const override = dfmeaOverrides[row.id];
        const severity = override?.severity ?? row.severity;
        const occurrence = override?.occurrence ?? row.occurrence;
        const detection = override?.detection ?? row.detection;
        const baselineRpn = computeRpn(row.severity, row.occurrence, row.detection);
        const rpn = computeRpn(severity, occurrence, detection);
        const soScore = severity * occurrence;
        return {
          ...row,
          severity,
          occurrence,
          detection,
          baselineRpn,
          rpn,
          soScore,
          band: rpnBand(rpn),
          mitigated: rpn !== baselineRpn,
          controlsSummary: `${row.designControls} · ${row.detectionControls}`,
          forcedFailed: injections[row.faultEventId] === "failed",
        };
      }),
    [dfmeaOverrides, injections],
  );

  const summary = useMemo(() => dfmeaSummary(dfmeaGridRows), [dfmeaGridRows]);

  const activeDfmeaBase = useMemo(
    () => (activeDfmeaId ? DFMEA_ROWS.find((row) => row.id === activeDfmeaId) ?? null : null),
    [activeDfmeaId],
  );

  const cutSetRows = useMemo<CutSetGridRow[]>(
    () =>
      analysis.cutSets.map((cut) => ({
        key: cut.events.join("|"),
        order: cut.order,
        events: cut.events,
        eventsLabel: cut.events.map(eventName).join(" · "),
        probability: cut.probability,
        contribution: cut.contribution,
        active: cut.active,
      })),
    [analysis.cutSets],
  );
  const cutSetCounts = useMemo(
    () => ({
      all: cutSetRows.length,
      order1: cutSetRows.filter((c) => c.order === 1).length,
      order2: cutSetRows.filter((c) => c.order === 2).length,
      active: cutSetRows.filter((c) => c.active).length,
    }),
    [cutSetRows],
  );
  const filteredCutSetRows = useMemo(() => {
    if (cutSetFilter === "order1") return cutSetRows.filter((c) => c.order === 1);
    if (cutSetFilter === "order2") return cutSetRows.filter((c) => c.order === 2);
    if (cutSetFilter === "active") return cutSetRows.filter((c) => c.active);
    return cutSetRows;
  }, [cutSetRows, cutSetFilter]);

  const applySyncedProbability = useCallback((row: DfmeaRow, nextOccurrence: number, enabled: boolean) => {
    const basic = BASIC_EVENTS.find((ev) => ev.id === row.faultEventId);
    if (!basic) return;
    setProbabilities((current) => {
      const next = { ...current };
      if (!enabled || nextOccurrence === row.occurrence) {
        delete next[row.faultEventId];
      } else {
        const ratio = nextOccurrence / Math.max(1, row.occurrence);
        next[row.faultEventId] = Math.min(0.25, Math.max(0, basic.p * ratio));
      }
      return next;
    });
  }, []);

  const dfmeaColumns = useMemo<LabGridColumn<DfmeaGridRow>[]>(
    () => [
      {
        field: "subsystem",
        headerName: "Subsystem",
        minWidth: 168,
        maxWidth: 176,
        flex: 0,
        cellRenderer: (params: ICellRendererParams<DfmeaGridRow, DfmeaSubsystem>) => {
          const val = params.value;
          if (!val) return "—";
          return <Badge tone={subsystemTone(val)}>{val}</Badge>;
        },
      },
      {
        field: "component",
        headerName: "Component",
        minWidth: 148,
        flex: 0.9,
        cellRenderer: (params: ICellRendererParams<DfmeaGridRow, string>) => {
          const row = params.data;
          if (!row) return "—";
          return (
            <span className="flex items-center gap-1.5 truncate font-medium text-[#f5f5f5]" title={row.component}>
              {row.forcedFailed ? <span className="h-2 w-2 shrink-0 rounded-full bg-[#f87171]" aria-label="Forced failed" /> : null}
              <span className="truncate">{row.component}</span>
            </span>
          );
        },
      },
      {
        field: "failureMode",
        headerName: "Failure mode",
        minWidth: 168,
        flex: 1.15,
      },
      {
        field: "potentialCause",
        headerName: "Potential cause",
        minWidth: 156,
        flex: 1.05,
      },
      {
        field: "severity",
        headerName: "S",
        minWidth: 96,
        maxWidth: 104,
        flex: 0,
        filter: false,
        cellClass: "ls-num",
        cellRenderer: (params: ICellRendererParams<DfmeaGridRow, number>) => {
          const val = params.value;
          if (val === undefined || val === null) return "—";
          return (
            <span className="inline-flex items-center gap-1">
              <span>{val}</span>
              {val >= 9 ? <Badge tone="critical">Crit</Badge> : null}
            </span>
          );
        },
      },
      {
        field: "occurrence",
        headerName: "O",
        minWidth: 48,
        maxWidth: 52,
        flex: 0,
        filter: false,
        cellClass: "ls-num",
      },
      {
        field: "detection",
        headerName: "D",
        minWidth: 48,
        maxWidth: 52,
        flex: 0,
        filter: false,
        cellClass: "ls-num",
      },
      {
        field: dfmeaRiskMode === "so" ? "soScore" : "rpn",
        headerName: dfmeaRiskMode === "so" ? "S×O" : "RPN",
        sort: "desc",
        minWidth: 124,
        maxWidth: 136,
        flex: 0,
        filter: false,
        cellClass: "ls-num",
        cellRenderer: (params: ICellRendererParams<DfmeaGridRow, number>) => {
          const row = params.data;
          if (!row) return "—";
          if (dfmeaRiskMode === "so") {
            const pct = Math.max(4, Math.min(100, row.soScore));
            const tone: LabTone =
              row.severity >= 9 && row.occurrence >= 5
                ? "critical"
                : row.soScore >= 40
                  ? "warn"
                  : row.soScore >= 20
                    ? "accent"
                    : "nominal";
            const color =
              tone === "critical" ? "#f87171" : tone === "warn" ? "#e2a43a" : tone === "accent" ? "#5cb8e4" : "#34d399";
            return (
              <div className="flex w-full items-center gap-2">
                <Badge tone={tone}>{row.soScore}</Badge>
                <div className="h-1.5 flex-1 overflow-hidden rounded-full bg-[rgba(245,245,245,0.1)]" aria-hidden="true">
                  <div className="h-full rounded-full" style={{ width: `${pct}%`, background: color }} />
                </div>
              </div>
            );
          }
          const pct = Math.max(4, Math.min(100, Math.round((row.rpn / 300) * 100)));
          return (
            <div className="flex w-full items-center gap-2">
              <Badge tone={rpnTone(row.band)}>{row.rpn}</Badge>
              <div className="h-1.5 flex-1 overflow-hidden rounded-full bg-[rgba(245,245,245,0.1)]" aria-hidden="true">
                <div
                  className="h-full rounded-full"
                  style={{ width: `${pct}%`, background: rpnBarColor(row.band) }}
                />
              </div>
            </div>
          );
        },
      },
      {
        field: "controlsSummary",
        headerName: "Controls",
        minWidth: 168,
        flex: 1.05,
      },
      {
        field: "recommendedAction",
        headerName: "Mitigation",
        minWidth: 156,
        flex: 1.0,
      },
      {
        headerName: "Fault tree",
        colId: "inspectAction",
        minWidth: 96,
        maxWidth: 104,
        flex: 0,
        sortable: false,
        filter: false,
        floatingFilter: false,
        cellRenderer: (params: ICellRendererParams<DfmeaGridRow>) => {
          const row = params.data;
          if (!row) return null;
          return (
            <button
              type="button"
              className="inline-flex h-7 items-center gap-1 rounded-md border border-[rgba(92,184,228,0.35)] bg-[rgba(92,184,228,0.1)] px-2 font-mono text-[11px] text-[#e0f2fe] hover:bg-[rgba(92,184,228,0.2)] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
              aria-label={`Inspect ${row.component} in Fault Tree`}
              onClick={(event) => {
                event.stopPropagation();
                focusBasicEvent(row.faultEventId, true);
              }}
            >
              <span>Inspect</span>
              <ArrowUpRight size={12} aria-hidden="true" />
            </button>
          );
        },
      },
    ],
    [focusBasicEvent, dfmeaRiskMode],
  );

  const cutSetColumns = useMemo<LabGridColumn<CutSetGridRow>[]>(
    () => [
      {
        field: "order",
        headerName: "Order",
        minWidth: 82,
        maxWidth: 96,
        flex: 0,
        cellClass: "ls-num",
      },
      {
        field: "eventsLabel",
        headerName: "Minimal cut set",
        minWidth: 260,
        flex: 2.2,
      },
      {
        field: "probability",
        headerName: "P(cut)",
        minWidth: 120,
        flex: 0.9,
        cellClass: "ls-num",
        valueFormatter: (params) => (typeof params.value === "number" ? formatProbability(params.value) : "—"),
      },
      {
        field: "contribution",
        headerName: "Contribution",
        minWidth: 120,
        flex: 0.9,
        cellClass: "ls-num",
        valueFormatter: (params) => (typeof params.value === "number" ? formatPercent(params.value) : "—"),
      },
      {
        field: "active",
        headerName: "Active",
        minWidth: 108,
        maxWidth: 132,
        flex: 0.6,
        cellRenderer: (params: ICellRendererParams<CutSetGridRow, boolean>) => {
          const active = params.value === true;
          return <Badge tone={active ? "critical" : "neutral"}>{active ? "Active" : "Quiet"}</Badge>;
        },
      },
    ],
    [],
  );

  function focusSubsystemBranch(gateId: string) {
    const allGates = collectGateIds(ROCKET_TREE).filter((id) => id !== "lov");
    const targetNode = findNode(ROCKET_TREE, gateId);
    const openIds = new Set(targetNode ? collectGateIds(targetNode) : [gateId]);
    setCollapsed(Object.fromEntries(allGates.map((id) => [id, !openIds.has(id)])));
    setSelectedId(gateId);
  }

  function resetLab() {
    setBeta(DEFAULT_CCF_BETA);
    setProbabilities({});
    setInjections({});
    setDfmeaOverrides({});
    setActiveDfmeaId(null);
    setCollapsed(Object.fromEntries(collectGateIds(ROCKET_TREE).filter((id) => id !== "lov").map((id) => [id, true])));
    setSelectedId("lov");
  }

  return (
    <LabShell
      active="systems"
      title="Fault Tree & DFMEA"
      subtitle={`${TREE_TITLE}: ${BASIC_EVENT_COUNT} basic events under ${TOP_EVENT_NAME}.`}
      infoTitle="How this fault tree is solved"
      infoBody={
        <>
          <p>
            The tree starts at the lost mission and walks down to hardware. An OR gate fails when any child fails, an AND
            gate fails only when every child fails, and a 2-of-3 vote fails when two of the three lanes fail.
          </p>
          <p>
            {PRA_PRIOR_LABEL}. Each prior is a lab number you can move. β is the share of a redundant group’s failure rate
            that arrives as one shared cause. Birnbaum importance is how much P(LOV) moves when that event is forced failed
            versus forced working. Fussell-Vesely is the share of current risk that disappears if the event cannot fail.
          </p>
        </>
      }
      kpis={
        <>
          <KpiTile label="P(LOV)" value={formatPercent(analysis.pLov)} sub="Top-event probability" tone="accent" />
          <KpiTile label="Minimal cut sets" value={String(analysis.cutSets.length)} sub="Single & dual failure paths" />
          <KpiTile
            label="Order-1 cuts"
            value={String(analysis.orderOne.length)}
            sub="Single-point losses"
            tone={analysis.orderOne.length > 0 ? "warn" : "nominal"}
          />
          <KpiTile
            label="Critical DFMEA"
            value={`${summary.criticalCount} / ${summary.total}`}
            sub={`RPN ≥ 200 · Peak ${summary.maxRpn}`}
            tone={summary.criticalCount > 0 ? "critical" : "nominal"}
          />
        </>
      }
    >
      <section
        ref={faultTreeRef}
        className="grid min-h-[620px] grid-cols-1 gap-3 lg:grid-cols-[minmax(0,1.45fr)_minmax(280px,0.72fr)]"
        aria-label="Fault tree workspace"
      >
        <div className="ft-tree relative flex min-h-[560px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
          <div className="z-20 flex flex-wrap items-end gap-2 border-b border-[rgba(245,245,245,0.11)] bg-[rgba(16,20,27,0.88)] p-2.5 backdrop-blur-[14px]">
            <div className="min-w-[180px] flex-1">
              <LabSlider
                label="Common-cause β"
                valueText={beta.toFixed(2)}
                value={beta}
                min={0}
                max={CCF_BETA_MAX}
                step={0.01}
                ariaLabel="Common-cause beta"
                info={
                  <p>
                    β is the share of a redundant group’s failure rate that arrives as one shared cause. At β = 0 the lanes
                    are independent. Raising β puts a single shared cut in front of the 2-of-3 votes.
                  </p>
                }
                onChange={setBeta}
              />
            </div>
            <SegmentedControl
              ariaLabel="Tree orientation"
              compact
              value={orientation}
              options={[
                { value: "ltr", label: "Left to right" },
                { value: "ttb", label: "Top down" },
              ]}
              onChange={setOrientation}
            />
            <button
              type="button"
              className="h-8 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
              onClick={resetLab}
            >
              Reset
            </button>
            <button
              type="button"
              className="h-8 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
              onClick={() => setCollapsed({})}
            >
              Expand all
            </button>
            <button
              type="button"
              className="h-8 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
              onClick={() =>
                setCollapsed(Object.fromEntries(collectGateIds(ROCKET_TREE).filter((id) => id !== "lov").map((id) => [id, true])))
              }
            >
              Collapse gates
            </button>
          </div>
          {ROCKET_TREE.kind === "gate" ? (
            <div
              className="z-10 flex flex-wrap items-center gap-1.5 border-b border-[rgba(245,245,245,0.08)] bg-[rgba(12,16,23,0.85)] px-2.5 py-1.5"
              aria-label="Focus subsystem branch"
            >
              <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Focus branch:</span>
              {ROCKET_TREE.children.map((child) => {
                const isFocused = collapsed[child.id] === false && selectedId === child.id;
                return (
                  <button
                    key={child.id}
                    type="button"
                    className={
                      isFocused
                        ? "rounded-full border border-[rgba(92,184,228,0.5)] bg-[rgba(92,184,228,0.16)] px-2.5 py-0.5 font-mono text-[11px] text-[#e0f2fe]"
                        : "rounded-full border border-[rgba(245,245,245,0.14)] bg-[#161b24] px-2.5 py-0.5 font-mono text-[11px] text-[#cbd5e1] hover:border-[rgba(245,245,245,0.28)] hover:text-[#f5f5f5]"
                    }
                    onClick={() => focusSubsystemBranch(child.id)}
                  >
                    {child.name}
                  </button>
                );
              })}
            </div>
          ) : null}
          <div className="h-[440px] min-h-[400px] flex-1 md:h-[680px] md:min-h-[520px]">
            <FaultTreeCanvas
              tree={ROCKET_TREE}
              analysis={analysis}
              injections={injections}
              collapsed={collapsed}
              selectedId={selectedId}
              orientation={orientation}
              onSelect={setSelectedId}
              onToggle={(id) => setCollapsed((current) => ({ ...current, [id]: !current[id] }))}
              onForce={(id) => setInjection(id, injections[id] === "failed" ? "nominal" : "failed")}
            />
          </div>
        </div>

        <Inspector
          node={selected}
          analysis={analysis}
          probabilities={probabilities}
          injections={injections}
          collapsed={collapsed}
          beta={beta}
          onProbability={(id, value) => setProbabilities((current) => ({ ...current, [id]: value }))}
          onInjection={setInjection}
          onToggleGate={(id) => setCollapsed((current) => ({ ...current, [id]: !current[id] }))}
          onSelectChild={(id) => focusBasicEvent(id, false)}
          onBeta={setBeta}
        />
      </section>

      <section aria-label="DFMEA Matrix">
        <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-1.5">
            <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">DFMEA Matrix</h2>
            <InfoTip label="About the DFMEA Matrix" title="Design FMEA & RPN scoring">
              <p>{DFMEA_BASELINE_LABEL}</p>
              <p>
                Risk Priority Number is RPN = Severity × Occurrence × Detection (1–10 each). Bands: Critical ≥ 200,
                High 100–199, Moderate 50–99, Low &lt; 50. Click any row to open the What-If Mitigation Drawer and
                simulate design or test improvements, or click Inspect to jump straight to that event in the Fault Tree.
              </p>
            </InfoTip>
          </div>
          <div className="flex flex-wrap items-center gap-2">
            <SegmentedControl
              ariaLabel="DFMEA risk ranking view"
              compact
              value={dfmeaRiskMode}
              options={[
                { value: "rpn", label: "RPN (S×O×D)" },
                { value: "so", label: "Criticality (S×O)" },
              ]}
              onChange={setDfmeaRiskMode}
            />
            <Badge tone="critical">S ≥ 9: {dfmeaGridRows.filter((r) => r.severity >= 9).length}</Badge>
            <Badge tone={summary.criticalCount > 0 ? "critical" : "nominal"}>Critical: {summary.criticalCount}</Badge>
            <Badge tone={summary.highCount > 0 ? "warn" : "neutral"}>High: {summary.highCount}</Badge>
            <Badge tone="accent">Mean RPN: {summary.meanRpn.toFixed(0)}</Badge>
            {summary.topSubsystem ? (
              <Badge tone="neutral">
                Top risk: {summary.topSubsystem.subsystem} ({summary.topSubsystem.totalRpn})
              </Badge>
            ) : null}
          </div>
        </div>

        <LabDataGrid
          rowData={dfmeaGridRows}
          columnDefs={dfmeaColumns}
          floatingFilters
          quickFilter
          csvExport
          csvFileName="methalox-dfmea.csv"
          ariaLabel="Methalox booster DFMEA matrix"
          getRowId={(row) => row.id}
          selectedRowId={activeDfmeaId}
          getRowClass={(row) => (row.forcedFailed ? "is-fail" : undefined)}
          onRowClick={(row) => {
            focusBasicEvent(row.faultEventId, false);
            setActiveDfmeaId((prev) => (prev === row.id ? null : row.id));
          }}
        />
      </section>

      <section className="grid grid-cols-1 gap-3 lg:grid-cols-2" aria-label="PRA charts">
        <div className="ft-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
          <div className="flex items-center justify-between gap-2 px-3 pt-2">
            <p className="ft-chart-label m-0">Importance</p>
            <div className="flex items-center gap-1.5">
              <SegmentedControl
                ariaLabel="Importance metric"
                compact
                value={metric}
                options={[
                  { value: "birnbaum", label: "Birnbaum" },
                  { value: "fussellVesely", label: "Fussell-Vesely" },
                ]}
                onChange={setMetric}
              />
              <InfoTip label="About importance measures" title="Importance measures">
                <p>
                  Birnbaum importance is how much P(LOV) moves when that event is forced failed versus forced working.
                  Fussell-Vesely importance is the share of current risk that disappears if the event cannot fail. The two
                  scales are shown one at a time so the smaller Fussell-Vesely bars stay readable.
                </p>
              </InfoTip>
            </div>
          </div>
          <ChartView option={importanceOption} />
        </div>
        <div className="ft-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
          <div className="flex items-center gap-1.5 px-3 pt-2">
            <p className="ft-chart-label m-0">Common-cause β sensitivity, P(LOV)</p>
            <InfoTip label="About beta sensitivity" title="Common-cause β">
              <p>
                The curve is P(LOV) as β sweeps from 0 to 0.25. A rising curve means shared causes, not independent lane
                failures, dominate the redundant votes.
              </p>
            </InfoTip>
          </div>
          <ChartView option={betaOption} />
        </div>
      </section>

      <section aria-label="Minimal cut sets">
        <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-1.5">
            <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">Minimal cut sets</h2>
            <InfoTip label="About minimal cut sets" title="Minimal cut sets">
              <p>
                A cut set is a combination of basic events that is enough to lose the mission. A minimal cut set drops any
                event that is not required. Order-1 cuts are single-point losses. Active means every event in the cut is
                currently forced failed.
              </p>
            </InfoTip>
          </div>
          <SegmentedControl
            ariaLabel="Cut-set filter"
            compact
            value={cutSetFilter}
            options={[
              { value: "all", label: "All", count: cutSetCounts.all },
              { value: "order1", label: "Order-1 (Single-Point)", count: cutSetCounts.order1 },
              { value: "order2", label: "Order-2", count: cutSetCounts.order2 },
              { value: "active", label: "Active", count: cutSetCounts.active },
            ]}
            onChange={setCutSetFilter}
          />
        </div>
        <LabDataGrid
          className="ft-table"
          rowData={filteredCutSetRows}
          columnDefs={cutSetColumns}
          quickFilter
          csvExport
          csvFileName="minimal-cut-sets.csv"
          ariaLabel="Minimal cut sets"
          getRowId={(row) => row.key}
          getRowClass={(row) => (row.active ? "is-selected" : undefined)}
          onRowClick={(row) => {
            const target = row.events.find((id) => !id.startsWith("ccf:"));
            if (target) focusBasicEvent(target, true);
          }}
        />
      </section>

      {activeDfmeaBase ? (
        <MitigationDrawer
          row={activeDfmeaBase}
          override={dfmeaOverrides[activeDfmeaBase.id]}
          forcedFailed={injections[activeDfmeaBase.faultEventId] === "failed"}
          syncOccurrenceToPra={syncOccurrenceToPra}
          linkedBaseP={BASIC_EVENTS.find((ev) => ev.id === activeDfmeaBase.faultEventId)?.p ?? null}
          linkedLiveP={
            probabilities[activeDfmeaBase.faultEventId] ??
            BASIC_EVENTS.find((ev) => ev.id === activeDfmeaBase.faultEventId)?.p ??
            null
          }
          pLov={analysis.pLov}
          onToggleSync={(enabled) => {
            setSyncOccurrenceToPra(enabled);
            const currentO = dfmeaOverrides[activeDfmeaBase.id]?.occurrence ?? activeDfmeaBase.occurrence;
            applySyncedProbability(activeDfmeaBase, currentO, enabled);
          }}
          onChange={(next) => {
            setDfmeaOverrides((current) => ({
              ...current,
              [activeDfmeaBase.id]: next,
            }));
            if (syncOccurrenceToPra) {
              applySyncedProbability(activeDfmeaBase, next.occurrence, true);
            }
          }}
          onReset={() => {
            setDfmeaOverrides((current) => {
              const next = { ...current };
              delete next[activeDfmeaBase.id];
              return next;
            });
            if (syncOccurrenceToPra) {
              applySyncedProbability(activeDfmeaBase, activeDfmeaBase.occurrence, false);
            }
          }}
          onInspectInTree={() => focusBasicEvent(activeDfmeaBase.faultEventId, true)}
          onToggleForceFailed={() => {
            const isFailed = injections[activeDfmeaBase.faultEventId] === "failed";
            setInjection(activeDfmeaBase.faultEventId, isFailed ? "nominal" : "failed");
            focusBasicEvent(activeDfmeaBase.faultEventId, false);
          }}
          onClose={() => setActiveDfmeaId(null)}
        />
      ) : null}
    </LabShell>
  );
}

function MitigationDrawer({
  row,
  override,
  forcedFailed,
  syncOccurrenceToPra,
  linkedBaseP,
  linkedLiveP,
  pLov,
  onToggleSync,
  onChange,
  onReset,
  onInspectInTree,
  onToggleForceFailed,
  onClose,
}: {
  row: DfmeaRow;
  override: SodOverride | undefined;
  forcedFailed: boolean;
  syncOccurrenceToPra: boolean;
  linkedBaseP: number | null;
  linkedLiveP: number | null;
  pLov: number;
  onToggleSync: (enabled: boolean) => void;
  onChange: (next: SodOverride) => void;
  onReset: () => void;
  onInspectInTree: () => void;
  onToggleForceFailed: () => void;
  onClose: () => void;
}) {
  const drawerRef = useRef<HTMLElement>(null);
  useDrawerFocus(true, drawerRef);
  const s = override?.severity ?? row.severity;
  const o = override?.occurrence ?? row.occurrence;
  const d = override?.detection ?? row.detection;
  const baselineRpn = computeRpn(row.severity, row.occurrence, row.detection);
  const currentRpn = computeRpn(s, o, d);
  const baselineBand = rpnBand(baselineRpn);
  const currentBand = rpnBand(currentRpn);
  const delta = currentRpn - baselineRpn;
  const pctReduction = baselineRpn > 0 ? Math.round(((baselineRpn - currentRpn) / baselineRpn) * 100) : 0;
  const hasOverride = s !== row.severity || o !== row.occurrence || d !== row.detection;

  return (
    <aside
      ref={drawerRef}
      role="dialog"
      tabIndex={-1}
      className="fixed right-4 top-16 z-40 max-h-[calc(100dvh-5rem)] w-[min(440px,calc(100vw-2rem))] overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.18)] bg-[rgba(16,20,27,0.96)] p-4 shadow-[0_24px_56px_rgba(0,0,0,0.65)] backdrop-blur-[16px]"
      aria-label="What-If Mitigation Drawer"
    >
      <div className="flex items-start justify-between gap-2">
        <div className="min-w-0">
          <div className="flex flex-wrap items-center gap-1.5">
            <span className="font-mono text-[11px] text-[#94a3b8]">{row.id}</span>
            <Badge tone={subsystemTone(row.subsystem)}>{row.subsystem}</Badge>
            {forcedFailed ? (
              <Badge tone="critical" dot>
                Forced failed
              </Badge>
            ) : null}
          </div>
          <h2 className="mt-1 mb-0 text-[1.05rem] font-semibold text-[#f5f5f5]">{row.component}</h2>
        </div>
        <button
          type="button"
          className="inline-flex h-7 w-7 shrink-0 items-center justify-center rounded-md border border-[rgba(245,245,245,0.14)] bg-transparent text-[#94a3b8] hover:border-[rgba(245,245,245,0.28)] hover:text-[#f5f5f5] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
          aria-label="Close mitigation drawer"
          onClick={onClose}
        >
          <X size={14} aria-hidden="true" />
        </button>
      </div>

      <div className="mt-3 grid grid-cols-2 gap-2">
        <div className="rounded-lg border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-2.5">
          <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Baseline RPN</span>
          <div className="mt-1 flex items-center gap-2">
            <strong className="font-mono text-[1.15rem] tabular-nums text-[#cbd5e1]">{baselineRpn}</strong>
            <Badge tone={rpnTone(baselineBand)}>{baselineBand}</Badge>
          </div>
          <span className="mt-0.5 block font-mono text-[11px] tabular-nums text-[#94a3b8]">
            S {row.severity} × O {row.occurrence} × D {row.detection}
          </span>
        </div>

        <div className="rounded-lg border border-[rgba(245,245,245,0.15)] bg-[#161b24] p-2.5">
          <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Simulated RPN</span>
          <div className="mt-1 flex items-center gap-2">
            <strong className="font-mono text-[1.15rem] tabular-nums text-[#f5f5f5]">{currentRpn}</strong>
            <Badge tone={rpnTone(currentBand)}>{currentBand}</Badge>
          </div>
          <span
            className={`mt-0.5 block font-mono text-[11px] tabular-nums ${
              delta < 0 ? "text-[#34d399]" : delta > 0 ? "text-[#f87171]" : "text-[#94a3b8]"
            }`}
          >
            {delta === 0
              ? "No change"
              : delta < 0
                ? `${delta} (${pctReduction}% risk cut)`
                : `+${delta} (+${Math.abs(pctReduction)}%)`}
          </span>
        </div>
      </div>

      <div className="mt-3 flex flex-col gap-2.5 rounded-lg border border-[rgba(245,245,245,0.11)] bg-[#0c1017] p-3">
        <div className="flex items-center justify-between gap-2">
          <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
            What-if mitigation sliders
          </span>
          {hasOverride ? (
            <button
              type="button"
              className="inline-flex items-center gap-1 rounded border border-[rgba(245,245,245,0.14)] bg-[#161b24] px-2 py-0.5 font-mono text-[11px] text-[#cbd5e1] hover:text-[#f5f5f5]"
              onClick={onReset}
            >
              <RotateCcw size={11} aria-hidden="true" />
              <span>Reset S/O/D</span>
            </button>
          ) : null}
        </div>
        <LabSlider
          label="Severity (S)"
          valueText={`${s} / 10`}
          value={s}
          min={1}
          max={10}
          step={1}
          ariaLabel="Severity rating"
          onChange={(value) => onChange({ severity: value, occurrence: o, detection: d })}
        />
        <LabSlider
          label="Occurrence (O)"
          valueText={`${o} / 10`}
          value={o}
          min={1}
          max={10}
          step={1}
          ariaLabel="Occurrence rating"
          onChange={(value) => onChange({ severity: s, occurrence: value, detection: d })}
        />
        <LabSlider
          label="Detection (D)"
          valueText={`${d} / 10`}
          value={d}
          min={1}
          max={10}
          step={1}
          ariaLabel="Detection rating"
          onChange={(value) => onChange({ severity: s, occurrence: o, detection: value })}
        />
        <div className="mt-1 border-t border-[rgba(245,245,245,0.09)] pt-2">
          <button
            type="button"
            role="switch"
            aria-checked={syncOccurrenceToPra}
            onClick={() => onToggleSync(!syncOccurrenceToPra)}
            className={
              syncOccurrenceToPra
                ? "flex w-full items-center justify-between gap-2 rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2.5 py-1.5 text-left text-[11.5px] text-[#e0f2fe]"
                : "flex w-full items-center justify-between gap-2 rounded-md border border-[rgba(245,245,245,0.12)] bg-[#161b24] px-2.5 py-1.5 text-left text-[11.5px] text-[#cbd5e1]"
            }
          >
            <span>Sync O change → Fault Tree prior p</span>
            <Badge tone={syncOccurrenceToPra ? "accent" : "neutral"}>{syncOccurrenceToPra ? "On" : "Off"}</Badge>
          </button>
          {linkedBaseP !== null && linkedLiveP !== null ? (
            <p className="mb-0 mt-1 font-mono text-[10.5px] tabular-nums text-[#94a3b8]">
              Linked event prior p: {linkedBaseP.toExponential(2)}
              {syncOccurrenceToPra && linkedLiveP !== linkedBaseP ? (
                <>
                  {" → "}
                  <strong className="text-[#5cb8e4]">{linkedLiveP.toExponential(2)}</strong>
                </>
              ) : (
                " (baseline)"
              )}
            </p>
          ) : null}
        </div>
      </div>

      <div className="mt-3 flex flex-wrap gap-2">
        <button
          type="button"
          className="inline-flex h-8 flex-1 items-center justify-center gap-1.5 rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.14)] px-3 text-[12px] font-medium text-[#e0f2fe] hover:bg-[rgba(92,184,228,0.22)] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
          onClick={onInspectInTree}
        >
          <span>Inspect in Fault Tree</span>
          <ArrowUpRight size={13} aria-hidden="true" />
        </button>
        <button
          type="button"
          className={
            forcedFailed
              ? "inline-flex h-8 flex-1 items-center justify-center rounded-md border border-[rgba(52,211,153,0.45)] bg-[rgba(52,211,153,0.12)] px-3 text-[12px] font-medium text-[#a7f3d0] hover:bg-[rgba(52,211,153,0.2)] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
              : "inline-flex h-8 flex-1 items-center justify-center rounded-md border border-[rgba(248,113,113,0.45)] bg-[rgba(248,113,113,0.12)] px-3 text-[12px] font-medium text-[#fecaca] hover:bg-[rgba(248,113,113,0.2)] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
          }
          onClick={onToggleForceFailed}
        >
          {forcedFailed ? "Restore nominal in Fault Tree" : "Force failed in Fault Tree"}
        </button>
      </div>
      <p className="mt-2 mb-0 font-mono text-[11px] tabular-nums text-[#94a3b8]">
        Live top-event P(LOV): <strong className="text-[#f5f5f5]">{formatPercent(pLov)}</strong>
      </p>

      <dl className="mt-3 mb-0 grid gap-2.5 border-t border-[rgba(245,245,245,0.1)] pt-3">
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Failure mode</dt>
          <dd className="m-0 mt-0.5 text-[13px] leading-relaxed text-[#f5f5f5]">{row.failureMode}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Potential effect</dt>
          <dd className="m-0 mt-0.5 text-[13px] leading-relaxed text-[#cbd5e1]">{row.potentialEffect}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Potential cause</dt>
          <dd className="m-0 mt-0.5 text-[13px] leading-relaxed text-[#cbd5e1]">{row.potentialCause}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Design controls</dt>
          <dd className="m-0 mt-0.5 text-[13px] leading-relaxed text-[#cbd5e1]">{row.designControls}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Detection controls</dt>
          <dd className="m-0 mt-0.5 text-[13px] leading-relaxed text-[#cbd5e1]">{row.detectionControls}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Recommended mitigation</dt>
          <dd className="m-0 mt-0.5 text-[13px] leading-relaxed text-[#e0f2fe]">{row.recommendedAction}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Cited flight mishap</dt>
          <dd className="m-0 mt-0.5 font-mono text-[12px] text-[#cbd5e1]">
            {row.citedMishap ? (
              (() => {
                const tag = row.citedMishap.split(" · ")[0].trim();
                const href = `/lab/failures?tag=${encodeURIComponent(tag)}`;
                return (
                  <a
                    href={href}
                    onClick={(event) => follow(event, href)}
                    className="inline-flex items-center gap-1 text-[#5cb8e4] no-underline hover:underline"
                  >
                    <span>{row.citedMishap}</span>
                    <ArrowUpRight size={12} aria-hidden="true" />
                  </a>
                );
              })()
            ) : (
              "—"
            )}
          </dd>
        </div>
      </dl>
    </aside>
  );
}

function Inspector({
  node,
  analysis,
  probabilities,
  injections,
  collapsed,
  beta,
  onProbability,
  onInjection,
  onToggleGate,
  onSelectChild,
  onBeta,
}: {
  node: FaultNode | null;
  analysis: FaultTreeAnalysis;
  probabilities: Record<string, number>;
  injections: Record<string, InjectionMode>;
  collapsed: Record<string, boolean>;
  beta: number;
  onProbability: (id: string, value: number) => void;
  onInjection: (id: string, mode: InjectionMode) => void;
  onToggleGate: (id: string) => void;
  onSelectChild: (id: string) => void;
  onBeta: (value: number) => void;
}) {
  if (!node) {
    return (
      <aside className="sticky top-14 max-h-[calc(100dvh-5rem)] overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-4">
        <p className="m-0 text-[13px] text-[#94a3b8]">Select a gate or a basic event.</p>
      </aside>
    );
  }

  if (node.kind === "gate") {
    const p = analysis.nodeProbability[node.id] ?? analysis.nodeProbability[`${node.id}-ccf`] ?? 0;
    const isCollapsed = collapsed[node.id] === true;
    const childRows = node.children
      .map((child) => ({
        child,
        p: analysis.nodeProbability[child.id] ?? analysis.nodeProbability[`${child.id}-ccf`] ?? (child.kind === "basic" ? child.p : 0),
      }))
      .sort((a, b) => b.p - a.p);
    return (
      <aside
        className="sticky top-14 flex max-h-[calc(100dvh-5rem)] flex-col gap-3 overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-4"
        aria-label="Gate inspector"
      >
        <div className="flex items-start justify-between gap-2">
          <h2 className="m-0 text-[1.05rem] font-semibold text-[#f5f5f5]">{node.name}</h2>
          <Badge tone="accent">{gateBadge({ gate: node.gate, k: node.k, childCount: node.children.length })}</Badge>
        </div>
        <div className="flex flex-wrap items-center justify-between gap-2">
          <p className="m-0 font-mono text-[12px] tabular-nums text-[#94a3b8]">P = {formatProbability(p)}</p>
          {node.id !== "lov" ? (
            <button
              type="button"
              className="rounded-md border border-[rgba(92,184,228,0.4)] bg-[rgba(92,184,228,0.12)] px-2.5 py-1 font-mono text-[11px] text-[#e0f2fe] hover:bg-[rgba(92,184,228,0.2)]"
              onClick={() => onToggleGate(node.id)}
            >
              {isCollapsed ? `Expand (+${node.children.length})` : "Collapse branch"}
            </button>
          ) : null}
        </div>
        <p className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">{node.role}</p>
        {node.ccfGroup ? (
          <LabSlider
            label="Group β"
            valueText={beta.toFixed(2)}
            value={beta}
            min={0}
            max={CCF_BETA_MAX}
            step={0.01}
            ariaLabel="Group common-cause beta"
            onChange={onBeta}
          />
        ) : null}
        <div className="border-t border-[rgba(245,245,245,0.1)] pt-3">
          <div className="mb-2 flex items-center justify-between">
            <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
              Direct children ({childRows.length})
            </span>
            <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Live P</span>
          </div>
          <ul className="m-0 flex list-none flex-col gap-1.5 p-0">
            {childRows.map(({ child, p: childP }) => (
              <li key={child.id}>
                <button
                  type="button"
                  className="flex w-full items-center justify-between gap-2 rounded-md border border-[rgba(245,245,245,0.1)] bg-[#161b24] px-2.5 py-2 text-left hover:border-[rgba(92,184,228,0.45)]"
                  onClick={() => onSelectChild(child.id)}
                >
                  <div className="min-w-0">
                    <span className="block truncate text-[12.5px] font-medium text-[#f5f5f5]">{child.name}</span>
                    <span className="font-mono text-[10px] text-[#94a3b8]">
                      {child.kind === "gate"
                        ? `${gateBadge({ gate: child.gate, k: child.k, childCount: child.children.length })} · ${child.children.length} items`
                        : "Basic event"}
                    </span>
                  </div>
                  <span className="shrink-0 font-mono text-[11px] tabular-nums text-[#5cb8e4]">
                    {formatProbability(childP)}
                  </span>
                </button>
              </li>
            ))}
          </ul>
        </div>
      </aside>
    );
  }

  const scene = sceneById(node.dynamicsSceneId);
  const path = pathForSceneId(node.dynamicsSceneId);
  const p = probabilities[node.id] ?? node.p;
  const mode = injections[node.id] ?? "nominal";
  const importance = analysis.importance.find((row) => row.id === node.id);

  return (
    <aside
      className="sticky top-14 flex max-h-[calc(100dvh-5rem)] flex-col gap-3 overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-4"
      aria-label="Basic event inspector"
    >
      <div className="flex items-start justify-between gap-2">
        <h2 className="m-0 text-[1.05rem] font-semibold text-[#f5f5f5]">{node.name}</h2>
        <Badge tone={mode === "failed" ? "critical" : mode === "degraded" ? "warn" : "nominal"} dot>
          {mode === "nominal" ? "Nominal" : mode === "degraded" ? "Degraded" : "Forced failed"}
        </Badge>
      </div>
      <p className="m-0 font-mono text-[12px] tabular-nums text-[#94a3b8]">
        Live p = {formatProbability(analysis.nodeProbability[node.id] ?? p)}
      </p>
      <dl className="m-0 grid gap-2">
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Role</dt>
          <dd className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">{node.role}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Failure mechanism</dt>
          <dd className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">{node.mechanism}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Observable signature</dt>
          <dd className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">{node.signature}</dd>
        </div>
      </dl>
      <LabSlider
        label="Prior p"
        valueText={p.toExponential(2)}
        value={Math.min(0.02, p)}
        min={0}
        max={0.02}
        step={0.00005}
        ariaLabel="Basic event probability"
        info={<p>{PRA_PRIOR_LABEL}.</p>}
        onChange={(value) => onProbability(node.id, value)}
      />
      <SegmentedControl
        ariaLabel="Fault injection"
        value={mode}
        options={[
          { value: "nominal", label: "Nominal" },
          { value: "degraded", label: "Degraded 10×" },
          { value: "failed", label: "Forced failed" },
        ]}
        onChange={(value) => onInjection(node.id, value)}
      />
      {importance ? (
        <div className="grid grid-cols-3 gap-2">
          <div className="rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2 py-1.5">
            <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Birnbaum</span>
            <strong className="font-mono text-[13px] tabular-nums text-[#f5f5f5]">{importance.birnbaum.toFixed(3)}</strong>
          </div>
          <div className="rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2 py-1.5">
            <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">FV</span>
            <strong className="font-mono text-[13px] tabular-nums text-[#f5f5f5]">{importance.fussellVesely.toFixed(3)}</strong>
          </div>
          <div className="rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2 py-1.5">
            <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">RAW</span>
            <strong className="font-mono text-[13px] tabular-nums text-[#f5f5f5]">
              {Number.isFinite(importance.raw) ? importance.raw.toFixed(2) : "—"}
            </strong>
          </div>
        </div>
      ) : null}
      <p className="m-0">
        <a className="text-[13px] text-[#5cb8e4] no-underline" href={path} onClick={(event) => follow(event, path)}>
          {scene.title}
        </a>
      </p>
      <ul className="m-0 flex list-none flex-col gap-2 p-0">
        {node.mishaps.map((mishap) => {
          const atlasHref = `/lab/failures?tag=${encodeURIComponent(mishap.launchTag)}`;
          return (
            <li key={`${mishap.launchTag}-${mishap.url}`} className="rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] p-2.5">
              <strong className="block text-[12px] text-[#f5f5f5]">
                {mishap.launchTag} · {mishap.mission}
              </strong>
              <span className="mt-1 block text-[12px] leading-relaxed text-[#94a3b8]">{mishap.note}</span>
              <div className="mt-1.5 flex flex-wrap items-center gap-3">
                <a
                  className="text-[12px] text-[#5cb8e4] no-underline hover:underline"
                  href={atlasHref}
                  onClick={(event) => follow(event, atlasHref)}
                >
                  Open in Failure Atlas
                </a>
                <a
                  className="text-[12px] text-[#94a3b8] no-underline hover:text-[#f5f5f5]"
                  href={mishap.url}
                  target="_blank"
                  rel="noreferrer"
                >
                  Primary source ↗
                </a>
              </div>
            </li>
          );
        })}
      </ul>
    </aside>
  );
}
