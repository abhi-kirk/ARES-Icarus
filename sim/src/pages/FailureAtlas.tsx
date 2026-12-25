import { useEffect, useMemo, useRef, useState } from "react";
import { useQuery } from "@tanstack/react-query";
import { X } from "lucide-react";
import { ChartView } from "../ChartView";
import { FailureSunburst } from "../lab/FailureSunburstCanvas";
import {
  failuresByDecadeOption,
  failuresByPhaseOption,
  failuresBySubsystemOption,
} from "../lab/failureCharts";
import { sunburstPathFilters, type SunburstNode, type SunburstRing } from "../lab/failureSunburst";
import {
  atlasKpis,
  DEFAULT_ATLAS_FILTERS,
  extractForensicRecords,
  filterAtlasEvents,
  isFailureAtlasFile,
  uniqueSorted,
  type AtlasConfidenceFilter,
  type AtlasFilters,
  type AtlasRegimeFilter,
  type FailureAtlasEvent,
  type FailureAtlasFile,
  type ForensicLessonRecord,
} from "../lab/failureTypes";
import { fetchLabDataset } from "../lab/fetchDataset";
import { BASIC_EVENTS } from "../lab/rocketTreeData";
import { Badge, humanizeToken, InfoTip, KpiTile, LabShell, SegmentedControl, useDrawerFocus } from "../lab/ui";
import { LabDataGrid, type LabGridColumn } from "../lab/ui/LabDataGrid";
import type { CustomCellRendererProps } from "ag-grid-react";
import { follow, readSearchParam, useSearch } from "../route";

async function fetchFailureAtlas(): Promise<FailureAtlasFile | null> {
  const data = await fetchLabDataset("failure_atlas.json");
  if (!isFailureAtlasFile(data)) return null;
  return data;
}

async function fetchForensicLessons(): Promise<Record<string, ForensicLessonRecord>> {
  const data = await fetchLabDataset("forensic_lessons.json");
  const byTag: Record<string, ForensicLessonRecord> = {};
  for (const rec of extractForensicRecords(data)) {
    if (!rec.launch_tag) continue;
    const prev = byTag[rec.launch_tag];
    if (!prev || (rec.corrective_actions?.length ?? 0) > (prev.corrective_actions?.length ?? 0)) {
      byTag[rec.launch_tag] = rec;
    }
  }
  return byTag;
}

function faultEventLabel(id: string): string {
  return BASIC_EVENTS.find((ev) => ev.id === id)?.name ?? humanizeToken(id);
}

function missing(value: string | null | undefined): string {
  if (value === null || value === undefined || String(value).trim() === "") return "—";
  return value;
}

export function FailureAtlasPage() {
  const search = useSearch();
  const query = useQuery({
    queryKey: ["failure-atlas"],
    queryFn: fetchFailureAtlas,
  });
  const forensicQuery = useQuery({
    queryKey: ["forensic-lessons"],
    queryFn: fetchForensicLessons,
  });
  const forensicByTag = useMemo(() => forensicQuery.data ?? {}, [forensicQuery.data]);
  const forensicTags = useMemo(() => new Set(Object.keys(forensicByTag)), [forensicByTag]);
  const [filters, setFilters] = useState<AtlasFilters>(DEFAULT_ATLAS_FILTERS);
  const [selectedId, setSelectedId] = useState<string | null>(null);
  const [ring, setRing] = useState<SunburstRing>("regime");
  const [focusKey, setFocusKey] = useState("root");
  const [chartView, setChartView] = useState<"decade" | "phase" | "subsystem">("decade");

  const file = query.data ?? null;
  const events = file?.events ?? [];
  const appliedSearchRef = useRef<string | null>(null);

  useEffect(() => {
    if (!events.length || appliedSearchRef.current === search) return;
    appliedSearchRef.current = search;
    const tagParam = readSearchParam(search, "tag");
    const subParam = readSearchParam(search, "subsystem");
    const qParam = readSearchParam(search, "q");
    if (!tagParam && !subParam && !qParam) return;

    if (tagParam) {
      const needle = tagParam.toLowerCase();
      const matched =
        events.find((ev) => ev.launch_tag.toLowerCase() === needle) ??
        events.find((ev) => ev.event_id.toLowerCase() === needle) ??
        events.find((ev) => ev.launch_tag.toLowerCase().includes(needle));
      if (matched) {
        setFilters((current) => ({
          ...DEFAULT_ATLAS_FILTERS,
          query: matched.launch_tag,
          confidence:
            matched.confidence === "low" ? "all" : current.confidence,
          includeUnknown:
            matched.subsystem === "unknown" ? true : current.includeUnknown,
        }));
        setFocusKey("root");
        setSelectedId(matched.event_id);
        return;
      }
      setFilters((current) => ({ ...current, query: tagParam, confidence: "all", includeUnknown: true }));
      return;
    }

    setFilters((current) => ({
      ...current,
      ...(subParam ? { subsystem: subParam, includeUnknown: subParam === "unknown" ? true : current.includeUnknown } : {}),
      ...(qParam ? { query: qParam } : {}),
    }));
  }, [events, search]);
  const filtered = useMemo(() => filterAtlasEvents(events, filters, forensicTags), [events, filters, forensicTags]);
  const sunburstSource = useMemo(
    () =>
      filterAtlasEvents(
        events,
        { ...filters, cycle: "all", subsystem: "all", family: "all" },
        forensicTags,
      ),
    [events, filters, forensicTags],
  );
  const decadeSource = useMemo(
    () => filterAtlasEvents(events, { ...filters, decadeFrom: null, decadeTo: null }, forensicTags),
    [events, filters, forensicTags],
  );
  const subsystemSource = useMemo(
    () => filterAtlasEvents(events, { ...filters, subsystem: "all" }, forensicTags),
    [events, filters, forensicTags],
  );
  const forensicMatchedCount = useMemo(
    () => events.filter((event) => forensicTags.has(event.launch_tag)).length,
    [events, forensicTags],
  );
  const corpus = useMemo(() => atlasKpis(events), [events]);
  const classified = useMemo(
    () => events.filter((event) => event.subsystem && event.subsystem !== "unknown").length,
    [events],
  );
  const families = useMemo(() => uniqueSorted(events.map((event) => event.vehicle_family || event.vehicle)), [events]);
  const cycles = useMemo(() => uniqueSorted(events.map((event) => event.propulsion_cycle)), [events]);
  const subsystems = useMemo(() => uniqueSorted(events.map((event) => event.subsystem)), [events]);
  const selected = selectedId ? (filtered.find((event) => event.event_id === selectedId) ?? null) : null;
  const activeDecade =
    filters.decadeFrom !== null && filters.decadeFrom === filters.decadeTo ? filters.decadeFrom : null;
  const rightChartOption = useMemo(() => {
    if (chartView === "decade") {
      return decadeSource.length ? failuresByDecadeOption(decadeSource, activeDecade) : null;
    }
    if (chartView === "phase") {
      return filtered.length ? failuresByPhaseOption(filtered) : null;
    }
    return subsystemSource.length ? failuresBySubsystemOption(subsystemSource, filters.subsystem) : null;
  }, [chartView, decadeSource, activeDecade, filtered, subsystemSource, filters.subsystem]);
  const atlasColumns = useMemo<LabGridColumn<FailureAtlasEvent>[]>(
    () => [
      {
        headerName: "Tag",
        field: "launch_tag",
        minWidth: 96,
        cellStyle: { color: "#5cb8e4" },
      },
      {
        headerName: "Date",
        minWidth: 92,
        cellClass: "ls-num",
        valueGetter: (params) => missing(params.data?.date),
      },
      {
        headerName: "Vehicle",
        minWidth: 100,
        valueGetter: (params) => missing(params.data?.vehicle),
      },
      {
        headerName: "Mission",
        minWidth: 104,
        valueGetter: (params) => missing(params.data?.mission),
      },
      {
        headerName: "Outcome",
        minWidth: 84,
        valueGetter: (params) => humanizeToken(String(params.data?.atlas_regime ?? "")),
      },
      {
        headerName: "Fail code",
        minWidth: 132,
        valueGetter: (params) => {
          const code = params.data?.gcat_fail_code?.trim() ?? "";
          const rawGloss = params.data?.fail_gloss?.trim() ?? "";
          const gloss = rawGloss && rawGloss.toLowerCase() !== code.toLowerCase() ? rawGloss : "";
          if (!code && !gloss) return "—";
          if (code && gloss) return `${code} · ${gloss}`;
          return gloss || humanizeToken(code);
        },
        cellRenderer: (params: CustomCellRendererProps<FailureAtlasEvent>) => {
          const code = params.data?.gcat_fail_code?.trim() ?? "";
          const rawGloss = params.data?.fail_gloss?.trim() ?? "";
          const gloss = rawGloss && rawGloss.toLowerCase() !== code.toLowerCase() ? rawGloss : "";
          if (!code && !gloss) return <span className="text-[#94a3b8]">—</span>;
          return (
            <span className="inline-flex max-w-full items-center gap-1.5 truncate" title={gloss || code}>
              {code ? <span className="font-mono text-[11px] text-[#e2e8f0]">{code}</span> : null}
              {gloss ? <span className="truncate text-[12px] text-[#94a3b8]">{gloss}</span> : null}
            </span>
          );
        },
      },
      {
        headerName: "Subsystem",
        minWidth: 108,
        valueGetter: (params) => humanizeToken(params.data?.subsystem),
      },
      {
        headerName: "Phase",
        minWidth: 96,
        valueGetter: (params) => humanizeToken(params.data?.flight_phase),
      },
      {
        headerName: "Confidence",
        minWidth: 78,
        valueGetter: (params) => humanizeToken(String(params.data?.confidence ?? "")),
      },
      {
        headerName: "Report",
        minWidth: 244,
        valueGetter: (params) => {
          const row = params.data;
          if (!row) return "—";
          const parts: string[] = [];
          if (forensicTags.has(row.launch_tag)) parts.push("Forensic");
          if (row.investigation_url) parts.push("Report");
          if (row.caveats.length > 0) parts.push("Caveat");
          return parts.length ? parts.join(" · ") : "—";
        },
        cellRenderer: (params: CustomCellRendererProps<FailureAtlasEvent>) => {
          const row = params.data;
          if (!row) return <span className="text-[#94a3b8]">—</span>;
          const hasForensic = forensicTags.has(row.launch_tag);
          const hasReport = Boolean(row.investigation_url);
          const hasCaveat = row.caveats.length > 0;
          if (!hasForensic && !hasReport && !hasCaveat) {
            return <span className="text-[#94a3b8]">—</span>;
          }
          return (
            <span className="inline-flex items-center gap-1">
              {hasForensic ? <Badge tone="accent">Forensic</Badge> : null}
              {hasReport ? <Badge tone="nominal">Report</Badge> : null}
              {hasCaveat ? (
                <span title={row.caveats.join(" ")}>
                  <Badge tone="warn">Caveat</Badge>
                </span>
              ) : null}
            </span>
          );
        },
      },
    ],
    [forensicTags],
  );

  useEffect(() => {
    if (!selectedId) return;
    function onKeyDown(event: KeyboardEvent) {
      if (event.key === "Escape") setSelectedId(null);
    }
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [selectedId]);

  function patch(next: Partial<AtlasFilters>) {
    setFilters((current) => ({ ...current, ...next }));
  }

  function applyFocusKey(nextKey: string) {
    setFocusKey(nextKey);
    if (!nextKey || nextKey === "root") {
      patch({ cycle: "all", subsystem: "all", family: "all", regime: "all" });
      return;
    }
    const next: Partial<AtlasFilters> = { cycle: "all", subsystem: "all", family: "all", regime: "all" };
    for (const seg of nextKey.split("|")) {
      if (seg.startsWith("regime:")) {
        const val = seg.slice("regime:".length);
        if (val === "orbital" || val === "recovery" || val === "pad" || val === "suborbital") {
          next.regime = val;
        }
      } else if (seg.startsWith("cycle:")) {
        next.cycle = seg.slice("cycle:".length);
      } else if (seg.startsWith("subsystem:")) {
        next.subsystem = seg.slice("subsystem:".length);
      } else if (seg.startsWith("family:")) {
        next.family = seg.slice("family:".length);
      }
    }
    patch(next);
  }

  function onSunburstFocus(node: SunburstNode | null) {
    if (!node || node.kind === "root") {
      applyFocusKey("root");
      return;
    }
    setFocusKey(node.key);
    const path = sunburstPathFilters(node);
    const nextRegime =
      path.regime === "orbital" ||
      path.regime === "recovery" ||
      path.regime === "pad" ||
      path.regime === "suborbital"
        ? path.regime
        : filters.regime;
    patch({
      cycle: path.cycle ?? "all",
      subsystem: path.subsystem ?? "all",
      family: path.family ?? "all",
      regime: nextRegime,
    });
  }

  const hasActiveFilters =
    focusKey !== "root" ||
    filters.query.trim() !== "" ||
    filters.family !== "all" ||
    filters.regime !== "all" ||
    filters.subsystem !== "all" ||
    filters.cycle !== "all" ||
    filters.decadeFrom !== null ||
    filters.decadeTo !== null ||
    filters.hasReport !== DEFAULT_ATLAS_FILTERS.hasReport ||
    filters.hasForensic !== DEFAULT_ATLAS_FILTERS.hasForensic ||
    filters.includeUnknown !== DEFAULT_ATLAS_FILTERS.includeUnknown ||
    filters.confidence !== DEFAULT_ATLAS_FILTERS.confidence;

  function onRightChartSelect(params: unknown) {
    const item = params as { data?: { decade?: number; subsystem?: string }; name?: string };
    if (chartView === "decade") {
      const decade =
        typeof item?.data?.decade === "number"
          ? item.data.decade
          : typeof item?.name === "string" && /^\d{4}s$/.test(item.name)
            ? Number(item.name.slice(0, 4))
            : null;
      if (decade === null || !Number.isFinite(decade)) return;
      if (activeDecade === decade) {
        patch({ decadeFrom: null, decadeTo: null });
      } else {
        patch({ decadeFrom: decade, decadeTo: decade });
      }
      return;
    }
    if (chartView === "subsystem") {
      const sub = item?.data?.subsystem;
      if (!sub) return;
      if (filters.subsystem === sub) {
        patch({ subsystem: "all" });
      } else {
        patch({ subsystem: sub, ...(sub === "unknown" ? { includeUnknown: true } : {}) });
      }
    }
  }

  function clearAllFilters() {
    setFocusKey("root");
    setFilters(DEFAULT_ATLAS_FILTERS);
  }

  const loading = query.isLoading;
  const missingFile = query.isFetched && !file;

  return (
    <LabShell
      active="failures"
      title="Failure Atlas"
      subtitle="Launch, pad, and recovery losses drawn from GCAT and Launch Library 2."
      infoTitle="Failure Atlas sources"
      infoBody={
        <>
          <p>
            Each row is one launch failure, pad loss, or unsuccessful recovery. GCAT LaunchCode and FailCode stay as
            McDowell recorded them. A filled mode sits beside those codes and carries the source link, the match
            confidence, and the caveats.
          </p>
          <p>
            {file ? file.attribution.join(" · ") : "Jonathan C. McDowell, GCAT, and Launch Library 2."} Unknown stays off
            the default sunburst so classified hardware failures fill the rings. Turn Include unknown on to put the
            unclassified historical rows back.
          </p>
        </>
      }
      kpis={
        file ? (
          <>
            <KpiTile label="Total events" value={file.n_events.toLocaleString("en-US")} sub="GCAT and LL2 extract" tone="accent" />
            <KpiTile
              label="Official reports"
              value={String(corpus.reports)}
              sub="Rows with an investigation URL"
              tone="nominal"
            />
            <KpiTile
              label="Classified subsystems"
              value={classified.toLocaleString("en-US")}
              sub="Known hardware assignment"
            />
            <KpiTile
              label="Filtered view"
              value={filtered.length.toLocaleString("en-US")}
              sub={`${filters.confidence === "all" ? "All conf" : "High/Med conf"} · ${filters.includeUnknown ? "Unknown incl." : "Unknown hidden"}`}
              tone="warn"
            />
          </>
        ) : null
      }
    >
      {loading ? (
        <p className="atlas-empty m-0 text-[14px] text-[#94a3b8]" role="status">
          Loading failure atlas
        </p>
      ) : null}
      {missingFile ? (
        <p className="atlas-empty m-0 text-[14px] text-[#94a3b8]" role="status">
          Failure Atlas data is temporarily unavailable. Reload the page to retry.
        </p>
      ) : null}

      {file ? (
        <>
          <section
            className="grid min-h-[420px] grid-cols-1 gap-3 lg:grid-cols-[minmax(0,1.05fr)_minmax(0,0.95fr)]"
            aria-label="Failure atlas visuals"
          >
            <div className="relative flex min-h-[470px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
              <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[rgba(245,245,245,0.11)] px-3 py-2">
                <div className="flex items-center gap-1.5">
                  <strong className="text-[13px] font-semibold text-[#f5f5f5]">Failure breakdown</strong>
                  <InfoTip label="About the failure breakdown rings" title="Failure breakdown">
                    <p>
                      Inner ring is flight regime or propulsion cycle, middle ring is hardware subsystem, and outer ring
                      is rocket family. Click any slice to zoom in and filter the mishap list below. Use Back or Reset
                      (or click the center circle) to zoom back out.
                    </p>
                  </InfoTip>
                </div>
                <div className="flex flex-wrap items-center gap-2">
                  {focusKey !== "root" ? (
                    <button
                      type="button"
                      className="rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2.5 py-1 font-mono text-[11px] text-[#e0f2fe] transition hover:bg-[rgba(92,184,228,0.2)]"
                      onClick={() => {
                        const parts = focusKey.split("|");
                        const parentKey = parts.length > 1 ? parts.slice(0, -1).join("|") : "root";
                        applyFocusKey(parentKey);
                      }}
                    >
                      ← Zoom out
                    </button>
                  ) : null}
                  {focusKey !== "root" ? (
                    <button
                      type="button"
                      className="rounded-md border border-[rgba(245,245,245,0.16)] bg-transparent px-2 py-1 font-mono text-[11px] text-[#cbd5e1] transition hover:text-[#f5f5f5]"
                      onClick={() => applyFocusKey("root")}
                    >
                      Reset
                    </button>
                  ) : null}
                  <SegmentedControl
                    ariaLabel="Breakdown inner ring"
                    compact
                    value={ring}
                    options={[
                      { value: "regime", label: "Regime" },
                      { value: "cycle", label: "Cycle" },
                    ]}
                    onChange={(value) => {
                      setRing(value);
                      setFocusKey("root");
                    }}
                  />
                  <Toggle
                    label="Include unknown"
                    pressed={filters.includeUnknown}
                    onPressed={(pressed) => {
                      patch({ includeUnknown: pressed });
                      setFocusKey("root");
                    }}
                  />
                </div>
              </div>
              <div className="flex items-center gap-1.5 border-b border-[rgba(245,245,245,0.06)] bg-[rgba(16,20,27,0.55)] px-3 py-1.5 font-mono text-[11px] text-[#94a3b8]">
                <button
                  type="button"
                  className={focusKey === "root" ? "text-[#f5f5f5]" : "text-[#5cb8e4] hover:underline"}
                  onClick={() => applyFocusKey("root")}
                >
                  All failures
                </button>
                {focusKey !== "root"
                  ? focusKey
                      .split("|")
                      .filter((seg) => seg && seg !== "root")
                      .map((seg, idx, arr) => {
                        const segKey = ["root", ...arr.slice(0, idx + 1)].join("|");
                        const label = seg.includes(":") ? seg.slice(seg.indexOf(":") + 1) : seg;
                        const isLast = idx === arr.length - 1;
                        return (
                          <span key={segKey} className="inline-flex items-center gap-1.5">
                            <span className="opacity-50">›</span>
                            <button
                              type="button"
                              className={isLast ? "text-[#f5f5f5]" : "text-[#5cb8e4] hover:underline"}
                              onClick={() => applyFocusKey(segKey)}
                            >
                              {humanizeToken(label)}
                            </button>
                          </span>
                        );
                      })
                  : <span className="ml-auto text-[10px] text-[#94a3b8]">Click any slice to drill down</span>}
              </div>
              <div className="h-[420px]">
                <FailureSunburst
                  events={sunburstSource}
                  includeUnknown={filters.includeUnknown}
                  ring={ring}
                  focusKey={focusKey}
                  onFocus={onSunburstFocus}
                />
              </div>
            </div>

            <div className="atlas-chart flex min-h-[470px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
              <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[rgba(245,245,245,0.11)] px-3 py-2">
                <div className="flex items-center gap-1.5">
                  <strong className="text-[13px] font-semibold text-[#f5f5f5]">
                    {chartView === "decade"
                      ? "Losses by decade & outcome"
                      : chartView === "phase"
                        ? "Losses by flight phase"
                        : "Losses by subsystem"}
                  </strong>
                  <InfoTip label="About the failure distribution chart" title="Failure distribution">
                    {chartView === "decade" ? (
                      <p>
                        Each bar stacks ascent, pad, landing, and suborbital losses by decade. Click any decade bar to
                        filter the table and sunburst to that decade; click again to clear.
                      </p>
                    ) : chartView === "phase" ? (
                      <p>
                        Compares ascent/pad losses against reusable landing/recovery losses across each flight phase in
                        the current filter view.
                      </p>
                    ) : (
                      <p>
                        Ranks hardware subsystems by loss count in the current filter view. Click any bar to filter the
                        table to that subsystem.
                      </p>
                    )}
                  </InfoTip>
                </div>
                <SegmentedControl
                  ariaLabel="Failure distribution view"
                  compact
                  value={chartView}
                  options={[
                    { value: "decade", label: "By Decade" },
                    { value: "phase", label: "By Flight Phase" },
                    { value: "subsystem", label: "By Subsystem" },
                  ]}
                  onChange={setChartView}
                />
              </div>
              <div className="flex items-center justify-between gap-2 border-b border-[rgba(245,245,245,0.06)] bg-[rgba(16,20,27,0.55)] px-3 py-1.5 font-mono text-[11px] text-[#94a3b8]">
                <div className="flex flex-wrap items-center gap-1.5">
                  {activeDecade !== null ? (
                    <button
                      type="button"
                      className="inline-flex items-center gap-1 rounded-full border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.14)] px-2 py-0.5 text-[10.5px] text-[#e0f2fe] hover:bg-[rgba(92,184,228,0.22)]"
                      onClick={() => patch({ decadeFrom: null, decadeTo: null })}
                      aria-label={`Clear ${activeDecade}s decade filter`}
                    >
                      <span>Decade: {activeDecade}s</span>
                      <X size={11} aria-hidden="true" />
                    </button>
                  ) : (
                    <span>
                      {chartView === "decade"
                        ? "All decades"
                        : chartView === "phase"
                          ? `${filtered.length.toLocaleString("en-US")} filtered losses`
                          : filters.subsystem !== "all"
                            ? `Subsystem: ${humanizeToken(filters.subsystem)}`
                            : "All subsystems"}
                    </span>
                  )}
                </div>
                {chartView !== "phase" ? (
                  <span className="text-[10px] text-[#94a3b8]">Click a bar to filter</span>
                ) : null}
              </div>
              <div className="flex-1 p-2">
                {rightChartOption ? (
                  <ChartView
                    option={rightChartOption}
                    onSelect={chartView !== "phase" ? onRightChartSelect : undefined}
                  />
                ) : (
                  <p className="m-3 text-[13px] text-[#94a3b8]">No matching losses to plot.</p>
                )}
              </div>
            </div>
          </section>

          <section
            className="flex flex-wrap items-end gap-2 rounded-[10px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-2.5"
            aria-label="Mishap filters"
          >
            <label className="flex min-w-[180px] flex-1 flex-col gap-1">
              <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Search</span>
              <input
                className="h-9 rounded-md border border-[#5e6b7e] bg-[#161b24] px-2.5 text-[16px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5] md:text-[13px]"
                value={filters.query}
                onChange={(event) => patch({ query: event.target.value })}
                aria-label="Search mishaps"
                placeholder="Tag, vehicle, cause"
              />
            </label>
            <FilterSelect
              label="Vehicle"
              value={filters.family}
              onChange={(value) => patch({ family: value })}
              options={[{ value: "all", label: "All" }, ...families.map((family) => ({ value: family, label: family }))]}
            />
            <FilterSelect
              label="Outcome"
              value={filters.regime}
              onChange={(value) => patch({ regime: value as AtlasRegimeFilter })}
              options={[
                { value: "all", label: "All" },
                { value: "orbital", label: "Orbital" },
                { value: "recovery", label: "Recovery" },
                { value: "pad", label: "Pad" },
                { value: "suborbital", label: "Suborbital" },
              ]}
            />
            <FilterSelect
              label="Subsystem"
              value={filters.subsystem}
              onChange={(value) => patch({ subsystem: value })}
              options={[
                { value: "all", label: "All" },
                ...subsystems
                  .filter((subsystem) => filters.includeUnknown || subsystem !== "unknown")
                  .map((subsystem) => ({ value: subsystem, label: humanizeToken(subsystem) })),
              ]}
            />
            <FilterSelect
              label="Cycle"
              value={filters.cycle}
              onChange={(value) => patch({ cycle: value })}
              options={[
                { value: "all", label: "All" },
                ...cycles
                  .filter((cycle) => filters.includeUnknown || cycle !== "unknown")
                  .map((cycle) => ({ value: cycle, label: humanizeToken(cycle) })),
              ]}
            />
            <FilterSelect
              label="Confidence"
              value={filters.confidence}
              onChange={(value) => {
                patch({ confidence: value as AtlasConfidenceFilter });
                setFocusKey("root");
              }}
              options={[
                { value: "high_medium", label: "High & Medium" },
                { value: "all", label: "All (incl. Low)" },
              ]}
            />
            <Toggle
              label="Has official report"
              pressed={filters.hasReport}
              onPressed={(pressed) => patch({ hasReport: pressed })}
            />
            <Toggle
              label={`Has forensic dossier (${forensicMatchedCount})`}
              pressed={filters.hasForensic}
              onPressed={(pressed) => patch({ hasForensic: pressed })}
            />
            {hasActiveFilters ? (
              <button
                type="button"
                className="h-9 rounded-md border border-[rgba(245,245,245,0.2)] bg-transparent px-2.5 text-[12px] text-[#cbd5e1] hover:border-[rgba(245,245,245,0.35)] hover:text-[#f5f5f5]"
                onClick={clearAllFilters}
              >
                Clear filters
              </button>
            ) : null}
          </section>

          {filtered.length === 0 ? (
            <p className="atlas-empty m-0 text-[14px] text-[#94a3b8]" role="status">
              No events match the current filters.
            </p>
          ) : (
            <div className="relative">
              <LabDataGrid
                rowData={filtered}
                columnDefs={atlasColumns}
                floatingFilters
                csvExport
                csvFileName="failure-atlas.csv"
                ariaLabel="Filtered mishap events"
                getRowId={(event) => event.event_id}
                selectedRowId={selected?.event_id ?? null}
                onRowClick={(event) => setSelectedId((prev) => (prev === event.event_id ? null : event.event_id))}
              />
              {selected ? (
                <MishapCard
                  event={selected}
                  forensic={forensicByTag[selected.launch_tag] ?? null}
                  onClose={() => setSelectedId(null)}
                />
              ) : null}
            </div>
          )}
        </>
      ) : null}
    </LabShell>
  );
}

function FilterSelect({
  label,
  value,
  onChange,
  options,
}: {
  label: string;
  value: string;
  onChange: (value: string) => void;
  options: Array<{ value: string; label: string }>;
}) {
  return (
    <label className="flex min-w-[132px] flex-col gap-1">
      <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">{label}</span>
      <select
        className="h-9 rounded-md border border-[#5e6b7e] bg-[#161b24] px-2 text-[16px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5] md:text-[13px]"
        value={value}
        onChange={(event) => onChange(event.target.value)}
        aria-label={label}
      >
        {options.map((option) => (
          <option key={option.value} value={option.value}>
            {option.label}
          </option>
        ))}
      </select>
    </label>
  );
}

function Toggle({
  label,
  pressed,
  onPressed,
}: {
  label: string;
  pressed: boolean;
  onPressed: (pressed: boolean) => void;
}) {
  return (
    <button
      type="button"
      className={
        pressed
          ? "h-9 rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2.5 text-[12px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
          : "h-9 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#cbd5e1] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
      }
      aria-pressed={pressed}
      onClick={() => onPressed(!pressed)}
    >
      {label}
    </button>
  );
}

function MishapCard({
  event,
  forensic,
  onClose,
}: {
  event: FailureAtlasEvent;
  forensic: ForensicLessonRecord | null;
  onClose: () => void;
}) {
  const drawerRef = useRef<HTMLElement>(null);
  useDrawerFocus(true, drawerRef);
  const report = forensic?.source_url || event.investigation_url || event.source_url;
  return (
    <aside
      ref={drawerRef}
      role="dialog"
      tabIndex={-1}
      className="atlas-detail fixed right-4 top-16 z-40 w-[min(450px,calc(100vw-2rem))] max-h-[calc(100dvh-5rem)] overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.18)] bg-[rgba(16,20,27,0.96)] p-4 shadow-[0_24px_56px_rgba(0,0,0,0.65)] backdrop-blur-[16px]"
      aria-label="Mishap detail"
    >
      <div className="flex items-start justify-between gap-2">
        <div className="flex flex-wrap items-center gap-2">
          <h2 className="m-0 text-[1.05rem] font-semibold text-[#f5f5f5]">
            {event.launch_tag} · {event.vehicle ?? "Unknown vehicle"}
          </h2>
          <Badge tone={event.investigation_url ? "nominal" : "neutral"}>{event.investigation_url ? "Report" : "No report"}</Badge>
          {forensic && forensic.failure_mechanism && forensic.failure_mechanism !== "unknown" ? (
            <Badge tone="warn">{humanizeToken(forensic.failure_mechanism)}</Badge>
          ) : null}
        </div>
        <button
          type="button"
          className="inline-flex h-7 w-7 shrink-0 items-center justify-center rounded-md border border-[rgba(245,245,245,0.14)] bg-transparent text-[#94a3b8] hover:border-[rgba(245,245,245,0.28)] hover:text-[#f5f5f5]"
          aria-label="Close mishap detail"
          onClick={onClose}
        >
          <X size={14} />
        </button>
      </div>
      <p className="mt-1 mb-1 font-mono text-[12px] tabular-nums text-[#94a3b8]">
        {missing(event.date)} · {humanizeToken(String(event.atlas_regime))} · GCAT {missing(event.gcat_launch_code)} /{" "}
        {missing(event.gcat_fail_code)}
      </p>
      {event.fail_gloss &&
      event.fail_gloss.trim().toLowerCase() !== (event.gcat_fail_code ?? "").trim().toLowerCase() ? (
        <p className="mt-0 mb-2 text-[12px] text-[#cbd5e1]">{event.fail_gloss}</p>
      ) : null}
      <dl className="m-0 grid grid-cols-2 gap-2">
        {event.mission ? (
          <div className="col-span-2">
            <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Mission</dt>
            <dd className="m-0 text-[13px] text-[#f5f5f5]">{event.mission}</dd>
          </div>
        ) : null}
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Subsystem</dt>
          <dd className="m-0 text-[13px] text-[#e2e8f0]">{humanizeToken(event.subsystem)}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Cycle</dt>
          <dd className="m-0 text-[13px] text-[#e2e8f0]">{humanizeToken(event.propulsion_cycle)}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Phase</dt>
          <dd className="m-0 text-[13px] text-[#e2e8f0]">{humanizeToken(event.flight_phase)}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Confidence</dt>
          <dd className="m-0 text-[13px] text-[#e2e8f0]">{humanizeToken(String(event.confidence))}</dd>
        </div>
        {forensic?.failed_component ? (
          <div className="col-span-2">
            <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Failed component</dt>
            <dd className="m-0 text-[13px] text-[#f5f5f5]">{forensic.failed_component}</dd>
          </div>
        ) : null}
        {forensic?.material_involved ? (
          <div className="col-span-2">
            <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Material involved</dt>
            <dd className="m-0 text-[13px] text-[#e2e8f0]">{forensic.material_involved}</dd>
          </div>
        ) : null}
      </dl>

      {forensic && forensic.root_cause_chain.length > 0 ? (
        <div className="mt-3 rounded-[10px] border border-[rgba(245,245,245,0.09)] bg-[#0b0e14] p-3">
          <h3 className="m-0 font-mono text-[10px] uppercase tracking-[0.06em] text-[#7dd3fc]">Root-cause chain</h3>
          <ol className="mb-0 mt-1.5 pl-4 text-[12.5px] leading-snug text-[#cbd5e1]">
            {forensic.root_cause_chain.map((step) => (
              <li key={step} className="mb-1 last:mb-0">
                {step}
              </li>
            ))}
          </ol>
          {forensic.telemetry_or_observable_signature ? (
            <p className="mb-0 mt-2 text-[12px] leading-snug text-[#94a3b8]">
              <strong className="text-[#cbd5e1]">Observable signature:</strong> {forensic.telemetry_or_observable_signature}
            </p>
          ) : null}
        </div>
      ) : (
        <p className="mt-3 mb-0 text-[13px] leading-relaxed text-[#cbd5e1]">
          {event.root_cause_summary || "No cited cause summary is attached to this row."}
        </p>
      )}

      {forensic && forensic.corrective_actions.length > 0 ? (
        <div className="mt-2.5">
          <h3 className="m-0 font-mono text-[10px] uppercase tracking-[0.06em] text-[#34d399]">Corrective actions</h3>
          <ul className="mb-0 mt-1 pl-4 text-[12.5px] leading-snug text-[#cbd5e1]">
            {forensic.corrective_actions.map((action) => (
              <li key={action} className="mb-0.5 last:mb-0">
                {action}
              </li>
            ))}
          </ul>
        </div>
      ) : null}

      {forensic?.reliability_lesson ? (
        <p className="mb-0 mt-2.5 rounded-lg border border-[rgba(92,184,228,0.22)] bg-[rgba(92,184,228,0.07)] px-2.5 py-2 text-[12px] leading-snug text-[#e2e8f0]">
          <strong className="text-[#7dd3fc]">Lesson:</strong> {forensic.reliability_lesson}
        </p>
      ) : null}

      {forensic && forensic.fault_tree_event_ids.length > 0 ? (
        <div className="mt-2.5 flex flex-wrap items-center gap-1.5">
          <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Fault tree:</span>
          {forensic.fault_tree_event_ids.map((id) => {
            const href = `/lab/systems?event=${encodeURIComponent(id)}`;
            return (
              <a
                key={id}
                href={href}
                onClick={(e) => follow(e, href)}
                className="rounded-full border border-[rgba(92,184,228,0.32)] bg-[rgba(92,184,228,0.1)] px-2 py-0.5 font-mono text-[10.5px] text-[#bfe3f7] no-underline hover:bg-[rgba(92,184,228,0.2)]"
              >
                {faultEventLabel(id)}
              </a>
            );
          })}
        </div>
      ) : null}

      {event.caveats.length ? (
        <ul className="mt-2.5 mb-0 pl-4 text-[11.5px] leading-relaxed text-[#94a3b8]">
          {event.caveats.map((caveat) => (
            <li key={caveat}>{caveat}</li>
          ))}
        </ul>
      ) : null}
      {report ? (
        <p className="mt-3 mb-0">
          <a className="text-[13px] text-[#5cb8e4] no-underline" href={report} target="_blank" rel="noreferrer">
            Open primary source ({forensic?.agency ?? "Report"})
          </a>
        </p>
      ) : (
        <p className="mt-3 mb-0 text-[13px] text-[#94a3b8]">No source URL is attached.</p>
      )}
    </aside>
  );
}
