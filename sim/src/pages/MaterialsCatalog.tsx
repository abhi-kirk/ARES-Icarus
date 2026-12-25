import { useEffect, useMemo, useRef, useState } from "react";
import { useQuery } from "@tanstack/react-query";
import { ChartView } from "../ChartView";
import { MaterialsEnvelope } from "../lab/MaterialsEnvelope";
import { categoryCountOrComparisonOption, strengthVsTempOption } from "../lab/materialsCharts";
import {
  CATEGORY_FILTERS,
  categoryLabel,
  crossLinksFor,
  cryoStrengthGain,
  DEFAULT_SELECTED_IDS,
  filterMaterials,
  filterQualFactors,
  formatFactorValue,
  formatMaybeNumber,
  heeTone,
  isMaterialsFile,
  isMaterialsReliabilityPropsFile,
  isQualStandardsFile,
  loxTone,
  materialsWithCryoComparison,
  qualFactorCount,
  shortName,
  type HeeFilter,
  type LoxFilter,
  type MaterialCategoryFilter,
  type MaterialRecord,
  type MaterialReliabilityProps,
  type MaterialsFile,
  type QualFactor,
  type QualStandardsFile,
  type StrengthMetric,
} from "../lab/materialsTypes";
import { fetchLabDataset } from "../lab/fetchDataset";
import { BASIC_EVENTS } from "../lab/rocketTreeData";
import { Badge, humanizeToken, InfoTip, KpiTile, LabShell, SegmentedControl } from "../lab/ui";
import { LabDataGrid, type LabGridColumn } from "../lab/ui/LabDataGrid";
import type { CustomCellRendererProps } from "ag-grid-react";
import { follow, readSearchParam, useSearch } from "../route";

type LoadState =
  | { status: "loading" }
  | { status: "missing" }
  | {
      status: "ready";
      materials: MaterialsFile;
      standards: QualStandardsFile;
      reliabilityById: Record<string, MaterialReliabilityProps>;
    };

type QualFactorRow = QualFactor & { standardId: string; standardTitle: string };

function eventName(id: string): string {
  return BASIC_EVENTS.find((event) => event.id === id)?.name ?? humanizeToken(id);
}

function gainSentence(material: MaterialRecord): string {
  const gain = cryoStrengthGain(material);
  if (!gain.yield && !gain.uts) {
    return `${shortName(material)} has no pair of tabulated room-temperature and cryogenic strength values, so this page leaves the cryogenic gain blank.`;
  }
  const parts: string[] = [];
  if (gain.yield) {
    parts.push(
      `yield rises from ${gain.yield.roomMpa.toFixed(1)} MPa at ${gain.yield.roomTempK} K to ${gain.yield.cryoMpa.toFixed(1)} MPa at ${gain.yield.cryoTempK} K, a ratio of ${gain.yield.ratio.toFixed(2)}`,
    );
  }
  if (gain.uts) {
    parts.push(
      `ultimate tensile strength rises from ${gain.uts.roomMpa.toFixed(1)} MPa at ${gain.uts.roomTempK} K to ${gain.uts.cryoMpa.toFixed(1)} MPa at ${gain.uts.cryoTempK} K, a ratio of ${gain.uts.ratio.toFixed(2)}`,
    );
  }
  return `${shortName(material)}: ${parts.join("; ")}.`;
}

async function fetchMaterialsPack(): Promise<LoadState> {
  try {
    const [materials, standards, relProps] = await Promise.all([
      fetchLabDataset("materials.json"),
      fetchLabDataset("qual_standards.json"),
      fetchLabDataset("materials_reliability_props.json"),
    ]);
    if (!isMaterialsFile(materials) || !isQualStandardsFile(standards)) return { status: "missing" };
    const reliabilityById: Record<string, MaterialReliabilityProps> = {};
    if (isMaterialsReliabilityPropsFile(relProps)) {
      for (const item of relProps.materials) reliabilityById[item.material_id] = item;
    }
    return { status: "ready", materials, standards, reliabilityById };
  } catch {
    return { status: "missing" };
  }
}

export function MaterialsCatalogPage() {
  const search = useSearch();
  const query = useQuery({
    queryKey: ["lab-materials-pack"],
    queryFn: fetchMaterialsPack,
  });
  const load: LoadState = query.data ?? { status: "loading" };
  const [metric, setMetric] = useState<StrengthMetric>("yield_mpa");
  const [category, setCategory] = useState<MaterialCategoryFilter>("all");
  const [loxFilter, setLoxFilter] = useState<LoxFilter>("all");
  const [heeFilter, setHeeFilter] = useState<HeeFilter>("all");
  const [queryText, setQueryText] = useState("");
  const [selectedIds, setSelectedIds] = useState<string[]>([...DEFAULT_SELECTED_IDS]);
  const [inspectId, setInspectId] = useState<string>(DEFAULT_SELECTED_IDS[0]);
  const [standardId, setStandardId] = useState("all");
  const [standardQuery, setStandardQuery] = useState("");
  const inspectorRef = useRef<HTMLElement>(null);
  const standardsRef = useRef<HTMLElement>(null);
  const appliedSearchRef = useRef<string | null>(null);

  const materials = useMemo(() => (load.status === "ready" ? load.materials.materials : []), [load]);
  const standards = useMemo(() => (load.status === "ready" ? load.standards.standards : []), [load]);
  const reliabilityById = useMemo(
    () => (load.status === "ready" ? load.reliabilityById : {}),
    [load],
  );
  const visible = useMemo(
    () => filterMaterials(materials, category, queryText, { reliabilityById, loxFilter, heeFilter }),
    [materials, category, queryText, reliabilityById, loxFilter, heeFilter],
  );
  const chartIds = useMemo(
    () => selectedIds.filter((id) => visible.some((material) => material.id === id)),
    [selectedIds, visible],
  );
  const strengthOption = useMemo(
    () => strengthVsTempOption(visible, metric, chartIds),
    [visible, metric, chartIds],
  );
  const comparableCount = useMemo(
    () => materialsWithCryoComparison(visible, metric).length,
    [visible, metric],
  );
  const comparisonOption = useMemo(
    () => categoryCountOrComparisonOption(visible, metric),
    [visible, metric],
  );
  const inspected =
    materials.find((material) => material.id === inspectId) ?? visible[0] ?? materials[0] ?? null;
  const inspectedRel = inspected ? (reliabilityById[inspected.id] ?? null) : null;
  const selectedStandard = useMemo(
    () => (standardId === "all" ? null : (standards.find((s) => s.id === standardId) ?? null)),
    [standards, standardId],
  );
  const factorRows = useMemo(
    () => filterQualFactors(standards, standardId, standardQuery),
    [standards, standardId, standardQuery],
  );

  function selectAndScrollToInspector(id: string) {
    setInspectId(id);
    const reduced =
      typeof window !== "undefined" &&
      window.matchMedia?.("(prefers-reduced-motion: reduce)").matches;
    requestAnimationFrame(() => {
      inspectorRef.current?.scrollIntoView({ behavior: reduced ? "auto" : "smooth", block: "start" });
    });
  }

  useEffect(() => {
    if (load.status !== "ready" || appliedSearchRef.current === search) return;
    appliedSearchRef.current = search;
    const idParam = readSearchParam(search, "id");
    const stdParam = readSearchParam(search, "standard");
    const reduced =
      typeof window !== "undefined" &&
      window.matchMedia?.("(prefers-reduced-motion: reduce)").matches;
    if (idParam) {
      const matched = materials.find((m) => m.id.toLowerCase() === idParam.toLowerCase());
      if (matched) {
        setInspectId(matched.id);
        setSelectedIds((prev) => (prev.includes(matched.id) ? prev : [...prev, matched.id]));
        window.setTimeout(() => {
          inspectorRef.current?.scrollIntoView({ behavior: reduced ? "auto" : "smooth", block: "start" });
        }, 160);
      }
    }
    if (stdParam) {
      const matchedStd = standards.find((s) => s.id.toLowerCase() === stdParam.toLowerCase());
      if (matchedStd) {
        setStandardId(matchedStd.id);
        if (!idParam) {
          window.setTimeout(() => {
            standardsRef.current?.scrollIntoView({ behavior: reduced ? "auto" : "smooth", block: "start" });
          }, 160);
        }
      }
    }
  }, [load.status, materials, standards, search]);
  const factorColumns = useMemo<LabGridColumn<QualFactorRow>[]>(
    () => [
      {
        headerName: "Standard",
        minWidth: 150,
        valueGetter: (params) =>
          params.data?.standardId === "NASA-STD-5012" ? "NASA-STD-5012C" : (params.data?.standardId ?? "—"),
      },
      {
        headerName: "Factor",
        field: "name",
        minWidth: 240,
        valueGetter: (params) => params.data?.name?.trim() || "—",
      },
      {
        headerName: "Value",
        minWidth: 110,
        cellClass: "ls-num",
        valueGetter: (params) => (params.data ? formatFactorValue(params.data.value) : "—"),
      },
      {
        headerName: "Context",
        field: "context",
        minWidth: 280,
        flex: 2,
        valueGetter: (params) => params.data?.context?.trim() || "—",
      },
      {
        headerName: "Source",
        minWidth: 100,
        valueGetter: (params) => (params.data?.source_url ? "PDF" : "—"),
        cellRenderer: (params: CustomCellRendererProps<QualFactorRow>) => {
          const url = params.data?.source_url;
          if (!url) return "—";
          return (
            <a
              href={url}
              target="_blank"
              rel="noreferrer"
              onClick={(event) => event.stopPropagation()}
            >
              <Badge tone="accent">PDF</Badge>
            </a>
          );
        },
      },
    ],
    [],
  );
  const pointCount = materials.reduce((sum, material) => sum + material.temperature_curve.length, 0);

  function toggleSelected(id: string) {
    setSelectedIds((current) => (current.includes(id) ? current.filter((item) => item !== id) : [...current, id]));
  }

  return (
    <LabShell
      active="materials"
      title="Rocket Materials"
      subtitle="Cited alloy and composite strength from cryogenic tanks through the hot section."
      infoTitle="Materials provenance"
      infoBody={
        <>
          <p>
            Every tabulated point on this page comes from a cited public table in NIST, NTRS, or MMPDS. A missing cell
            means no tabulated public value was found, and the charts leave those gaps unplotted.
          </p>
          <p>
            Yield is the stress where the metal starts to stay bent. Ultimate tensile strength is the stress where the
            specimen breaks. Both numbers change with temperature.
          </p>
        </>
      }
      kpis={
        load.status === "ready" ? (
          <>
            <KpiTile label="Materials" value={String(materials.length)} sub="Cited alloys and composites" tone="accent" />
            <KpiTile label="Temp points" value={String(pointCount)} sub="Tabulated curve samples" />
            <KpiTile label="Qual standards" value={String(standards.length)} sub="Public qualification docs" />
            <KpiTile label="Test factors" value={String(qualFactorCount(standards))} sub="Published factors" tone="nominal" />
          </>
        ) : null
      }
    >
      {load.status === "loading" ? (
        <p className="mat-empty" role="status">
          Loading materials catalog
        </p>
      ) : null}
      {load.status === "missing" ? (
        <p className="mat-empty" role="status">
          Rocket materials and qualification standards data are temporarily unavailable. Reload the page to retry.
        </p>
      ) : null}

      {load.status === "ready" ? (
        <>
          <section aria-label="Cryogenic to hot operating envelope">
            <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
              <div className="flex items-center gap-1.5">
                <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">Operating envelope</h2>
                <InfoTip label="About the operating envelope" title="Operating envelope">
                  <p>
                    Each bar is the tabulated temperature span of one material, from 4 K to 1,200 K. Diamonds mark
                    single-temperature tabulated entries. Liquid hydrogen sits near 20 K, liquid oxygen near 90 K,
                    liquid methane near 112 K, room temperature is marked at 295 K, and the hot section starts above
                    800 K. Click any row to jump straight to its full property sheet below.
                  </p>
                </InfoTip>
              </div>
              {inspected ? (
                <button
                  type="button"
                  onClick={() => selectAndScrollToInspector(inspected.id)}
                  className="rounded-md border border-[rgba(92,184,228,0.36)] bg-[rgba(92,184,228,0.1)] px-2.5 py-1 font-mono text-[11px] text-[#bfe3f7] hover:bg-[rgba(92,184,228,0.18)]"
                >
                  Inspecting: {shortName(inspected)} ↓
                </button>
              ) : null}
            </div>
            <MaterialsEnvelope
              materials={visible}
              selectedId={inspected?.id ?? null}
              reliabilityById={reliabilityById}
              onSelect={selectAndScrollToInspector}
            />
          </section>

          <section aria-label="Temperature and strength">
            <div className="mb-2 flex flex-wrap items-center gap-2">
              <SegmentedControl
                ariaLabel="Strength metric"
                compact
                value={metric}
                options={[
                  { value: "yield_mpa", label: "Yield (MPa)" },
                  { value: "uts_mpa", label: "UTS (MPa)" },
                  { value: "modulus_gpa", label: "Modulus E (GPa)" },
                ]}
                onChange={setMetric}
              />
              <SegmentedControl
                ariaLabel="Vehicle zone"
                compact
                value={category}
                options={CATEGORY_FILTERS.map((item) => ({ value: item.id, label: item.label }))}
                onChange={setCategory}
              />
              <input
                className="h-9 min-w-[180px] flex-1 rounded-md border border-[#5e6b7e] bg-[#161b24] px-2.5 text-[16px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5] md:text-[13px]"
                type="search"
                value={queryText}
                onChange={(event) => setQueryText(event.target.value)}
                aria-label="Search materials by name, usage, or failure mode"
                placeholder="Search materials"
              />
            </div>
            <div className="mb-2.5 flex flex-wrap items-center gap-2">
              <SegmentedControl
                ariaLabel="LOX compatibility filter"
                compact
                value={loxFilter}
                options={[
                  { value: "all", label: "LOX: All" },
                  { value: "compatible", label: "LOX-safe" },
                  { value: "caution", label: "LOX caution" },
                ]}
                onChange={setLoxFilter}
              />
              <SegmentedControl
                ariaLabel="Hydrogen embrittlement filter"
                compact
                value={heeFilter}
                options={[
                  { value: "all", label: "H₂: All" },
                  { value: "low_risk", label: "H₂ resistant" },
                  { value: "susceptible", label: "H₂ susceptible" },
                ]}
                onChange={setHeeFilter}
              />
              <span className="font-mono text-[11px] tabular-nums text-[#94a3b8]">
                {visible.length} of {materials.length} materials shown
              </span>
              {category !== "all" || loxFilter !== "all" || heeFilter !== "all" || queryText.trim() !== "" ? (
                <button
                  type="button"
                  onClick={() => {
                    setCategory("all");
                    setLoxFilter("all");
                    setHeeFilter("all");
                    setQueryText("");
                  }}
                  className="rounded-md border border-[rgba(245,245,245,0.18)] bg-transparent px-2 py-1 font-mono text-[11px] text-[#cbd5e1] hover:text-[#f5f5f5]"
                >
                  Clear screening
                </button>
              ) : null}
            </div>
            <div className="mb-3 flex flex-wrap gap-1.5" role="group" aria-label="Materials on the charts">
              {visible.map((material) => {
                const on = selectedIds.includes(material.id);
                return (
                  <button
                    key={material.id}
                    type="button"
                    className={
                      on
                        ? "rounded-full border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2.5 py-1 text-[12px] text-[#e2e8f0]"
                        : "rounded-full border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 py-1 text-[12px] text-[#94a3b8]"
                    }
                    aria-pressed={on}
                    onClick={() => toggleSelected(material.id)}
                  >
                    {shortName(material)}
                  </button>
                );
              })}
            </div>
            <div className="grid grid-cols-1 gap-3 lg:grid-cols-2">
              <div className="mat-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                <p className="mat-chart-label">
                  {metric === "yield_mpa" ? "Yield" : metric === "uts_mpa" ? "UTS" : "Modulus E"} versus temperature
                </p>
                <ChartView option={strengthOption} />
              </div>
              <div className="mat-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                <p className="mat-chart-label">
                  Room temperature versus cryogenic{" "}
                  {metric === "yield_mpa" ? "yield" : metric === "uts_mpa" ? "UTS" : "modulus E"}
                </p>
                {comparableCount > 0 ? (
                  <ChartView option={comparisonOption} />
                ) : (
                  <p className="m-4 text-[13px] text-[#94a3b8]">
                    No materials in the current filter have both room-temperature and cryogenic values for this metric.
                  </p>
                )}
              </div>
            </div>
          </section>

          <section ref={inspectorRef} className="scroll-mt-16" aria-label="Material catalog">
            <div className="grid grid-cols-1 items-start gap-3 lg:grid-cols-[240px_minmax(0,1fr)]">
              <div className="grid grid-cols-2 gap-1.5 sm:grid-cols-3 lg:flex lg:flex-col lg:gap-1" role="list">
                {visible.map((material) => (
                  <button
                    key={material.id}
                    type="button"
                    role="listitem"
                    className={
                      inspected?.id === material.id
                        ? "rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2.5 py-2 text-left"
                        : "rounded-md border border-[rgba(245,245,245,0.11)] bg-[#10141b] px-2.5 py-2 text-left"
                    }
                    onClick={() => setInspectId(material.id)}
                  >
                    <strong className="block truncate text-[13px] text-[#f5f5f5]">{shortName(material)}</strong>
                    <span className="block truncate text-[11.5px] text-[#94a3b8]">{categoryLabel(material.category)}</span>
                  </button>
                ))}
              </div>
              {inspected ? (
                <article className="mat-inspect rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-4 lg:sticky lg:top-14 lg:max-h-[calc(100dvh-5rem)] lg:overflow-y-auto lg:overscroll-contain">
                  <div className="flex flex-wrap items-start justify-between gap-2">
                    <h3 className="m-0 min-w-0 text-[1.05rem] font-semibold text-[#f5f5f5]">{inspected.name}</h3>
                    <Badge>{categoryLabel(inspected.category)}</Badge>
                  </div>
                  <p className="mt-2 text-[13px] leading-relaxed text-[#cbd5e1]">{gainSentence(inspected)}</p>
                  <h4 className="mb-1 mt-3 text-[12px] uppercase tracking-[0.06em] text-[#94a3b8]">Where it flies</h4>
                  <ul className="m-0 pl-4 text-[13px] text-[#cbd5e1]">
                    {inspected.rocket_usage.map((line) => (
                      <li key={line}>{line}</li>
                    ))}
                  </ul>
                  <h4 className="mb-1 mt-3 text-[12px] uppercase tracking-[0.06em] text-[#94a3b8]">Tabulated temperature points</h4>
                  <div className="ls-table-wrap">
                    <table className="ls-table min-w-[520px]">
                      <thead>
                        <tr>
                          <th scope="col">T (K)</th>
                          <th scope="col">Yield (MPa)</th>
                          <th scope="col">UTS (MPa)</th>
                          <th scope="col">E (GPa)</th>
                          <th scope="col">Condition</th>
                          <th scope="col">Source</th>
                        </tr>
                      </thead>
                      <tbody>
                        {inspected.temperature_curve.map((point, index) => (
                          <tr key={`${inspected.id}-${point.temp_k}-${index}`}>
                            <td className="ls-num">{point.temp_k}</td>
                            <td className="ls-num">{formatMaybeNumber(point.yield_mpa)}</td>
                            <td className="ls-num">{formatMaybeNumber(point.uts_mpa)}</td>
                            <td className="ls-num">{formatMaybeNumber(point.modulus_gpa)}</td>
                            <td>{point.condition}</td>
                            <td>
                              <a className="text-[#5cb8e4] no-underline" href={point.source_url} target="_blank" rel="noreferrer">
                                Table
                              </a>
                            </td>
                          </tr>
                        ))}
                      </tbody>
                    </table>
                  </div>
                  <h4 className="mb-1 mt-3 text-[12px] uppercase tracking-[0.06em] text-[#94a3b8]">Dominant failure modes</h4>
                  <ul className="m-0 pl-4 text-[13px] text-[#cbd5e1]">
                    {inspected.dominant_failure_modes.map((mode) => (
                      <li key={mode}>{mode}</li>
                    ))}
                  </ul>
                  {inspectedRel ? <ReliabilityProfileBlock props={inspectedRel} /> : null}
                  <h4 className="mb-1 mt-3 text-[12px] uppercase tracking-[0.06em] text-[#94a3b8]">Fault tree and mishaps</h4>
                  <CrossLinkBlock material={inspected} extraEvents={inspectedRel?.linked_fault_tree_events} />
                  {inspected.notes ? <p className="mt-2 text-[12px] text-[#94a3b8]">{inspected.notes}</p> : null}
                  <h4 className="mb-1 mt-3 text-[12px] uppercase tracking-[0.06em] text-[#94a3b8]">Cited sources</h4>
                  <ul className="m-0 pl-4 text-[13px]">
                    {inspected.sources.map((source) => (
                      <li key={source.url}>
                        <a className="text-[#5cb8e4] no-underline" href={source.url} target="_blank" rel="noreferrer">
                          {source.title}
                        </a>
                      </li>
                    ))}
                  </ul>
                </article>
              ) : (
                <p className="mat-empty">No material matches this filter.</p>
              )}
            </div>
          </section>

          <section ref={standardsRef} className="scroll-mt-16" aria-label="Qualification standards">
            <div className="mb-2 flex flex-wrap items-center gap-2">
              <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">Qualification standards</h2>
              <InfoTip label="About qualification standards" title="Qualification standards">
                <p>
                  These {standards.length} public standards set the strength, life, materials, NDE, LOX compatibility,
                  and fracture-control factors used when launch-vehicle hardware is qualified. The numbers below are
                  copied directly from the published standards.
                </p>
              </InfoTip>
            </div>
            <div className="mb-2 flex flex-wrap items-center gap-2">
              <SegmentedControl
                ariaLabel="Qualification standard"
                compact
                value={standardId}
                options={[
                  { value: "all", label: "All standards" },
                  ...standards.map((standard) => ({
                    value: standard.id,
                    label: standard.id === "NASA-STD-5012" ? "NASA-STD-5012C" : standard.id,
                  })),
                ]}
                onChange={setStandardId}
              />
              <input
                className="h-9 min-w-[180px] flex-1 rounded-md border border-[#5e6b7e] bg-[#161b24] px-2.5 text-[16px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5] md:text-[13px]"
                type="search"
                value={standardQuery}
                onChange={(event) => setStandardQuery(event.target.value)}
                aria-label="Search qualification factors"
                placeholder="Search factors"
              />
            </div>
            {selectedStandard ? (
              <div
                className="mb-2.5 rounded-[10px] border border-[rgba(92,184,228,0.28)] bg-[#10141b] px-3.5 py-2.5"
                aria-label="Selected standard summary"
              >
                <div className="flex flex-wrap items-center justify-between gap-2">
                  <div className="flex flex-wrap items-center gap-2">
                    <strong className="text-[13.5px] font-semibold text-[#f5f5f5]">
                      {selectedStandard.id === "NASA-STD-5012" ? "NASA-STD-5012C" : selectedStandard.id} —{" "}
                      {selectedStandard.title}
                    </strong>
                    <Badge tone="accent">{selectedStandard.issuing_body}</Badge>
                    <Badge tone="neutral">Rev. {selectedStandard.revision_year}</Badge>
                  </div>
                  {selectedStandard.sources.length > 0 ? (
                    <div className="flex flex-wrap items-center gap-3 font-mono text-[11px]">
                      {selectedStandard.sources.slice(0, 2).map((src, idx) => (
                        <a
                          key={src.url}
                          href={src.url}
                          target="_blank"
                          rel="noreferrer"
                          title={src.title}
                          className="text-[#5cb8e4] no-underline hover:underline"
                        >
                          {src.url.toLowerCase().includes(".pdf")
                            ? "Source PDF ↗"
                            : idx === 0
                              ? "Primary source ↗"
                              : "Standard page ↗"}
                        </a>
                      ))}
                    </div>
                  ) : null}
                </div>
                <p className="mb-0 mt-1.5 text-[12.5px] leading-snug text-[#cbd5e1]">{selectedStandard.scope}</p>
              </div>
            ) : null}
            <LabDataGrid
              className="mat-qual"
              rowData={factorRows}
              columnDefs={factorColumns}
              floatingFilters
              csvExport
              csvFileName="qualification-factors.csv"
              ariaLabel="Qualification standards factors"
              getRowId={(factor) => `${factor.standardId}-${factor.name}`}
            />
            <p className="mt-2 font-mono text-[12px] tabular-nums text-[#94a3b8]">
              {factorRows.length} of {qualFactorCount(standards)} factors match this filter.
            </p>
          </section>
        </>
      ) : null}
    </LabShell>
  );
}

function ReliabilityProfileBlock({ props }: { props: MaterialReliabilityProps }) {
  const lox = props.lox_compatibility;
  const hee = props.hydrogen_embrittlement;
  const kic = props.fracture_toughness_kic ?? [];
  const thermal = props.thermal_properties ?? [];
  const fatigue = props.fatigue_and_creep_notes;
  return (
    <div className="mt-3 rounded-[10px] border border-[rgba(245,245,245,0.1)] bg-[#0b0e14] p-3">
      <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
        <h4 className="m-0 text-[12px] uppercase tracking-[0.06em] text-[#94a3b8]">
          Propellant compatibility &amp; fracture profile
        </h4>
        <div className="flex flex-wrap items-center gap-1.5">
          {lox ? (
            <Badge tone={loxTone(lox.rating)}>LOX: {humanizeToken(lox.rating)}</Badge>
          ) : null}
          {hee ? (
            <Badge tone={heeTone(hee.susceptibility)}>H₂: {humanizeToken(hee.susceptibility)}</Badge>
          ) : null}
        </div>
      </div>
      <dl className="m-0 grid grid-cols-1 gap-2 text-[12.5px] text-[#cbd5e1] md:grid-cols-2">
        {lox?.ignition_risk_summary || lox?.nasa_std_6001_or_astm_g86_notes ? (
          <div>
            <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">LOX impact / ignition</dt>
            <dd className="m-0 mt-0.5 leading-snug">
              {lox.ignition_risk_summary ?? lox.nasa_std_6001_or_astm_g86_notes}{" "}
              {lox.source_url ? (
                <a className="text-[#5cb8e4] no-underline" href={lox.source_url} target="_blank" rel="noreferrer">
                  Source
                </a>
              ) : null}
            </dd>
          </div>
        ) : null}
        {hee?.nasa_tm_notes || hee?.mitigation_notes ? (
          <div>
            <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Hydrogen embrittlement</dt>
            <dd className="m-0 mt-0.5 leading-snug">
              {hee.nasa_tm_notes ?? hee.mitigation_notes}{" "}
              {hee.source_url ? (
                <a className="text-[#5cb8e4] no-underline" href={hee.source_url} target="_blank" rel="noreferrer">
                  Source
                </a>
              ) : null}
            </dd>
          </div>
        ) : null}
        {kic.length > 0 ? (
          <div>
            <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
              Fracture toughness K_Ic
            </dt>
            <dd className="m-0 mt-0.5 font-mono text-[12px] tabular-nums text-[#e2e8f0]">
              {kic
                .map((pt) => `${pt.temp_k} K: ${formatMaybeNumber(pt.kic_mpa_sqrt_m)} MPa√m`)
                .join(" · ")}
            </dd>
          </div>
        ) : null}
        {thermal.length > 0 ? (
          <div>
            <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Thermal properties</dt>
            <dd className="m-0 mt-0.5 font-mono text-[12px] tabular-nums text-[#e2e8f0]">
              {thermal
                .slice(0, 3)
                .map((pt) => {
                  const parts = [`${pt.temp_k} K`];
                  if (pt.thermal_conductivity_w_mk !== null) parts.push(`k=${pt.thermal_conductivity_w_mk} W/m·K`);
                  if (pt.cte_um_mk !== null) parts.push(`CTE=${pt.cte_um_mk} µm/m·K`);
                  return parts.join(" ");
                })
                .join(" · ")}
            </dd>
          </div>
        ) : null}
      </dl>
      {fatigue?.dominant_degradation ? (
        <p className="mb-0 mt-2 text-[12px] leading-snug text-[#94a3b8]">
          <strong className="text-[#cbd5e1]">Fatigue / creep:</strong> {fatigue.dominant_degradation}
        </p>
      ) : null}
    </div>
  );
}

function CrossLinkBlock({
  material,
  extraEvents,
}: {
  material: MaterialRecord;
  extraEvents?: string[];
}) {
  const links = crossLinksFor(material);
  const faultEventIds = [...new Set([...links.faultEventIds, ...(extraEvents ?? [])])];
  return (
    <div className="mat-links text-[13px] text-[#cbd5e1]">
      {faultEventIds.length > 0 ? (
        <div className="mb-2 flex flex-wrap items-center gap-1.5">
          <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Fault-tree events:</span>
          {faultEventIds.map((id) => {
            const href = `/lab/systems?event=${encodeURIComponent(id)}`;
            return (
              <a
                key={id}
                href={href}
                onClick={(event) => follow(event, href)}
                className="rounded-full border border-[rgba(92,184,228,0.32)] bg-[rgba(92,184,228,0.1)] px-2 py-0.5 font-mono text-[11px] text-[#bfe3f7] no-underline hover:bg-[rgba(92,184,228,0.2)]"
              >
                {eventName(id)}
              </a>
            );
          })}
        </div>
      ) : (
        <p>The current methalox fault tree has no basic event named for this material.</p>
      )}
      {material.real_mishap_links.length > 0 ? (
        <ul className="pl-4">
          {material.real_mishap_links.map((link) => {
            const atlasHref = `/lab/failures?tag=${encodeURIComponent(link.launch_tag)}`;
            return (
              <li key={link.source_url}>
                {link.mission}. {link.mechanism}{" "}
                <a className="text-[#5cb8e4] no-underline hover:underline" href={atlasHref} onClick={(event) => follow(event, atlasHref)}>
                  Failure atlas ({link.launch_tag})
                </a>
                {" · "}
                <a className="text-[#5cb8e4] no-underline hover:underline" href={link.source_url} target="_blank" rel="noreferrer">
                  Investigation
                </a>
              </li>
            );
          })}
        </ul>
      ) : links.launchTags.length > 0 ? (
        <p>
          Related launch tags:{" "}
          {links.launchTags.map((tag, idx) => {
            const atlasHref = `/lab/failures?tag=${encodeURIComponent(tag)}`;
            return (
              <span key={tag}>
                {idx > 0 ? ", " : ""}
                <a className="text-[#5cb8e4] no-underline hover:underline" href={atlasHref} onClick={(event) => follow(event, atlasHref)}>
                  {tag}
                </a>
              </span>
            );
          })}
        </p>
      ) : (
        <p>
          This pack attaches no cited mishap investigation to {shortName(material)}.{" "}
          <a className="text-[#5cb8e4] no-underline hover:underline" href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            Open failure atlas
          </a>
        </p>
      )}
    </div>
  );
}
