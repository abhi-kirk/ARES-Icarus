import { useMemo, useState } from "react";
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
  isMaterialsFile,
  isQualStandardsFile,
  qualFactorCount,
  shortName,
  type MaterialCategoryFilter,
  type MaterialRecord,
  type MaterialsFile,
  type QualFactor,
  type QualStandardsFile,
  type StrengthMetric,
} from "../lab/materialsTypes";
import { BASIC_EVENTS } from "../lab/rocketTreeData";
import { Badge, humanizeToken, InfoTip, KpiTile, LabShell, SegmentedControl } from "../lab/ui";
import { LabDataGrid, type LabGridColumn } from "../lab/ui/LabDataGrid";
import type { CustomCellRendererProps } from "ag-grid-react";
import { follow } from "../route";

type LoadState =
  | { status: "loading" }
  | { status: "missing" }
  | { status: "ready"; materials: MaterialsFile; standards: QualStandardsFile };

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
    const [materialsResponse, standardsResponse] = await Promise.all([
      fetch("/lab-data/materials.json"),
      fetch("/lab-data/qual_standards.json"),
    ]);
    if (!materialsResponse.ok || !standardsResponse.ok) return { status: "missing" };
    const materials = (await materialsResponse.json()) as unknown;
    const standards = (await standardsResponse.json()) as unknown;
    if (!isMaterialsFile(materials) || !isQualStandardsFile(standards)) return { status: "missing" };
    return { status: "ready", materials, standards };
  } catch {
    return { status: "missing" };
  }
}

export function MaterialsCatalogPage() {
  const query = useQuery({
    queryKey: ["lab-materials-pack"],
    queryFn: fetchMaterialsPack,
  });
  const load: LoadState = query.data ?? { status: "loading" };
  const [metric, setMetric] = useState<StrengthMetric>("yield_mpa");
  const [category, setCategory] = useState<MaterialCategoryFilter>("all");
  const [queryText, setQueryText] = useState("");
  const [selectedIds, setSelectedIds] = useState<string[]>([...DEFAULT_SELECTED_IDS]);
  const [inspectId, setInspectId] = useState<string>(DEFAULT_SELECTED_IDS[0]);
  const [standardId, setStandardId] = useState("all");
  const [standardQuery, setStandardQuery] = useState("");

  const materials = useMemo(() => (load.status === "ready" ? load.materials.materials : []), [load]);
  const standards = useMemo(() => (load.status === "ready" ? load.standards.standards : []), [load]);
  const visible = useMemo(() => filterMaterials(materials, category, queryText), [materials, category, queryText]);
  const chartIds = useMemo(
    () => selectedIds.filter((id) => visible.some((material) => material.id === id)),
    [selectedIds, visible],
  );
  const strengthOption = useMemo(
    () => strengthVsTempOption(visible, metric, chartIds),
    [visible, metric, chartIds],
  );
  const comparisonOption = useMemo(
    () => categoryCountOrComparisonOption(visible, metric),
    [visible, metric],
  );
  const inspected =
    materials.find((material) => material.id === inspectId) ?? visible[0] ?? materials[0] ?? null;
  const factorRows = useMemo(
    () => filterQualFactors(standards, standardId, standardQuery),
    [standards, standardId, standardQuery],
  );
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
          materials.json or qual_standards.json is missing from sim/public/lab-data. This page shows only staged
          material properties.
        </p>
      ) : null}

      {load.status === "ready" ? (
        <>
          <section aria-label="Cryogenic to hot operating envelope">
            <div className="mb-2 flex items-center gap-1.5">
              <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">Operating envelope</h2>
              <InfoTip label="About the operating envelope" title="Operating envelope">
                <p>
                  Each bar is the tabulated temperature span of one material, from 4 K to 1,200 K. Liquid hydrogen sits
                  near 20 K, liquid oxygen near 90 K, liquid methane near 112 K, room temperature is marked at 295 K, and
                  the hot section starts above 800 K. Click a bar to inspect that material.
                </p>
              </InfoTip>
            </div>
            <MaterialsEnvelope materials={visible} selectedId={inspected?.id ?? null} onSelect={setInspectId} />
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
                className="h-9 min-w-[180px] flex-1 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[16px] text-[#e2e8f0] outline-none md:text-[13px]"
                type="search"
                value={queryText}
                onChange={(event) => setQueryText(event.target.value)}
                aria-label="Search materials by name, usage, or failure mode"
                placeholder="Search materials"
              />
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
                <p className="mat-chart-label">{metric === "yield_mpa" ? "Yield" : "UTS"} versus temperature</p>
                <ChartView option={strengthOption} />
              </div>
              <div className="mat-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                <p className="mat-chart-label">
                  Room temperature versus cryogenic {metric === "yield_mpa" ? "yield" : "UTS"}
                </p>
                <ChartView option={comparisonOption} />
              </div>
            </div>
          </section>

          <section aria-label="Material catalog">
            <div className="grid grid-cols-1 items-start gap-3 lg:grid-cols-[240px_minmax(0,1fr)]">
              <div className="flex flex-col gap-1" role="list">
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
                    <strong className="block text-[13px] text-[#f5f5f5]">{shortName(material)}</strong>
                    <span className="text-[12px] text-[#94a3b8]">{categoryLabel(material.category)}</span>
                  </button>
                ))}
              </div>
              {inspected ? (
                <article className="mat-inspect sticky top-14 max-h-[calc(100dvh-5rem)] overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-4">
                  <div className="flex items-start justify-between gap-2">
                    <h3 className="m-0 text-[1.05rem] font-semibold text-[#f5f5f5]">{inspected.name}</h3>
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
                    <table className="ls-table">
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
                  <h4 className="mb-1 mt-3 text-[12px] uppercase tracking-[0.06em] text-[#94a3b8]">Fault tree and mishaps</h4>
                  <CrossLinkBlock material={inspected} />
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

          <section aria-label="Qualification standards">
            <div className="mb-2 flex flex-wrap items-center gap-2">
              <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">Qualification standards</h2>
              <InfoTip label="About qualification standards" title="Qualification standards">
                <p>
                  These four public standards set the strength, life, test, and fracture-control factors used when a
                  launch-vehicle part is qualified. The numbers below are the published factors, copied as printed.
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
                className="h-9 min-w-[180px] flex-1 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[16px] text-[#e2e8f0] outline-none md:text-[13px]"
                type="search"
                value={standardQuery}
                onChange={(event) => setStandardQuery(event.target.value)}
                aria-label="Search qualification factors"
                placeholder="Search factors"
              />
            </div>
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

function CrossLinkBlock({ material }: { material: MaterialRecord }) {
  const links = crossLinksFor(material);
  return (
    <div className="mat-links text-[13px] text-[#cbd5e1]">
      {links.faultEventIds.length > 0 ? (
        <p>
          Fault-tree events: {links.faultEventIds.map((id) => eventName(id)).join(", ")}.{" "}
          <a className="text-[#5cb8e4] no-underline" href="/lab/systems" onClick={(event) => follow(event, "/lab/systems")}>
            Open fault tree
          </a>
        </p>
      ) : (
        <p>The current methalox fault tree has no basic event named for this material.</p>
      )}
      {material.real_mishap_links.length > 0 ? (
        <ul className="pl-4">
          {material.real_mishap_links.map((link) => (
            <li key={link.source_url}>
              {link.mission}. {link.mechanism}{" "}
              <a className="text-[#5cb8e4] no-underline" href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
                Failure atlas
              </a>
              {" · "}
              <a className="text-[#5cb8e4] no-underline" href={link.source_url} target="_blank" rel="noreferrer">
                Investigation
              </a>
            </li>
          ))}
        </ul>
      ) : links.launchTags.length > 0 ? (
        <p>
          Related launch tags: {links.launchTags.join(", ")}.{" "}
          <a className="text-[#5cb8e4] no-underline" href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            Open failure atlas
          </a>
        </p>
      ) : (
        <p>
          This pack attaches no cited mishap investigation to {shortName(material)}.{" "}
          <a className="text-[#5cb8e4] no-underline" href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            Open failure atlas
          </a>
        </p>
      )}
    </div>
  );
}
