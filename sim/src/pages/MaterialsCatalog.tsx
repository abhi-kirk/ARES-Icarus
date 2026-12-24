import { useEffect, useMemo, useState } from "react";
import { ChartView } from "../ChartView";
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
  type QualStandardsFile,
  type StrengthMetric,
} from "../lab/materialsTypes";
import { BASIC_EVENTS } from "../lab/rocketTreeData";
import { follow } from "../route";

type LoadState =
  | { status: "loading" }
  | { status: "missing" }
  | { status: "ready"; materials: MaterialsFile; standards: QualStandardsFile };

function eventName(id: string): string {
  return BASIC_EVENTS.find((event) => event.id === id)?.name ?? id;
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

export function MaterialsCatalogPage() {
  const [load, setLoad] = useState<LoadState>({ status: "loading" });
  const [metric, setMetric] = useState<StrengthMetric>("yield_mpa");
  const [category, setCategory] = useState<MaterialCategoryFilter>("all");
  const [query, setQuery] = useState("");
  const [selectedIds, setSelectedIds] = useState<string[]>([...DEFAULT_SELECTED_IDS]);
  const [inspectId, setInspectId] = useState<string>(DEFAULT_SELECTED_IDS[0]);
  const [standardId, setStandardId] = useState("all");
  const [standardQuery, setStandardQuery] = useState("");

  useEffect(() => {
    let cancelled = false;
    void Promise.all([
      fetch("/lab-data/materials.json").then(async (response) => {
        if (!response.ok) return null;
        return (await response.json()) as unknown;
      }),
      fetch("/lab-data/qual_standards.json").then(async (response) => {
        if (!response.ok) return null;
        return (await response.json()) as unknown;
      }),
    ])
      .then(([materials, standards]) => {
        if (cancelled) return;
        if (!isMaterialsFile(materials) || !isQualStandardsFile(standards)) {
          setLoad({ status: "missing" });
          return;
        }
        setLoad({ status: "ready", materials, standards });
      })
      .catch(() => {
        if (!cancelled) setLoad({ status: "missing" });
      });
    return () => {
      cancelled = true;
    };
  }, []);

  const materials = load.status === "ready" ? load.materials.materials : [];
  const standards = load.status === "ready" ? load.standards.standards : [];
  const visible = useMemo(() => filterMaterials(materials, category, query), [materials, category, query]);
  const chartIds = selectedIds.filter((id) => visible.some((material) => material.id === id));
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
  const pointCount = materials.reduce((sum, material) => sum + material.temperature_curve.length, 0);

  function toggleSelected(id: string) {
    setSelectedIds((current) => (current.includes(id) ? current.filter((item) => item !== id) : [...current, id]));
  }

  return (
    <main className="mat-page" id="reading-main">
      <header className="mat-head">
        <p className="mat-kicker">
          <a href="/lab" onClick={(event) => follow(event, "/lab")}>
            Flight Records
          </a>
          {" · "}
          <a href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            Failure atlas
          </a>
          {" · "}
          <a href="/lab/systems" onClick={(event) => follow(event, "/lab/systems")}>
            Subsystem fault tree
          </a>
          {" · "}
          <a href="/lab/demrel" onClick={(event) => follow(event, "/lab/demrel")}>
            Demonstrated reliability
          </a>
          {" · "}
          <a href="/lab/graph" onClick={(event) => follow(event, "/lab/graph")}>
            Reliability physics library
          </a>
        </p>
        <h1>Rocket materials</h1>
        <p className="mat-lead">
          A launch vehicle uses different alloys in different zones because a cryogenic tank, a hot chamber wall, a
          helium bottle, and a heat-shield tile each ask a different thing of the material. Yield is the stress where
          the metal starts to stay bent. Ultimate tensile strength, written UTS, is the stress where the specimen
          breaks. Both numbers change with temperature, which is why 304L and 301 stainless get stronger in liquid
          oxygen and liquid hydrogen, and why Inconel 718 and GRCop-84 are chosen to keep useful strength in the hot
          section.
        </p>
        <p className="mat-note">
          Every tabulated point on this page comes from a cited public table. A null means no tabulated public value
          was found in the fetched sources, and the charts leave those gaps unplotted.
        </p>
      </header>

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
          <section className="mat-kpis" aria-label="Materials catalog readings">
            <p>
              <strong>{materials.length}</strong> materials
            </p>
            <p>
              <strong>{pointCount}</strong> temperature points
            </p>
            <p>
              <strong>{standards.length}</strong> standards
            </p>
            <p>
              <strong>{qualFactorCount(standards)}</strong> published factors
            </p>
          </section>

          <section className="mat-section" aria-labelledby="mat-explorer-title">
            <h2 id="mat-explorer-title">Temperature and strength</h2>
            <p className="mat-note">
              Liquid hydrogen sits near 20 K, liquid oxygen near 90 K, liquid methane near 112 K, and room temperature
              is marked at 295 K. Austenitic stainless steels used in cryogenic tanks gain strength as they cool.
              Hot-section alloys are the ones that still carry load above 900 K.
            </p>
            <div className="mat-toolbar">
              <div className="mat-presets" role="group" aria-label="Strength metric">
                <button
                  type="button"
                  className={metric === "yield_mpa" ? "mat-preset is-current" : "mat-preset"}
                  onClick={() => setMetric("yield_mpa")}
                >
                  Yield (MPa)
                </button>
                <button
                  type="button"
                  className={metric === "uts_mpa" ? "mat-preset is-current" : "mat-preset"}
                  onClick={() => setMetric("uts_mpa")}
                >
                  UTS (MPa)
                </button>
              </div>
              <div className="mat-presets" role="group" aria-label="Vehicle zone">
                {CATEGORY_FILTERS.map((item) => (
                  <button
                    key={item.id}
                    type="button"
                    className={item.id === category ? "mat-preset is-current" : "mat-preset"}
                    onClick={() => setCategory(item.id)}
                  >
                    {item.label}
                  </button>
                ))}
              </div>
            </div>
            <label className="mat-search">
              <span>Search materials</span>
              <input
                type="search"
                value={query}
                onChange={(event) => setQuery(event.target.value)}
                aria-label="Search materials by name, usage, or failure mode"
              />
            </label>
            <div className="mat-checks" role="group" aria-label="Materials on the charts">
              {visible.map((material) => (
                <label key={material.id} className="mat-check">
                  <input
                    type="checkbox"
                    checked={selectedIds.includes(material.id)}
                    onChange={() => toggleSelected(material.id)}
                  />
                  <span>{shortName(material)}</span>
                </label>
              ))}
            </div>
            <div className="mat-charts">
              <div className="mat-chart">
                <p className="mat-chart-label">
                  {metric === "yield_mpa" ? "Yield" : "UTS"} versus temperature
                </p>
                <ChartView option={strengthOption} />
              </div>
              <div className="mat-chart">
                <p className="mat-chart-label">Room temperature versus cryogenic {metric === "yield_mpa" ? "yield" : "UTS"}</p>
                <ChartView option={comparisonOption} />
              </div>
            </div>
            <p className="mat-note">
              The bar chart keeps only materials that have both a room-temperature point and a cryogenic point at or
              below 90 K for the selected metric. GRCop-84 has no tabulated cryogenic tensile values in this pack, and
              Carbon-Epoxy COPV has no tabulated yield or UTS at all.
            </p>
          </section>

          <section className="mat-section" aria-labelledby="mat-catalog-title">
            <h2 id="mat-catalog-title">Material catalog</h2>
            <p className="mat-note">
              Open a material to read where it flies, every tabulated temperature point with its test condition, the
              failure modes that dominate that alloy or composite, and the public sources.
            </p>
            <div className="mat-split">
              <div className="mat-list" role="list">
                {visible.map((material) => (
                  <button
                    key={material.id}
                    type="button"
                    role="listitem"
                    className={inspected?.id === material.id ? "mat-item is-current" : "mat-item"}
                    onClick={() => setInspectId(material.id)}
                  >
                    <strong>{shortName(material)}</strong>
                    <span>{categoryLabel(material.category)}</span>
                  </button>
                ))}
              </div>
              {inspected ? (
                <article className="mat-inspect">
                  <h3>{inspected.name}</h3>
                  <p className="mat-card-meta">{categoryLabel(inspected.category)}</p>
                  <p>{gainSentence(inspected)}</p>
                  <h4>Where it flies</h4>
                  <ul>
                    {inspected.rocket_usage.map((line) => (
                      <li key={line}>{line}</li>
                    ))}
                  </ul>
                  <h4>Tabulated temperature points</h4>
                  <div className="mat-table-wrap">
                    <table className="mat-table">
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
                            <td>{point.temp_k}</td>
                            <td>{formatMaybeNumber(point.yield_mpa)}</td>
                            <td>{formatMaybeNumber(point.uts_mpa)}</td>
                            <td>{formatMaybeNumber(point.modulus_gpa)}</td>
                            <td>{point.condition}</td>
                            <td>
                              <a href={point.source_url} target="_blank" rel="noreferrer">
                                table
                              </a>
                            </td>
                          </tr>
                        ))}
                      </tbody>
                    </table>
                  </div>
                  <h4>Dominant failure modes</h4>
                  <ul>
                    {inspected.dominant_failure_modes.map((mode) => (
                      <li key={mode}>{mode}</li>
                    ))}
                  </ul>
                  <h4>Fault tree and mishaps</h4>
                  <CrossLinkBlock material={inspected} />
                  {inspected.notes ? <p className="mat-note">{inspected.notes}</p> : null}
                  <h4>Cited sources</h4>
                  <ul className="mat-sources">
                    {inspected.sources.map((source) => (
                      <li key={source.url}>
                        <a href={source.url} target="_blank" rel="noreferrer">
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

          <section className="mat-section" aria-labelledby="mat-qual-title">
            <h2 id="mat-qual-title">Qualification standards</h2>
            <p className="mat-note">
              These four public standards set the strength, life, test, and fracture-control factors used when a
              launch-vehicle part is qualified. The numbers below are the published factors, copied as printed. The
              demonstrated-reliability planner on{" "}
              <a href="/lab/demrel" onClick={(event) => follow(event, "/lab/demrel")}>
                /lab/demrel
              </a>{" "}
              uses the same qualification idea for test counts.
            </p>
            <div className="mat-presets" role="group" aria-label="Qualification standard">
              <button
                type="button"
                className={standardId === "all" ? "mat-preset is-current" : "mat-preset"}
                onClick={() => setStandardId("all")}
              >
                All standards
              </button>
              {standards.map((standard) => (
                <button
                  key={standard.id}
                  type="button"
                  className={standard.id === standardId ? "mat-preset is-current" : "mat-preset"}
                  onClick={() => setStandardId(standard.id)}
                >
                  {standard.id === "NASA-STD-5012" ? "NASA-STD-5012C" : standard.id}
                </button>
              ))}
            </div>
            {standardId !== "all"
              ? standards
                  .filter((standard) => standard.id === standardId)
                  .map((standard) => (
                    <p key={standard.id} className="mat-note">
                      {standard.title}. {standard.scope} {standard.revision_year}.
                    </p>
                  ))
              : null}
            <label className="mat-search">
              <span>Search factors</span>
              <input
                type="search"
                value={standardQuery}
                onChange={(event) => setStandardQuery(event.target.value)}
                aria-label="Search qualification factors"
              />
            </label>
            <div className="mat-table-wrap">
              <table className="mat-table mat-qual">
                <thead>
                  <tr>
                    <th scope="col">Standard</th>
                    <th scope="col">Factor</th>
                    <th scope="col">Value</th>
                    <th scope="col">Context</th>
                    <th scope="col">Source</th>
                  </tr>
                </thead>
                <tbody>
                  {factorRows.map((factor) => (
                    <tr key={`${factor.standardId}-${factor.name}`}>
                      <td>{factor.standardId === "NASA-STD-5012" ? "NASA-STD-5012C" : factor.standardId}</td>
                      <th scope="row">{factor.name}</th>
                      <td>{formatFactorValue(factor.value)}</td>
                      <td>{factor.context}</td>
                      <td>
                        <a href={factor.source_url} target="_blank" rel="noreferrer">
                          PDF
                        </a>
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
            <p className="mat-note">
              {factorRows.length} of {qualFactorCount(standards)} factors match this filter.
            </p>
          </section>
        </>
      ) : null}
    </main>
  );
}

function CrossLinkBlock({ material }: { material: MaterialRecord }) {
  const links = crossLinksFor(material);
  return (
    <div className="mat-links">
      {links.faultEventIds.length > 0 ? (
        <p>
          Fault-tree events on{" "}
          <a href="/lab/systems" onClick={(event) => follow(event, "/lab/systems")}>
            /lab/systems
          </a>
          {": "}
          {links.faultEventIds.map((id) => eventName(id)).join(", ")}.
        </p>
      ) : (
        <p>The current methalox fault tree has no basic event named for this material.</p>
      )}
      {material.real_mishap_links.length > 0 ? (
        <ul>
          {material.real_mishap_links.map((link) => (
            <li key={link.source_url}>
              {link.mission}. {link.mechanism}{" "}
              <a href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
                Failure atlas
              </a>
              {" · "}
              <a href={link.source_url} target="_blank" rel="noreferrer">
                investigation
              </a>
            </li>
          ))}
        </ul>
      ) : links.launchTags.length > 0 ? (
        <p>
          Related launch tags on{" "}
          <a href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            /lab/failures
          </a>
          {": "}
          {links.launchTags.join(", ")}.
        </p>
      ) : (
        <p>
          This pack attaches no cited mishap investigation to {shortName(material)}. Open the{" "}
          <a href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            failure atlas
          </a>{" "}
          to search the wider mishap record.
        </p>
      )}
    </div>
  );
}
