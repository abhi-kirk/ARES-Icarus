import { useEffect, useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { failuresByDecadeOption, failuresByPhaseOption, failuresBySubsystemOption } from "../lab/failureCharts";
import {
  atlasKpis,
  CYCLE_LABELS,
  DEFAULT_ATLAS_FILTERS,
  filterAtlasEvents,
  isFailureAtlasFile,
  PHASE_LABELS,
  SUBSYSTEM_LABELS,
  uniqueSorted,
  type AtlasConfidenceFilter,
  type AtlasFilters,
  type AtlasRegimeFilter,
  type FailureAtlasEvent,
  type FailureAtlasFile,
} from "../lab/failureTypes";
import { follow } from "../route";

type LoadState =
  | { status: "loading" }
  | { status: "missing" }
  | { status: "ready"; data: FailureAtlasFile };

function pct(value: number): string {
  return `${(value * 100).toFixed(1)}%`;
}

function labelOf(map: Record<string, string>, key: string): string {
  return map[key] ?? key;
}

export function FailureAtlasPage() {
  const [load, setLoad] = useState<LoadState>({ status: "loading" });
  const [filters, setFilters] = useState<AtlasFilters>(DEFAULT_ATLAS_FILTERS);
  const [selectedId, setSelectedId] = useState<string | null>(null);

  useEffect(() => {
    let cancelled = false;
    void fetch("/lab-data/failure_atlas.json")
      .then(async (response) => {
        if (!response.ok) return { status: "missing" } as const;
        const data = (await response.json()) as unknown;
        if (!isFailureAtlasFile(data)) return { status: "missing" } as const;
        return { status: "ready", data } as const;
      })
      .catch(() => ({ status: "missing" }) as const)
      .then((state) => {
        if (!cancelled) setLoad(state);
      });
    return () => {
      cancelled = true;
    };
  }, []);

  const events = load.status === "ready" ? load.data.events : [];
  const filtered = useMemo(() => filterAtlasEvents(events, filters), [events, filters]);
  const kpis = useMemo(() => atlasKpis(filtered), [filtered]);
  const families = useMemo(() => uniqueSorted(events.map((event) => event.vehicle_family || event.vehicle)), [events]);
  const cycles = useMemo(() => uniqueSorted(events.map((event) => event.propulsion_cycle)), [events]);
  const subsystems = useMemo(() => uniqueSorted(events.map((event) => event.subsystem)), [events]);
  const decades = useMemo(
    () => [...new Set(events.map((event) => event.decade).filter((value): value is number => value !== null))].sort((a, b) => a - b),
    [events],
  );
  const selected = filtered.find((event) => event.event_id === selectedId) ?? filtered[0] ?? null;
  const decadeOption = useMemo(() => (filtered.length ? failuresByDecadeOption(filtered) : null), [filtered]);
  const subsystemOption = useMemo(() => (filtered.length ? failuresBySubsystemOption(filtered) : null), [filtered]);
  const phaseOption = useMemo(() => (filtered.length ? failuresByPhaseOption(filtered) : null), [filtered]);
  const visibleRows = filtered.slice(0, 180);

  function patch(next: Partial<AtlasFilters>) {
    setFilters((current) => ({ ...current, ...next }));
  }

  return (
    <main className="atlas-page" id="reading-main">
      <header className="atlas-head">
        <p className="atlas-kicker">
          <a href="/lab" onClick={(event) => follow(event, "/lab")}>
            Flight Records
          </a>
        </p>
        <h1>Failure atlas</h1>
        <p className="atlas-lead">
          Each row is one launch failure, pad loss, or unsuccessful recovery drawn from GCAT and Launch Library 2.
          GCAT LaunchCode and FailCode stay as McDowell recorded them. A filled mode sits beside those codes and
          carries the source link, the match confidence, and the caveats.
        </p>
      </header>

      {load.status === "loading" ? (
        <p className="atlas-empty" role="status">
          Loading failure atlas
        </p>
      ) : null}
      {load.status === "missing" ? (
        <p className="atlas-empty" role="status">
          failure_atlas.json is not staged. Rebuild the local launch-failure extract and copy the compact export into
          sim/public/lab-data, then reload. This page does not invent mishap rows.
        </p>
      ) : null}

      {load.status === "ready" ? (
        <>
          <p className="atlas-attr">
            {load.data.attribution.join(" · ")} · {load.data.n_events} events
          </p>

          <div className="atlas-filter-bar">
            <label className="atlas-select">
              <span>Regime</span>
              <select
                value={filters.regime}
                onChange={(event) => patch({ regime: event.target.value as AtlasRegimeFilter })}
                aria-label="Regime"
              >
                <option value="all">All</option>
                <option value="orbital">Orbital</option>
                <option value="recovery">Recovery / Landing</option>
                <option value="pad">Pad</option>
              </select>
            </label>
            <label className="atlas-select">
              <span>Decade from</span>
              <select
                value={filters.decadeFrom ?? ""}
                onChange={(event) => patch({ decadeFrom: event.target.value ? Number(event.target.value) : null })}
                aria-label="Decade from"
              >
                <option value="">Any</option>
                {decades.map((decade) => (
                  <option key={decade} value={decade}>
                    {decade}s
                  </option>
                ))}
              </select>
            </label>
            <label className="atlas-select">
              <span>Decade to</span>
              <select
                value={filters.decadeTo ?? ""}
                onChange={(event) => patch({ decadeTo: event.target.value ? Number(event.target.value) : null })}
                aria-label="Decade to"
              >
                <option value="">Any</option>
                {decades.map((decade) => (
                  <option key={decade} value={decade}>
                    {decade}s
                  </option>
                ))}
              </select>
            </label>
            <label className="atlas-select">
              <span>Vehicle family</span>
              <select value={filters.family} onChange={(event) => patch({ family: event.target.value })} aria-label="Vehicle family">
                <option value="all">All</option>
                {families.map((family) => (
                  <option key={family} value={family}>
                    {family}
                  </option>
                ))}
              </select>
            </label>
            <label className="atlas-select">
              <span>Propulsion cycle</span>
              <select value={filters.cycle} onChange={(event) => patch({ cycle: event.target.value })} aria-label="Propulsion cycle">
                <option value="all">All</option>
                {cycles.map((cycle) => (
                  <option key={cycle} value={cycle}>
                    {labelOf(CYCLE_LABELS, cycle)}
                  </option>
                ))}
              </select>
            </label>
            <label className="atlas-select">
              <span>Subsystem</span>
              <select
                value={filters.subsystem}
                onChange={(event) => patch({ subsystem: event.target.value })}
                aria-label="Subsystem"
              >
                <option value="all">All</option>
                {subsystems.map((subsystem) => (
                  <option key={subsystem} value={subsystem}>
                    {labelOf(SUBSYSTEM_LABELS, subsystem)}
                  </option>
                ))}
              </select>
            </label>
            <label className="atlas-select">
              <span>Confidence</span>
              <select
                value={filters.confidence}
                onChange={(event) => patch({ confidence: event.target.value as AtlasConfidenceFilter })}
                aria-label="Confidence"
              >
                <option value="high_medium">High + Medium only</option>
                <option value="all">All, including low</option>
              </select>
            </label>
            <label className="atlas-select">
              <span>Search</span>
              <input
                value={filters.query}
                onChange={(event) => patch({ query: event.target.value })}
                aria-label="Search mishaps"
                placeholder="Tag, vehicle, cause"
              />
            </label>
          </div>

          <section className="atlas-kpis" aria-label="Filtered counts">
            <p>
              <strong>{kpis.n}</strong> events
            </p>
            <p>
              <strong>{pct(kpis.knownSubsystemPct)}</strong> with a known subsystem
            </p>
            <p>
              <strong>{pct(kpis.recoveryPct)}</strong> recovery vs <strong>{pct(kpis.ascentPct)}</strong> ascent or pad
            </p>
            <p>
              <strong>{kpis.reports}</strong> attached official reports
            </p>
          </section>

          {filtered.length === 0 ? (
            <p className="atlas-empty" role="status">
              No events match the current filters.
            </p>
          ) : (
            <>
              <div className="atlas-charts">
                <div className="atlas-chart">
                  <p className="atlas-chart-label">Failures by decade</p>
                  {decadeOption ? <ChartView option={decadeOption} /> : null}
                </div>
                <div className="atlas-chart">
                  <p className="atlas-chart-label">Failures by subsystem</p>
                  {subsystemOption ? <ChartView option={subsystemOption} /> : null}
                </div>
                <div className="atlas-chart">
                  <p className="atlas-chart-label">Failures by flight phase</p>
                  {phaseOption ? <ChartView option={phaseOption} /> : null}
                </div>
              </div>
              <p className="atlas-note">
                Unknown stays on the subsystem chart. A reusable landing loss is a later event, and GCAT can still
                code the ascent as a success. Max q is peak aerodynamic pressure.
              </p>

              <div className="atlas-split">
                <div className="atlas-table-wrap">
                  <table className="atlas-table">
                    <thead>
                      <tr>
                        <th scope="col">Tag</th>
                        <th scope="col">Date</th>
                        <th scope="col">Vehicle</th>
                        <th scope="col">Regime</th>
                        <th scope="col">FailCode</th>
                        <th scope="col">Subsystem</th>
                        <th scope="col">Phase</th>
                        <th scope="col">Confidence</th>
                      </tr>
                    </thead>
                    <tbody>
                      {visibleRows.map((event) => (
                        <tr
                          key={event.event_id}
                          className={selected?.event_id === event.event_id ? "is-current" : undefined}
                        >
                          <th scope="row">
                            <button type="button" className="atlas-row" onClick={() => setSelectedId(event.event_id)}>
                              {event.launch_tag}
                            </button>
                          </th>
                          <td>{event.date ?? "n/a"}</td>
                          <td>{event.vehicle ?? "n/a"}</td>
                          <td>{event.atlas_regime}</td>
                          <td>{event.gcat_fail_code ?? "n/a"}</td>
                          <td>{labelOf(SUBSYSTEM_LABELS, event.subsystem)}</td>
                          <td>{labelOf(PHASE_LABELS, event.flight_phase)}</td>
                          <td>{event.confidence}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                  {filtered.length > visibleRows.length ? (
                    <p className="atlas-note">
                      Showing {visibleRows.length} of {filtered.length} filtered events. Narrow the filters to see the
                      rest.
                    </p>
                  ) : null}
                </div>
                {selected ? <MishapCard event={selected} /> : null}
              </div>
            </>
          )}
        </>
      ) : null}
    </main>
  );
}

function MishapCard({ event }: { event: FailureAtlasEvent }) {
  const report = event.investigation_url || event.source_url;
  return (
    <aside className="atlas-card" aria-label="Mishap detail">
      <h2>
        {event.launch_tag} · {event.vehicle ?? "Unknown vehicle"}
      </h2>
      <p className="atlas-card-meta">
        {event.date ?? "n/a"} · {event.atlas_regime} · GCAT {event.gcat_launch_code ?? "n/a"} /{" "}
        {event.gcat_fail_code ?? "n/a"}
      </p>
      <dl>
        <div>
          <dt>Subsystem</dt>
          <dd>{labelOf(SUBSYSTEM_LABELS, event.subsystem)}</dd>
        </div>
        <div>
          <dt>Cycle</dt>
          <dd>{labelOf(CYCLE_LABELS, event.propulsion_cycle)}</dd>
        </div>
        <div>
          <dt>Phase</dt>
          <dd>{labelOf(PHASE_LABELS, event.flight_phase)}</dd>
        </div>
        <div>
          <dt>Confidence</dt>
          <dd>{event.confidence}</dd>
        </div>
      </dl>
      <p>{event.root_cause_summary || "No cited cause summary is attached to this row."}</p>
      {event.caveats.length ? (
        <ul>
          {event.caveats.map((caveat) => (
            <li key={caveat}>{caveat}</li>
          ))}
        </ul>
      ) : null}
      {report ? (
        <p>
          <a href={report} target="_blank" rel="noreferrer">
            Open source
          </a>
        </p>
      ) : (
        <p>No source URL is attached.</p>
      )}
    </aside>
  );
}
