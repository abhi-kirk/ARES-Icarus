import { useEffect, useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { follow } from "../route";
import {
  falconCloudOption,
  overlayAltitudeOption,
  overlaySpeedOption,
  starshipAltitudeOption,
  starshipSpeedOption,
} from "../lab/labCharts";
import type {
  CatalogFlight,
  FalconCloud,
  FalconFlight,
  FleetFlight,
  LabCatalog,
  LabTab,
  LandingFilter,
  OverlayFlight,
} from "../lab/types";

type CatalogState =
  | { status: "loading" }
  | { status: "unconfigured" }
  | { status: "error"; message: string }
  | { status: "ready"; catalog: LabCatalog };

type SeriesState<T> =
  | { status: "idle" }
  | { status: "loading" }
  | { status: "ready"; data: T }
  | { status: "missing" }
  | { status: "gated"; code: 401 | 403 }
  | { status: "unconfigured" }
  | { status: "error"; message: string };

const TABS: { id: LabTab; label: string }[] = [
  { id: "falcon", label: "Falcon Fleet" },
  { id: "starship", label: "Starship" },
  { id: "cloud", label: "Landing Cloud" },
  { id: "icarus", label: "Icarus-I" },
];

async function loadCatalog(): Promise<CatalogState> {
  try {
    const response = await fetch("/api/lab/flights");
    if (response.status === 503) return { status: "unconfigured" };
    if (!response.ok) return { status: "error", message: "The flight catalog could not be read." };
    const catalog = (await response.json()) as LabCatalog;
    if (!catalog || !Array.isArray(catalog.flights)) {
      return { status: "error", message: "The flight catalog could not be read." };
    }
    return { status: "ready", catalog };
  } catch {
    return { status: "error", message: "The flight catalog could not be read." };
  }
}

async function loadSeries<T>(flightId: string): Promise<SeriesState<T>> {
  try {
    const response = await fetch(`/api/lab/flights/${encodeURIComponent(flightId)}/series`);
    if (response.status === 401 || response.status === 403) {
      return { status: "gated", code: response.status };
    }
    if (response.status === 404) return { status: "missing" };
    if (response.status === 503) return { status: "unconfigured" };
    if (!response.ok) return { status: "error", message: "The series for this flight could not be read." };
    const data = (await response.json()) as T;
    return { status: "ready", data };
  } catch {
    return { status: "error", message: "The series for this flight could not be read." };
  }
}

function percentile(sorted: number[], p: number): number | null {
  if (sorted.length === 0) return null;
  const index = ((sorted.length - 1) * p) / 100;
  const lo = Math.floor(index);
  const hi = Math.ceil(index);
  if (lo === hi) return sorted[lo];
  const weight = index - lo;
  return sorted[lo] * (1 - weight) + sorted[hi] * weight;
}

function touchdownStats(flights: FalconFlight[], landingType: string) {
  const cohort = flights.filter((flight) => flight.landing_type === landingType);
  const times = cohort
    .map((flight) => flight.booster_touchdown_t_s)
    .filter((value): value is number => value !== null && Number.isFinite(value))
    .sort((a, b) => a - b);
  return {
    n: cohort.length,
    nTimed: times.length,
    p10: percentile(times, 10),
    p50: percentile(times, 50),
    p90: percentile(times, 90),
  };
}

function formatSeconds(value: number | null): string {
  if (value === null || !Number.isFinite(value)) return "n/a";
  return `${value.toFixed(1)} s`;
}

function isFleetFlight(value: FleetFlight | null): value is FleetFlight {
  return Boolean(value && Array.isArray(value.series));
}

function isFalconCloud(value: FalconCloud | null): value is FalconCloud {
  return Boolean(value && Array.isArray(value.flights));
}

function isFalconSeries(flight: CatalogFlight): boolean {
  return flight.vehicle === "falcon" && (flight.kind === "flight" || flight.kind === "series");
}

function flightLabel(flight: CatalogFlight): string {
  const index = flight.meta?.flight_index;
  if (index !== null && index !== undefined) return `Flight ${index}`;
  return flight.mission;
}

function SeriesNote({ state, noun }: { state: SeriesState<unknown>; noun: string }) {
  if (state.status === "loading" || state.status === "idle") {
    return <p className="lab-empty">Loading {noun}</p>;
  }
  if (state.status === "unconfigured") {
    return (
      <p className="lab-empty" role="status">
        Series storage is not bound on this host. Add the LAB_R2 bucket, seed the compact JSON, and reload.
      </p>
    );
  }
  if (state.status === "gated") {
    return (
      <p className="lab-empty" role="status">
        {state.code === 401
          ? "This record is private. Sign in with Cloudflare Access to open the series."
          : "Cloudflare Access could not verify this session. Sign in again, then reload."}
      </p>
    );
  }
  if (state.status === "missing") {
    return (
      <p className="lab-empty" role="status">
        The series object for this flight is not in R2. Seed local storage with node scripts/seed_lab_local.mjs, then
        reload.
      </p>
    );
  }
  if (state.status === "error") {
    return (
      <p className="lab-empty" role="status">
        {state.message}
      </p>
    );
  }
  return null;
}

function VisibilityBadge({ flight }: { flight: CatalogFlight }) {
  return <span className={flight.visibility === "private" ? "lab-badge is-private" : "lab-badge"}>{flight.visibility}</span>;
}

export function LabPage() {
  const [catalogState, setCatalogState] = useState<CatalogState>({ status: "loading" });
  const [tab, setTab] = useState<LabTab>("falcon");
  const [serial, setSerial] = useState("");
  const [landingType, setLandingType] = useState<LandingFilter>("all");
  const [outcome, setOutcome] = useState("all");
  const [missionClass, setMissionClass] = useState("all");
  const [showOcr, setShowOcr] = useState(true);
  const [selectedIds, setSelectedIds] = useState<string[]>([]);
  const [seriesById, setSeriesById] = useState<Record<string, SeriesState<FleetFlight>>>({});
  const [starshipId, setStarshipId] = useState("");
  const [starship, setStarship] = useState<SeriesState<FleetFlight>>({ status: "idle" });
  const [falcon, setFalcon] = useState<SeriesState<FalconCloud>>({ status: "idle" });
  const [filter, setFilter] = useState<LandingFilter>("all");

  useEffect(() => {
    let cancelled = false;
    void loadCatalog().then((state) => {
      if (!cancelled) setCatalogState(state);
    });
    return () => {
      cancelled = true;
    };
  }, []);

  const catalog = catalogState.status === "ready" ? catalogState.catalog : null;
  const falconFlights = useMemo(() => catalog?.flights.filter(isFalconSeries) ?? [], [catalog]);
  const starshipFlights = useMemo(
    () =>
      (catalog?.flights.filter((flight) => flight.kind === "starship" || flight.vehicle === "starship") ?? [])
        .slice()
        .sort((a, b) => String(a.launch_utc).localeCompare(String(b.launch_utc))),
    [catalog],
  );
  const cloudFlight = catalog?.flights.find((flight) => flight.kind === "cloud") ?? null;

  const serialOptions = useMemo(() => {
    const counts = new Map<string, number>();
    for (const flight of falconFlights) {
      if (!flight.booster_serial) continue;
      counts.set(flight.booster_serial, (counts.get(flight.booster_serial) ?? 0) + 1);
    }
    return [...counts.entries()].sort((a, b) => b[1] - a[1] || a[0].localeCompare(b[0]));
  }, [falconFlights]);

  const missionOptions = useMemo(() => {
    const values = new Set<string>();
    for (const flight of falconFlights) {
      if (flight.meta?.mission_class) values.add(flight.meta.mission_class);
    }
    return [...values].sort();
  }, [falconFlights]);

  const outcomeOptions = useMemo(() => {
    const values = new Set<string>();
    for (const flight of falconFlights) {
      if (flight.landing_outcome) values.add(flight.landing_outcome);
    }
    return [...values].sort();
  }, [falconFlights]);

  useEffect(() => {
    if (!serial && serialOptions[0]) setSerial(serialOptions[0][0]);
  }, [serial, serialOptions]);

  const filteredFalcon = useMemo(() => {
    return falconFlights
      .filter((flight) => (serial ? flight.booster_serial === serial : true))
      .filter((flight) => (landingType === "all" ? true : flight.landing_type === landingType))
      .filter((flight) => (outcome === "all" ? true : flight.landing_outcome === outcome))
      .filter((flight) => (missionClass === "all" ? true : flight.meta?.mission_class === missionClass))
      .filter((flight) => (showOcr ? true : !flight.meta?.has_ocr_glitch))
      .slice()
      .sort((a, b) => (a.meta?.flight_index ?? 0) - (b.meta?.flight_index ?? 0) || String(a.launch_utc).localeCompare(String(b.launch_utc)));
  }, [falconFlights, serial, landingType, outcome, missionClass, showOcr]);

  useEffect(() => {
    setSelectedIds(earlyMidLatest(filteredFalcon));
  }, [serial, landingType, outcome, missionClass, showOcr, filteredFalcon.length]);

  useEffect(() => {
    if (selectedIds.length === 0) return;
    let cancelled = false;
    for (const id of selectedIds) {
      setSeriesById((current) => (current[id]?.status === "ready" ? current : { ...current, [id]: { status: "loading" } }));
      void loadSeries<FleetFlight>(id).then((state) => {
        if (!cancelled) setSeriesById((current) => ({ ...current, [id]: state }));
      });
    }
    return () => {
      cancelled = true;
    };
  }, [selectedIds]);

  useEffect(() => {
    if (!starshipId && starshipFlights[0]) setStarshipId(starshipFlights[0].flight_id);
  }, [starshipFlights, starshipId]);

  useEffect(() => {
    if (!starshipId) {
      setStarship({ status: "idle" });
      return;
    }
    let cancelled = false;
    setStarship({ status: "loading" });
    void loadSeries<FleetFlight>(starshipId).then((state) => {
      if (!cancelled) setStarship(state);
    });
    return () => {
      cancelled = true;
    };
  }, [starshipId]);

  useEffect(() => {
    if (!cloudFlight) {
      setFalcon({ status: "idle" });
      return;
    }
    let cancelled = false;
    setFalcon({ status: "loading" });
    void loadSeries<FalconCloud>(cloudFlight.flight_id).then((state) => {
      if (!cancelled) setFalcon(state);
    });
    return () => {
      cancelled = true;
    };
  }, [cloudFlight]);

  const overlayFlights: OverlayFlight[] = useMemo(
    () =>
      selectedIds
        .map((id) => {
          const catalogFlight = falconFlights.find((flight) => flight.flight_id === id);
          const state = seriesById[id];
          if (!catalogFlight || !state || state.status !== "ready" || !isFleetFlight(state.data)) return null;
          return { flight_id: id, label: flightLabel(catalogFlight), flight: state.data };
        })
        .filter((item): item is OverlayFlight => item !== null),
    [falconFlights, selectedIds, seriesById],
  );

  const overlayLoading = selectedIds.some((id) => {
    const state = seriesById[id];
    return !state || state.status === "loading" || state.status === "idle";
  });
  const overlayProblem = selectedIds
    .map((id) => seriesById[id])
    .find((state) => state && state.status !== "ready" && state.status !== "loading" && state.status !== "idle");

  const altOption = useMemo(
    () => (overlayFlights.length ? overlayAltitudeOption(overlayFlights) : null),
    [overlayFlights],
  );
  const speedOption = useMemo(
    () => (overlayFlights.length ? overlaySpeedOption(overlayFlights) : null),
    [overlayFlights],
  );

  const starshipReady = starship.status === "ready" && isFleetFlight(starship.data) ? starship.data : null;
  const starshipReturnRows = starshipReady?.series.filter((row) => row.t_s >= 70000) ?? [];
  const starshipReturn = starshipReturnRows.length > 0;
  const starshipReturnWindow = starshipReturn
    ? {
        min: Math.floor(starshipReturnRows[0].t_s) - 10,
        max: Math.ceil(starshipReturnRows[starshipReturnRows.length - 1].t_s) + 10,
      }
    : null;
  const falconReady = falcon.status === "ready" && isFalconCloud(falcon.data) ? falcon.data : null;
  const asds = falconReady ? touchdownStats(falconReady.flights, "ASDS") : null;
  const rtls = falconReady ? touchdownStats(falconReady.flights, "RTLS") : null;
  const plotted =
    falconReady?.flights.filter(
      (flight) => flight.booster_touchdown_t_s !== null && flight.booster_max_alt_m !== null,
    ).length ?? 0;

  function toggleFlight(id: string) {
    setSelectedIds((current) => {
      if (current.includes(id)) return current.filter((item) => item !== id);
      if (current.length >= 4) return current;
      return [...current, id];
    });
  }

  return (
    <main className="lab-page" id="reading-main">
      <header className="lab-head">
        <h1>Flight Records</h1>
        <p className="lab-lead">
          The catalog lists the flights this host is allowed to show. A Falcon series is one booster return drawn at
          one sample a second, with webcast gaps left open. Starship flights keep their recorded cutoffs,
          and the landing cloud is every Falcon booster in this export that was tracked to touchdown.
        </p>
        <p className="lab-lead">
          <a href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            Failure atlas
          </a>
          {" "}
          lists cited launch, pad, and recovery failures from GCAT and Launch Library 2.
        </p>
        <p className="lab-lead">
          <a href="/lab/systems" onClick={(event) => follow(event, "/lab/systems")}>
            Subsystem fault tree
          </a>
          {" "}
          walks a compact methalox booster and engine tree down to minimal cut sets, importance, and cited mishaps.
        </p>
        <p className="lab-lead">
          <a href="/lab/demrel" onClick={(event) => follow(event, "/lab/demrel")}>
            Demonstrated reliability
          </a>
          {" "}
          sizes a zero-failure test campaign, updates a Beta prior as successes and failures arrive, and fits Crow-AMSAA
          growth to cited Falcon 9, Starship, and Electron flights.
        </p>
        <p className="lab-lead">
          <a href="/lab/materials" onClick={(event) => follow(event, "/lab/materials")}>
            Rocket materials
          </a>
          {" "}
          compares cited alloy and composite strength from cryogenic tanks through the hot section, and lists the
          qualification factors those parts are tested against.
        </p>
        <p className="lab-lead">
          <a href="/lab/graph" onClick={(event) => follow(event, "/lab/graph")}>
            Reliability physics library
          </a>
          {" "}
          joins fault-tree events, materials, standards, cited mishaps, program histories, and dynamics scenes in one
          cross-domain graph.
        </p>
      </header>

      <section className="lab-status" aria-label="Catalog status">
        {catalogState.status === "loading" ? <p className="lab-empty">Loading catalog</p> : null}
        {catalogState.status === "unconfigured" ? (
          <p className="lab-empty" role="status">
            The flight catalog is not bound on this host. Add the LAB_DB D1 binding, apply the flights migration, and
            reload.
          </p>
        ) : null}
        {catalogState.status === "error" ? (
          <p className="lab-empty" role="status">
            {catalogState.message}
          </p>
        ) : null}
        {catalog ? (
          <p className="lab-status-line">
            <span>{catalog.authenticated ? `Signed in as ${catalog.email ?? "Access user"}` : "Public view"}</span>
            <span>
              {catalog.flights.length} flight{catalog.flights.length === 1 ? "" : "s"}
            </span>
          </p>
        ) : null}
      </section>

      <div className="lab-tabs" role="tablist" aria-label="Flight record views">
        {TABS.map((item) => (
          <button
            key={item.id}
            type="button"
            role="tab"
            aria-selected={tab === item.id}
            className={tab === item.id ? "lab-tab is-current" : "lab-tab"}
            onClick={() => setTab(item.id)}
          >
            {item.label}
          </button>
        ))}
      </div>

      {tab === "falcon" ? (
        <section className="lab-panel" aria-labelledby="falcon-title">
          <div className="lab-panel-head">
            <h2 id="falcon-title">Falcon booster fleet</h2>
            <p className="lab-meta">
              {falconFlights.length} series flight{falconFlights.length === 1 ? "" : "s"}
              {serial ? ` · ${serial}` : ""}
            </p>
          </div>
          {catalogState.status === "ready" && falconFlights.length === 0 ? (
            <p className="lab-empty" role="status">
              {catalog?.authenticated
                ? "No Falcon series flights are in the catalog yet. Seed local D1 and R2 with node scripts/seed_lab_local.mjs, then reload."
                : "No public Falcon series flights are in the catalog. Private records stay hidden until Cloudflare Access signs you in."}
            </p>
          ) : null}
          {falconFlights.length > 0 ? (
            <>
              <div className="lab-filter-bar">
                <label className="lab-select">
                  <span>Booster serial</span>
                  <select value={serial} onChange={(event) => setSerial(event.target.value)} aria-label="Booster serial">
                    {serialOptions.map(([id, count]) => (
                      <option key={id} value={id}>
                        {id} ({count})
                      </option>
                    ))}
                  </select>
                </label>
                <label className="lab-select">
                  <span>Landing type</span>
                  <select
                    value={landingType}
                    onChange={(event) => setLandingType(event.target.value as LandingFilter)}
                    aria-label="Landing type"
                  >
                    <option value="all">All</option>
                    <option value="ASDS">ASDS</option>
                    <option value="RTLS">RTLS</option>
                  </select>
                </label>
                <label className="lab-select">
                  <span>Outcome</span>
                  <select value={outcome} onChange={(event) => setOutcome(event.target.value)} aria-label="Landing outcome">
                    <option value="all">All</option>
                    {outcomeOptions.map((id) => (
                      <option key={id} value={id}>
                        {id}
                      </option>
                    ))}
                  </select>
                </label>
                <label className="lab-select">
                  <span>Mission class</span>
                  <select
                    value={missionClass}
                    onChange={(event) => setMissionClass(event.target.value)}
                    aria-label="Mission class"
                  >
                    <option value="all">All</option>
                    {missionOptions.map((id) => (
                      <option key={id} value={id}>
                        {id}
                      </option>
                    ))}
                  </select>
                </label>
                <label className="lab-toggle">
                  <input type="checkbox" checked={showOcr} onChange={(event) => setShowOcr(event.target.checked)} />
                  Show OCR-flagged
                </label>
              </div>
              <div className="lab-overlay-bar">
                <button type="button" className="lab-filter" onClick={() => setSelectedIds(earlyMidLatest(filteredFalcon))}>
                  Early / Mid / Latest
                </button>
                <p className="lab-meta">Pick up to 4 flights of this booster. Selected {selectedIds.length} of 4.</p>
              </div>
              <div className="lab-flight-list" role="group" aria-label="Booster flights">
                {filteredFalcon.map((flight) => {
                  const checked = selectedIds.includes(flight.flight_id);
                  const disabled = !checked && selectedIds.length >= 4;
                  return (
                    <label key={flight.flight_id} className={checked ? "lab-flight is-current" : "lab-flight"}>
                      <input
                        type="checkbox"
                        checked={checked}
                        disabled={disabled}
                        onChange={() => toggleFlight(flight.flight_id)}
                      />
                      <span>
                        {flightLabel(flight)} · {flight.mission}
                      </span>
                      <VisibilityBadge flight={flight} />
                      {flight.meta?.has_ocr_glitch ? <span className="lab-badge is-ocr">OCR</span> : null}
                    </label>
                  );
                })}
              </div>
              {filteredFalcon.length === 0 ? (
                <p className="lab-empty" role="status">
                  No flights of this booster match the current filters.
                </p>
              ) : null}
              {falconFlights.length > 0 && selectedIds.length === 0 ? (
                <p className="lab-empty">Loading selected flights</p>
              ) : null}
              {overlayLoading ? <p className="lab-empty">Loading selected flights</p> : null}
              {overlayProblem ? <SeriesNote state={overlayProblem} noun="selected flight" /> : null}
              {altOption && speedOption ? (
                <>
                  <div className="lab-chart">
                    <p className="lab-chart-label">Booster altitude (km)</p>
                    <ChartView option={altOption} />
                  </div>
                  <div className="lab-chart">
                    <p className="lab-chart-label">Booster speed (m/s)</p>
                    <ChartView option={speedOption} />
                  </div>
                  <p className="lab-note">
                    Each trace is one flight of the selected booster. Speed drops out when the broadcast switches to
                    the Merlin engine diagram, and those blackouts stay as gaps. Hollow diamonds mark OCR jumps larger
                    than 5 km or 100 m/s. A missing reading is left empty.
                  </p>
                </>
              ) : null}
              {selectedIds.length > 0 ? (
                <div className="lab-table-wrap">
                  <table className="lab-table">
                    <thead>
                      <tr>
                        <th scope="col">Flight</th>
                        <th scope="col">Index</th>
                        <th scope="col">Launch</th>
                        <th scope="col">Class</th>
                        <th scope="col">Landing</th>
                        <th scope="col">Touchdown</th>
                        <th scope="col">Speed coverage</th>
                        <th scope="col">Flags</th>
                      </tr>
                    </thead>
                    <tbody>
                      {selectedIds.map((id) => {
                        const flight = falconFlights.find((item) => item.flight_id === id);
                        if (!flight) return null;
                        return (
                          <tr key={id}>
                            <th scope="row">{flight.mission}</th>
                            <td>{flight.meta?.flight_index ?? "n/a"}</td>
                            <td>{flight.launch_utc ?? "n/a"}</td>
                            <td>{flight.meta?.mission_class ?? "n/a"}</td>
                            <td>{flight.landing_type ?? "n/a"}</td>
                            <td>
                              {flight.booster_touchdown_t_s !== null && Number.isFinite(flight.booster_touchdown_t_s)
                                ? `${flight.booster_touchdown_t_s.toFixed(1)} s`
                                : "n/a"}
                            </td>
                            <td>
                              {flight.meta?.cov_speed_pct !== null && flight.meta?.cov_speed_pct !== undefined
                                ? `${flight.meta.cov_speed_pct.toFixed(1)}%`
                                : "n/a"}
                            </td>
                            <td>{flight.meta?.flags?.length ? flight.meta.flags.join(", ") : "n/a"}</td>
                          </tr>
                        );
                      })}
                    </tbody>
                  </table>
                </div>
              ) : null}
            </>
          ) : null}
        </section>
      ) : null}

      {tab === "starship" ? (
        <section className="lab-panel" aria-labelledby="starship-title">
          <div className="lab-panel-head">
            <h2 id="starship-title">Starship</h2>
            {starshipFlights.length > 0 ? (
              <label className="lab-select">
                <span>Flight</span>
                <select
                  value={starshipId}
                  onChange={(event) => setStarshipId(event.target.value)}
                  aria-label="Starship flight"
                >
                  {starshipFlights.map((flight) => (
                    <option key={flight.flight_id} value={flight.flight_id}>
                      {flight.mission} ({flight.visibility})
                    </option>
                  ))}
                </select>
              </label>
            ) : null}
          </div>
          {catalogState.status === "ready" && starshipFlights.length === 0 ? (
            <p className="lab-empty" role="status">
              No Starship flights are in this catalog view.
            </p>
          ) : null}
          {starshipId ? <SeriesNote state={starship} noun="Starship series" /> : null}
          {starship.status === "ready" && !starshipReady ? (
            <p className="lab-empty" role="status">
              The series payload for this Starship flight is missing the samples.
            </p>
          ) : null}
          {starshipReady ? (
            <>
              <p className="lab-meta lab-meta-items">
                {starshipReady.booster_serial ? <span>{starshipReady.booster_serial}</span> : null}
                {starshipReady.landing_type ? <span>{starshipReady.landing_type}</span> : null}
                {starshipReady.landing_outcome ? <span>{starshipReady.landing_outcome}</span> : null}
                {starshipReady.t_end_s ? <span>t end {starshipReady.t_end_s.toFixed(1)} s</span> : null}
              </p>
              {starshipReady.flight_id.toLowerCase().includes("flight-14") ? (
                <p className="lab-note">
                  Flight 14 ends at T+900.6 s. The ship entry and splashdown window near T+9 h 29 min is not in this
                  extract, so the traces stop at that cutoff.
                </p>
              ) : starshipReady.flight_id.toLowerCase().includes("flight-15") ? (
                <p className="lab-note">
                  Flight 15 is Booster 22 aborting to a Gulf splashdown, then Ship 42 returning after the untracked
                  orbital coast. Ship altitude ends at payload deploy until that return segment.
                </p>
              ) : starshipReady.note ? (
                <p className="lab-note">{starshipReady.note}</p>
              ) : null}
              <StarshipCharts flight={starshipReady} stage="booster" />
              <StarshipCharts
                flight={starshipReady}
                stage="ship"
                window={starshipReturn ? { min: 0, max: 4610 } : null}
              />
              {starshipReturn ? (
                <>
                  <p className="lab-chart-label">Ship return segment</p>
                  <StarshipCharts flight={starshipReady} stage="ship" window={starshipReturnWindow} />
                </>
              ) : null}
            </>
          ) : null}
        </section>
      ) : null}

      {tab === "cloud" ? (
        <section className="lab-panel" aria-labelledby="cloud-title">
          <div className="lab-panel-head">
            <h2 id="cloud-title">Falcon booster landing cloud</h2>
            {falconReady ? (
              <p className="lab-meta">
                n = {falconReady.n_flights} tracked boosters, {plotted} with both touchdown time and peak altitude
              </p>
            ) : cloudFlight ? (
              <p className="lab-meta lab-meta-items">
                <VisibilityBadge flight={cloudFlight} />
              </p>
            ) : null}
          </div>
          {catalogState.status === "ready" && !cloudFlight ? (
            <p className="lab-empty" role="status">
              The Falcon landing cloud is not in this catalog view.
            </p>
          ) : null}
          {cloudFlight ? <SeriesNote state={falcon} noun="landing cloud" /> : null}
          {falcon.status === "ready" && !falconReady ? (
            <p className="lab-empty" role="status">
              The landing cloud payload is missing the booster rows.
            </p>
          ) : null}
          {falconReady && asds && rtls ? (
            <>
              <div className="lab-filters" role="group" aria-label="Landing type">
                {(["all", "ASDS", "RTLS"] as const).map((id) => (
                  <button
                    key={id}
                    type="button"
                    className={filter === id ? "lab-filter is-current" : "lab-filter"}
                    aria-pressed={filter === id}
                    onClick={() => setFilter(id)}
                  >
                    {id === "all" ? "All" : id}
                  </button>
                ))}
              </div>
              <div className="lab-summary">
                <p>
                  ASDS n = {asds.n}, touchdown p10 / p50 / p90 {formatSeconds(asds.p10)} / {formatSeconds(asds.p50)} /{" "}
                  {formatSeconds(asds.p90)}
                  {asds.nTimed !== asds.n ? ` (${asds.nTimed} with a touchdown time)` : ""}
                </p>
                <p>
                  RTLS n = {rtls.n}, touchdown p10 / p50 / p90 {formatSeconds(rtls.p10)} / {formatSeconds(rtls.p50)} /{" "}
                  {formatSeconds(rtls.p90)}
                  {rtls.nTimed !== rtls.n ? ` (${rtls.nTimed} with a touchdown time)` : ""}
                </p>
              </div>
              <div className="lab-chart is-cloud">
                <ChartView option={falconCloudOption(falconReady.flights, filter)} />
              </div>
              <p className="lab-note">
                Each point is one booster. The horizontal axis is touchdown time after liftoff, and the vertical axis is
                peak altitude. ASDS is a droneship landing, and RTLS is a return to the launch site. Sky blue marks ASDS,
                amber marks RTLS, and the filter keeps one cohort or both.
              </p>
            </>
          ) : null}
        </section>
      ) : null}

      {tab === "icarus" ? (
        <section className="lab-wait" aria-labelledby="icarus-i-wait-title">
          <h2 id="icarus-i-wait-title">Icarus-I Flight 2</h2>
          <p>Waiting on Blue Raven 2 flight log. Importer ready in rockets/sim/hprsim/compare.py</p>
        </section>
      ) : null}
    </main>
  );
}

function StarshipCharts({
  flight,
  stage,
  window = null,
}: {
  flight: FleetFlight;
  stage?: "booster" | "ship";
  window?: { min: number; max: number } | null;
}) {
  const stages = stage ? [stage] : (["booster", "ship"] as const);
  return (
    <>
      {stages.map((item) => (
        <div key={item}>
          <div className="lab-chart">
            <p className="lab-chart-label">{item === "ship" ? "Ship" : "Booster"} altitude (km)</p>
            <ChartView option={starshipAltitudeOption(flight, item, window)} />
          </div>
          <div className="lab-chart">
            <p className="lab-chart-label">{item === "ship" ? "Ship" : "Booster"} speed (m/s)</p>
            <ChartView option={starshipSpeedOption(flight, item, window)} />
          </div>
        </div>
      ))}
    </>
  );
}

function earlyMidLatest(flights: CatalogFlight[]): string[] {
  if (flights.length === 0) return [];
  if (flights.length === 1) return [flights[0].flight_id];
  if (flights.length === 2) return [flights[0].flight_id, flights[1].flight_id];
  const mid = flights[Math.floor((flights.length - 1) / 2)];
  return [flights[0].flight_id, mid.flight_id, flights[flights.length - 1].flight_id];
}
