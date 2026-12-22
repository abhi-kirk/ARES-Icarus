import { useEffect, useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { crsAltitudeOption, crsSpeedOption, falconCloudOption } from "../lab/labCharts";
import type { CatalogFlight, CrsFlight, FalconCloud, FalconFlight, LabCatalog, LandingFilter } from "../lab/types";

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

function isCrsFlight(value: CrsFlight | null): value is CrsFlight {
  return Boolean(value && Array.isArray(value.series) && Number.isFinite(value.booster_touchdown_t_s));
}

function isFalconCloud(value: FalconCloud | null): value is FalconCloud {
  return Boolean(value && Array.isArray(value.flights));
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

export function LabPage() {
  const [catalogState, setCatalogState] = useState<CatalogState>({ status: "loading" });
  const [selectedId, setSelectedId] = useState<string>("");
  const [crs, setCrs] = useState<SeriesState<CrsFlight>>({ status: "idle" });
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
  const seriesFlights = useMemo(
    () => catalog?.flights.filter((flight) => flight.kind === "series") ?? [],
    [catalog],
  );
  const cloudFlight = catalog?.flights.find((flight) => flight.kind === "cloud") ?? null;

  useEffect(() => {
    if (!catalog) return;
    const next = seriesFlights.some((flight) => flight.flight_id === selectedId)
      ? selectedId
      : (seriesFlights[0]?.flight_id ?? "");
    if (next !== selectedId) setSelectedId(next);
  }, [catalog, selectedId, seriesFlights]);

  useEffect(() => {
    if (!selectedId) {
      setCrs({ status: "idle" });
      return;
    }
    let cancelled = false;
    setCrs({ status: "loading" });
    void loadSeries<CrsFlight>(selectedId).then((state) => {
      if (!cancelled) setCrs(state);
    });
    return () => {
      cancelled = true;
    };
  }, [selectedId]);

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

  const crsReady = crs.status === "ready" && isCrsFlight(crs.data) ? crs.data : null;
  const falconReady = falcon.status === "ready" && isFalconCloud(falcon.data) ? falcon.data : null;
  const selected = seriesFlights.find((flight) => flight.flight_id === selectedId) ?? null;

  const altOption = useMemo(() => (crsReady ? crsAltitudeOption(crsReady) : null), [crsReady]);
  const speedOption = useMemo(() => (crsReady ? crsSpeedOption(crsReady) : null), [crsReady]);
  const cloudOption = useMemo(
    () => (falconReady ? falconCloudOption(falconReady.flights, filter) : null),
    [falconReady, filter],
  );

  const asds = falconReady ? touchdownStats(falconReady.flights, "ASDS") : null;
  const rtls = falconReady ? touchdownStats(falconReady.flights, "RTLS") : null;
  const plotted =
    falconReady?.flights.filter(
      (flight) => flight.booster_touchdown_t_s !== null && flight.booster_max_alt_m !== null,
    ).length ?? 0;

  return (
    <main className="lab-page" id="reading-main">
      <header className="lab-head">
        <h1>Flight Records</h1>
        <p className="lab-lead">
          The catalog lists the flights this host is allowed to show. A series record is one booster return drawn at
          one sample a second, with the webcast gaps left open. The landing cloud is every Falcon booster in this
          export that was tracked to touchdown.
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
          <>
            <p className="lab-status-line">
              <span>{catalog.authenticated ? `Signed in as ${catalog.email ?? "Access user"}` : "Public view"}</span>
              <span>
                {catalog.flights.length} flight{catalog.flights.length === 1 ? "" : "s"}
              </span>
            </p>
            {seriesFlights.length > 0 ? (
              <label className="lab-select">
                <span>Series flight</span>
                <select
                  value={selectedId}
                  onChange={(event) => setSelectedId(event.target.value)}
                  aria-label="Series flight"
                >
                  {seriesFlights.map((flight) => (
                    <option key={flight.flight_id} value={flight.flight_id}>
                      {flight.mission} ({flight.visibility})
                    </option>
                  ))}
                </select>
                {selected ? <VisibilityBadge flight={selected} /> : null}
              </label>
            ) : (
              <p className="lab-empty" role="status">
                {catalog.authenticated
                  ? "No series flights are in the catalog yet. Seed local D1 and R2 with node scripts/seed_lab_local.mjs, then reload."
                  : "No public series flights are in the catalog. Private records stay hidden until Cloudflare Access signs you in."}
              </p>
            )}
          </>
        ) : null}
      </section>

      <section className="lab-panel" aria-labelledby="crs-title">
        <div className="lab-panel-head">
          <h2 id="crs-title">{selected ? selected.mission : "Booster return"}</h2>
          {crsReady ? (
            <p className="lab-meta lab-meta-items">
              {crsReady.booster_serial ? <span>{crsReady.booster_serial}</span> : null}
              {crsReady.landing_type ? <span>{crsReady.landing_type}</span> : null}
              {crsReady.landing_site ? <span>{crsReady.landing_site}</span> : null}
              {Number.isFinite(crsReady.booster_touchdown_t_s) ? (
                <span>touchdown t {crsReady.booster_touchdown_t_s.toFixed(1)} s</span>
              ) : null}
              {crsReady.source_url ? (
                <a href={crsReady.source_url} target="_blank" rel="noreferrer">
                  source
                </a>
              ) : null}
            </p>
          ) : selected ? (
            <p className="lab-meta lab-meta-items">
              <VisibilityBadge flight={selected} />
            </p>
          ) : null}
        </div>
        {!selected && catalogState.status === "ready" ? (
          <p className="lab-empty" role="status">
            Choose a series flight from the catalog to draw altitude and speed.
          </p>
        ) : null}
        {selected ? <SeriesNote state={crs} noun={selected.mission} /> : null}
        {crs.status === "ready" && !crsReady ? (
          <p className="lab-empty" role="status">
            The series payload for this flight is missing the booster samples.
          </p>
        ) : null}
        {crsReady && altOption && speedOption ? (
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
              Altitude on this webcast is quantized to 0.1 km below 100 km, so the climb and the descent move in 100 m
              steps. Speed drops out when the broadcast switches to the Merlin engine diagram. Those blackouts stay as
              gaps, and the amber bands mark the recorded speed-gap windows. A missing reading is left empty.
            </p>
          </>
        ) : null}
      </section>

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
        {falconReady && asds && rtls && cloudOption ? (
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
              <ChartView option={cloudOption} />
            </div>
            <p className="lab-note">
              Each point is one booster. The horizontal axis is touchdown time after liftoff, and the vertical axis is
              peak altitude. ASDS is a droneship landing, and RTLS is a return to the launch site. Sky blue marks ASDS,
              amber marks RTLS, and the filter keeps one cohort or both.
            </p>
          </>
        ) : null}
      </section>

      <section className="lab-wait" aria-labelledby="icarus-i-wait-title">
        <h2 id="icarus-i-wait-title">Icarus-I Flight 2</h2>
        <p>Waiting on Blue Raven 2 flight log. Importer ready in rockets/sim/hprsim/compare.py</p>
      </section>
    </main>
  );
}

function VisibilityBadge({ flight }: { flight: CatalogFlight }) {
  return <span className={flight.visibility === "private" ? "lab-badge is-private" : "lab-badge"}>{flight.visibility}</span>;
}
