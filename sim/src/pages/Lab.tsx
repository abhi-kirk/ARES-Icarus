import { useEffect, useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { crsAltitudeOption, crsSpeedOption, falconCloudOption } from "../lab/labCharts";
import {
  STAGE_SCRIPT,
  type CrsFlight,
  type FalconCloud,
  type FalconFlight,
  type LandingFilter,
} from "../lab/types";

type LoadState<T> =
  | { status: "loading" }
  | { status: "missing"; file: string }
  | { status: "ready"; data: T };

async function loadLabJson<T>(file: string): Promise<LoadState<T>> {
  try {
    const response = await fetch(`/lab-data/${file}`);
    if (response.status === 404) return { status: "missing", file };
    if (!response.ok) return { status: "missing", file };
    const data = (await response.json()) as T;
    return { status: "ready", data };
  } catch {
    return { status: "missing", file };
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

function MissingNote({ file }: { file: string }) {
  return (
    <p className="lab-empty" role="status">
      {file} is not staged. Run {STAGE_SCRIPT} from the repo root, then reload this page.
    </p>
  );
}

export function LabPage() {
  const [crs, setCrs] = useState<LoadState<CrsFlight>>({ status: "loading" });
  const [falcon, setFalcon] = useState<LoadState<FalconCloud>>({ status: "loading" });
  const [filter, setFilter] = useState<LandingFilter>("all");

  useEffect(() => {
    let cancelled = false;
    void loadLabJson<CrsFlight>("crs35_1hz.json").then((state) => {
      if (!cancelled) setCrs(state);
    });
    void loadLabJson<FalconCloud>("falcon_landing_cloud.json").then((state) => {
      if (!cancelled) setFalcon(state);
    });
    return () => {
      cancelled = true;
    };
  }, []);

  const crsReady = crs.status === "ready" ? crs.data : null;
  const falconReady = falcon.status === "ready" ? falcon.data : null;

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
          CRS-35 is the Falcon 9 booster return on 13 Oct 2026, drawn at one sample a second with the
          webcast gaps left open. The landing cloud is every Falcon booster in this export that was
          tracked to touchdown.
        </p>
      </header>

      <section className="lab-panel" aria-labelledby="crs-title">
        <div className="lab-panel-head">
          <h2 id="crs-title">CRS-35 RTLS return</h2>
          {crsReady ? (
            <p className="lab-meta lab-meta-items">
              <span>{crsReady.booster_serial}</span>
              <span>{crsReady.landing_type}</span>
              <span>{crsReady.landing_site}</span>
              <span>touchdown t {crsReady.booster_touchdown_t_s.toFixed(1)} s</span>
              <a href={crsReady.source_url} target="_blank" rel="noreferrer">
                source
              </a>
            </p>
          ) : null}
        </div>
        {crs.status === "loading" ? <p className="lab-empty">Loading CRS-35</p> : null}
        {crs.status === "missing" ? <MissingNote file="crs35_1hz.json" /> : null}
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
              Altitude on this webcast is quantized to 0.1 km below 100 km, so the climb and the
              descent move in 100 m steps. Speed drops out when the broadcast switches to the Merlin
              engine diagram. Those blackouts stay as gaps, and the amber bands mark the recorded
              speed-gap windows. A missing reading is left empty.
            </p>
          </>
        ) : null}
      </section>

      <section className="lab-panel" aria-labelledby="cloud-title">
        <div className="lab-panel-head">
          <h2 id="cloud-title">Falcon booster landing cloud</h2>
          {falconReady ? (
            <p className="lab-meta">
              n = {falconReady.n_flights} tracked boosters, {plotted} with both touchdown time and
              peak altitude
            </p>
          ) : null}
        </div>
        {falcon.status === "loading" ? <p className="lab-empty">Loading landing cloud</p> : null}
        {falcon.status === "missing" ? <MissingNote file="falcon_landing_cloud.json" /> : null}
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
                ASDS n = {asds.n}, touchdown p10 / p50 / p90 {formatSeconds(asds.p10)} /{" "}
                {formatSeconds(asds.p50)} / {formatSeconds(asds.p90)}
                {asds.nTimed !== asds.n ? ` (${asds.nTimed} with a touchdown time)` : ""}
              </p>
              <p>
                RTLS n = {rtls.n}, touchdown p10 / p50 / p90 {formatSeconds(rtls.p10)} /{" "}
                {formatSeconds(rtls.p50)} / {formatSeconds(rtls.p90)}
                {rtls.nTimed !== rtls.n ? ` (${rtls.nTimed} with a touchdown time)` : ""}
              </p>
            </div>
            <div className="lab-chart is-cloud">
              <ChartView option={cloudOption} />
            </div>
            <p className="lab-note">
              Each point is one booster. The horizontal axis is touchdown time after liftoff, and the
              vertical axis is peak altitude. ASDS is a droneship landing, and RTLS is a return to
              the launch site. Sky blue marks ASDS, amber marks RTLS, and the filter keeps one
              cohort or both.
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
