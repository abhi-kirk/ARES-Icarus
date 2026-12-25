import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { useQuery } from "@tanstack/react-query";
import * as d3 from "d3";
import { ArrowUpRight, X } from "lucide-react";
import { ChartView } from "../ChartView";
import {
  DEFAULT_FATIGUE_M,
  DEFAULT_WEIBULL_BETA,
  FATIGUE_M_MAX,
  FATIGUE_M_MIN,
  WEIBULL_BETA_MAX,
  WEIBULL_BETA_MIN,
  boosterOptions,
  falconBoosters,
  falconFlights,
  flightsForSerial,
  formatG,
  formatIndex,
  formatKpa,
  formatPercent,
  isFiniteNumber,
  isFleetHealthFile,
  landingRateOf,
  minerDamage,
  projectLife,
  vehicleBoosters,
  vehicleFlights,
  type FleetBooster,
  type FleetFlight,
  type FleetHealthFile,
  type FleetVehicle,
} from "../lab/fleetHealth";
import {
  boosterLoadOption,
  entrySeverityOption,
  fleetWearOption,
  regimeColor,
  type WearCurveMode,
} from "../lab/fleetHealthCharts";
import {
  empiricalSurvivalOption,
  isSurvivalStudyFile,
  kmAtFlight,
  turnaroundCadenceOption,
  type SurvivalStudyFile,
} from "../lab/survivalStudy";
import { fetchLabDataset } from "../lab/fetchDataset";
import { Badge, humanizeToken, InfoTip, KpiTile, LabShell, LabSlider, SegmentedControl, useDrawerFocus } from "../lab/ui";
import { follow } from "../route";

const SELECT =
  "h-9 w-full rounded-md border border-[#5e6b7e] bg-[#161b24] px-2 text-[16px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5] md:text-[13px]";

async function fetchFleetHealth(): Promise<FleetHealthFile | null> {
  const data = await fetchLabDataset("fleet_health.json");
  if (!isFleetHealthFile(data)) return null;
  return data;
}

async function fetchSurvivalStudy(): Promise<SurvivalStudyFile | null> {
  const data = await fetchLabDataset("survival_study.json");
  if (!isSurvivalStudyFile(data)) return null;
  return data;
}


function FleetReuseMatrix({
  boosters,
  flights,
  selectedSerial,
  onSelect,
}: {
  boosters: FleetBooster[];
  flights: FleetFlight[];
  selectedSerial: string | null;
  onSelect: (serial: string) => void;
}) {
  const hostRef = useRef<HTMLDivElement>(null);
  const [hover, setHover] = useState<{ x: number; y: number; flight: FleetFlight } | null>(null);
  const [width, setWidth] = useState(960);

  const rows = useMemo(() => {
    return [...boosters]
      .sort((a, b) => b.flights - a.flights || a.serial.localeCompare(b.serial, "en"))
      .map((booster) => ({
        booster,
        flights: flights.filter((flight) => flight.serial === booster.serial),
      }));
  }, [boosters, flights]);

  useEffect(() => {
    const host = hostRef.current;
    if (!host) return;
    const observer = new ResizeObserver(() => {
      setWidth(Math.max(host.clientWidth, 320));
    });
    observer.observe(host);
    setWidth(Math.max(host.clientWidth, 320));
    return () => observer.disconnect();
  }, []);

  const maxFlights = useMemo(() => Math.max(1, ...rows.map((row) => row.booster.flights)), [rows]);
  const maxSerialLen = useMemo(() => Math.max(5, ...rows.map((row) => row.booster.serial.length)), [rows]);
  const leftMargin = Math.max(72, Math.round(maxSerialLen * 6.8 + 18));
  const svgWidth = Math.max(width, maxFlights * 22 + leftMargin + 24);

  useEffect(() => {
    const host = hostRef.current;
    if (!host) return;
    const rowH = 18;
    const margin = { top: 26, right: 16, bottom: 28, left: leftMargin };
    const height = Math.max(360, margin.top + margin.bottom + rows.length * rowH);
    const x = d3.scaleLinear().domain([0.5, maxFlights + 0.5]).range([margin.left, svgWidth - margin.right]);
    const y = d3
      .scaleBand()
      .domain(rows.map((row) => row.booster.serial))
      .range([margin.top, height - margin.bottom])
      .padding(0.18);
    const stressExtent = d3.extent(
      rows.flatMap((row) => row.flights.map((flight) => flight.s).filter((value): value is number => value !== null)),
    );
    const radius = d3
      .scaleSqrt()
      .domain([Math.max(0.2, stressExtent[0] ?? 0.4), Math.max(1.2, stressExtent[1] ?? 1.4)])
      .range([3.2, 8.2]);

    const svg = d3
      .select(host)
      .selectAll<SVGSVGElement, unknown>("svg")
      .data([null])
      .join("svg")
      .attr("width", svgWidth)
      .attr("height", height)
      .attr("role", "img")
      .attr("aria-label", "Fleet reuse matrix");

    svg.selectAll("*").remove();

    svg
      .append("g")
      .selectAll("text")
      .data(rows)
      .join("text")
      .attr("x", margin.left - 8)
      .attr("y", (row) => (y(row.booster.serial) ?? 0) + y.bandwidth() / 2)
      .attr("text-anchor", "end")
      .attr("dominant-baseline", "middle")
      .attr("fill", (row) => (row.booster.serial === selectedSerial ? "#f5f5f5" : "#94a3b8"))
      .attr("font-family", "Fragment Mono, monospace")
      .attr("font-size", 10)
      .style("cursor", "pointer")
      .text((row) => row.booster.serial)
      .on("click", (_, row) => onSelect(row.booster.serial));

    const flightLayer = svg.append("g");
    for (const row of rows) {
      const cy = (y(row.booster.serial) ?? 0) + y.bandwidth() / 2;
      flightLayer
        .append("g")
        .selectAll("circle")
        .data(row.flights)
        .join("circle")
        .attr("cx", (flight) => x(flight.flight_n))
        .attr("cy", cy)
        .attr("r", (flight) => radius(flight.s ?? 0.5))
        .attr("fill", (flight) => regimeColor(flight.regime))
        .attr("fill-opacity", (flight) => (selectedSerial && flight.serial !== selectedSerial ? 0.28 : 0.9))
        .attr("stroke", (flight) => (flight.serial === selectedSerial ? "#f5f5f5" : "rgba(8,10,14,0.6)"))
        .attr("stroke-width", (flight) => (flight.serial === selectedSerial ? 1.2 : 0.6))
        .style("cursor", "pointer")
        .on("mousemove", (event: MouseEvent, flight) => {
          const bounds = host.getBoundingClientRect();
          setHover({
            x: event.clientX - bounds.left + host.scrollLeft,
            y: event.clientY - bounds.top + host.scrollTop,
            flight,
          });
        })
        .on("mouseleave", () => setHover(null))
        .on("click", (_, flight) => onSelect(flight.serial));
    }

    const ticks = d3.range(1, maxFlights + 1).filter((n) => n === 1 || n === maxFlights || n % 5 === 0);
    for (const axisY of [14, height - margin.bottom + 14]) {
      svg
        .append("g")
        .attr("transform", `translate(0,${axisY})`)
        .selectAll("text")
        .data(ticks)
        .join("text")
        .attr("x", (n) => x(n))
        .attr("text-anchor", "middle")
        .attr("fill", "#94a3b8")
        .attr("font-family", "Fragment Mono, monospace")
        .attr("font-size", 10)
        .text((n) => String(n));
    }
  }, [leftMargin, maxFlights, onSelect, rows, selectedSerial, svgWidth]);

  const tooltipLeft = hover
    ? hover.x + 14 + 260 > svgWidth
      ? Math.max(8, hover.x - 274)
      : hover.x + 14
    : 0;

  return (
    <div ref={hostRef} className="relative min-h-[360px] w-full overflow-x-auto overflow-y-auto">
      {hover ? (
        <div
          className="pointer-events-none absolute z-20 w-[256px] rounded-md border border-[rgba(245,245,245,0.22)] bg-[rgba(16,20,27,0.95)] px-2.5 py-2 font-mono text-[11px] tabular-nums text-[#e2e8f0] shadow-[0_12px_28px_rgba(0,0,0,0.5)]"
          style={{ left: tooltipLeft, top: Math.max(8, hover.y - 12) }}
        >
          <div className="text-[#f5f5f5]">
            {hover.flight.serial} · flight {hover.flight.flight_n}
          </div>
          <div>{hover.flight.mission}</div>
          <div>
            {hover.flight.date} · {hover.flight.regime} · {humanizeToken(hover.flight.landing_outcome)}
          </div>
          <div>Entry peak-q {formatKpa(hover.flight.q_entry_kpa)}</div>
          <div>Peak axial g {formatG(hover.flight.a_peak_g)}</div>
          <div>Thermal load {formatIndex(hover.flight.heat_index)}</div>
          <div>Fatigue index {formatIndex(hover.flight.s)}</div>
        </div>
      ) : null}
    </div>
  );
}

function BoosterDrawer({
  booster,
  flights,
  exponent,
  b50Remaining,
  onClose,
}: {
  booster: FleetBooster;
  flights: FleetFlight[];
  exponent: number;
  b50Remaining: number | null;
  onClose: () => void;
}) {
  const drawerRef = useRef<HTMLElement>(null);
  useDrawerFocus(true, drawerRef);
  const damage = minerDamage(
    flights.map((flight) => flight.s),
    exponent,
  );
  const ocrCount = flights.filter((flight) => flight.ocr_high).length;
  const peakEntryQ = useMemo(() => {
    const vals = flights.map((flight) => flight.q_entry_kpa).filter(isFiniteNumber);
    return vals.length > 0 ? Math.max(...vals) : null;
  }, [flights]);
  const peakAxialG = useMemo(() => {
    const vals = flights.map((flight) => flight.a_peak_g).filter(isFiniteNumber);
    return vals.length > 0 ? Math.max(...vals) : null;
  }, [flights]);
  const orderedFlights = useMemo(
    () => [...flights].sort((a, b) => b.flight_n - a.flight_n),
    [flights],
  );
  const recordsHref = `/lab?serial=${encodeURIComponent(booster.serial)}`;

  return (
    <aside
      ref={drawerRef}
      role="dialog"
      tabIndex={-1}
      className="fixed right-4 top-16 z-40 max-h-[calc(100dvh-5rem)] w-[min(440px,calc(100vw-2rem))] overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.18)] bg-[rgba(16,20,27,0.96)] p-4 shadow-[0_24px_56px_rgba(0,0,0,0.65)] backdrop-blur-[16px]"
      aria-label="Booster detail"
    >
      <div className="flex items-start justify-between gap-2">
        <div className="flex flex-wrap items-center gap-2">
          <h2 className="m-0 text-[1.05rem] font-semibold text-[#f5f5f5]">{booster.serial}</h2>
          <Badge tone={booster.censored ? "nominal" : "warn"}>{booster.censored ? "Still flying" : "Retired"}</Badge>
          {booster.vehicle === "starship" ? <Badge tone="accent">Starship</Badge> : null}
        </div>
        <button
          type="button"
          className="inline-flex h-7 w-7 shrink-0 items-center justify-center rounded-md border border-[rgba(245,245,245,0.14)] bg-transparent text-[#94a3b8] hover:border-[rgba(245,245,245,0.28)] hover:text-[#f5f5f5]"
          aria-label="Close booster detail"
          onClick={onClose}
        >
          <X size={14} />
        </button>
      </div>
      <p className="mt-1 mb-3 font-mono text-[12px] tabular-nums text-[#94a3b8]">
        {booster.flights} {booster.flights === 1 ? "flight" : "flights"} · {booster.first} to {booster.last}
      </p>
      <dl className="m-0 grid grid-cols-2 gap-2.5">
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">ASDS / RTLS</dt>
          <dd className="m-0 font-mono text-[13px] tabular-nums text-[#e2e8f0]">
            {booster.asds} / {booster.rtls}
          </dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Aborts / Failures</dt>
          <dd className="m-0 font-mono text-[13px] tabular-nums text-[#e2e8f0]">
            {booster.abort} / {booster.failure}
          </dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Landing successes</dt>
          <dd className="m-0 font-mono text-[13px] tabular-nums text-[#e2e8f0]">{booster.success}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Cumulative fatigue</dt>
          <dd className="m-0 font-mono text-[13px] tabular-nums text-[#e2e8f0]">{formatIndex(damage, 2)}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Peak entry-q</dt>
          <dd className="m-0 font-mono text-[13px] tabular-nums text-[#e2e8f0]">{formatKpa(peakEntryQ)}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Peak axial g</dt>
          <dd className="m-0 font-mono text-[13px] tabular-nums text-[#e2e8f0]">{formatG(peakAxialG)}</dd>
        </div>
        <div className="col-span-2">
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
            B50 remaining (slider <span className="normal-case">β</span>)
          </dt>
          <dd className="m-0 font-mono text-[13px] tabular-nums text-[#e2e8f0]">
            {b50Remaining !== null ? `${b50Remaining.toFixed(1)} flights` : "— (Falcon 9 model only)"}
          </dd>
        </div>
      </dl>
      <p className="mt-3 mb-2 text-[12.5px] leading-relaxed text-[#cbd5e1]">
        Last landing outcome: {humanizeToken(booster.last_outcome)}. {ocrCount} of {flights.length} flights carry a
        webcast readout-spike flag.
      </p>
      <div className="mt-2 border-t border-[rgba(245,245,245,0.11)] pt-2.5">
        <div className="mb-1.5 flex items-center justify-between font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
          <span>Flight history ({orderedFlights.length})</span>
          <span>Entry-q · Peak g</span>
        </div>
        <ul className="m-0 max-h-[200px] list-none space-y-1.5 overflow-y-auto pr-1 p-0">
          {orderedFlights.map((flight) => (
            <li
              key={flight.id}
              className="flex items-center justify-between gap-2 rounded-md border border-[rgba(245,245,245,0.08)] bg-[#10141b] px-2 py-1.5"
            >
              <div className="min-w-0">
                <div className="flex flex-wrap items-center gap-1.5">
                  <span className="font-mono text-[11px] font-semibold tabular-nums text-[#f5f5f5]">
                    #{flight.flight_n}
                  </span>
                  <span className="truncate text-[12px] text-[#e2e8f0]">{flight.mission}</span>
                  {flight.ocr_high ? <Badge tone="warn">OCR</Badge> : null}
                </div>
                <div className="font-mono text-[10px] tabular-nums text-[#94a3b8]">
                  {flight.date} · {flight.regime} · {humanizeToken(flight.landing_outcome)}
                </div>
              </div>
              <div className="shrink-0 text-right font-mono text-[10.5px] tabular-nums text-[#cbd5e1]">
                <div>{formatKpa(flight.q_entry_kpa)}</div>
                <div className="text-[#94a3b8]">{formatG(flight.a_peak_g)}</div>
              </div>
            </li>
          ))}
        </ul>
      </div>
      <div className="mt-3 border-t border-[rgba(245,245,245,0.11)] pt-3">
        <a
          href={recordsHref}
          onClick={(event) => follow(event, recordsHref)}
          className="inline-flex w-full items-center justify-center gap-1.5 rounded-md border border-[rgba(92,184,228,0.4)] bg-[rgba(92,184,228,0.1)] px-3 py-2 font-mono text-[12px] text-[#5cb8e4] no-underline hover:bg-[rgba(92,184,228,0.18)]"
        >
          <span>Open {booster.serial} telemetry in Flight Records</span>
          <ArrowUpRight size={14} aria-hidden="true" />
        </a>
      </div>
    </aside>
  );
}

export function FleetHealthPage() {
  const query = useQuery({
    queryKey: ["fleet-health"],
    queryFn: fetchFleetHealth,
  });
  const survivalQuery = useQuery({
    queryKey: ["booster-survival-study"],
    queryFn: fetchSurvivalStudy,
  });
  const file = query.data ?? null;
  const survival = survivalQuery.data ?? null;
  const [exponent, setExponent] = useState(DEFAULT_FATIGUE_M);
  const [beta, setBeta] = useState(DEFAULT_WEIBULL_BETA);
  const [vehicle, setVehicle] = useState<FleetVehicle>("falcon9");
  const [wearMode, setWearMode] = useState<WearCurveMode>("km");
  const [selectedSerial, setSelectedSerial] = useState("B1067");
  const [drawerOpen, setDrawerOpen] = useState(false);

  const falconFlightRows = useMemo(() => (file ? falconFlights(file) : []), [file]);
  const falconBoosterRows = useMemo(() => (file ? falconBoosters(file) : []), [file]);
  const starshipBoosterRows = useMemo(() => (file ? vehicleBoosters(file, "starship") : []), [file]);
  const activeFlightRows = useMemo(() => (file ? vehicleFlights(file, vehicle) : []), [file, vehicle]);
  const activeBoosterRows = useMemo(() => (file ? vehicleBoosters(file, vehicle) : []), [file, vehicle]);
  const serials = useMemo(() => boosterOptions(activeBoosterRows), [activeBoosterRows]);
  const selectedBooster =
    activeBoosterRows.find((booster) => booster.serial === selectedSerial) ?? activeBoosterRows[0] ?? null;
  const selectedFlights = useMemo(
    () => (selectedBooster ? flightsForSerial(activeFlightRows, selectedBooster.serial) : []),
    [activeFlightRows, selectedBooster],
  );
  const projection = useMemo(
    () =>
      projectLife(
        falconBoosterRows,
        beta,
        file?.kpis.leader_serial ?? "B1067",
        selectedBooster?.vehicle === "falcon9" ? selectedBooster.serial : null,
      ),
    [falconBoosterRows, beta, file?.kpis.leader_serial, selectedBooster],
  );
  const loadOption = useMemo(() => boosterLoadOption(selectedFlights, exponent), [selectedFlights, exponent]);
  const wearOption = useMemo(
    () =>
      fleetWearOption(falconBoosterRows, beta, {
        mode: wearMode,
        projection,
        selectedFlights: selectedBooster?.vehicle === "falcon9" ? selectedBooster.flights : null,
        selectedSerial: selectedBooster?.vehicle === "falcon9" ? selectedBooster.serial : null,
      }),
    [falconBoosterRows, beta, wearMode, projection, selectedBooster],
  );
  const severityOption = useMemo(() => entrySeverityOption(falconFlightRows), [falconFlightRows]);
  const survivalOption = useMemo(() => (survival ? empiricalSurvivalOption(survival) : null), [survival]);
  const cadenceOption = useMemo(() => (survival ? turnaroundCadenceOption(survival) : null), [survival]);
  const km20 = useMemo(
    () => (survival ? kmAtFlight(survival.kaplan_meier.overall.curve, 20) : null),
    [survival],
  );
  const selectedDamage = minerDamage(
    selectedFlights.map((flight) => flight.s),
    exponent,
  );

  useEffect(() => {
    if (!drawerOpen) return;
    function onKeyDown(event: KeyboardEvent) {
      if (event.key === "Escape") setDrawerOpen(false);
    }
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [drawerOpen]);

  useEffect(() => {
    if (!serials.includes(selectedSerial) && serials[0]) setSelectedSerial(serials[0]);
  }, [selectedSerial, serials]);

  const inspectBooster = useCallback((serial: string) => {
    setSelectedSerial(serial);
    setDrawerOpen(true);
  }, []);

  const loading = query.isLoading;
  const missingFile = query.isFetched && !file;
  const landingRate = file ? landingRateOf(file) : null;

  return (
    <LabShell
      active="fleet"
      title="Fleet Health"
      subtitle="Booster reuse fatigue from 1 Hz Falcon 9 and Starship webcast altitude and speed."
      infoTitle="Fleet Health load proxies"
      infoBody={
        <>
          <p>
            Each flight’s dynamic pressure is ½ ρ(h) v² from the US Standard Atmosphere and the webcast altitude and
            speed. Entry peak-q is the descent maximum above 2 km. The thermal load index follows Sutton-Graves
            convective heating, √ρ · v³, scaled to a reference flight.
          </p>
          <p>
            The fatigue stress index mixes normalized entry peak-q (0.45), thermal load (0.35), and peak axial g (0.20).
            Miner’s rule then sums Sᵢᵐ as the fatigue exponent m moves. These are telemetry-derived load proxies, not
            SpaceX strain-gauge or calorimeter measurements. Crew flights whose webcast gauges followed the capsule stay
            blank.
          </p>
        </>
      }
      kpis={
        file ? (
          <>
            <KpiTile
              label="Boosters tracked"
              value={String(file.kpis.falcon9_boosters)}
              sub={`${file.kpis.falcon9_flights} Falcon 9 flights`}
              tone="accent"
            />
            <KpiTile
              label="High-flight leader"
              value={file.kpis.leader_serial ?? "—"}
              sub={`${file.kpis.leader_flights ?? "—"} flights`}
              tone="nominal"
            />
            <KpiTile
              label="Median entry peak-q"
              value={formatKpa(file.kpis.median_entry_q_kpa)}
              sub="Descent above 2 km"
            />
            <KpiTile
              label="Fleet landing rate"
              value={formatPercent(landingRate)}
              sub={`${file.kpis.landing_successes} of ${file.kpis.landing_attempts} attempts`}
              tone="nominal"
            />
          </>
        ) : null
      }
      fullBleed
    >
      {loading ? (
        <p className="m-0 text-[14px] text-[#94a3b8]" role="status">
          Loading fleet health
        </p>
      ) : null}
      {missingFile ? (
        <p className="m-0 text-[14px] text-[#94a3b8]" role="status">
          Fleet health telemetry is temporarily unavailable. Reload the page to retry.
        </p>
      ) : null}

      {file ? (
        <>
          <section
            className="relative overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]"
            aria-label="Fleet reuse matrix"
          >
            <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[rgba(245,245,245,0.11)] px-3 py-2">
              <div className="flex flex-wrap items-center gap-2.5">
                <div className="flex items-center gap-1.5">
                  <strong className="text-[13px] font-semibold text-[#f5f5f5]">Fleet reuse matrix</strong>
                  <InfoTip label="About the fleet reuse matrix" title="Fleet reuse matrix">
                    <p>
                      Each row is one booster serial, sorted by reuse count. Each bubble is one flight. Color marks the
                      landing regime: ASDS drone-ship, RTLS pad return, or abort / ocean splashdown. Bubble size follows
                      the fatigue stress index. Click a booster to inspect it.
                    </p>
                  </InfoTip>
                </div>
                <SegmentedControl
                  ariaLabel="Fleet vehicle"
                  compact
                  value={vehicle}
                  options={[
                    { value: "falcon9", label: "Falcon 9", count: falconBoosterRows.length },
                    { value: "starship", label: "Starship", count: starshipBoosterRows.length },
                  ]}
                  onChange={(next) => {
                    setVehicle(next);
                    setDrawerOpen(false);
                  }}
                />
              </div>
              <div className="flex flex-wrap items-center gap-3 font-mono text-[11px] text-[#94a3b8]">
                <span className="inline-flex items-center gap-1.5">
                  <span className="h-2 w-2 rounded-full bg-[#5cb8e4]" /> ASDS
                </span>
                <span className="inline-flex items-center gap-1.5">
                  <span className="h-2 w-2 rounded-full bg-[#e2a43a]" /> RTLS
                </span>
                <span className="inline-flex items-center gap-1.5">
                  <span className="h-2 w-2 rounded-full bg-[#f87171]" /> Abort
                </span>
                <span className="inline-flex items-center gap-1.5 border-l border-[rgba(245,245,245,0.16)] pl-3">
                  <span className="h-1.5 w-1.5 rounded-full bg-[#94a3b8]" />
                  <span className="h-2.5 w-2.5 rounded-full bg-[#94a3b8]" />
                  <span className="h-3.5 w-3.5 rounded-full bg-[#94a3b8]" />
                  <span>Size ∝ fatigue S</span>
                </span>
              </div>
            </div>
            <FleetReuseMatrix
              boosters={activeBoosterRows}
              flights={activeFlightRows}
              selectedSerial={selectedBooster?.serial ?? null}
              onSelect={inspectBooster}
            />
          </section>

          <section
            className="grid grid-cols-1 gap-3 rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-3 lg:grid-cols-[minmax(0,1fr)_minmax(0,1fr)_220px]"
            aria-label="Fatigue and Weibull controls"
          >
            <LabSlider
              label="Fatigue exponent m"
              valueText={exponent.toFixed(2)}
              value={exponent}
              min={FATIGUE_M_MIN}
              max={FATIGUE_M_MAX}
              step={0.05}
              ariaLabel="Fatigue exponent m"
              info={
                <p>
                  Miner’s rule raises each flight’s fatigue stress index to the power m, then sums those terms. A higher
                  m makes the hardest flights dominate the cumulative fatigue index.
                </p>
              }
              onChange={setExponent}
            />
            <LabSlider
              label="Weibull wear-out β"
              valueText={beta.toFixed(2)}
              value={beta}
              min={WEIBULL_BETA_MIN}
              max={WEIBULL_BETA_MAX}
              step={0.05}
              ariaLabel="Weibull wear-out beta"
              info={
                <p>
                  Weibull shape β sets how sharply reuse wear-out rises with flight count. β near 1 is a flat hazard. β
                  above 1 is wear-out. The characteristic life is fitted so the Weibull median matches the fleet’s median
                  reuse depth.
                </p>
              }
              onChange={setBeta}
            />
            <label className="flex min-w-0 flex-col gap-1">
              <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Booster serial</span>
              <select
                className={SELECT}
                value={selectedBooster?.serial ?? ""}
                onChange={(event) => setSelectedSerial(event.target.value)}
                aria-label="Booster serial"
              >
                {serials.map((serial) => (
                  <option key={serial} value={serial}>
                    {serial}
                  </option>
                ))}
              </select>
            </label>
          </section>

          <section className="lab-chart mt-0 flex min-h-[360px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)]" style={{ minHeight: 360 }} aria-label="Cumulative damage and flight-by-flight load profile">
            <div className="flex flex-wrap items-center justify-between gap-2 px-3 pt-2">
              <div className="flex items-center gap-1.5">
                <p className="lab-chart-label m-0 p-0">
                  {selectedBooster?.serial ?? "Booster"} load profile
                </p>
                <InfoTip label="About the load profile" title="Load profile">
                  <p>
                    Ascent max-q is the climb peak of ½ ρ v². Entry peak-q is the descent peak. The cumulative fatigue
                    index is the running Miner sum at the current exponent m. A blank flight means the webcast did not
                    yield a usable booster speed and altitude pair.
                  </p>
                </InfoTip>
              </div>
              <span className="font-mono text-[11px] tabular-nums text-[#94a3b8]">
                D = {formatIndex(selectedDamage, 2)} at m {exponent.toFixed(2)}
              </span>
            </div>
            <ChartView option={loadOption} />
          </section>

          <section className="grid grid-cols-1 items-stretch gap-3 lg:grid-cols-2" aria-label="Wear-out and entry severity">
            <div className="lab-chart mt-0 flex min-h-[380px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)]" style={{ minHeight: 380 }}>
              <div className="flex flex-wrap items-center justify-between gap-2 px-3 pt-2">
                <div className="flex items-center gap-1.5">
                  <p className="lab-chart-label m-0 p-0">What-if wear-out sensitivity (slider β)</p>
                  <InfoTip label="About what-if wear-out sensitivity" title="What-if wear-out sensitivity">
                    <p>
                      Interactive Falcon 9 parametric model driven by the β slider above, anchoring Weibull median life
                      to the fleet median reuse depth. Use it to stress-test hypothetical wear-out (β &gt; 1) against
                      the empirical Kaplan-Meier curve.
                    </p>
                    <p>
                      By contrast, the right-censored Block 5 MLE study below fits β directly from flight history (β ≈{" "}
                      {survival ? survival.weibull.shape_beta.toFixed(2) : "0.85"}, constant-hazard regime).
                    </p>
                  </InfoTip>
                </div>
                <SegmentedControl
                  ariaLabel="Empirical survival estimator"
                  compact
                  value={wearMode}
                  options={[
                    { value: "km", label: "Kaplan-Meier (censored)" },
                    { value: "empirical", label: "Fleet depth (uncensored)" },
                  ]}
                  onChange={setWearMode}
                />
              </div>
              <div
                className="mx-3 mt-2 grid grid-cols-2 gap-x-3 gap-y-1 rounded-md border border-[rgba(245,245,245,0.09)] bg-[#0c1016] px-2.5 py-1.5 font-mono text-[11px] tabular-nums sm:grid-cols-4"
                aria-label="Weibull life projection summary"
              >
                <div>
                  <span className="block text-[9.5px] uppercase tracking-[0.06em] text-[#94a3b8]">B10 life</span>
                  <span className="text-[#e2a43a]">{projection.b10Life.toFixed(1)} flt</span>
                </div>
                <div>
                  <span className="block text-[9.5px] uppercase tracking-[0.06em] text-[#94a3b8]">
                    Scale <span className="normal-case">η</span>
                  </span>
                  <span className="text-[#e2e8f0]">{projection.eta.toFixed(1)} flt</span>
                </div>
                <div>
                  <span className="block text-[9.5px] uppercase tracking-[0.06em] text-[#94a3b8]">Median B50</span>
                  <span className="text-[#5cb8e4]">{projection.medianLife.toFixed(1)} flt</span>
                </div>
                <div>
                  <span className="block text-[9.5px] uppercase tracking-[0.06em] text-[#94a3b8]">
                    {selectedBooster?.vehicle === "falcon9" ? `${selectedBooster.serial} rem.` : "Leader rem."}
                  </span>
                  <span className="text-[#34d399]">{projection.selectedRemaining.toFixed(1)} flt</span>
                </div>
              </div>
              <ChartView option={wearOption} />
            </div>
            <div className="lab-chart mt-0 flex min-h-[380px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)]" style={{ minHeight: 380 }}>
              <div className="flex items-center gap-1.5 px-3 pt-2">
                <p className="lab-chart-label m-0 p-0">ASDS vs RTLS entry severity</p>
                <InfoTip label="About ASDS and RTLS entry severity" title="ASDS vs RTLS entry severity">
                  <p>
                    A drone-ship return keeps more speed at entry interface than a pad return, so ASDS flights pile up
                    higher entry dynamic pressure and thermal load per flight. Boxes show the fleet spread, not a
                    single-booster trace.
                  </p>
                </InfoTip>
              </div>
              <ChartView option={severityOption} />
            </div>
          </section>

          {survival && survivalOption && cadenceOption ? (
            <section
              className="grid grid-cols-1 items-stretch gap-3 lg:grid-cols-2"
              aria-label="Empirical Block 5 survival and turnaround cadence"
            >
              <div
                className="lab-chart mt-0 flex min-h-[360px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)]"
                style={{ minHeight: 360 }}
              >
                <div className="flex flex-wrap items-center justify-between gap-2 px-3 pt-2">
                  <div className="flex items-center gap-1.5">
                    <p className="lab-chart-label m-0 p-0">Empirical Block 5 survival (right-censored)</p>
                    <InfoTip label="About empirical Block 5 survival" title="Block 5 Kaplan-Meier & Weibull MLE">
                      <p>
                        Tracks {survival.coverage.block5_boosters_primary} Falcon 9 Block 5 cores across{" "}
                        {survival.coverage.block5_flight_rows} flights ({survival.coverage.unintended_failure_events_primary}{" "}
                        unintended recovery/post-landing losses, {survival.coverage.right_censored_primary} right-censored
                        active or intentionally expended cores).
                      </p>
                      <p>
                        Right-censored Weibull MLE: β = {survival.weibull.shape_beta.toFixed(2)} (95% CI{" "}
                        {survival.weibull.shape_beta_ci95[0].toFixed(2)}–{survival.weibull.shape_beta_ci95[1].toFixed(2)}),
                        η = {survival.weibull.scale_eta_flights.toFixed(1)} flights. Because the β interval straddles 1,
                        the fleet is consistent with a constant per-flight hazard rather than established wear-out.
                      </p>
                      {survival.kaplan_meier.by_cohort?.logrank_early_vs_mature ? (
                        <p>
                          Early (2018–21) vs Mature (2022–26) cohorts differ significantly (log-rank p ={" "}
                          {survival.kaplan_meier.by_cohort.logrank_early_vs_mature.p_value.toFixed(4)}).
                        </p>
                      ) : null}
                    </InfoTip>
                  </div>
                  <span className="font-mono text-[11px] tabular-nums text-[#94a3b8]">
                    S(20) {km20 ? `${(km20.survival * 100).toFixed(1)}%` : "—"} · β {survival.weibull.shape_beta.toFixed(2)}
                  </span>
                </div>
                <ChartView option={survivalOption} />
              </div>

              <div
                className="lab-chart mt-0 flex min-h-[360px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)]"
                style={{ minHeight: 360 }}
              >
                <div className="flex flex-wrap items-center justify-between gap-2 px-3 pt-2">
                  <div className="flex items-center gap-1.5">
                    <p className="lab-chart-label m-0 p-0">Booster turnaround cadence (2018–2026)</p>
                    <InfoTip label="About booster turnaround cadence" title="Turnaround compression & hazard check">
                      <p>
                        Elapsed UTC days between consecutive launches of the same Block 5 core (
                        {survival.turnaround.n_turnarounds_primary} turnarounds). Median refurbishment fell from{" "}
                        {survival.turnaround.compression_curve[0]?.median_days.toFixed(0) ?? "—"} days in 2018 to{" "}
                        {survival.turnaround.compression_curve.at(-1)?.median_days.toFixed(1) ?? "—"} days in 2026.
                      </p>
                      {survival.fleet_health_cross_validation?.asds_load_s_vs_next_turnaround_year_adjusted ? (
                        <p>
                          After adjusting for launch year, higher ASDS entry loads do not lengthen the next turnaround
                          (Spearman ρ ={" "}
                          {survival.fleet_health_cross_validation.asds_load_s_vs_next_turnaround_year_adjusted.spearman_rho?.toFixed(
                            3,
                          )}
                          , p ={" "}
                          {survival.fleet_health_cross_validation.asds_load_s_vs_next_turnaround_year_adjusted.spearman_p?.toFixed(
                            2,
                          )}
                          ), and turnaround before unintended losses does not differ significantly from nominal flights.
                        </p>
                      ) : null}
                    </InfoTip>
                  </div>
                  <span className="font-mono text-[11px] tabular-nums text-[#94a3b8]">
                    {survival.turnaround.n_turnarounds_primary} turnarounds
                  </span>
                </div>
                <ChartView option={cadenceOption} />
              </div>
            </section>
          ) : null}
        </>
      ) : null}

      {drawerOpen && selectedBooster ? (
        <BoosterDrawer
          booster={selectedBooster}
          flights={selectedFlights}
          exponent={exponent}
          b50Remaining={selectedBooster.vehicle === "falcon9" ? projection.selectedRemaining : null}
          onClose={() => setDrawerOpen(false)}
        />
      ) : null}
    </LabShell>
  );
}
