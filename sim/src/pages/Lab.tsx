import { useEffect, useMemo, useRef, useState } from "react";
import { useQueries, useQuery } from "@tanstack/react-query";
import { ChartView } from "../ChartView";
import {
  falconCloudOption,
  formatMissionTime,
  overlayAltSpeedEnvelopeOption,
  overlayAltitudeOption,
  overlayAxialAccelOption,
  overlayDynamicPressureOption,
  overlaySpeedOption,
  peakAscent,
  starshipAltitudeOption,
  starshipOverlayOption,
  starshipSpeedOption,
  trackDurationS,
  vehicleOverlayAltitudeOption,
  vehicleOverlaySpeedOption,
} from "../lab/labCharts";
import type {
  CatalogFlight,
  FalconCloud,
  FalconFlight,
  FleetFlight,
  LabCatalog,
  LabTab,
  LandingFilter,
  OtherVehicleFilter,
  OverlayFlight,
} from "../lab/types";
import { Badge, humanizeToken, InfoTip, KpiTile, LabShell, SegmentedControl } from "../lab/ui";
import { LabDataGrid, type LabGridColumn } from "../lab/ui/LabDataGrid";
import type { CustomCellRendererProps } from "ag-grid-react";
import { readSearchParam, useSearch } from "../route";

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
  { id: "multi", label: "Multi-Vehicle" },
];

const OTHER_VEHICLE_FILTERS: { id: OtherVehicleFilter; label: string }[] = [
  { id: "all", label: "All" },
  { id: "electron", label: "Electron" },
  { id: "newglenn", label: "New Glenn" },
  { id: "newshepard", label: "New Shepard" },
  { id: "alpha", label: "Firefly Alpha" },
];

const VEHICLE_LABELS: Record<string, string> = {
  falcon: "Falcon 9",
  starship: "Starship",
  electron: "Electron",
  newglenn: "New Glenn",
  newshepard: "New Shepard",
  alpha: "Firefly Alpha",
};

const OTHER_VEHICLES = new Set(["electron", "newglenn", "newshepard", "alpha"]);

const SELECT =
  "h-9 w-full rounded-md border border-[#5e6b7e] bg-[#161b24] px-2 text-[16px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5] md:text-[13px]";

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
  if (value === null || !Number.isFinite(value)) return "—";
  return `${value.toFixed(1)} s`;
}

function missing(value: string | number | null | undefined): string {
  if (value === null || value === undefined || String(value).trim() === "") return "—";
  return String(value);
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

function isOtherVehicle(flight: CatalogFlight): boolean {
  return OTHER_VEHICLES.has(flight.vehicle);
}

function vehicleLabel(vehicle: string | null | undefined): string {
  if (!vehicle) return "—";
  return VEHICLE_LABELS[vehicle] ?? vehicle;
}

function flightLabel(flight: CatalogFlight): string {
  const index = flight.meta?.flight_index;
  if (index !== null && index !== undefined) return `Flight ${index}`;
  return flight.mission;
}

function overlayLabel(flight: CatalogFlight): string {
  return `${vehicleLabel(flight.vehicle)} · ${flight.mission}`;
}

function latestFlight(flights: CatalogFlight[]): CatalogFlight | null {
  if (flights.length === 0) return null;
  return flights
    .slice()
    .sort((a, b) => String(a.launch_utc).localeCompare(String(b.launch_utc)))
    .at(-1) ?? null;
}

function orbitalAscentPreset(
  falconFlights: CatalogFlight[],
  starshipFlights: CatalogFlight[],
  otherFlights: CatalogFlight[],
): string[] {
  const falcon =
    falconFlights.find((flight) => flight.flight_id === "2026-10-13_Dragon-CRS-2-SpX-35") ?? latestFlight(falconFlights);
  const starship =
    starshipFlights.find((flight) => flight.flight_id.toLowerCase().includes("flight-16")) ?? latestFlight(starshipFlights);
  const glenn =
    otherFlights.find((flight) => flight.flight_id.includes("ng-2")) ??
    latestFlight(otherFlights.filter((flight) => flight.vehicle === "newglenn"));
  const electron = latestFlight(otherFlights.filter((flight) => flight.vehicle === "electron"));
  return [falcon, starship, glenn, electron]
    .filter((flight): flight is CatalogFlight => flight !== null)
    .map((flight) => flight.flight_id);
}

type MultiCompareRow = {
  flight_id: string;
  mission: string;
  vehicle: string;
  launch_utc: string | null;
  peak_alt_km: number | null;
  peak_speed_mps: number | null;
  duration_s: number | null;
};

function SeriesNote({ state, noun }: { state: SeriesState<unknown>; noun: string }) {
  if (state.status === "loading" || state.status === "idle") {
    return <p className="lab-empty">Loading {noun}</p>;
  }
  if (state.status === "unconfigured") {
    return (
      <p className="lab-empty" role="status">
        Flight telemetry storage is temporarily unavailable on this host. Reload to retry.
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
        No time-series telemetry file is staged for this flight yet.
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
  const search = useSearch();
  const catalogQuery = useQuery({
    queryKey: ["lab-catalog"],
    queryFn: loadCatalog,
  });
  const catalogState: CatalogState = catalogQuery.data ?? { status: "loading" };
  const [tab, setTab] = useState<LabTab>(() => {
    const param = readSearchParam(search, "tab");
    if (param === "falcon" || param === "starship" || param === "cloud" || param === "icarus" || param === "multi") {
      return param;
    }
    return "falcon";
  });
  const [serial, setSerial] = useState(() => readSearchParam(search, "serial") ?? "");
  const [landingType, setLandingType] = useState<LandingFilter>("all");
  const [outcome, setOutcome] = useState("all");
  const [missionClass, setMissionClass] = useState("all");
  const [showOcr, setShowOcr] = useState(true);
  const [selectedIds, setSelectedIds] = useState<string[]>([]);
  const [falconChannel, setFalconChannel] = useState<"alt_speed" | "q" | "accel" | "envelope">("alt_speed");
  const [starshipIds, setStarshipIds] = useState<string[]>([]);
  const [filter, setFilter] = useState<LandingFilter>("all");
  const [otherVehicle, setOtherVehicle] = useState<OtherVehicleFilter>("all");
  const [multiIds, setMultiIds] = useState<string[]>([]);
  const pendingCloudFlightRef = useRef<string | null>(null);

  const catalog = catalogState.status === "ready" ? catalogState.catalog : null;
  const falconFlights = useMemo(() => catalog?.flights.filter(isFalconSeries) ?? [], [catalog]);
  const starshipFlights = useMemo(
    () =>
      (catalog?.flights.filter((flight) => flight.kind === "starship" || flight.vehicle === "starship") ?? [])
        .slice()
        .sort((a, b) => String(a.launch_utc).localeCompare(String(b.launch_utc))),
    [catalog],
  );
  const otherFlights = useMemo(
    () =>
      (catalog?.flights.filter(isOtherVehicle) ?? [])
        .slice()
        .sort((a, b) => String(a.launch_utc).localeCompare(String(b.launch_utc))),
    [catalog],
  );
  const cloudFlight = catalog?.flights.find((flight) => flight.kind === "cloud") ?? null;
  const catalogById = useMemo(() => {
    const out = new Map<string, CatalogFlight>();
    for (const flight of catalog?.flights ?? []) out.set(flight.flight_id, flight);
    return out;
  }, [catalog]);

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
    const tabParam = readSearchParam(search, "tab");
    if (tabParam === "falcon" || tabParam === "starship" || tabParam === "cloud" || tabParam === "icarus" || tabParam === "multi") {
      setTab(tabParam);
    }
    const serialParam = readSearchParam(search, "serial");
    if (serialParam) {
      const exactFalcon = serialOptions.find(([s]) => s.toLowerCase() === serialParam.toLowerCase());
      if (exactFalcon) {
        setTab("falcon");
        setSerial(exactFalcon[0]);
        setLandingType("all");
        setOutcome("all");
        setMissionClass("all");
      } else if (starshipFlights.length > 0) {
        const starMatch = starshipFlights.find(
          (f) =>
            (f.booster_serial ?? "").toLowerCase() === serialParam.toLowerCase() ||
            f.mission.toLowerCase().includes(serialParam.toLowerCase()),
        );
        if (starMatch) {
          setTab("starship");
          setStarshipIds([starMatch.flight_id]);
        }
      }
    }
    const flightParam = readSearchParam(search, "flight");
    if (flightParam && catalog) {
      const target = catalog.flights.find((f) => f.flight_id === flightParam);
      if (target) {
        if (target.vehicle === "starship" || target.kind === "starship") {
          setTab("starship");
          setStarshipIds([target.flight_id]);
        } else if (isFalconSeries(target) && target.booster_serial) {
          pendingCloudFlightRef.current = target.flight_id;
          setTab("falcon");
          setSerial(target.booster_serial);
        }
      }
    }
  }, [search, serialOptions, starshipFlights, catalog]);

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
    const pending = pendingCloudFlightRef.current;
    if (pending && filteredFalcon.some((f) => f.flight_id === pending)) {
      pendingCloudFlightRef.current = null;
      setSelectedIds([pending]);
      return;
    }
    setSelectedIds(earlyMidLatest(filteredFalcon));
  }, [serial, landingType, outcome, missionClass, showOcr, filteredFalcon.length]);

  const seriesQueries = useQueries({
    queries: selectedIds.map((id) => ({
      queryKey: ["lab-series", id],
      queryFn: () => loadSeries<FleetFlight>(id),
    })),
  });

  const seriesById = useMemo(() => {
    const out: Record<string, SeriesState<FleetFlight>> = {};
    selectedIds.forEach((id, index) => {
      const query = seriesQueries[index];
      if (!query || query.isLoading || query.isFetching) out[id] = { status: "loading" };
      else out[id] = query.data ?? { status: "error", message: "The series for this flight could not be read." };
    });
    return out;
  }, [selectedIds, seriesQueries]);

  useEffect(() => {
    if (starshipIds.length === 0 && starshipFlights[0]) {
      setStarshipIds([starshipFlights[starshipFlights.length - 1].flight_id]);
    }
  }, [starshipFlights, starshipIds.length]);

  const starshipQueries = useQueries({
    queries: starshipIds.map((id) => ({
      queryKey: ["lab-series", id],
      queryFn: () => loadSeries<FleetFlight>(id),
    })),
  });
  const starshipSeriesById = useMemo(() => {
    const out: Record<string, SeriesState<FleetFlight>> = {};
    starshipIds.forEach((id, index) => {
      const q = starshipQueries[index];
      if (!q || q.isLoading || q.isFetching) out[id] = { status: "loading" };
      else out[id] = q.data ?? { status: "error", message: "The series for this flight could not be read." };
    });
    return out;
  }, [starshipIds, starshipQueries]);
  const starshipOverlayFlights: OverlayFlight[] = useMemo(
    () =>
      starshipIds
        .map((id) => {
          const catalogFlight = starshipFlights.find((f) => f.flight_id === id);
          const state = starshipSeriesById[id];
          if (!catalogFlight || !state || state.status !== "ready" || !isFleetFlight(state.data)) return null;
          return { flight_id: id, label: catalogFlight.mission, flight: state.data };
        })
        .filter((item): item is OverlayFlight => item !== null),
    [starshipFlights, starshipIds, starshipSeriesById],
  );
  const starshipLoading = starshipIds.some((id) => {
    const st = starshipSeriesById[id];
    return !st || st.status === "loading" || st.status === "idle";
  });
  const starshipProblem = starshipIds
    .map((id) => starshipSeriesById[id])
    .find((st) => st && st.status !== "ready" && st.status !== "loading" && st.status !== "idle");
  const singleStarship = starshipIds.length === 1 ? starshipSeriesById[starshipIds[0]] ?? { status: "idle" as const } : null;
  const starshipReady =
    singleStarship && singleStarship.status === "ready" && isFleetFlight(singleStarship.data)
      ? singleStarship.data
      : null;

  const cloudQuery = useQuery({
    queryKey: ["lab-series", cloudFlight?.flight_id ?? "cloud"],
    queryFn: () => loadSeries<FalconCloud>(cloudFlight!.flight_id),
    enabled: Boolean(cloudFlight),
  });
  const falcon: SeriesState<FalconCloud> = !cloudFlight
    ? { status: "idle" }
    : cloudQuery.isLoading
      ? { status: "loading" }
      : (cloudQuery.data ?? { status: "error", message: "The series for this flight could not be read." });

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
  const qOption = useMemo(
    () => (overlayFlights.length ? overlayDynamicPressureOption(overlayFlights) : null),
    [overlayFlights],
  );
  const accelOption = useMemo(
    () => (overlayFlights.length ? overlayAxialAccelOption(overlayFlights) : null),
    [overlayFlights],
  );
  const envelopeOption = useMemo(
    () => (overlayFlights.length ? overlayAltSpeedEnvelopeOption(overlayFlights) : null),
    [overlayFlights],
  );

  const starshipReturnRows = starshipReady?.series.filter((row) => row.t_s >= 70000) ?? [];
  const starshipReturn = starshipReturnRows.length > 0;
  const starshipReturnWindow = starshipReturn
    ? {
        min: Math.floor(starshipReturnRows[0].t_s) - 10,
        max: Math.ceil(starshipReturnRows[starshipReturnRows.length - 1].t_s) + 10,
      }
    : null;
  const filteredOther = useMemo(
    () => otherFlights.filter((flight) => (otherVehicle === "all" ? true : flight.vehicle === otherVehicle)),
    [otherFlights, otherVehicle],
  );

  useEffect(() => {
    if (multiIds.length > 0 || otherFlights.length === 0) return;
    const defaults = ["electron", "newglenn", "newshepard", "alpha"]
      .map((vehicle) => latestFlight(otherFlights.filter((flight) => flight.vehicle === vehicle)))
      .filter((flight): flight is CatalogFlight => flight !== null)
      .map((flight) => flight.flight_id);
    if (defaults.length) setMultiIds(defaults);
  }, [multiIds.length, otherFlights]);

  const multiQueries = useQueries({
    queries: multiIds.map((id) => ({
      queryKey: ["lab-series", id],
      queryFn: () => loadSeries<FleetFlight>(id),
    })),
  });

  const multiSeriesById = useMemo(() => {
    const out: Record<string, SeriesState<FleetFlight>> = {};
    multiIds.forEach((id, index) => {
      const query = multiQueries[index];
      if (!query || query.isLoading || query.isFetching) out[id] = { status: "loading" };
      else out[id] = query.data ?? { status: "error", message: "The series for this flight could not be read." };
    });
    return out;
  }, [multiIds, multiQueries]);

  const multiOverlayFlights: OverlayFlight[] = useMemo(
    () =>
      multiIds
        .map((id) => {
          const catalogFlight = catalogById.get(id);
          const state = multiSeriesById[id];
          if (!catalogFlight || !state || state.status !== "ready" || !isFleetFlight(state.data)) return null;
          return { flight_id: id, label: overlayLabel(catalogFlight), flight: state.data };
        })
        .filter((item): item is OverlayFlight => item !== null),
    [catalogById, multiIds, multiSeriesById],
  );

  const multiLoading = multiIds.some((id) => {
    const state = multiSeriesById[id];
    return !state || state.status === "loading" || state.status === "idle";
  });
  const multiProblem = multiIds
    .map((id) => multiSeriesById[id])
    .find((state) => state && state.status !== "ready" && state.status !== "loading" && state.status !== "idle");

  const multiAltOption = useMemo(
    () => (multiOverlayFlights.length ? vehicleOverlayAltitudeOption(multiOverlayFlights) : null),
    [multiOverlayFlights],
  );
  const multiSpeedOption = useMemo(
    () => (multiOverlayFlights.length ? vehicleOverlaySpeedOption(multiOverlayFlights) : null),
    [multiOverlayFlights],
  );

  const multiRows = useMemo<MultiCompareRow[]>(
    () =>
      multiIds.map((id) => {
        const catalogFlight = catalogById.get(id);
        const overlay = multiOverlayFlights.find((item) => item.flight_id === id);
        const peak = overlay ? peakAscent(overlay.flight) : { alt_m: null, speed_mps: null };
        return {
          flight_id: id,
          mission: catalogFlight?.mission ?? id,
          vehicle: vehicleLabel(catalogFlight?.vehicle),
          launch_utc: catalogFlight?.launch_utc ?? overlay?.flight.launch_utc ?? null,
          peak_alt_km: peak.alt_m === null ? null : peak.alt_m / 1000,
          peak_speed_mps: peak.speed_mps,
          duration_s: overlay ? trackDurationS(overlay.flight) : null,
        };
      }),
    [catalogById, multiIds, multiOverlayFlights],
  );

  const multiColumns = useMemo<LabGridColumn<MultiCompareRow>[]>(
    () => [
      {
        headerName: "Mission",
        field: "mission",
        minWidth: 220,
        wrapText: true,
        autoHeight: true,
        valueGetter: (params) => missing(params.data?.mission),
      },
      {
        headerName: "Vehicle",
        field: "vehicle",
        minWidth: 140,
        valueGetter: (params) => missing(params.data?.vehicle),
      },
      {
        headerName: "Launch",
        field: "launch_utc",
        minWidth: 210,
        cellClass: "ls-num",
        valueGetter: (params) => missing(params.data?.launch_utc),
      },
      {
        headerName: "Peak altitude",
        minWidth: 140,
        cellClass: "ls-num",
        valueGetter: (params) =>
          params.data?.peak_alt_km !== null && params.data?.peak_alt_km !== undefined
            ? `${params.data.peak_alt_km.toFixed(1)} km`
            : "—",
      },
      {
        headerName: "Peak speed",
        minWidth: 130,
        cellClass: "ls-num",
        valueGetter: (params) =>
          params.data?.peak_speed_mps !== null && params.data?.peak_speed_mps !== undefined
            ? `${params.data.peak_speed_mps.toFixed(0)} m/s`
            : "—",
      },
      {
        headerName: "Track duration",
        minWidth: 140,
        cellClass: "ls-num",
        valueGetter: (params) => formatMissionTime(params.data?.duration_s),
      },
    ],
    [],
  );

  const falconReady = falcon.status === "ready" && isFalconCloud(falcon.data) ? falcon.data : null;
  const asds = falconReady ? touchdownStats(falconReady.flights, "ASDS") : null;
  const rtls = falconReady ? touchdownStats(falconReady.flights, "RTLS") : null;
  const plotted =
    falconReady?.flights.filter(
      (flight) => flight.booster_touchdown_t_s !== null && flight.booster_max_alt_m !== null,
    ).length ?? 0;

  const comparisonRows = useMemo(
    () =>
      selectedIds
        .map((id) => falconFlights.find((item) => item.flight_id === id) ?? null)
        .filter((flight): flight is CatalogFlight => flight !== null),
    [falconFlights, selectedIds],
  );
  const crewOnlyNotices = useMemo(() => {
    return comparisonRows
      .filter((row) => {
        const flags = row.meta?.flags ?? [];
        const hasFlag = flags.some((f) => f.toUpperCase().includes("CREW_GAUGES"));
        const ov = overlayFlights.find((item) => item.flight_id === row.flight_id);
        const noBoosterSamples =
          ov !== undefined &&
          ov.flight.series.every((s) => s.booster_alt_m === null && s.booster_speed_mps === null);
        return hasFlag || noBoosterSamples;
      })
      .map((row) => row.mission);
  }, [comparisonRows, overlayFlights]);
  const comparisonColumns = useMemo<LabGridColumn<CatalogFlight>[]>(
    () => [
      {
        headerName: "Flight",
        field: "mission",
        minWidth: 180,
        wrapText: true,
        autoHeight: true,
        valueGetter: (params) => missing(params.data?.mission),
      },
      {
        headerName: "Index",
        minWidth: 90,
        cellClass: "ls-num",
        valueGetter: (params) => missing(params.data?.meta?.flight_index),
      },
      {
        headerName: "Launch",
        minWidth: 180,
        cellClass: "ls-num",
        valueGetter: (params) => missing(params.data?.launch_utc),
      },
      {
        headerName: "Class",
        minWidth: 140,
        valueGetter: (params) =>
          params.data?.meta?.mission_class ? humanizeToken(params.data.meta.mission_class) : "—",
        cellRenderer: (params: CustomCellRendererProps<CatalogFlight>) =>
          params.data?.meta?.mission_class ? <Badge>{humanizeToken(params.data.meta.mission_class)}</Badge> : "—",
      },
      {
        headerName: "Landing",
        minWidth: 110,
        valueGetter: (params) => missing(params.data?.landing_type),
      },
      {
        headerName: "Touchdown",
        minWidth: 120,
        cellClass: "ls-num",
        valueGetter: (params) =>
          params.data?.booster_touchdown_t_s !== null &&
          params.data?.booster_touchdown_t_s !== undefined &&
          Number.isFinite(params.data.booster_touchdown_t_s)
            ? `${params.data.booster_touchdown_t_s.toFixed(1)} s`
            : "—",
      },
      {
        headerName: "Speed coverage",
        minWidth: 140,
        cellClass: "ls-num",
        valueGetter: (params) =>
          params.data?.meta?.cov_speed_pct !== null && params.data?.meta?.cov_speed_pct !== undefined
            ? `${params.data.meta.cov_speed_pct.toFixed(1)}%`
            : "—",
      },
      {
        headerName: "Flags",
        minWidth: 220,
        wrapText: true,
        autoHeight: true,
        valueGetter: (params) =>
          params.data?.meta?.flags?.length ? params.data.meta.flags.map((flag) => humanizeToken(flag)).join(", ") : "—",
        cellRenderer: (params: CustomCellRendererProps<CatalogFlight>) => {
          const flags = params.data?.meta?.flags;
          if (!flags?.length) return "—";
          return (
            <div className="flex flex-wrap gap-1">
              {flags.map((flag) => (
                <Badge key={flag}>{humanizeToken(flag)}</Badge>
              ))}
            </div>
          );
        },
      },
    ],
    [],
  );

  function toggleFlight(id: string) {
    setSelectedIds((current) => {
      if (current.includes(id)) return current.filter((item) => item !== id);
      if (current.length >= 4) return current;
      return [...current, id];
    });
  }

  function toggleStarshipFlight(id: string) {
    setStarshipIds((current) => {
      if (current.includes(id)) {
        if (current.length <= 1) return current;
        return current.filter((item) => item !== id);
      }
      if (current.length >= 4) return current;
      return [...current, id];
    });
  }

  function openCloudFlight(params: unknown) {
    const item = params as { data?: { flight?: FalconFlight } };
    const flight = item?.data?.flight;
    if (!flight?.booster_serial) return;
    pendingCloudFlightRef.current = flight.flight_id;
    setLandingType("all");
    setOutcome("all");
    setMissionClass("all");
    setShowOcr(true);
    setSerial(flight.booster_serial);
    setTab("falcon");
  }

  function toggleMultiFlight(id: string) {
    setMultiIds((current) => {
      if (current.includes(id)) return current.filter((item) => item !== id);
      if (current.length >= 4) return current;
      return [...current, id];
    });
  }

  return (
    <LabShell
      active="lab"
      title="Flight Records"
      subtitle="Falcon booster returns, Starship flights, other launch vehicles, and the landing cloud at one sample a second."
      infoTitle="Flight Records catalog"
      infoBody={
        <>
          <p>
            The catalog lists the flights this host is allowed to show. A Falcon series is one booster return drawn at
            one sample a second, with webcast gaps left open. Starship flights keep their recorded cutoffs. Electron, New
            Glenn, New Shepard, and Firefly Alpha keep stack, upper-stage, and booster tracks where the webcast recorded
            them. The landing cloud is every Falcon booster in this export that was tracked to touchdown.
          </p>
          <p>
            Private records stay hidden until Cloudflare Access signs you in. A missing reading is left empty, and OCR
            jumps larger than 5 km or 100 m/s are marked with hollow diamonds.
          </p>
        </>
      }
      actions={
        catalog ? (
          <Badge tone={catalog.authenticated ? "nominal" : "neutral"} dot>
            {catalog.authenticated ? `Signed in as ${catalog.email ?? "Access user"}` : "Public view"}
          </Badge>
        ) : null
      }
      kpis={
        catalog ? (
          <>
            <KpiTile
              label="Catalog flights"
              value={String(catalog.flights.filter((flight) => flight.kind !== "cloud").length)}
              sub="Visible on this host"
              tone="accent"
            />
            <KpiTile label="Falcon series" value={String(falconFlights.length)} sub="Booster returns" />
            <KpiTile label="Starship" value={String(starshipFlights.length)} sub="IFT-1 through Flight 16" />
            <KpiTile label="Other vehicles" value={String(otherFlights.length)} sub="Recorded flights" />
          </>
        ) : null
      }
    >
      {catalogState.status !== "ready" ? (
        <section className="lab-status" aria-label="Catalog status">
          {catalogState.status === "loading" ? <p className="lab-empty">Loading catalog</p> : null}
          {catalogState.status === "unconfigured" ? (
            <p className="lab-empty" role="status">
              The flight catalog is temporarily unavailable on this host. Reload to retry.
            </p>
          ) : null}
          {catalogState.status === "error" ? (
            <p className="lab-empty" role="status">
              {catalogState.message}
            </p>
          ) : null}
        </section>
      ) : (
        <section className="lab-status sr-only" aria-label="Catalog status">
          <p className="lab-status-line">Catalog ready</p>
        </section>
      )}

      <div
        className="lab-tabs flex flex-wrap gap-1.5"
        role="tablist"
        aria-label="Flight record views"
        onKeyDown={(event) => {
          const currentIdx = TABS.findIndex((item) => item.id === tab);
          let nextIdx = -1;
          if (event.key === "ArrowRight") nextIdx = (currentIdx + 1) % TABS.length;
          else if (event.key === "ArrowLeft") nextIdx = (currentIdx - 1 + TABS.length) % TABS.length;
          else if (event.key === "Home") nextIdx = 0;
          else if (event.key === "End") nextIdx = TABS.length - 1;
          if (nextIdx >= 0) {
            event.preventDefault();
            setTab(TABS[nextIdx].id);
            const buttons = event.currentTarget.querySelectorAll<HTMLButtonElement>('[role="tab"]');
            buttons[nextIdx]?.focus();
          }
        }}
      >
        {TABS.map((item) => (
          <button
            key={item.id}
            type="button"
            role="tab"
            tabIndex={tab === item.id ? 0 : -1}
            aria-selected={tab === item.id}
            className={
              tab === item.id
                ? "lab-tab is-current rounded-md border border-[rgba(245,245,245,0.22)] bg-[#161b24] px-3 py-1.5 text-[13px] text-[#f5f5f5]"
                : "lab-tab rounded-md border border-transparent px-3 py-1.5 text-[13px] text-[#94a3b8]"
            }
            onClick={() => setTab(item.id)}
          >
            {item.label}
          </button>
        ))}
      </div>

      {tab === "falcon" ? (
        <section className="lab-panel" aria-labelledby="falcon-title">
          <div className="mb-3 flex items-center gap-1.5">
            <h2 id="falcon-title" className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">
              Falcon booster fleet
            </h2>
            <InfoTip label="About Falcon overlays" title="Falcon overlays">
              <p>
                Each trace is one flight of the selected booster. Speed drops out when the broadcast switches to the
                Merlin engine diagram, and those blackouts stay as gaps. Pick up to 4 flights.
              </p>
            </InfoTip>
          </div>
          {catalogState.status === "ready" && falconFlights.length === 0 ? (
            <p className="lab-empty" role="status">
              {catalog?.authenticated
                ? "No Falcon series flights are staged in this catalog yet."
                : "No public Falcon series flights are in this view. Private records stay hidden until Cloudflare Access signs you in."}
            </p>
          ) : null}
          {falconFlights.length > 0 ? (
            <div className="grid grid-cols-1 gap-3 lg:grid-cols-[280px_minmax(0,1fr)]">
              <aside className="flex flex-col gap-2.5 rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-3">
                <label className="flex flex-col gap-1">
                  <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Booster serial</span>
                  <select className={SELECT} value={serial} onChange={(event) => setSerial(event.target.value)} aria-label="Booster serial">
                    {serialOptions.map(([id, count]) => (
                      <option key={id} value={id}>
                        {id} ({count})
                      </option>
                    ))}
                  </select>
                </label>
                <label className="flex flex-col gap-1">
                  <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Landing type</span>
                  <select
                    className={SELECT}
                    value={landingType}
                    onChange={(event) => setLandingType(event.target.value as LandingFilter)}
                    aria-label="Landing type"
                  >
                    <option value="all">All</option>
                    <option value="ASDS">ASDS</option>
                    <option value="RTLS">RTLS</option>
                  </select>
                </label>
                <label className="flex flex-col gap-1">
                  <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Outcome</span>
                  <select className={SELECT} value={outcome} onChange={(event) => setOutcome(event.target.value)} aria-label="Landing outcome">
                    <option value="all">All</option>
                    {outcomeOptions.map((id) => (
                      <option key={id} value={id}>
                        {humanizeToken(id)}
                      </option>
                    ))}
                  </select>
                </label>
                <label className="flex flex-col gap-1">
                  <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Mission class</span>
                  <select
                    className={SELECT}
                    value={missionClass}
                    onChange={(event) => setMissionClass(event.target.value)}
                    aria-label="Mission class"
                  >
                    <option value="all">All</option>
                    {missionOptions.map((id) => (
                      <option key={id} value={id}>
                        {humanizeToken(id)}
                      </option>
                    ))}
                  </select>
                </label>
                <button
                  type="button"
                  className={
                    showOcr
                      ? "h-9 rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2.5 text-[12px] text-[#e2e8f0]"
                      : "h-9 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#cbd5e1]"
                  }
                  aria-pressed={showOcr}
                  onClick={() => setShowOcr((value) => !value)}
                >
                  Show OCR-flagged
                </button>
                <button
                  type="button"
                  className="h-9 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#e2e8f0]"
                  onClick={() => setSelectedIds(earlyMidLatest(filteredFalcon))}
                >
                  Early / Mid / Latest
                </button>
                <p className="m-0 font-mono text-[11px] tabular-nums text-[#94a3b8]">Selected {selectedIds.length} of 4</p>
                <div className="flex max-h-[min(640px,calc(100dvh-16rem))] flex-col gap-1 overflow-y-auto overscroll-contain" role="group" aria-label="Booster flights">
                  {filteredFalcon.map((flight) => {
                    const checked = selectedIds.includes(flight.flight_id);
                    const disabled = !checked && selectedIds.length >= 4;
                    return (
                      <button
                        key={flight.flight_id}
                        type="button"
                        disabled={disabled}
                        className={
                          checked
                            ? "flex items-center justify-between gap-2 rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2 py-1.5 text-left text-[12px] text-[#f5f5f5]"
                            : "flex items-center justify-between gap-2 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2 py-1.5 text-left text-[12px] text-[#cbd5e1]"
                        }
                        onClick={() => toggleFlight(flight.flight_id)}
                      >
                        <span>
                          {flightLabel(flight)} · {flight.mission}
                        </span>
                        {flight.meta?.has_ocr_glitch ? (
                          <span className="flex gap-1">
                            <Badge tone="warn">OCR</Badge>
                          </span>
                        ) : null}
                      </button>
                    );
                  })}
                </div>
              </aside>
              <div className="flex min-w-0 flex-col gap-3">
                <div className="flex flex-wrap items-center justify-between gap-2 rounded-[10px] border border-[rgba(245,245,245,0.1)] bg-[#10141b] px-3 py-2">
                  <SegmentedControl
                    ariaLabel="Telemetry channel view"
                    compact
                    value={falconChannel}
                    options={[
                      { value: "alt_speed", label: "Alt & Speed" },
                      { value: "q", label: "Dynamic Pressure q (kPa)" },
                      { value: "accel", label: "Axial Accel (g)" },
                      { value: "envelope", label: "Alt vs. Speed Envelope" },
                    ]}
                    onChange={setFalconChannel}
                  />
                  <div className="flex flex-wrap items-center gap-3 font-mono text-[10.5px] text-[#94a3b8]">
                    <span className="inline-flex items-center gap-1.5">
                      <span className="inline-block h-2.5 w-3.5 rounded-[2px] border border-[rgba(226,164,58,0.45)] bg-[rgba(226,164,58,0.18)]" />
                      Webcast telemetry blackout
                    </span>
                    <span className="inline-flex items-center gap-1.5">
                      <span className="inline-block h-2.5 w-2.5 rotate-45 border-[1.5px] border-[#5cb8e4] bg-transparent" />
                      OCR jump &gt; 5 km or 100 m/s
                    </span>
                  </div>
                </div>
                {crewOnlyNotices.length > 0 ? (
                  <div
                    className="rounded-[10px] border border-[rgba(226,164,58,0.38)] bg-[rgba(226,164,58,0.09)] px-3 py-2 text-[12.5px] leading-snug text-[#f5f5f5]"
                    role="status"
                  >
                    <strong className="text-[#e2a43a]">Booster telemetry blank on {crewOnlyNotices.join(", ")}:</strong>{" "}
                    The SpaceX webcast tracked Dragon capsule gauges instead of the first-stage booster, so booster
                    altitude and speed remain intentionally empty.
                  </div>
                ) : null}
                {filteredFalcon.length === 0 ? (
                  <p className="lab-empty" role="status">
                    No flights of this booster match the current filters.
                  </p>
                ) : null}
                {filteredFalcon.length > 0 && selectedIds.length === 0 ? (
                  <p className="lab-empty">Select up to 4 flights on the left to plot telemetry.</p>
                ) : null}
                {overlayLoading ? <p className="lab-empty">Loading selected flights</p> : null}
                {overlayProblem ? <SeriesNote state={overlayProblem} noun="selected flight" /> : null}
                {falconChannel === "alt_speed" && altOption && speedOption ? (
                  <>
                    <div className="lab-chart mt-0 flex-1 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                      <p className="lab-chart-label">Booster altitude (km)</p>
                      <ChartView option={altOption} />
                    </div>
                    <div className="lab-chart mt-0 flex-1 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                      <p className="lab-chart-label">Booster speed (m/s)</p>
                      <ChartView option={speedOption} />
                    </div>
                  </>
                ) : null}
                {falconChannel === "q" && qOption ? (
                  <div className="lab-chart mt-0 min-h-[420px] flex-1 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]" style={{ minHeight: 420 }}>
                    <p className="lab-chart-label">Derived dynamic pressure q = ½ ρ(h) v² (kPa, US Standard Atmosphere)</p>
                    <ChartView option={qOption} />
                  </div>
                ) : null}
                {falconChannel === "accel" && accelOption ? (
                  <div className="lab-chart mt-0 min-h-[420px] flex-1 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]" style={{ minHeight: 420 }}>
                    <p className="lab-chart-label">Derived longitudinal acceleration dv/dt (g)</p>
                    <ChartView option={accelOption} />
                  </div>
                ) : null}
                {falconChannel === "envelope" && envelopeOption ? (
                  <div className="lab-chart mt-0 min-h-[420px] flex-1 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]" style={{ minHeight: 420 }}>
                    <p className="lab-chart-label">Altitude vs. speed flight envelope (iso-q contours: 20, 40, 80, 120 kPa)</p>
                    <ChartView option={envelopeOption} />
                  </div>
                ) : null}
              </div>
            </div>
          ) : null}
          {selectedIds.length > 0 ? (
            <div className="mt-3">
              <LabDataGrid
                rowData={comparisonRows}
                columnDefs={comparisonColumns}
                ariaLabel="Selected Falcon flights"
                getRowId={(flight) => flight.flight_id}
              />
            </div>
          ) : null}
        </section>
      ) : null}

      {tab === "starship" ? (
        <section className="lab-panel" aria-labelledby="starship-title">
          <div className="mb-3 flex flex-wrap items-center justify-between gap-2">
            <h2 id="starship-title" className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">
              Starship
            </h2>
            <div className="flex flex-wrap items-center gap-3 font-mono text-[10.5px] text-[#94a3b8]">
              <span className="inline-flex items-center gap-1.5">
                <span className="inline-block h-2.5 w-3.5 rounded-[2px] border border-[rgba(226,164,58,0.45)] bg-[rgba(226,164,58,0.18)]" />
                Webcast telemetry blackout
              </span>
              <span className="inline-flex items-center gap-1.5">
                <span className="inline-block h-2.5 w-2.5 rotate-45 border-[1.5px] border-[#e2a43a] bg-transparent" />
                OCR jump &gt; 5 km or 100 m/s
              </span>
            </div>
          </div>
          {catalogState.status === "ready" && starshipFlights.length === 0 ? (
            <p className="lab-empty" role="status">
              No Starship flights are in this catalog view.
            </p>
          ) : null}
          {starshipFlights.length > 0 ? (
            <div className="grid grid-cols-1 gap-3 lg:grid-cols-[280px_minmax(0,1fr)]">
              <aside className="flex flex-col gap-1.5 self-start rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-3 lg:sticky lg:top-14 lg:max-h-[calc(100dvh-5rem)] lg:overflow-y-auto lg:overscroll-contain">
                <div className="mb-1 flex items-center justify-between font-mono text-[10.5px] tabular-nums text-[#94a3b8]">
                  <span>Selected {starshipIds.length} of 4</span>
                  {starshipIds.length > 1 ? (
                    <button
                      type="button"
                      className="text-[#5cb8e4] hover:underline"
                      onClick={() => setStarshipIds([starshipIds[0]])}
                    >
                      Single view
                    </button>
                  ) : null}
                </div>
                {starshipFlights.map((flight) => {
                  const checked = starshipIds.includes(flight.flight_id);
                  const disabled = !checked && starshipIds.length >= 4;
                  return (
                    <button
                      key={flight.flight_id}
                      type="button"
                      disabled={disabled}
                      aria-pressed={checked}
                      className={
                        checked
                          ? "flex items-center justify-between gap-2 rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2.5 py-2 text-left text-[12px] font-medium text-[#f5f5f5]"
                          : "flex items-center justify-between gap-2 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 py-2 text-left text-[12px] text-[#cbd5e1] hover:border-[rgba(245,245,245,0.22)] disabled:opacity-45"
                      }
                      onClick={() => toggleStarshipFlight(flight.flight_id)}
                    >
                      <span>{flight.mission}</span>
                      {flight.booster_serial ? (
                        <span className="font-mono text-[10px] text-[#94a3b8]">{flight.booster_serial}</span>
                      ) : null}
                    </button>
                  );
                })}
              </aside>
              <div className="min-w-0">
                {starshipLoading ? <p className="lab-empty">Loading Starship telemetry</p> : null}
                {starshipProblem ? <SeriesNote state={starshipProblem} noun="Starship series" /> : null}
                {starshipIds.length === 1 && singleStarship?.status === "ready" && !starshipReady ? (
                  <p className="lab-empty" role="status">
                    The series payload for this Starship flight is missing the samples.
                  </p>
                ) : null}
                {starshipIds.length === 1 && starshipReady ? (
                  <>
                    <div className="mb-2 flex flex-wrap gap-1.5">
                      {starshipReady.booster_serial ? <Badge>{starshipReady.booster_serial}</Badge> : null}
                      {starshipReady.landing_type && !/^(none|null|—)$/i.test(starshipReady.landing_type.trim()) ? (
                        <Badge>{starshipReady.landing_type}</Badge>
                      ) : null}
                      {starshipReady.landing_outcome && !/^(none|null|—)$/i.test(starshipReady.landing_outcome.trim()) ? (
                        <Badge>{humanizeToken(starshipReady.landing_outcome)}</Badge>
                      ) : null}
                      {starshipReady.t_end_s ? <Badge>t end {formatMissionTime(starshipReady.t_end_s)}</Badge> : null}
                      {starshipReady.flight_id.toLowerCase().includes("flight-14") ||
                      starshipReady.flight_id.toLowerCase().includes("flight-15") ||
                      starshipReady.note ? (
                        <InfoTip label="About this Starship extract" title="Starship extract">
                          <p>
                            {starshipReady.flight_id.toLowerCase().includes("flight-14")
                              ? "Flight 14 ends at T+900.6 s. The ship entry and splashdown window near T+9 h 29 min is not in this extract, so the traces stop at that cutoff."
                              : starshipReady.flight_id.toLowerCase().includes("flight-15")
                                ? "Flight 15 is Booster 22 aborting to a Gulf splashdown, then Ship 42 returning after the untracked orbital coast. Ship altitude ends at payload deploy until that return segment."
                                : starshipReady.note}
                          </p>
                        </InfoTip>
                      ) : null}
                    </div>
                    <StarshipCharts flight={starshipReady} stage="booster" />
                    {starshipReady.series.some((s) => s.ship_alt_m != null || s.ship_speed_mps != null) ? (
                      <StarshipCharts flight={starshipReady} stage="ship" window={starshipReturn ? { min: 0, max: 4610 } : null} />
                    ) : null}
                    {starshipReturn ? (
                      <>
                        <p className="lab-chart-label">Ship return segment</p>
                        <StarshipCharts flight={starshipReady} stage="ship" window={starshipReturnWindow} />
                      </>
                    ) : null}
                  </>
                ) : null}
                {starshipIds.length > 1 && starshipOverlayFlights.length > 0 ? (
                  <div className="flex flex-col gap-3">
                    <div className="lab-chart mt-0 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                      <p className="lab-chart-label">Super Heavy booster altitude overlay (km)</p>
                      <ChartView option={starshipOverlayOption(starshipOverlayFlights, "booster", "alt")} />
                    </div>
                    <div className="lab-chart mt-0 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                      <p className="lab-chart-label">Super Heavy booster speed overlay (m/s)</p>
                      <ChartView option={starshipOverlayOption(starshipOverlayFlights, "booster", "speed")} />
                    </div>
                    <div className="lab-chart mt-0 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                      <p className="lab-chart-label">Ship ascent altitude overlay (km)</p>
                      <ChartView option={starshipOverlayOption(starshipOverlayFlights, "ship", "alt")} />
                    </div>
                    <div className="lab-chart mt-0 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                      <p className="lab-chart-label">Ship ascent speed overlay (m/s)</p>
                      <ChartView option={starshipOverlayOption(starshipOverlayFlights, "ship", "speed")} />
                    </div>
                  </div>
                ) : null}
              </div>
            </div>
          ) : null}
        </section>
      ) : null}

      {tab === "cloud" ? (
        <section className="lab-panel" aria-labelledby="cloud-title">
          <div className="mb-3 flex flex-wrap items-center justify-between gap-2">
            <h2 id="cloud-title" className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">
              Falcon booster landing cloud
            </h2>
            {falconReady ? (
              <p className="m-0 font-mono text-[12px] tabular-nums text-[#94a3b8]">
                n = {falconReady.n_flights} tracked boosters, {plotted} plotted · click any dot to inspect its trace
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
              <SegmentedControl
                ariaLabel="Landing type"
                value={filter}
                options={[
                  { value: "all", label: "All" },
                  { value: "ASDS", label: "ASDS" },
                  { value: "RTLS", label: "RTLS" },
                ]}
                onChange={setFilter}
              />
              <div className="mt-3 grid grid-cols-1 gap-2 md:grid-cols-2">
                <KpiTile
                  label="ASDS touchdown"
                  value={formatSeconds(asds.p50)}
                  sub={`n = ${asds.n} · p10 ${formatSeconds(asds.p10)} · p90 ${formatSeconds(asds.p90)}`}
                />
                <KpiTile
                  label="RTLS touchdown"
                  value={formatSeconds(rtls.p50)}
                  sub={`n = ${rtls.n} · p10 ${formatSeconds(rtls.p10)} · p90 ${formatSeconds(rtls.p90)}`}
                />
              </div>
              <div className="lab-chart is-cloud mt-3 overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
                <ChartView option={falconCloudOption(falconReady.flights, filter)} onSelect={openCloudFlight} />
              </div>
            </>
          ) : null}
        </section>
      ) : null}

      {tab === "icarus" ? (
        <section
          className="lab-panel rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-5"
          aria-labelledby="icarus-i-wait-title"
        >
          <div className="flex flex-wrap items-center justify-between gap-2">
            <div>
              <h2 id="icarus-i-wait-title" className="m-0 text-[1.1rem] font-semibold text-[#f5f5f5]">
                Icarus-I Flight 2 · Instrumentation &amp; Correlation Readiness
              </h2>
              <p className="mb-0 mt-1 text-[13px] text-[#94a3b8]">
                Awaiting post-flight telemetry ingest from the onboard Blue Raven 6-DOF flight computer.
              </p>
            </div>
            <Badge tone="warn" dot>
              Pre-flight staged
            </Badge>
          </div>
          <div className="mt-4 grid grid-cols-1 gap-3 md:grid-cols-3">
            <div className="rounded-[10px] border border-[rgba(245,245,245,0.09)] bg-[#0b0e14] p-3">
              <div className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#5cb8e4]">Inertial &amp; Baro Channels</div>
              <p className="mb-0 mt-1.5 text-[12.5px] leading-relaxed text-[#cbd5e1]">
                500 Hz 3-axis accelerometer (±400 g axial, ±32 g lateral), 3-axis MEMS rate gyro, and dual-port
                barometric altitude for ascent drag and apogee correlation.
              </p>
            </div>
            <div className="rounded-[10px] border border-[rgba(245,245,245,0.09)] bg-[#0b0e14] p-3">
              <div className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#e2a43a]">Attitude &amp; Events</div>
              <p className="mb-0 mt-1.5 text-[12.5px] leading-relaxed text-[#cbd5e1]">
                Onboard quaternion tilt history, rail-exit velocity, motor burnout detection, drogue/main deployment
                g-spikes, and touchdown impact signature.
              </p>
            </div>
            <div className="rounded-[10px] border border-[rgba(245,245,245,0.09)] bg-[#0b0e14] p-3">
              <div className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#34d399]">Model Correlation Goal</div>
              <p className="mb-0 mt-1.5 text-[12.5px] leading-relaxed text-[#cbd5e1]">
                Overlay measured ascent acceleration, dynamic pressure, and descent profile directly against the
                Icarus-S 6-DOF C++ trajectory solver to close aerodynamic drag and thrust residuals.
              </p>
            </div>
          </div>
        </section>
      ) : null}

      {tab === "multi" ? (
        <section className="lab-panel" aria-labelledby="multi-title">
          <div className="mb-3 flex items-center gap-1.5">
            <h2 id="multi-title" className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">
              Other vehicles and ascent compare
            </h2>
            <InfoTip label="About multi-vehicle overlays" title="Ascent compare">
              <p>
                Each trace is the recorded climb of one flight: stack while the stages are still together, then the
                upper stage on orbital vehicles. Falcon 9 traces stay on the booster webcast. Pick up to 4 flights.
                Missing readings stay open.
              </p>
            </InfoTip>
          </div>
          {catalogState.status === "ready" && otherFlights.length === 0 ? (
            <p className="lab-empty" role="status">
              {catalog?.authenticated
                ? "No Electron, New Glenn, New Shepard, or Firefly Alpha flights are staged in this catalog yet."
                : "No public other-vehicle flights are in this view. Private records stay hidden until Cloudflare Access signs you in."}
            </p>
          ) : null}
          {otherFlights.length > 0 ? (
            <div className="grid grid-cols-1 gap-3 lg:grid-cols-[280px_minmax(0,1fr)]">
              <aside className="flex flex-col gap-2.5 rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-3 lg:sticky lg:top-14 lg:max-h-[calc(100dvh-5rem)] lg:overflow-y-auto lg:overscroll-contain">
                <label className="flex flex-col gap-1">
                  <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Vehicle</span>
                  <select
                    className={SELECT}
                    value={otherVehicle}
                    onChange={(event) => setOtherVehicle(event.target.value as OtherVehicleFilter)}
                    aria-label="Vehicle"
                  >
                    {OTHER_VEHICLE_FILTERS.map((item) => (
                      <option key={item.id} value={item.id}>
                        {item.label}
                      </option>
                    ))}
                  </select>
                </label>
                <button
                  type="button"
                  className="h-9 rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2.5 text-[12px] text-[#e2e8f0]"
                  onClick={() => setMultiIds(orbitalAscentPreset(falconFlights, starshipFlights, otherFlights))}
                >
                  Compare orbital ascent
                </button>
                <p className="m-0 font-mono text-[11px] tabular-nums text-[#94a3b8]">Selected {multiIds.length} of 4</p>
                <div className="flex flex-col gap-1" role="group" aria-label="Other vehicle flights">
                  {filteredOther.map((flight) => {
                    const checked = multiIds.includes(flight.flight_id);
                    const disabled = !checked && multiIds.length >= 4;
                    return (
                      <button
                        key={flight.flight_id}
                        type="button"
                        disabled={disabled}
                        className={
                          checked
                            ? "flex items-center justify-between gap-2 rounded-md border border-[rgba(92,184,228,0.45)] bg-[rgba(92,184,228,0.12)] px-2 py-1.5 text-left text-[12px] text-[#f5f5f5]"
                            : "flex items-center justify-between gap-2 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2 py-1.5 text-left text-[12px] text-[#cbd5e1]"
                        }
                        onClick={() => toggleMultiFlight(flight.flight_id)}
                      >
                        <span>
                          {vehicleLabel(flight.vehicle)} · {flight.mission}
                        </span>
                      </button>
                    );
                  })}
                </div>
              </aside>
              <div className="flex min-w-0 flex-col gap-3">
                {filteredOther.length === 0 ? (
                  <p className="lab-empty" role="status">
                    No flights of this vehicle match the current filter.
                  </p>
                ) : null}
                {multiIds.length === 0 ? <p className="lab-empty">Pick up to 4 flights to compare ascent.</p> : null}
                {multiLoading ? <p className="lab-empty">Loading selected flights</p> : null}
                {multiProblem ? <SeriesNote state={multiProblem} noun="selected flight" /> : null}
                {multiAltOption && multiSpeedOption ? (
                  <>
                    <div
                      className="lab-chart mt-0 flex min-h-[340px] flex-1 flex-col overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]"
                      style={{ minHeight: 340 }}
                    >
                      <p className="lab-chart-label">Altitude (km)</p>
                      <ChartView option={multiAltOption} />
                    </div>
                    <div
                      className="lab-chart mt-0 flex min-h-[340px] flex-1 flex-col overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]"
                      style={{ minHeight: 340 }}
                    >
                      <p className="lab-chart-label">Speed (m/s)</p>
                      <ChartView option={multiSpeedOption} />
                    </div>
                  </>
                ) : null}
                {multiIds.length > 0 ? (
                  <LabDataGrid
                    rowData={multiRows}
                    columnDefs={multiColumns}
                    ariaLabel="Selected vehicle flights"
                    getRowId={(flight) => flight.flight_id}
                  />
                ) : null}
              </div>
            </div>
          ) : null}
        </section>
      ) : null}
    </LabShell>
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
          <div className="lab-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
            <p className="lab-chart-label">{item === "ship" ? "Ship" : "Booster"} altitude (km)</p>
            <ChartView option={starshipAltitudeOption(flight, item, window)} />
          </div>
          <div className="lab-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)]">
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
