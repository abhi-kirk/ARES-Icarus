export type AtlasRegime = "orbital" | "recovery" | "pad" | "suborbital";
export type AtlasRegimeFilter = "all" | "orbital" | "recovery" | "pad" | "suborbital";
export type AtlasConfidence = "high" | "medium" | "low";
export type AtlasConfidenceFilter = "high_medium" | "all";

export type FailureAtlasEvent = {
  event_id: string;
  launch_tag: string;
  date: string | null;
  year: number | null;
  decade: number | null;
  vehicle: string | null;
  vehicle_family: string | null;
  mission: string | null;
  regime: string | null;
  atlas_regime: AtlasRegime | string;
  event_kind: string;
  class: string;
  gcat_launch_code: string | null;
  gcat_fail_code: string | null;
  fail_gloss: string | null;
  subsystem: string;
  propulsion_cycle: string;
  flight_phase: string;
  confidence: AtlasConfidence | string;
  root_cause_summary: string | null;
  source_url: string | null;
  investigation_url: string | null;
  caveats: string[];
  note: string | null;
};

export type FailureAtlasFile = {
  attribution: string[];
  built: string;
  n_events: number;
  events: FailureAtlasEvent[];
};

export type ForensicLessonRecord = {
  investigation_id: string;
  launch_tag: string;
  vehicle: string;
  date: string | null;
  agency: string;
  source_url: string;
  retrieved: string;
  subsystem: string;
  propulsion_cycle: string;
  flight_phase: string;
  failed_component: string | null;
  material_involved: string | null;
  failure_mechanism: string;
  root_cause_chain: string[];
  contributing_factors: string[];
  telemetry_or_observable_signature: string | null;
  corrective_actions: string[];
  fault_tree_event_ids: string[];
  reliability_lesson: string | null;
  confidence: string;
  caveats: string[];
};

export type AtlasFilters = {
  regime: AtlasRegimeFilter;
  decadeFrom: number | null;
  decadeTo: number | null;
  family: string;
  cycle: string;
  subsystem: string;
  confidence: AtlasConfidenceFilter;
  query: string;
  includeUnknown: boolean;
  hasReport: boolean;
  hasForensic: boolean;
};

export const SUBSYSTEM_LABELS: Record<string, string> = {
  propulsion_turbopump: "Turbopump",
  propulsion_chamber_nozzle: "Chamber or nozzle",
  propulsion_valves_feed: "Valves or feed",
  structures_tank_copv: "Tank or COPV",
  tvc_gimbal: "Gimbal or TVC",
  guidance_avionics_sw: "Guidance or avionics",
  stage_sep_fairing: "Separation or fairing",
  tps_entry: "Thermal protection",
  recovery_landing: "Recovery or landing",
  unknown: "Unknown",
};

export const CYCLE_LABELS: Record<string, string> = {
  gas_generator: "Gas generator",
  staged_combustion_ox: "Oxidizer-rich staged combustion",
  staged_combustion_ffsc: "Full-flow staged combustion",
  expander: "Expander",
  electric_pump: "Electric pump",
  pressure_fed: "Pressure-fed",
  solid: "Solid",
  hybrid: "Hybrid",
  unknown: "Unknown",
};

export const PHASE_LABELS: Record<string, string> = {
  pad_static_fire: "Pad or static fire",
  liftoff_ascent: "Liftoff or ascent",
  max_q: "Max q",
  stage_sep: "Stage separation",
  upper_stage: "Upper stage",
  reentry_tps: "Reentry",
  landing_recovery: "Landing or recovery",
  unknown: "Unknown",
};

export const DEFAULT_ATLAS_FILTERS: AtlasFilters = {
  regime: "all",
  decadeFrom: null,
  decadeTo: null,
  family: "all",
  cycle: "all",
  subsystem: "all",
  confidence: "high_medium",
  query: "",
  includeUnknown: false,
  hasReport: false,
  hasForensic: false,
};

export function isFailureAtlasFile(value: unknown): value is FailureAtlasFile {
  if (!value || typeof value !== "object") return false;
  const file = value as FailureAtlasFile;
  return Array.isArray(file.events) && typeof file.n_events === "number";
}

export function extractForensicRecords(value: unknown): ForensicLessonRecord[] {
  if (Array.isArray(value)) return value as ForensicLessonRecord[];
  if (value && typeof value === "object" && Array.isArray((value as { records?: unknown }).records)) {
    return (value as { records: ForensicLessonRecord[] }).records;
  }
  return [];
}

export function confidenceAllowed(confidence: string, filter: AtlasConfidenceFilter): boolean {
  if (filter === "all") return true;
  return confidence === "high" || confidence === "medium";
}

export function filterAtlasEvents(
  events: FailureAtlasEvent[],
  filters: AtlasFilters,
  forensicTags?: ReadonlySet<string>,
): FailureAtlasEvent[] {
  const query = filters.query.trim().toLowerCase();
  return events.filter((event) => {
    if (filters.regime !== "all" && event.atlas_regime !== filters.regime) return false;
    if (filters.decadeFrom !== null && (event.decade === null || event.decade < filters.decadeFrom)) return false;
    if (filters.decadeTo !== null && (event.decade === null || event.decade > filters.decadeTo)) return false;
    if (filters.family !== "all" && (event.vehicle_family || event.vehicle || "") !== filters.family) return false;
    if (filters.cycle !== "all" && event.propulsion_cycle !== filters.cycle) return false;
    if (filters.subsystem !== "all" && event.subsystem !== filters.subsystem) return false;
    if (!filters.includeUnknown && event.subsystem === "unknown") return false;
    if (filters.hasReport && !event.investigation_url) return false;
    if (filters.hasForensic && (!forensicTags || !forensicTags.has(event.launch_tag))) return false;
    if (!confidenceAllowed(String(event.confidence), filters.confidence)) return false;
    if (!query) return true;
    const hay = [
      event.launch_tag,
      event.vehicle,
      event.vehicle_family,
      event.mission,
      event.root_cause_summary,
      event.gcat_fail_code,
      event.fail_gloss,
      event.subsystem,
    ]
      .filter(Boolean)
      .join(" ")
      .toLowerCase();
    return hay.includes(query);
  });
}

export function atlasKpis(events: FailureAtlasEvent[]) {
  const n = events.length;
  const knownSubsystem = events.filter((event) => event.subsystem && event.subsystem !== "unknown").length;
  const recovery = events.filter((event) => event.atlas_regime === "recovery").length;
  const ascent = events.filter((event) => event.atlas_regime === "orbital" || event.atlas_regime === "pad").length;
  const reports = events.filter((event) => Boolean(event.investigation_url)).length;
  return {
    n,
    knownSubsystemPct: n ? knownSubsystem / n : 0,
    recoveryPct: n ? recovery / n : 0,
    ascentPct: n ? ascent / n : 0,
    reports,
  };
}

export function uniqueSorted(values: Array<string | null | undefined>): string[] {
  return [...new Set(values.filter((value): value is string => Boolean(value)))].sort((a, b) => a.localeCompare(b));
}
