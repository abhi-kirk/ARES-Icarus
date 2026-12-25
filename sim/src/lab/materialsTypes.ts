// Typed schema and filters for /lab/materials.
// Zero DOM or React imports. Null gaps stay null.

export type MaterialCategory =
  | "cryogenic_tanks"
  | "hot_section_propulsion"
  | "pressure_vessels_structures"
  | "thermal_protection_seals";

export type MaterialCategoryFilter =
  | "all"
  | "cryogenic_tanks"
  | "hot_section"
  | "pressure_vessels"
  | "tps_seals";

export type StrengthMetric = "yield_mpa" | "uts_mpa" | "modulus_gpa";
export type LoxFilter = "all" | "compatible" | "caution";
export type HeeFilter = "all" | "low_risk" | "susceptible";

export type MaterialSource = {
  title: string;
  url: string;
};

export type TemperaturePoint = {
  temp_k: number;
  yield_mpa: number | null;
  uts_mpa: number | null;
  modulus_gpa: number | null;
  condition: string;
  source_url: string;
};

export type MishapLink = {
  launch_tag: string;
  mission: string;
  mechanism: string;
  source_url: string;
};

export type MaterialRecord = {
  id: string;
  name: string;
  category: MaterialCategory | string;
  rocket_usage: string[];
  temperature_curve: TemperaturePoint[];
  dominant_failure_modes: string[];
  real_mishap_links: MishapLink[];
  sources: MaterialSource[];
  notes: string;
};

export type MaterialsFile = {
  title: string;
  generated: string;
  units: {
    temp_k: string;
    yield_mpa: string;
    uts_mpa: string;
    modulus_gpa: string;
  };
  conventions: string[];
  materials: MaterialRecord[];
};

export type QualFactor = {
  name: string;
  value: number | string;
  context: string;
  source_url: string;
};

export type QualStandard = {
  id: string;
  title: string;
  issuing_body: string;
  revision_year: string;
  scope: string;
  test_factors: QualFactor[];
  sources: MaterialSource[];
};

export type QualStandardsFile = {
  title: string;
  generated: string;
  standards: QualStandard[];
};

export type FractureToughnessPoint = {
  temp_k: number;
  kic_mpa_sqrt_m: number | null;
  condition: string;
  source_url: string;
};

export type ThermalPropertyPoint = {
  temp_k: number;
  thermal_conductivity_w_mk: number | null;
  cte_um_mk: number | null;
  source_url: string;
};

export type MaterialReliabilityProps = {
  material_id: string;
  fracture_toughness_kic: FractureToughnessPoint[];
  thermal_properties: ThermalPropertyPoint[];
  lox_compatibility?: {
    rating: string;
    nasa_std_6001_or_astm_g86_notes?: string | null;
    ignition_risk_summary?: string | null;
    source_url?: string | null;
  };
  hydrogen_embrittlement?: {
    susceptibility: string;
    nasa_tm_notes?: string | null;
    mitigation_notes?: string | null;
    source_url?: string | null;
  };
  fatigue_and_creep_notes?: {
    dominant_degradation?: string | null;
    key_reference_data?: string | null;
    source_url?: string | null;
  };
  linked_fault_tree_events?: string[];
  caveats?: string[];
};

export type MaterialsReliabilityPropsFile = {
  title: string;
  generated: string;
  materials: MaterialReliabilityProps[];
};

export type CryoRatio = {
  metric: StrengthMetric;
  roomTempK: number;
  cryoTempK: number;
  roomMpa: number;
  cryoMpa: number;
  ratio: number;
};

export type CryoStrengthGain = {
  yield: CryoRatio | null;
  uts: CryoRatio | null;
  modulus: CryoRatio | null;
};

export type MaterialCrossLinks = {
  faultEventIds: string[];
  launchTags: string[];
};

export const DEFAULT_SELECTED_IDS = [
  "304l-ss",
  "301-ss",
  "al-li-2195",
  "inconel-718",
  "grcop-84",
  "ti-6al-4v",
] as const;

export const CATEGORY_FILTERS: Array<{ id: MaterialCategoryFilter; label: string }> = [
  { id: "all", label: "All zones" },
  { id: "cryogenic_tanks", label: "Cryogenic tanks" },
  { id: "hot_section", label: "Hot-section propulsion" },
  { id: "pressure_vessels", label: "Pressure vessels" },
  { id: "tps_seals", label: "TPS and seals" },
];

export const CATEGORY_LABELS: Record<string, string> = {
  cryogenic_tanks: "Cryogenic tanks",
  hot_section_propulsion: "Hot-section propulsion",
  pressure_vessels_structures: "Pressure vessels and structures",
  thermal_protection_seals: "Thermal protection and seals",
};

const FILTER_TO_CATEGORY: Record<Exclude<MaterialCategoryFilter, "all">, MaterialCategory> = {
  cryogenic_tanks: "cryogenic_tanks",
  hot_section: "hot_section_propulsion",
  pressure_vessels: "pressure_vessels_structures",
  tps_seals: "thermal_protection_seals",
};

export const SHORT_NAMES: Record<string, string> = {
  "304l-ss": "304L",
  "301-ss": "301",
  "al-li-2195": "Al-Li 2195",
  "al-2219": "Al 2219",
  "inconel-718": "Inconel 718",
  "grcop-84": "GRCop-84",
  "ti-6al-4v": "Ti-6Al-4V",
  "copv-carbon-epoxy": "Carbon-Epoxy COPV",
  "im7-8552": "IM7/8552",
  pica: "PICA / PICA-X",
  "li-900-tufroc": "LI-900 / TUFROC",
  "ptfe-pctfe-seals": "PTFE / PCTFE",
  "grcop-42": "GRCop-42",
  "narloy-z": "NARloy-Z",
  "c103-niobium": "C-103 Niobium",
  "inconel-625": "Inconel 625",
  "haynes-282": "Haynes 282",
  "a286-superalloy": "A-286",
  "monel-k500": "Monel K-500",
  "al-6061-t6": "Al 6061-T6",
  "al-7075-t6": "Al 7075-T6",
  "ti-6al-4v-eli": "Ti-6Al-4V ELI",
  "invar-36": "Invar 36",
  "c-sic-cmc": "C/SiC CMC",
};

// Fault-tree basic-event IDs already on /lab/systems, plus GCAT launch tags
// already on /lab/failures. Mishap tags come from the materials pack where
// a cited investigation exists; other rows stay empty.
const CROSS_LINKS: Record<string, MaterialCrossLinks> = {
  "304l-ss": { faultEventIds: ["cryoTankBuckle"], launchTags: [] },
  "301-ss": { faultEventIds: ["cryoTankBuckle"], launchTags: [] },
  "al-li-2195": { faultEventIds: ["cryoTankBuckle"], launchTags: [] },
  "al-2219": { faultEventIds: ["cryoTankBuckle"], launchTags: [] },
  "inconel-718": {
    faultEventIds: ["loxTurbopump", "ch4Turbopump", "frPreburner", "oxPreburner"],
    launchTags: [],
  },
  "grcop-84": { faultEventIds: ["chamberRegen"], launchTags: [] },
  "grcop-42": { faultEventIds: ["chamberRegen"], launchTags: [] },
  "narloy-z": { faultEventIds: ["chamberRegen"], launchTags: [] },
  "c103-niobium": { faultEventIds: ["chamberRegen"], launchTags: [] },
  "inconel-625": { faultEventIds: ["frPreburner", "oxPreburner", "mainOxValve"], launchTags: [] },
  "haynes-282": { faultEventIds: ["frPreburner", "oxPreburner", "loxTurbopump"], launchTags: [] },
  "a286-superalloy": { faultEventIds: ["loxTurbopump", "ch4Turbopump"], launchTags: [] },
  "monel-k500": { faultEventIds: ["loxTurbopump", "mainOxValve"], launchTags: [] },
  "ti-6al-4v": { faultEventIds: ["copvStrut", "loxTurbopump"], launchTags: [] },
  "ti-6al-4v-eli": { faultEventIds: ["cryoTankBuckle", "copvStrut"], launchTags: [] },
  "al-6061-t6": { faultEventIds: ["copvStrut"], launchTags: [] },
  "al-7075-t6": { faultEventIds: ["cryoTankBuckle"], launchTags: [] },
  "invar-36": { faultEventIds: ["mainOxValve", "autogenousPress"], launchTags: [] },
  "copv-carbon-epoxy": { faultEventIds: ["copvStrut"], launchTags: ["2015-F02", "2016-E01"] },
  "im7-8552": { faultEventIds: ["copvStrut"], launchTags: [] },
  pica: { faultEventIds: ["tpsTiles"], launchTags: [] },
  "li-900-tufroc": { faultEventIds: ["tpsTiles"], launchTags: [] },
  "c-sic-cmc": { faultEventIds: ["tpsTiles"], launchTags: [] },
  "ptfe-pctfe-seals": { faultEventIds: ["mainOxValve", "autogenousPress"], launchTags: [] },
};

const ROOM_MIN_K = 290;
const ROOM_MAX_K = 310;
const CRYO_MAX_K = 90;

function isFiniteNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

function isNullableNumber(value: unknown): value is number | null {
  return value === null || isFiniteNumber(value);
}

function isHttps(url: unknown): url is string {
  return typeof url === "string" && url.startsWith("https://");
}

export function shortName(material: MaterialRecord): string {
  return SHORT_NAMES[material.id] ?? material.name;
}

export function categoryLabel(category: string): string {
  return CATEGORY_LABELS[category] ?? category;
}

export function isMaterialsFile(value: unknown): value is MaterialsFile {
  if (!value || typeof value !== "object") return false;
  const file = value as MaterialsFile;
  return Array.isArray(file.materials) && file.materials.length > 0;
}

export function isQualStandardsFile(value: unknown): value is QualStandardsFile {
  if (!value || typeof value !== "object") return false;
  const file = value as QualStandardsFile;
  return Array.isArray(file.standards) && file.standards.length > 0;
}

export function isMaterialsReliabilityPropsFile(value: unknown): value is MaterialsReliabilityPropsFile {
  if (!value || typeof value !== "object") return false;
  const file = value as MaterialsReliabilityPropsFile;
  return Array.isArray(file.materials) && file.materials.length > 0;
}

export function loxTone(rating: string | undefined): "nominal" | "accent" | "warn" | "critical" | "neutral" {
  switch (rating) {
    case "recommended":
      return "nominal";
    case "acceptable_with_controls":
      return "accent";
    case "caution_ignition_sensitive":
      return "warn";
    case "not_recommended_in_lox":
      return "critical";
    default:
      return "neutral";
  }
}

export function heeTone(susceptibility: string | undefined): "nominal" | "accent" | "warn" | "critical" | "neutral" {
  switch (susceptibility) {
    case "negligible":
    case "low":
      return "nominal";
    case "moderate":
      return "warn";
    case "severe":
    case "extreme":
      return "critical";
    default:
      return "neutral";
  }
}

export function materialLooksValid(material: MaterialRecord): boolean {
  if (!material.id || !material.name) return false;
  if (!Array.isArray(material.sources) || material.sources.length === 0) return false;
  if (!material.sources.every((source) => source.title && isHttps(source.url))) return false;
  if (!Array.isArray(material.temperature_curve)) return false;
  for (const point of material.temperature_curve) {
    if (!isFiniteNumber(point.temp_k)) return false;
    if (!isNullableNumber(point.yield_mpa)) return false;
    if (!isNullableNumber(point.uts_mpa)) return false;
    if (!isNullableNumber(point.modulus_gpa)) return false;
    if (!point.condition || !isHttps(point.source_url)) return false;
  }
  for (const link of material.real_mishap_links ?? []) {
    if (!isHttps(link.source_url)) return false;
  }
  return true;
}

export function numericFieldsAreFinite(material: MaterialRecord): boolean {
  for (const point of material.temperature_curve) {
    const values = [point.temp_k, point.yield_mpa, point.uts_mpa, point.modulus_gpa];
    for (const value of values) {
      if (value === null) continue;
      if (!Number.isFinite(value)) return false;
    }
  }
  return true;
}

export function filterMaterials(
  materials: MaterialRecord[],
  category: MaterialCategoryFilter,
  query: string,
  options?: {
    reliabilityById?: Record<string, MaterialReliabilityProps>;
    loxFilter?: LoxFilter;
    heeFilter?: HeeFilter;
  },
): MaterialRecord[] {
  const needle = query.trim().toLowerCase();
  const loxFilter = options?.loxFilter ?? "all";
  const heeFilter = options?.heeFilter ?? "all";
  const relMap = options?.reliabilityById;

  return materials.filter((material) => {
    if (category !== "all" && material.category !== FILTER_TO_CATEGORY[category]) return false;
    if (loxFilter !== "all") {
      const rating = relMap?.[material.id]?.lox_compatibility?.rating;
      if (loxFilter === "compatible" && rating !== "recommended" && rating !== "acceptable_with_controls") {
        return false;
      }
      if (loxFilter === "caution" && rating !== "caution_ignition_sensitive" && rating !== "not_recommended_in_lox") {
        return false;
      }
    }
    if (heeFilter !== "all") {
      const susc = relMap?.[material.id]?.hydrogen_embrittlement?.susceptibility;
      if (heeFilter === "low_risk" && susc !== "negligible" && susc !== "low") {
        return false;
      }
      if (heeFilter === "susceptible" && susc !== "moderate" && susc !== "severe" && susc !== "extreme") {
        return false;
      }
    }
    if (!needle) return true;
    const hay = [
      material.id,
      material.name,
      shortName(material),
      material.category,
      categoryLabel(material.category),
      ...material.rocket_usage,
      ...material.dominant_failure_modes,
      material.notes,
    ]
      .join(" ")
      .toLowerCase();
    return hay.includes(needle);
  });
}

function pickRoomPoint(material: MaterialRecord, metric: StrengthMetric): TemperaturePoint | null {
  const candidates = material.temperature_curve.filter(
    (point) =>
      point.temp_k >= ROOM_MIN_K &&
      point.temp_k <= ROOM_MAX_K &&
      point[metric] !== null &&
      Number.isFinite(point[metric]),
  );
  if (candidates.length === 0) return null;
  return candidates.reduce((best, point) =>
    Math.abs(point.temp_k - 295) < Math.abs(best.temp_k - 295) ? point : best,
  );
}

function pickCryoPoint(material: MaterialRecord, metric: StrengthMetric): TemperaturePoint | null {
  const candidates = material.temperature_curve.filter(
    (point) => point.temp_k <= CRYO_MAX_K && point[metric] !== null && Number.isFinite(point[metric]),
  );
  if (candidates.length === 0) return null;
  return candidates.reduce((best, point) => (point.temp_k < best.temp_k ? point : best));
}

function ratioFor(material: MaterialRecord, metric: StrengthMetric): CryoRatio | null {
  const room = pickRoomPoint(material, metric);
  const cryo = pickCryoPoint(material, metric);
  if (!room || !cryo) return null;
  const roomMpa = room[metric];
  const cryoMpa = cryo[metric];
  if (roomMpa === null || cryoMpa === null || roomMpa === 0) return null;
  const ratio = cryoMpa / roomMpa;
  if (!Number.isFinite(ratio)) return null;
  return {
    metric,
    roomTempK: room.temp_k,
    cryoTempK: cryo.temp_k,
    roomMpa,
    cryoMpa,
    ratio,
  };
}

export function cryoStrengthGain(material: MaterialRecord): CryoStrengthGain {
  return {
    yield: ratioFor(material, "yield_mpa"),
    uts: ratioFor(material, "uts_mpa"),
    modulus: ratioFor(material, "modulus_gpa"),
  };
}

export function materialsWithCryoComparison(
  materials: MaterialRecord[],
  metric: StrengthMetric,
): MaterialRecord[] {
  return materials.filter((material) => {
    const gain = cryoStrengthGain(material);
    if (metric === "yield_mpa") return gain.yield !== null;
    if (metric === "uts_mpa") return gain.uts !== null;
    return gain.modulus !== null;
  });
}

export function tabulatedPoints(material: MaterialRecord, metric: StrengthMetric): Array<[number, number]> {
  return material.temperature_curve
    .filter((point) => point[metric] !== null && Number.isFinite(point[metric]))
    .map((point) => [point.temp_k, point[metric] as number] as [number, number])
    .sort((a, b) => a[0] - b[0] || a[1] - b[1]);
}

export function crossLinksFor(material: MaterialRecord): MaterialCrossLinks {
  const mapped = CROSS_LINKS[material.id] ?? { faultEventIds: [], launchTags: [] };
  const fromPack = material.real_mishap_links.map((link) => link.launch_tag);
  const launchTags = [...new Set([...mapped.launchTags, ...fromPack])];
  return { faultEventIds: [...mapped.faultEventIds], launchTags };
}

export function filterQualFactors(
  standards: QualStandard[],
  standardId: string,
  query: string,
): Array<QualFactor & { standardId: string; standardTitle: string }> {
  const needle = query.trim().toLowerCase();
  const rows: Array<QualFactor & { standardId: string; standardTitle: string }> = [];
  for (const standard of standards) {
    if (standardId !== "all" && standard.id !== standardId) continue;
    for (const factor of standard.test_factors) {
      const hay = [standard.id, standard.title, factor.name, String(factor.value), factor.context]
        .join(" ")
        .toLowerCase();
      if (needle && !hay.includes(needle)) continue;
      rows.push({ ...factor, standardId: standard.id, standardTitle: standard.title });
    }
  }
  return rows;
}

export function qualFactorCount(standards: QualStandard[]): number {
  return standards.reduce((sum, standard) => sum + standard.test_factors.length, 0);
}

export function formatMaybeNumber(value: number | null): string {
  if (value === null || !Number.isFinite(value)) return "—";
  if (Math.abs(value) < 10) return value.toFixed(3);
  return value.toFixed(1);
}

export function formatFactorValue(value: number | string): string {
  return typeof value === "number" ? String(value) : value;
}
