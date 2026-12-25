// Fleet reuse fatigue helpers for /lab/fleet.
// Weibull wear-out, Miner cumulative damage, and remaining-life projections.
// Zero DOM or React imports. Missing telemetry stays null.

export type FleetVehicle = "falcon9" | "starship";
export type LandingRegime = "ASDS" | "RTLS" | "Abort";

export type FleetFlight = {
  id: string;
  serial: string;
  vehicle: FleetVehicle | string;
  mission: string;
  date: string;
  flight_n: number;
  landing_type: string | null;
  landing_outcome: string | null;
  regime: LandingRegime | string;
  q_ascent_kpa: number | null;
  q_entry_kpa: number | null;
  a_peak_g: number | null;
  heat_index: number | null;
  s: number | null;
  descent_tracked: boolean;
  ocr_high: boolean;
  n_samples: number;
};

export type FleetBooster = {
  serial: string;
  vehicle: FleetVehicle | string;
  flights: number;
  first: string;
  last: string;
  asds: number;
  rtls: number;
  abort: number;
  success: number;
  failure: number;
  no_attempt: number;
  q_ascent_trend: Array<number | null>;
  s: Array<number | null>;
  damage_m25: number | null;
  last_outcome: string | null;
  censored: boolean;
};

export type FleetHealthKpis = {
  falcon9_flights: number;
  falcon9_boosters: number;
  starship_flights: number;
  usable_falcon9: number;
  ocr_high_falcon9: number;
  leader_serial: string | null;
  leader_flights: number | null;
  median_entry_q_kpa: number | null;
  landing_rate: number | null;
  landing_attempts: number;
  landing_successes: number;
};

export type FleetHealthFile = {
  built: string;
  source: string;
  atmosphere: string;
  notes: string[];
  weights: { entry_q: number; heat: number; g_load: number };
  default_m: number;
  reference: { flight_id: string; heat_raw: number; q_kpa: number; a_peak_g: number };
  kpis: FleetHealthKpis;
  flights: FleetFlight[];
  boosters: FleetBooster[];
};

export const DEFAULT_FATIGUE_M = 2.5;
export const DEFAULT_WEIBULL_BETA = 2.2;
export const FATIGUE_M_MIN = 1.5;
export const FATIGUE_M_MAX = 4.0;
export const WEIBULL_BETA_MIN = 1.0;
export const WEIBULL_BETA_MAX = 3.5;
export const PREFERRED_BOOSTERS = ["B1067", "B1062", "B1058", "B1061", "B1063"] as const;

export function isFiniteNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

export function finiteOrNull(value: number | null | undefined): number | null {
  return isFiniteNumber(value) ? value : null;
}

export function isFleetHealthFile(value: unknown): value is FleetHealthFile {
  if (!value || typeof value !== "object") return false;
  const file = value as FleetHealthFile;
  return (
    Array.isArray(file.flights) &&
    Array.isArray(file.boosters) &&
    !!file.kpis &&
    typeof file.kpis.falcon9_flights === "number"
  );
}

export function falconFlights(file: FleetHealthFile): FleetFlight[] {
  return file.flights.filter((flight) => flight.vehicle === "falcon9");
}

export function falconBoosters(file: FleetHealthFile): FleetBooster[] {
  return file.boosters.filter((booster) => booster.vehicle === "falcon9");
}

export function vehicleFlights(file: FleetHealthFile, vehicle: FleetVehicle): FleetFlight[] {
  return file.flights.filter((flight) => flight.vehicle === vehicle);
}

export function vehicleBoosters(file: FleetHealthFile, vehicle: FleetVehicle): FleetBooster[] {
  return file.boosters.filter((booster) => booster.vehicle === vehicle);
}

export function flightsForSerial(flights: FleetFlight[], serial: string): FleetFlight[] {
  return flights.filter((flight) => flight.serial === serial).sort((a, b) => a.flight_n - b.flight_n);
}

export function boosterOptions(boosters: FleetBooster[]): string[] {
  const serials = boosters.map((booster) => booster.serial);
  const preferred = PREFERRED_BOOSTERS.filter((serial) => serials.includes(serial));
  const rest = serials.filter((serial) => !preferred.includes(serial as (typeof PREFERRED_BOOSTERS)[number]));
  rest.sort((a, b) => a.localeCompare(b, "en"));
  return [...preferred, ...rest];
}

export function minerIncrement(stress: number, exponent: number): number {
  if (!isFiniteNumber(stress) || stress <= 0 || !isFiniteNumber(exponent) || exponent <= 0) return 0;
  return stress ** exponent;
}

export function minerDamage(stresses: Array<number | null | undefined>, exponent: number): number {
  let sum = 0;
  for (const stress of stresses) {
    if (!isFiniteNumber(stress)) continue;
    sum += minerIncrement(stress, exponent);
  }
  return sum;
}

export function cumulativeMiner(
  stresses: Array<number | null | undefined>,
  exponent: number,
): number[] {
  const out: number[] = [];
  let sum = 0;
  for (const stress of stresses) {
    if (isFiniteNumber(stress)) sum += minerIncrement(stress, exponent);
    out.push(sum);
  }
  return out;
}

export function weibullSurvival(flight: number, beta: number, eta: number): number {
  if (!isFiniteNumber(flight) || flight <= 0) return 1;
  if (!isFiniteNumber(beta) || beta <= 0 || !isFiniteNumber(eta) || eta <= 0) return 0;
  return Math.exp(-((flight / eta) ** beta));
}

export function weibullPdf(flight: number, beta: number, eta: number): number {
  if (!isFiniteNumber(flight) || flight <= 0) return 0;
  if (!isFiniteNumber(beta) || beta <= 0 || !isFiniteNumber(eta) || eta <= 0) return 0;
  const z = flight / eta;
  return (beta / eta) * z ** (beta - 1) * Math.exp(-(z ** beta));
}

export function weibullQuantile(reliability: number, beta: number, eta: number): number {
  if (!isFiniteNumber(reliability) || reliability <= 0 || reliability >= 1) return 0;
  if (!isFiniteNumber(beta) || beta <= 0 || !isFiniteNumber(eta) || eta <= 0) return 0;
  return eta * (-Math.log(reliability)) ** (1 / beta);
}

export function weibullMedian(beta: number, eta: number): number {
  return weibullQuantile(0.5, beta, eta);
}

export function weibullB10(beta: number, eta: number): number {
  return weibullQuantile(0.9, beta, eta);
}

export type SurvivalPoint = { n: number; survival: number; atRisk: number };

export function empiricalReuseSurvival(boosters: FleetBooster[]): SurvivalPoint[] {
  if (boosters.length === 0) return [];
  const maxN = Math.max(...boosters.map((booster) => booster.flights), 1);
  const points: SurvivalPoint[] = [];
  for (let n = 1; n <= maxN; n += 1) {
    const reached = boosters.filter((booster) => booster.flights >= n).length;
    points.push({ n, survival: reached / boosters.length, atRisk: reached });
  }
  return points;
}

export function kaplanMeierReuse(boosters: FleetBooster[]): SurvivalPoint[] {
  if (boosters.length === 0) return [];
  const maxN = Math.max(...boosters.map((booster) => booster.flights), 1);
  const points: SurvivalPoint[] = [];
  let survival = 1;
  for (let n = 1; n <= maxN; n += 1) {
    const atRisk = boosters.filter((booster) => booster.flights >= n).length;
    const retiredHere = boosters.filter((booster) => !booster.censored && booster.flights === n).length;
    if (atRisk > 0 && retiredHere > 0) {
      survival *= 1 - retiredHere / atRisk;
    }
    points.push({ n, survival, atRisk });
  }
  return points;
}

export function medianReuse(boosters: FleetBooster[]): number {
  const counts = boosters.map((booster) => booster.flights).sort((a, b) => a - b);
  if (counts.length === 0) return 1;
  const mid = Math.floor(counts.length / 2);
  if (counts.length % 2 === 1) return counts[mid];
  return 0.5 * (counts[mid - 1] + counts[mid]);
}

export function fitWeibullEta(boosters: FleetBooster[], beta: number): number {
  const median = Math.max(medianReuse(boosters), 1);
  if (!isFiniteNumber(beta) || beta <= 0) return median;
  // Match the Weibull median to the empirical median reuse depth.
  return median / Math.log(2) ** (1 / beta);
}

export type LifeProjection = {
  eta: number;
  medianLife: number;
  b10Life: number;
  leaderFlights: number;
  leaderMargin: number;
  selectedFlights: number;
  selectedRemaining: number;
};

export function projectLife(
  boosters: FleetBooster[],
  beta: number,
  leaderSerial: string | null,
  selectedSerial: string | null,
): LifeProjection {
  const eta = fitWeibullEta(boosters, beta);
  const medianLife = weibullMedian(beta, eta);
  const b10Life = weibullB10(beta, eta);
  const leader = boosters.find((booster) => booster.serial === leaderSerial) ?? boosters[0];
  const selected = boosters.find((booster) => booster.serial === selectedSerial) ?? leader;
  const leaderFlights = leader?.flights ?? 0;
  const selectedFlights = selected?.flights ?? 0;
  return {
    eta,
    medianLife,
    b10Life,
    leaderFlights,
    leaderMargin: medianLife - leaderFlights,
    selectedFlights,
    selectedRemaining: Math.max(0, medianLife - selectedFlights),
  };
}

export function median(values: number[]): number | null {
  const sorted = values.filter(isFiniteNumber).sort((a, b) => a - b);
  if (sorted.length === 0) return null;
  const mid = Math.floor(sorted.length / 2);
  if (sorted.length % 2 === 1) return sorted[mid];
  return 0.5 * (sorted[mid - 1] + sorted[mid]);
}

export function regimeValues(
  flights: FleetFlight[],
  regime: LandingRegime,
  key: "q_entry_kpa" | "heat_index" | "s",
): number[] {
  return flights
    .filter((flight) => flight.regime === regime)
    .map((flight) => flight[key])
    .filter(isFiniteNumber);
}

export function formatKpa(value: number | null | undefined, digits = 1): string {
  if (!isFiniteNumber(value)) return "—";
  return `${value.toFixed(digits)} kPa`;
}

export function formatG(value: number | null | undefined, digits = 2): string {
  if (!isFiniteNumber(value)) return "—";
  return `${value.toFixed(digits)} g`;
}

export function formatIndex(value: number | null | undefined, digits = 2): string {
  if (!isFiniteNumber(value)) return "—";
  return value.toFixed(digits);
}

export function formatPercent(value: number | null | undefined, digits = 1): string {
  if (!isFiniteNumber(value)) return "—";
  return `${(value * 100).toFixed(digits)}%`;
}

export function landingRateOf(file: FleetHealthFile): number | null {
  if (isFiniteNumber(file.kpis.landing_rate)) return file.kpis.landing_rate;
  if (file.kpis.landing_attempts <= 0) return null;
  return file.kpis.landing_successes / file.kpis.landing_attempts;
}
