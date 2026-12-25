export type CrsSample = {
  t_s: number;
  booster_alt_m: number | null;
  booster_speed_mps: number | null;
  gap_booster_speed: boolean;
  gap_booster_alt: boolean;
};

export type GapSpan = [number, number, number?];

export type CrsFlight = {
  flight_id: string;
  vehicle: string;
  rocket: string;
  mission: string;
  launch_utc: string;
  booster_serial: string;
  landing_type: string;
  landing_site: string;
  landing_outcome: string;
  source_url: string;
  booster_touchdown_t_s: number;
  gaps_s?: {
    booster?: { speed?: GapSpan[]; alt?: GapSpan[] };
    upper?: { speed?: GapSpan[]; alt?: GapSpan[] };
  };
  note: string;
  series: CrsSample[];
};

export type FalconFlight = {
  flight_id: string;
  booster_serial: string | null;
  landing_type: string;
  landing_site: string | null;
  landing_outcome: string | null;
  booster_touchdown_t_s: number | null;
  booster_max_alt_m: number | null;
  cov_booster_speed_pct: number | null;
};

export type FalconCloud = {
  n_flights: number;
  percentile_method: string;
  flights: FalconFlight[];
};

export type LandingFilter = "all" | "ASDS" | "RTLS";

export type FlightVisibility = "public" | "private";

export type LabTab = "falcon" | "starship" | "cloud" | "icarus" | "multi";

export type OtherVehicleId = "electron" | "newglenn" | "newshepard" | "alpha";

export type OtherVehicleFilter = "all" | OtherVehicleId;

export type LabMeta = {
  flight_index: number | null;
  mission_class: string | null;
  cov_speed_pct: number | null;
  has_ocr_glitch: boolean;
  flags: string[];
};

export type CatalogFlight = {
  flight_id: string;
  vehicle: string;
  kind: string;
  rocket: string | null;
  mission: string;
  launch_utc: string | null;
  booster_serial: string | null;
  landing_type: string | null;
  landing_site: string | null;
  landing_outcome: string | null;
  source_url: string | null;
  booster_touchdown_t_s: number | null;
  visibility: FlightVisibility;
  meta?: LabMeta;
};

export type OcrGlitch = {
  t_s: number;
  stream: string;
  field: string;
  jump: number;
};

export type FleetSample = {
  t_s: number;
  booster_alt_m: number | null;
  booster_speed_mps: number | null;
  gap_booster_speed: boolean;
  gap_booster_alt: boolean;
  ship_alt_m?: number | null;
  ship_speed_mps?: number | null;
  gap_ship_speed?: boolean;
  gap_ship_alt?: boolean;
  stack_alt_m?: number | null;
  stack_speed_mps?: number | null;
  upper_alt_m?: number | null;
  upper_speed_mps?: number | null;
  gap_stack_alt?: boolean;
  gap_stack_speed?: boolean;
  gap_upper_alt?: boolean;
  gap_upper_speed?: boolean;
};

export type FleetFlight = {
  flight_id: string;
  vehicle: string;
  rocket: string | null;
  mission: string;
  launch_utc: string | null;
  booster_serial: string | null;
  landing_type: string | null;
  landing_site: string | null;
  landing_outcome: string | null;
  source_url: string | null;
  booster_touchdown_t_s: number | null;
  t_end_s?: number | null;
  cutoff_t_s?: number | null;
  upper_touchdown_t_s?: number | null;
  stages?: string[];
  missing_windows?: { kind: string; start_s?: number; end_s?: number; after_t_s?: number | null; note: string }[];
  gaps_s?: {
    booster?: { speed?: GapSpan[]; alt?: GapSpan[] };
    upper?: { speed?: GapSpan[]; alt?: GapSpan[] };
    ship?: { speed?: GapSpan[]; alt?: GapSpan[] };
    stack?: { speed?: GapSpan[]; alt?: GapSpan[] };
  };
  ocr_glitches?: OcrGlitch[];
  note?: string;
  series: FleetSample[];
};

export type OverlayFlight = {
  flight_id: string;
  label: string;
  flight: FleetFlight;
};

export type StarshipStage = "booster" | "ship";
export type StarshipWindow = { min: number; max: number } | null;

export type LabCatalog = {
  authenticated: boolean;
  email: string | null;
  flights: CatalogFlight[];
};

export type ControllerId = "pid" | "mpc" | "scvx";
export type FaultId = "none" | "thrust_drop" | "gimbal_stuck" | "gimbal_rate" | "cg_shift";
export type HeatFaultId = Exclude<FaultId, "none">;
export type TouchKind = "soft" | "place" | "hard" | "air";

export type SurvivalRun = {
  controller: ControllerId;
  fault_type: FaultId;
  fault_time: number;
  fault_severity: number;
  touch: TouchKind;
  miss_m: number;
  end_vz: number;
  max_q_pa: number;
  max_q_alpha: number;
  max_g_lateral: number;
  gimbal_travel_rad: number;
};

export type SurvivalFile = {
  n_runs: number;
  runs: SurvivalRun[];
};

export const STAGE_SCRIPT = "node .cache/stage_ui_data.mjs";

export const CONTROLLERS: { id: ControllerId; label: string }[] = [
  { id: "pid", label: "PID" },
  { id: "mpc", label: "MPC" },
  { id: "scvx", label: "SCvx" },
];

export const FAULTS: { id: FaultId; label: string }[] = [
  { id: "none", label: "None" },
  { id: "thrust_drop", label: "Thrust drop" },
  { id: "gimbal_stuck", label: "Gimbal stuck" },
  { id: "gimbal_rate", label: "Gimbal rate" },
  { id: "cg_shift", label: "CG shift" },
];

export const HEAT_FAULTS: { id: HeatFaultId; label: string; meaning: string }[] = [
  { id: "thrust_drop", label: "Thrust drop", meaning: "a partial thrust loss" },
  { id: "gimbal_stuck", label: "Gimbal stuck", meaning: "a gimbal held at one angle" },
  { id: "gimbal_rate", label: "Gimbal rate", meaning: "a gimbal that can only turn so fast" },
  { id: "cg_shift", label: "CG shift", meaning: "a center-of-gravity shift" },
];
