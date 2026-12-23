import { HARD_VZ, MISS_M } from "./touch.ts";
import type { Sample } from "./samples.ts";

export type LandingKind = "soft" | "place" | "hard" | "air";

export type FlightDiag = {
  kind: LandingKind;
  miss_m: number;
  end_vz: number;
  fuel_burned_kg: number;
  max_q_pa: number;
  max_q_alpha: number;
  max_g_lateral: number;
  max_g_axial: number;
  gimbal_travel_rad: number;
  alt_drops: number;
  min_res_az: number | null;
  max_nis: number | null;
  max_att_err_deg: number | null;
};

function peak(samples: Sample[], read: (sample: Sample) => number | undefined): number {
  let best = 0;
  for (const sample of samples) {
    const value = read(sample);
    if (typeof value === "number" && Number.isFinite(value) && value > best) best = value;
  }
  return best;
}

export function landingKind(samples: Sample[]): LandingKind {
  if (samples.length === 0) return "air";
  const last = samples[samples.length - 1];
  if (last.z > 0.5) return "air";
  const miss = Math.hypot(last.x - last.padX, last.y - last.padY);
  const speed = Math.abs(last.vz);
  if (speed <= HARD_VZ && miss <= MISS_M) return "soft";
  if (speed > HARD_VZ) return "hard";
  return "place";
}

export function diagnose(samples: Sample[]): FlightDiag | null {
  if (samples.length === 0) return null;
  const first = samples[0];
  const last = samples[samples.length - 1];
  let altDrops = 0;
  let minResAz: number | null = null;
  let maxNis: number | null = null;
  let maxAtt: number | null = null;
  for (const sample of samples) {
    if (sample.altDropped) altDrops += 1;
    if (typeof sample.resAz === "number" && Number.isFinite(sample.resAz)) {
      minResAz = minResAz === null ? sample.resAz : Math.min(minResAz, sample.resAz);
    }
    const nis = Math.max(sample.nisAlt ?? 0, sample.nisPos ?? 0);
    if (nis > 0) maxNis = maxNis === null ? nis : Math.max(maxNis, nis);
    if (typeof sample.estAttErrDeg === "number" && Number.isFinite(sample.estAttErrDeg)) {
      maxAtt = maxAtt === null ? sample.estAttErrDeg : Math.max(maxAtt, sample.estAttErrDeg);
    }
  }
  return {
    kind: landingKind(samples),
    miss_m: Math.hypot(last.x - last.padX, last.y - last.padY),
    end_vz: last.vz,
    fuel_burned_kg: Math.max(0, first.fuel - last.fuel),
    max_q_pa: peak(samples, (sample) => sample.qPa),
    max_q_alpha: peak(samples, (sample) => sample.qAlpha),
    max_g_lateral: peak(samples, (sample) => sample.gLateral),
    max_g_axial: peak(samples, (sample) => sample.gAxial),
    gimbal_travel_rad: last.gimbalTravel ?? 0,
    alt_drops: altDrops,
    min_res_az: minResAz,
    max_nis: maxNis,
    max_att_err_deg: maxAtt,
  };
}

export function kindLabel(kind: LandingKind): string {
  if (kind === "soft") return "SOFT";
  if (kind === "place") return "PLACE";
  if (kind === "hard") return "HARD";
  return "AIRBORNE";
}
