// Part II reliability. Loads on the climb and the entry, then fatigue across flights.
// Time-domain scenes integrate at dt = 0.05 s. Fatigue and interference scenes
// place 201 samples on the horizontal axis. Nothing here draws a random number.

export type ReliabilityId =
  | "loadMaxQ"
  | "loadQAlpha"
  | "loadEnv"
  | "fatSN"
  | "fatMiner"
  | "fatMargin";

export type ReliabilityKnobs = {
  climbAcc: number;
  qBucket: number;
  relWind: number;
  relGust: number;
  entrySpeed: number;
  shieldCap: number;
  relStress: number;
  snSlope: number;
  hardCount: number;
  hardStress: number;
  relScatter: number;
  relFS: number;
};

export type ReliabilitySample = {
  t: number;
  height: number;
  rate: number;
  accel: number;
  attack: number;
  qKpa: number;
  qAlpha: number;
  heatFrac: number;
  gAxial: number;
  damage: number;
  reference: number;
  loadPdf: number;
  strengthPdf: number;
  flame: number;
  tilt: number; // rad, body lean in Viewport
  drift: number; // m, optional sideways offset
};

const G = 9.81;
const DT = 0.05;
const RHO0 = 1.225;
const SCALE_H = 8500;
const LOAD_TIME = 80;
const ENV_TIME = 30;
const ENV_H0 = 2500;
const Q_LIMIT = 35;
const QA_LIMIT = 90;
const SN_TIME = 100;
const MINER_TIME = 20;
const MINER_FLIGHTS = 20;
const MARGIN_S0 = 50;
const MARGIN_S1 = 250;
const POINTS = 201;
const MU_L = 100;
const SIGMA_R = 12;
const BUCKET_T0 = 25;
const BUCKET_T1 = 48;
const BUCKET_SCALE = 0.62;
const GUST_PEAK = 12;
const GUST_CENTER = 40;
const GUST_WIDTH = 6;
const TILT_CAP = 0.45;
// Tuned so default entrySpeed 90 m/s and shieldCap 1.0 give peak gAxial near 3 g
// and final heatFrac 0.75. Raising entrySpeed to 135 m/s pushes heatFrac past 1.
const ENV_KD = 0.004;
const ENV_KH = 1e-6;

export function reliabilityDuration(id: ReliabilityId): number {
  if (id === "loadMaxQ" || id === "loadQAlpha") return LOAD_TIME;
  if (id === "loadEnv") return ENV_TIME;
  if (id === "fatSN") return SN_TIME;
  if (id === "fatMiner") return MINER_TIME;
  return MARGIN_S1;
}

function rho(h: number): number {
  return RHO0 * Math.exp(-Math.max(0, h) / SCALE_H);
}

function qKpaOf(h: number, v: number): number {
  return (0.5 * rho(h) * v * v) / 1000;
}

function blankSample(t: number): ReliabilitySample {
  return {
    t,
    height: 0,
    rate: 0,
    accel: 0,
    attack: 0,
    qKpa: 0,
    qAlpha: 0,
    heatFrac: 0,
    gAxial: 0,
    damage: 0,
    reference: 0,
    loadPdf: 0,
    strengthPdf: 0,
    flame: 0,
    tilt: 0,
    drift: 0,
  };
}

function climbAccel(t: number, knobs: ReliabilityKnobs, bucket: boolean): number {
  const on = bucket && knobs.qBucket >= 0.5 && t >= BUCKET_T0 && t <= BUCKET_T1;
  const thrust = on ? BUCKET_SCALE * knobs.climbAcc : knobs.climbAcc;
  return thrust - G;
}

function windAt(t: number, knobs: ReliabilityKnobs): number {
  if (knobs.relGust < 0.5) return knobs.relWind;
  const z = (t - GUST_CENTER) / GUST_WIDTH;
  return knobs.relWind + GUST_PEAK * Math.exp(-0.5 * z * z);
}

function integrateMaxQ(knobs: ReliabilityKnobs): ReliabilitySample[] {
  const rows: ReliabilitySample[] = [];
  let h = 0;
  let v = 0;
  for (let t = 0; t <= LOAD_TIME + 1e-9; t += DT) {
    const a = climbAccel(t, knobs, true);
    const q = qKpaOf(h, v);
    const bucket = knobs.qBucket >= 0.5 && t >= BUCKET_T0 && t <= BUCKET_T1;
    rows.push({
      ...blankSample(t),
      height: h,
      rate: v,
      accel: a,
      qKpa: q,
      reference: Q_LIMIT,
      flame: bucket ? 0.55 : 0.95,
    });
    v = Math.max(0, v + a * DT);
    h = Math.max(0, h + v * DT);
  }
  return rows;
}

function integrateQAlpha(knobs: ReliabilityKnobs): ReliabilitySample[] {
  const rows: ReliabilitySample[] = [];
  let h = 0;
  let v = 0;
  const climb: ReliabilityKnobs = { ...knobs, climbAcc: 22, qBucket: 0 };
  for (let t = 0; t <= LOAD_TIME + 1e-9; t += DT) {
    const a = climbAccel(t, climb, false);
    const q = qKpaOf(h, v);
    const wind = windAt(t, knobs);
    const alpha = Math.atan2(wind, Math.max(v, 5));
    const attack = (alpha * 180) / Math.PI;
    const tilt = Math.max(-TILT_CAP, Math.min(TILT_CAP, alpha));
    rows.push({
      ...blankSample(t),
      height: h,
      rate: v,
      accel: a,
      attack,
      qKpa: q,
      qAlpha: q * attack,
      reference: QA_LIMIT,
      flame: 0.95,
      tilt,
      drift: wind * 4,
    });
    v = Math.max(0, v + a * DT);
    h = Math.max(0, h + v * DT);
  }
  return rows;
}

function envHeatLoad(entrySpeed: number): number {
  let h = ENV_H0;
  let v = entrySpeed;
  let Q = 0;
  for (let t = 0; t < ENV_TIME - 1e-9; t += DT) {
    if (h > 0) {
      Q += ENV_KH * Math.sqrt(rho(h)) * Math.pow(Math.max(0, v), 3) * DT;
      const aDrag = ENV_KD * rho(h) * v * v;
      v = Math.max(0, v - aDrag * DT);
      h = Math.max(0, h - v * DT);
    }
  }
  return Q;
}

const ENV_Q_REF = envHeatLoad(90) / 0.75;

function integrateEnv(knobs: ReliabilityKnobs): ReliabilitySample[] {
  const rows: ReliabilitySample[] = [];
  let h = ENV_H0;
  let v = knobs.entrySpeed;
  let Q = 0;
  const cap = Math.max(knobs.shieldCap, 1e-6);
  for (let t = 0; t <= ENV_TIME + 1e-9; t += DT) {
    const onPad = h <= 0;
    const aDrag = onPad ? 0 : ENV_KD * rho(h) * v * v;
    const gAxial = onPad ? 1 : Math.abs(aDrag) / G;
    const heatFrac = Q / (ENV_Q_REF * cap);
    rows.push({
      ...blankSample(t),
      height: h,
      rate: v,
      accel: onPad ? 0 : -aDrag,
      heatFrac,
      gAxial,
      reference: 1,
      flame: onPad ? 0 : 0.2,
    });
    if (t >= ENV_TIME - 1e-9) break;
    if (h > 0) {
      Q += ENV_KH * Math.sqrt(rho(h)) * Math.pow(Math.max(0, v), 3) * DT;
      v = Math.max(0, v - aDrag * DT);
      h = Math.max(0, h - v * DT);
    } else {
      v = 0;
      h = 0;
    }
  }
  return rows;
}

export function snLifeFlights(stress: number, slope: number): number {
  const s = Math.max(stress, 1e-6);
  return 1000 * Math.pow(140 / s, slope);
}

function integrateSN(knobs: ReliabilityKnobs): ReliabilitySample[] {
  const rows: ReliabilitySample[] = [];
  const life = snLifeFlights(knobs.relStress, knobs.snSlope);
  const base = snLifeFlights(140, knobs.snSlope);
  const flame = 0.2 + 0.6 * (knobs.relStress - 80) / 140;
  for (let i = 0; i < POINTS; i++) {
    const t = (i / (POINTS - 1)) * SN_TIME;
    const damage = Math.min(140, (t / life) * 100);
    const reference = Math.min(140, (t / base) * 100);
    rows.push({
      ...blankSample(t),
      damage,
      reference,
      flame,
    });
  }
  return rows;
}

export function minerLife(stress: number): number {
  const s = Math.max(stress, 1e-6);
  return 100 * Math.pow(100 / s, 4);
}

export function hardFlights(count: number): boolean[] {
  const flags = Array.from({ length: MINER_FLIGHTS + 1 }, () => false);
  const n = Math.max(0, Math.min(10, Math.round(count)));
  for (let i = 0; i < n; i++) {
    let flight = Math.round(((i + 1) * MINER_FLIGHTS) / (n + 1));
    flight = Math.max(1, Math.min(MINER_FLIGHTS, flight));
    if (flags[flight]) {
      let placed = false;
      for (let step = 1; step <= MINER_FLIGHTS && !placed; step++) {
        const right = flight + step;
        const left = flight - step;
        if (right <= MINER_FLIGHTS && !flags[right]) {
          flight = right;
          placed = true;
        } else if (left >= 1 && !flags[left]) {
          flight = left;
          placed = true;
        }
      }
    }
    flags[flight] = true;
  }
  return flags;
}

function minerDamageAt(flights: number, knobs: ReliabilityKnobs): number {
  const flags = hardFlights(knobs.hardCount);
  const nHard = minerLife(knobs.hardStress);
  const nNom = minerLife(100);
  const done = Math.max(0, Math.min(MINER_FLIGHTS, Math.floor(flights + 1e-9)));
  let damage = 0;
  for (let flight = 1; flight <= done; flight++) {
    damage += flags[flight] ? 1 / nHard : 1 / nNom;
  }
  return damage;
}

function integrateMiner(knobs: ReliabilityKnobs): ReliabilitySample[] {
  const rows: ReliabilitySample[] = [];
  for (let i = 0; i < POINTS; i++) {
    const t = (i / (POINTS - 1)) * MINER_TIME;
    rows.push({
      ...blankSample(t),
      damage: minerDamageAt(t, knobs),
      reference: t / 100,
      flame: 0.2,
    });
  }
  return rows;
}

function erf(x: number): number {
  const sign = x < 0 ? -1 : 1;
  const ax = Math.abs(x);
  const u = 1 / (1 + 0.3275911 * ax);
  const y =
    1 -
    (((((1.061405429 * u - 1.453152027) * u) + 1.421413741) * u - 0.284496736) * u + 0.254829592) *
      u *
      Math.exp(-ax * ax);
  return sign * y;
}

function erfc(x: number): number {
  return 1 - erf(x);
}

function gauss(x: number, mu: number, sigma: number): number {
  const s = Math.max(sigma, 1e-6);
  const z = (x - mu) / s;
  return Math.exp(-0.5 * z * z) / (s * Math.sqrt(2 * Math.PI));
}

// Acklam inverse-normal. Quantile (i + 0.5) / 24 is deterministic, so the
// 24-rod rack never draws Math.random.
function invNorm(p: number): number {
  const a = [
    -3.969683028665376e1, 2.209460984245205e2, -2.759285104469687e2, 1.383577509590705e2, -3.066479806614716e1,
    2.506628277459239,
  ];
  const b = [-5.447609879822406e1, 1.615858368580409e2, -1.556989798598866e2, 6.680131188771972e1, -1.328068155288572e1];
  const c = [
    -7.784894002430293e-3, -3.223964580411365e-1, -2.400758277161838, -2.549732539343734, 4.374664141464968,
    2.938163982698783,
  ];
  const d = [7.784695709041462e-3, 3.224671290700398e-1, 2.445134137142996, 3.754408661907416];
  const plow = 0.02425;
  const phigh = 1 - plow;
  const u = Math.min(1 - 1e-12, Math.max(1e-12, p));
  if (u < plow) {
    const q = Math.sqrt(-2 * Math.log(u));
    return (
      (((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) /
      ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1)
    );
  }
  if (u > phigh) {
    const q = Math.sqrt(-2 * Math.log(1 - u));
    return (
      -(((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) /
      ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1)
    );
  }
  const q = u - 0.5;
  const r = q * q;
  return (
    ((((((a[0] * r + a[1]) * r + a[2]) * r + a[3]) * r + a[4]) * r + a[5]) * q) /
    (((((b[0] * r + b[1]) * r + b[2]) * r + b[3]) * r + b[4]) * r + 1)
  );
}

export function sampleInverseNormal24(): number[] {
  const z: number[] = [];
  for (let i = 0; i < 24; i++) z.push(invNorm((i + 0.5) / 24));
  return z;
}

export function interferencePf(fs: number, scatter: number): { z: number; pf: number } {
  const muR = MU_L * fs;
  const sigmaL = Math.max(scatter, 1e-6);
  const z = (muR - MU_L) / Math.sqrt(SIGMA_R * SIGMA_R + sigmaL * sigmaL);
  const pf = 0.5 * erfc(z / Math.SQRT2);
  return { z, pf };
}

function integrateMargin(knobs: ReliabilityKnobs): ReliabilitySample[] {
  const rows: ReliabilitySample[] = [];
  const muR = MU_L * knobs.relFS;
  const tilt = 0.04 + 0.18 * ((knobs.relScatter - 5) / 30);
  for (let i = 0; i < POINTS; i++) {
    const t = MARGIN_S0 + (i / (POINTS - 1)) * (MARGIN_S1 - MARGIN_S0);
    rows.push({
      ...blankSample(t),
      loadPdf: 100 * gauss(t, MU_L, knobs.relScatter),
      strengthPdf: 100 * gauss(t, muR, SIGMA_R),
      flame: 0.2,
      tilt,
    });
  }
  return rows;
}

let cache: { key: string; rows: ReliabilitySample[] } | null = null;

function cacheKey(id: ReliabilityId, knobs: ReliabilityKnobs): string {
  return [
    id,
    knobs.climbAcc,
    knobs.qBucket,
    knobs.relWind,
    knobs.relGust,
    knobs.entrySpeed,
    knobs.shieldCap,
    knobs.relStress,
    knobs.snSlope,
    knobs.hardCount,
    knobs.hardStress,
    knobs.relScatter,
    knobs.relFS,
  ].join("|");
}

export function reliabilityRows(id: ReliabilityId, knobs: ReliabilityKnobs): ReliabilitySample[] {
  const key = cacheKey(id, knobs);
  if (cache && cache.key === key) return cache.rows;
  let rows: ReliabilitySample[];
  if (id === "loadMaxQ") rows = integrateMaxQ(knobs);
  else if (id === "loadQAlpha") rows = integrateQAlpha(knobs);
  else if (id === "loadEnv") rows = integrateEnv(knobs);
  else if (id === "fatSN") rows = integrateSN(knobs);
  else if (id === "fatMiner") rows = integrateMiner(knobs);
  else rows = integrateMargin(knobs);
  cache = { key, rows };
  return rows;
}

export function reliabilityAt(id: ReliabilityId, t: number, knobs: ReliabilityKnobs): ReliabilitySample {
  const rows = reliabilityRows(id, knobs);
  let chosen = rows[0];
  for (const row of rows) {
    if (row.t <= t + 1e-9) chosen = row;
    else break;
  }
  return chosen;
}

export function maxQInfo(knobs: ReliabilityKnobs): {
  peakQ: number;
  peakT: number;
  height: number;
  speed: number;
} {
  const rows = reliabilityRows("loadMaxQ", knobs);
  let peakQ = 0;
  let peakT = 0;
  let height = 0;
  let speed = 0;
  for (const row of rows) {
    if (row.qKpa > peakQ) {
      peakQ = row.qKpa;
      peakT = row.t;
      height = row.height;
      speed = row.rate;
    }
  }
  return { peakQ, peakT, height, speed };
}

export function qAlphaInfo(knobs: ReliabilityKnobs): {
  peakQa: number;
  peakT: number;
  attack: number;
  qKpa: number;
} {
  const rows = reliabilityRows("loadQAlpha", knobs);
  let peakQa = 0;
  let peakT = 0;
  let attack = 0;
  let qKpa = 0;
  for (const row of rows) {
    if (row.qAlpha > peakQa) {
      peakQa = row.qAlpha;
      peakT = row.t;
      attack = row.attack;
      qKpa = row.qKpa;
    }
  }
  return { peakQa, peakT, attack, qKpa };
}

export function envInfo(knobs: ReliabilityKnobs): {
  heatFrac: number;
  peakG: number;
  exceed: boolean;
  speed: number;
} {
  const rows = reliabilityRows("loadEnv", knobs);
  let peakG = 0;
  for (const row of rows) peakG = Math.max(peakG, row.gAxial);
  const end = rows[rows.length - 1];
  return {
    heatFrac: end.heatFrac,
    peakG,
    exceed: end.heatFrac > 1,
    speed: end.rate,
  };
}

export function minerInfo(knobs: ReliabilityKnobs): {
  damage: number;
  hardEq: number;
  failed: boolean;
} {
  const damage = minerDamageAt(MINER_TIME, knobs);
  return {
    damage,
    hardEq: Math.pow(knobs.hardStress / 100, 4),
    failed: damage >= 1,
  };
}

function formatPf(pf: number): string {
  const pct = pf * 100;
  if (pct < 0.01) return `${pct.toFixed(3)}%`;
  if (pct < 1) return `${pct.toFixed(2)}%`;
  return `${pct.toFixed(2)}%`;
}

export function reliabilityBrief(id: ReliabilityId, knobs: ReliabilityKnobs): string {
  if (id === "loadMaxQ") {
    const info = maxQInfo(knobs);
    const bucket = knobs.qBucket >= 0.5 ? "on, 0.62 of climb acceleration from 25 s to 48 s" : "off";
    return String.raw`Dynamic pressure and Max-Q. Exponential air $\rho = 1.225 e^{-h/8500}$. Climb acceleration ${knobs.climbAcc.toFixed(1)} m/s² minus $g$. Throttle bucket ${bucket}. $q = \tfrac12 \rho v^2$. Peak $q$ ${info.peakQ.toFixed(1)} kPa at ${info.peakT.toFixed(1)} s, height ${(info.height / 1000).toFixed(1)} km, speed ${info.speed.toFixed(0)} m/s. Dashed limit 35 kPa. The streamed channel is $q_{\mathrm{Pa}}$.`;
  }
  if (id === "loadQAlpha") {
    const info = qAlphaInfo(knobs);
    const gust = knobs.relGust >= 0.5 ? "Gaussian gust +12 m/s at 40 s, width 6 s" : "steady crosswind";
    return String.raw`Angle of attack and $q\alpha$. Same climb as Max-Q at 22 m/s², no bucket. Crosswind ${knobs.relWind.toFixed(1)} m/s, ${gust}. $\alpha = \mathrm{atan2}(w, \max(v, 5))$. Peak $q\alpha$ ${info.peakQa.toFixed(1)} kPa·deg at ${info.peakT.toFixed(1)} s, attack ${info.attack.toFixed(2)}°, $q$ ${info.qKpa.toFixed(1)} kPa. Dashed bending limit 90 kPa·deg. Streamed channels: $\alpha$, $q\alpha$, and lateral g.`;
  }
  if (id === "loadEnv") {
    const info = envInfo(knobs);
    return String.raw`Heat shield and load limits. Fall from 2500 m at ${knobs.entrySpeed.toFixed(0)} m/s. Drag $k_D \rho v^2$ with $k_D = ${ENV_KD}$. Heat rate follows $\sqrt{\rho}\, v^3$. Shield capacity ${knobs.shieldCap.toFixed(2)}. Final heat fraction ${info.heatFrac.toFixed(2)}${info.exceed ? " (exceed)" : ""}. Peak axial load ${info.peakG.toFixed(2)} g. Streamed channels: heatFrac, exceedHeat, gAxial.`;
  }
  if (id === "fatSN") {
    const life = snLifeFlights(knobs.relStress, knobs.snSlope);
    const ratio = Math.pow(knobs.relStress / 140, knobs.snSlope);
    return String.raw`Stress and cycles to failure. Basquin $N(S) = 1000 (140/S)^b$ with $S = ${knobs.relStress.toFixed(0)}$ MPa and $b = ${knobs.snSlope.toFixed(1)}$. Life $N = ${life.toFixed(1)}$ flights. Damage after 100 flights ${Math.min(140, (100 / life) * 100).toFixed(1)}%. Rate versus 140 MPa is ${ratio.toFixed(2)}. Streamed peaks $q\alpha$ and $g_{\mathrm{axial}}$ set the cyclic stress.`;
  }
  if (id === "fatMiner") {
    const info = minerInfo(knobs);
    return String.raw`Miner's rule. $N(S) = 100 (100/S)^4$. Hard landings ${Math.round(knobs.hardCount)} at ${knobs.hardStress.toFixed(0)} MPa, each worth ${info.hardEq.toFixed(2)} nominal flights. After 20 flights $D = ${info.damage.toFixed(3)}$, status ${info.failed ? "Failed" : "OK"}. All-nominal baseline is $t/100$. Streamed $q\alpha$ and gimbal travel mark a hard flight.`;
  }
  const fit = interferencePf(knobs.relFS, knobs.relScatter);
  return String.raw`Factor of safety and scatter. Load mean 100 MPa, load scatter ${knobs.relScatter.toFixed(1)} MPa, strength mean ${(100 * knobs.relFS).toFixed(0)} MPa, strength scatter 12 MPa. $FS = ${knobs.relFS.toFixed(2)}$, $Z = ${fit.z.toFixed(3)}$, $P_f = ${formatPf(fit.pf)}$. Streamed $q\alpha$ and $g_{\mathrm{axial}}$ are the load; the shield and the structure set the strength.`;
}
