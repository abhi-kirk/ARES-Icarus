// Part II reliability, batch 2. Weibull fleets, series/parallel/k-of-n
// architecture, and residual diagnostics. Every sample is deterministic.
// Nothing here draws a random number.

export type Reliability2Id =
  | "weibHazard"
  | "weibSurvival"
  | "weibCensor"
  | "sysSeries"
  | "sysParallel"
  | "sysKofN"
  | "diagRes"
  | "diagRoc"
  | "diagDelay";

export type Reliability2Knobs = {
  weibBeta: number;
  weibEta: number;
  censorAt: number;
  partRel: number;
  chainLen: number;
  redCount: number;
  ccfBeta: number;
  kReq: number;
  engRel: number;
  diagDrop: number;
  diagGate: number;
  rocSep: number;
  rocTau: number;
  persistN: number;
};

export type Reliability2Sample = {
  t: number;
  hazard: number;
  survival: number;
  failure: number;
  etaEst: number;
  naiveEst: number;
  sysRel: number;
  idealRel: number;
  resMag: number;
  persistCnt: number;
  tpr: number;
  fpr: number;
  reference: number;
};

const POINTS = 201;
const FLEET = 20;
const HAZARD_T0 = 0.5;
const HAZARD_T1 = 30;
const SURVIVAL_T1 = 30;
const CENSOR_ETA = 22;
const CENSOR_BETA = 2;
const CENSOR_C0 = 6;
const CENSOR_C1 = 28;
const SERIES_N0 = 1;
const SERIES_N1 = 20;
const PARALLEL_P = 0.9;
const PARALLEL_M0 = 1;
const PARALLEL_M1 = 5;
const KOFN_N = 9;
const KOFN_P0 = 0.85;
const KOFN_P1 = 1;
const RES_T1 = 10;
const ROC_T1 = 4.5;
const DELAY_DT = 0.1;
const DELAY_N = 101;
const DROP_AT = 4;
const DROP_GAIN = 16;
const GLITCH_T0 = 2;
const GLITCH_T1 = 2.2;
const FAULT_AT = 5;
const GLITCH_AMP = 2.8;
const FAULT_AMP = 3.2;
// 7 and 20 are coprime, so this is a fixed shuffle of the 20 fleet lives.
const FLEET_PERM = Array.from({ length: FLEET }, (_, i) => (i * 7) % FLEET);

export function reliability2Duration(id: Reliability2Id): number {
  if (id === "weibHazard" || id === "weibSurvival") return HAZARD_T1;
  if (id === "weibCensor") return CENSOR_C1;
  if (id === "sysSeries") return SERIES_N1;
  if (id === "sysParallel") return PARALLEL_M1;
  if (id === "sysKofN") return KOFN_P1;
  if (id === "diagRoc") return ROC_T1;
  return RES_T1;
}

function blankSample(t: number): Reliability2Sample {
  return {
    t,
    hazard: 0,
    survival: 0,
    failure: 0,
    etaEst: 0,
    naiveEst: 0,
    sysRel: 0,
    idealRel: 0,
    resMag: 0,
    persistCnt: 0,
    tpr: 0,
    fpr: 0,
    reference: 0,
  };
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

export function normalCdf(x: number): number {
  return 0.5 * (1 + erf(x / Math.SQRT2));
}

export function weibullQuantile(i: number, n: number, eta: number, beta: number): number {
  const p = (i + 0.5) / n;
  return eta * Math.pow(-Math.log(1 - p), 1 / Math.max(beta, 1e-6));
}

export function weibullHazard(t: number, beta: number, eta: number): number {
  const e = Math.max(eta, 1e-6);
  const tt = Math.max(t, 1e-6);
  return (beta / e) * Math.pow(tt / e, beta - 1);
}

export function weibullSurvivalPct(t: number, beta: number, eta: number): number {
  const e = Math.max(eta, 1e-6);
  return 100 * Math.exp(-Math.pow(Math.max(t, 0) / e, beta));
}

export function weibB10(beta: number, eta: number): number {
  return eta * Math.pow(-Math.log(0.9), 1 / Math.max(beta, 1e-6));
}

export function hazardRegime(beta: number): "Infant" | "Random" | "Wear-out" {
  if (beta < 0.9) return "Infant";
  if (beta <= 1.1) return "Random";
  return "Wear-out";
}

/** Ordered Weibull lives, then the fixed coprime shuffle used by the 2×10 rack. */
export function fleetLives(beta: number, eta: number): number[] {
  const ordered = Array.from({ length: FLEET }, (_, i) => weibullQuantile(i, FLEET, eta, beta));
  return FLEET_PERM.map((index) => ordered[index]);
}

export function fleetCounts(t: number, beta: number, eta: number): { surviving: number; failed: number } {
  const lives = fleetLives(beta, eta);
  let failed = 0;
  for (const life of lives) if (t >= life) failed += 1;
  return { surviving: FLEET - failed, failed };
}

export function censorLives(): number[] {
  return Array.from({ length: FLEET }, (_, i) => weibullQuantile(i, FLEET, CENSOR_ETA, CENSOR_BETA));
}

export function censorEstimates(cutoff: number): {
  failed: number;
  censored: number;
  etaMle: number;
  naiveMean: number;
} {
  const lives = censorLives();
  const c = cutoff;
  let failed = 0;
  let sumSq = 0;
  let sumFail = 0;
  for (const life of lives) {
    const observed = Math.min(life, c);
    sumSq += observed * observed;
    if (life <= c) {
      failed += 1;
      sumFail += life;
    }
  }
  const etaMle = failed === 0 ? 40 : Math.sqrt(sumSq / failed);
  const naiveMean = failed > 0 ? sumFail / failed : 0;
  return { failed, censored: FLEET - failed, etaMle, naiveMean };
}

function binom(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  const kk = Math.min(k, n - k);
  let c = 1;
  for (let i = 1; i <= kk; i++) c = (c * (n - kk + i)) / i;
  return c;
}

export function kOfNRel(k: number, n: number, p: number): number {
  const pp = Math.min(1, Math.max(0, p));
  const kk = Math.max(0, Math.min(n, Math.round(k)));
  let sum = 0;
  for (let j = kk; j <= n; j++) {
    sum += binom(n, j) * Math.pow(pp, j) * Math.pow(1 - pp, n - j);
  }
  return sum;
}

export function seriesRel(partRel: number, n: number): number {
  return Math.pow(partRel, n);
}

export function parallelIdeal(m: number, p = PARALLEL_P): number {
  return 1 - Math.pow(1 - p, m);
}

export function parallelCcf(m: number, ccfBeta: number, p = PARALLEL_P): number {
  return (1 - ccfBeta * (1 - p)) * parallelIdeal(m, p);
}

export function rocMetrics(sep: number, tau: number): {
  tpr: number;
  fpr: number;
  fnr: number;
  tnr: number;
} {
  const tpr = 100 * (1 - normalCdf(tau - sep));
  const fpr = 100 * (1 - normalCdf(tau));
  return { tpr, fpr, fnr: 100 - tpr, tnr: 100 - fpr };
}

export function residualNoise(t: number): number {
  return 0.14 * Math.sin(t * 17.3) + 0.08 * Math.sin(t * 41.7);
}

export function residualMag(t: number, dropFrac: number): number {
  const drop = t >= DROP_AT ? DROP_GAIN * dropFrac : 0;
  return Math.abs(residualNoise(t) - drop);
}

export function delaySignal(t: number): number {
  if (t >= FAULT_AT) return FAULT_AMP;
  if (t >= GLITCH_T0 && t < GLITCH_T1) return GLITCH_AMP;
  return 0.28 + 0.04 * Math.sin(t * 13.7) + 0.03 * Math.sin(t * 29.1);
}

export function delayInfo(knobs: Reliability2Knobs): {
  persistN: number;
  gate: number;
  glitchTrip: boolean;
  delayS: number;
  tripAt: number | null;
  glitchAt: number | null;
} {
  const persistN = Math.max(1, Math.round(knobs.persistN));
  const gate = knobs.diagGate;
  let count = 0;
  let tripAt: number | null = null;
  let glitchAt: number | null = null;
  for (let i = 0; i < DELAY_N; i++) {
    const t = i * DELAY_DT;
    const mag = delaySignal(t);
    if (mag > gate) count += 1;
    else count = 0;
    if (count >= persistN && tripAt === null) tripAt = t;
    if (t >= GLITCH_T0 && t < GLITCH_T1 && count >= persistN && glitchAt === null) glitchAt = t;
  }
  return {
    persistN,
    gate,
    glitchTrip: persistN <= 2,
    delayS: (persistN - 1) * DELAY_DT,
    tripAt,
    glitchAt,
  };
}

function integrateHazard(knobs: Reliability2Knobs): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  const baseline = 1 / Math.max(knobs.weibEta, 1e-6);
  for (let i = 0; i < POINTS; i++) {
    const t = HAZARD_T0 + (i / (POINTS - 1)) * (HAZARD_T1 - HAZARD_T0);
    rows.push({
      ...blankSample(t),
      hazard: weibullHazard(t, knobs.weibBeta, knobs.weibEta),
      reference: baseline,
    });
  }
  return rows;
}

function integrateSurvival(knobs: Reliability2Knobs): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  for (let i = 0; i < POINTS; i++) {
    const t = (i / (POINTS - 1)) * SURVIVAL_T1;
    const survival = weibullSurvivalPct(t, knobs.weibBeta, knobs.weibEta);
    rows.push({
      ...blankSample(t),
      survival,
      failure: 100 - survival,
    });
  }
  return rows;
}

function integrateCensor(): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  for (let i = 0; i < POINTS; i++) {
    const c = CENSOR_C0 + (i / (POINTS - 1)) * (CENSOR_C1 - CENSOR_C0);
    const fit = censorEstimates(c);
    rows.push({
      ...blankSample(c),
      etaEst: fit.etaMle,
      naiveEst: fit.naiveMean,
      reference: CENSOR_ETA,
    });
  }
  return rows;
}

function integrateSeries(knobs: Reliability2Knobs): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  const single = 100 * knobs.partRel;
  for (let i = 0; i < POINTS; i++) {
    const n = SERIES_N0 + (i / (POINTS - 1)) * (SERIES_N1 - SERIES_N0);
    rows.push({
      ...blankSample(n),
      sysRel: 100 * seriesRel(knobs.partRel, n),
      reference: single,
    });
  }
  return rows;
}

function integrateParallel(knobs: Reliability2Knobs): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  for (let i = 0; i < POINTS; i++) {
    const m = PARALLEL_M0 + (i / (POINTS - 1)) * (PARALLEL_M1 - PARALLEL_M0);
    const ideal = 100 * parallelIdeal(m);
    rows.push({
      ...blankSample(m),
      sysRel: 100 * parallelCcf(m, knobs.ccfBeta),
      idealRel: ideal,
      reference: ideal,
    });
  }
  return rows;
}

function integrateKofN(knobs: Reliability2Knobs): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  const k = Math.round(knobs.kReq);
  for (let i = 0; i < POINTS; i++) {
    const p = KOFN_P0 + (i / (POINTS - 1)) * (KOFN_P1 - KOFN_P0);
    rows.push({
      ...blankSample(p),
      sysRel: 100 * kOfNRel(k, KOFN_N, p),
      reference: 100 * Math.pow(p, KOFN_N),
    });
  }
  return rows;
}

function integrateRes(knobs: Reliability2Knobs): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  for (let i = 0; i < POINTS; i++) {
    const t = (i / (POINTS - 1)) * RES_T1;
    rows.push({
      ...blankSample(t),
      resMag: residualMag(t, knobs.diagDrop),
      reference: knobs.diagGate,
    });
  }
  return rows;
}

function integrateRoc(knobs: Reliability2Knobs): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  for (let i = 0; i < POINTS; i++) {
    const tau = (i / (POINTS - 1)) * ROC_T1;
    const fit = rocMetrics(knobs.rocSep, tau);
    rows.push({
      ...blankSample(tau),
      tpr: fit.tpr,
      fpr: fit.fpr,
    });
  }
  return rows;
}

function integrateDelay(knobs: Reliability2Knobs): Reliability2Sample[] {
  const rows: Reliability2Sample[] = [];
  let count = 0;
  for (let i = 0; i < DELAY_N; i++) {
    const t = i * DELAY_DT;
    const resMag = delaySignal(t);
    if (resMag > knobs.diagGate) count += 1;
    else count = 0;
    rows.push({
      ...blankSample(t),
      resMag,
      persistCnt: Math.min(count, Math.round(knobs.persistN)),
      reference: knobs.diagGate,
    });
  }
  return rows;
}

let cache: { key: string; rows: Reliability2Sample[] } | null = null;

function cacheKey(id: Reliability2Id, knobs: Reliability2Knobs): string {
  return [
    id,
    knobs.weibBeta,
    knobs.weibEta,
    knobs.censorAt,
    knobs.partRel,
    knobs.chainLen,
    knobs.redCount,
    knobs.ccfBeta,
    knobs.kReq,
    knobs.engRel,
    knobs.diagDrop,
    knobs.diagGate,
    knobs.rocSep,
    knobs.rocTau,
    knobs.persistN,
  ].join("|");
}

export function reliability2Rows(id: Reliability2Id, knobs: Reliability2Knobs): Reliability2Sample[] {
  const key = cacheKey(id, knobs);
  if (cache && cache.key === key) return cache.rows;
  let rows: Reliability2Sample[];
  if (id === "weibHazard") rows = integrateHazard(knobs);
  else if (id === "weibSurvival") rows = integrateSurvival(knobs);
  else if (id === "weibCensor") rows = integrateCensor();
  else if (id === "sysSeries") rows = integrateSeries(knobs);
  else if (id === "sysParallel") rows = integrateParallel(knobs);
  else if (id === "sysKofN") rows = integrateKofN(knobs);
  else if (id === "diagRes") rows = integrateRes(knobs);
  else if (id === "diagRoc") rows = integrateRoc(knobs);
  else rows = integrateDelay(knobs);
  cache = { key, rows };
  return rows;
}

export function reliability2At(id: Reliability2Id, t: number, knobs: Reliability2Knobs): Reliability2Sample {
  const rows = reliability2Rows(id, knobs);
  let chosen = rows[0];
  for (const row of rows) {
    if (row.t <= t + 1e-9) chosen = row;
    else break;
  }
  return chosen;
}

export function delayCountAt(t: number, knobs: Reliability2Knobs): { count: number; tripped: boolean; mag: number } {
  const persistN = Math.max(1, Math.round(knobs.persistN));
  let count = 0;
  let tripped = false;
  let mag = delaySignal(0);
  for (let i = 0; i < DELAY_N; i++) {
    const sampleT = i * DELAY_DT;
    if (sampleT > t + 1e-9) break;
    mag = delaySignal(sampleT);
    if (mag > knobs.diagGate) count += 1;
    else count = 0;
    if (count >= persistN) tripped = true;
  }
  return { count: Math.min(count, persistN), tripped, mag };
}

export function reliability2Brief(id: Reliability2Id, knobs: Reliability2Knobs): string {
  if (id === "weibHazard") {
    const h = weibullHazard(knobs.weibEta, knobs.weibBeta, knobs.weibEta);
    return String.raw`Hazard rate and shape $\beta$. $h(t) = (\beta/\eta)(t/\eta)^{\beta-1}$ with $\beta = ${knobs.weibBeta.toFixed(2)}$ and $\eta = ${knobs.weibEta.toFixed(1)}$ flights. At $t = \eta$, $h = ${h.toFixed(3)}$ /flight. Regime ${hazardRegime(knobs.weibBeta)}. Dashed baseline is the memoryless $\beta = 1$ rate $1/\eta$.`;
  }
  if (id === "weibSurvival") {
    const b10 = weibB10(knobs.weibBeta, knobs.weibEta);
    const counts = fleetCounts(0, knobs.weibBeta, knobs.weibEta);
    return String.raw`Survival curve and B10 life. $R(t) = 100\exp(-(t/\eta)^\beta)$ with $\beta = ${knobs.weibBeta.toFixed(2)}$ and $\eta = ${knobs.weibEta.toFixed(1)}$ flights. $B10 = ${b10.toFixed(2)}$ flights, the time when 90% still survive. The 20-unit rack starts with ${counts.surviving} healthy.`;
  }
  if (id === "weibCensor") {
    const fit = censorEstimates(knobs.censorAt);
    return String.raw`Right-censored fleets. Twenty lives from Weibull $\eta = 22$, $\beta = 2$. Cutoff ${knobs.censorAt.toFixed(1)} flights, failed ${fit.failed}/20. Closed-form MLE $\hat\eta = ${fit.etaMle.toFixed(2)}$ flights. Failed-only mean ${fit.naiveMean.toFixed(2)} flights. True $\eta = 22$.`;
  }
  if (id === "sysSeries") {
    const n = Math.round(knobs.chainLen);
    const chain = 100 * seriesRel(knobs.partRel, n);
    return String.raw`Series chains. $R = p^n$ with part $p = ${knobs.partRel.toFixed(3)}$ and $n = ${n}$. Chain $R = ${chain.toFixed(2)}\%$. Drop from one part is ${((knobs.partRel - seriesRel(knobs.partRel, n)) * 100).toFixed(2)} percentage points. Dashed line is the single-part reliability.`;
  }
  if (id === "sysParallel") {
    const m = Math.round(knobs.redCount);
    const ideal = 100 * parallelIdeal(m);
    const withCcf = 100 * parallelCcf(m, knobs.ccfBeta);
    return String.raw`Parallel redundancy. Lane $p = 0.90$, branches $m = ${m}$, common-cause $\beta = ${knobs.ccfBeta.toFixed(2)}$. Ideal $R = ${ideal.toFixed(2)}\%$. With CCF $R = ${withCcf.toFixed(2)}\%$. Penalty ${(ideal - withCcf).toFixed(2)} percentage points.`;
  }
  if (id === "sysKofN") {
    const k = Math.round(knobs.kReq);
    const mission = 100 * kOfNRel(k, KOFN_N, knobs.engRel);
    const all = 100 * Math.pow(knobs.engRel, KOFN_N);
    return String.raw`Engine-out $k$-of-$n$. Octaweb $n = 9$, require $k = ${k}$, engine $p = ${knobs.engRel.toFixed(3)}$. Mission $R = ${mission.toFixed(2)}\%$. All 9 required $R = ${all.toFixed(2)}\%$. Engines out allowed: ${KOFN_N - k}.`;
  }
  if (id === "diagRes") {
    return String.raw`Innovation residuals. Noise $0.14\sin(17.3 t) + 0.08\sin(41.7 t)$. At $t \ge 4$ s a thrust-drop step of $16 \times ${knobs.diagDrop.toFixed(2)}$ enters the residual. Gate ${knobs.diagGate.toFixed(2)} m/s². Alarm when $|\mathrm{residual}|$ exceeds the gate.`;
  }
  if (id === "diagRoc") {
    const fit = rocMetrics(knobs.rocSep, knobs.rocTau);
    return String.raw`False alarms versus missed faults. Separation ${knobs.rocSep.toFixed(2)} $\sigma$, gate $\tau = ${knobs.rocTau.toFixed(2)}$ $\sigma$. Detection TPR ${fit.tpr.toFixed(2)}\%. False alarm FPR ${fit.fpr.toFixed(2)}\%. Miss FNR ${fit.fnr.toFixed(2)}\%.`;
  }
  const info = delayInfo(knobs);
  return String.raw`Persistence windows. Gate ${knobs.diagGate.toFixed(2)}, persist $N = ${info.persistN}$ samples at $0.1$ s. A $2.8$ glitch occupies $t \in [2.0, 2.2)$. A $3.2$ fault starts at $5.0$ s. Glitch trip ${info.glitchTrip ? "yes" : "filtered"}. Delay ${info.delayS.toFixed(1)} s.`;
}
