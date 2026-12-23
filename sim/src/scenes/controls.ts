import {
  LOOP_HIDDEN_LAMBDA,
  LOOP_HOVER_KD,
  LOOP_HOVER_KP,
  LOOP_M,
  LOOP_SAMPLE_DELAY_MARK,
  LOOP_T0,
} from "../loopPlant";
import { turnBrief, turnRows } from "../turnPlant";
import {
  ascentTw,
  ascentWeight,
  noseBreakEvenDeg,
  noseClimbAccel,
  noseSideAccel,
  vehicleBrief,
} from "../vehiclePlant";
import {
  costGains,
  descentBrief,
  descentRows,
  gustoInfo,
  missOutcome,
  MISS_HARD_CEILING,
  scvxPassInfo,
  TOUCH_SPEED,
} from "../descentPlant";
import { eqBurnout, lossScore, nozzleFlow, propAt, propBrief, stageScore } from "../propellantPlant";
import { freqBode, freqBrief, freqSampleAt, type FreqId } from "../frequencyPlant";
import {
  envInfo,
  interferencePf,
  maxQInfo,
  minerInfo,
  qAlphaInfo,
  reliabilityAt,
  reliabilityBrief,
  snLifeFlights,
  type ReliabilityId,
} from "../reliabilityPlant";
import {
  censorEstimates,
  delayCountAt,
  delayInfo,
  hazardRegime,
  kOfNRel,
  parallelCcf,
  parallelIdeal,
  reliability2At,
  reliability2Brief,
  rocMetrics,
  seriesRel,
  weibB10,
  type Reliability2Id,
} from "../reliabilityPlant2";
import {
  ASK_AT,
  BURN,
  DRY,
  FUEL,
  LIMIT,
  LIMITS,
  SPRING_K,
  SPRING_M,
  type Column,
  type KnobControl,
  type KnobKey,
  type Knobs,
  type ReadoutLine,
  type SceneId,
} from "./types";
import {
  COLUMNS,
  chartColumns,
  columnName,
  isDescentScene,
  isFrequencyScene,
  isLoopScene,
  isPropellantScene,
  isReliability2Scene,
  isReliabilityScene,
  isStaticChart,
  isTurnScene,
  isVehicleScene,
  sceneById,
} from "./catalog";
import {
  engineStepAt,
  eulerHold,
  rowAt,
  rowsFor,
  springEnergy,
  springHeight,
  springRate,
} from "./sampling";

function formatReadout(value: number, column: Column): string {
  const unit = COLUMNS[column].unit;
  const suffix =
    unit === "deg"
      ? "°"
      : unit === "deg/s"
        ? "°/s"
        : unit === "Nm"
          ? " N·m"
          : unit === "unitless"
            ? ""
            : unit === "kPa·deg"
              ? " kPa·deg"
              : ` ${unit.replace("m/s2", "m/s²")}`;
  const digits = Math.abs(value) >= 100 ? 0 : Math.abs(value) >= 10 ? 1 : 2;
  return `${value.toFixed(digits)}${suffix}`;
}

function freqReadout(id: FreqId, t: number, knobs: Knobs): ReadoutLine[] {
  const here = freqSampleAt(id, t, knobs);
  const margins = freqBode(id, knobs).margins;
  const height =
    here.away > 0 ? "runs away" : here.height < 0.05 ? "on the pad" : `${here.height.toFixed(2)} m`;
  const phase = phaseText(margins.pm);
  const lines: ReadoutLine[] = [
    { name: "Time", text: `${t.toFixed(2)} s` },
    { name: "Height", text: height, column: "height" },
    { name: "Phase margin", text: phase },
  ];
  if (id === "freqDelay") {
    lines.push({
      name: "Phase lag",
      text: `delay ${margins.delayDeg.toFixed(0)}° · hold ${margins.holdDeg.toFixed(0)}°`,
    });
  } else if (id === "freqNotch") {
    lines.push({ name: "Peak", text: margins.covered ? "gone" : `${margins.peakDb.toFixed(0)} dB` });
  } else {
    lines.push({ name: "Gain margin", text: `${margins.gmDb.toFixed(1)} dB` });
  }
  return lines;
}

function formatPf(pf: number): string {
  const pct = pf * 100;
  if (pct < 0.01) return `${pct.toFixed(3)}%`;
  return `${pct.toFixed(2)}%`;
}

function reliabilityReadout(id: ReliabilityId, t: number, knobs: Knobs): ReadoutLine[] {
  const here = reliabilityAt(id, t, knobs);
  if (id === "loadMaxQ") {
    const info = maxQInfo(knobs);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Peak q", text: `${info.peakQ.toFixed(1)} kPa`, column: "qKpa" },
      { name: "Altitude", text: `${(here.height / 1000).toFixed(1)} km`, column: "height" },
      { name: "Speed", text: `${here.rate.toFixed(0)} m/s`, column: "rate" },
      { name: "q", text: `${here.qKpa.toFixed(1)} kPa`, column: "qKpa" },
    ];
  }
  if (id === "loadQAlpha") {
    const info = qAlphaInfo(knobs);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Peak q·α", text: `${info.peakQa.toFixed(1)} kPa·deg`, column: "qAlpha" },
      { name: "Attack", text: `${here.attack.toFixed(1)}°`, column: "attack" },
      { name: "q", text: `${here.qKpa.toFixed(1)} kPa`, column: "qKpa" },
    ];
  }
  if (id === "loadEnv") {
    const info = envInfo(knobs);
    const heat = here.heatFrac > 1 ? `${here.heatFrac.toFixed(2)} (exceed)` : here.heatFrac.toFixed(2);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Heat frac", text: heat, column: "heatFrac" },
      { name: "Peak g", text: `${info.peakG.toFixed(2)} g`, column: "gAxial" },
      { name: "Speed", text: `${here.rate.toFixed(0)} m/s`, column: "rate" },
    ];
  }
  if (id === "fatSN") {
    const life = snLifeFlights(knobs.relStress, knobs.snSlope);
    const ratio = Math.pow(knobs.relStress / 140, knobs.snSlope);
    return [
      { name: "Time", text: `${t.toFixed(1)}` },
      { name: "Flights", text: `${t.toFixed(1)}` },
      { name: "Life N", text: `${life.toFixed(0)} flights` },
      { name: "Used", text: `${here.damage.toFixed(1)}%`, column: "damage" },
      { name: "Ratio", text: `${ratio.toFixed(2)}×` },
    ];
  }
  if (id === "fatMiner") {
    const info = minerInfo(knobs);
    const status = here.damage >= 1 ? "Failed" : "OK";
    return [
      { name: "Time", text: `${t.toFixed(1)}` },
      { name: "Flights", text: `${t.toFixed(1)}` },
      { name: "Damage D", text: here.damage.toFixed(3), column: "damage" },
      { name: "Hard eq.", text: `${info.hardEq.toFixed(2)}` },
      { name: "Status", text: status },
    ];
  }
  const fit = interferencePf(knobs.relFS, knobs.relScatter);
  return [
    { name: "Time", text: `${t.toFixed(0)} MPa` },
    { name: "FS", text: knobs.relFS.toFixed(2) },
    { name: "Margin Z", text: `${fit.z.toFixed(2)} σ` },
    { name: "P(fail)", text: formatPf(fit.pf) },
    { name: "Load SD", text: `${knobs.relScatter.toFixed(0)} MPa` },
  ];
}

function reliability2Readout(id: Reliability2Id, t: number, knobs: Knobs): ReadoutLine[] {
  if (id === "weibHazard") {
    const here = reliability2At(id, Math.max(t, 0.5), knobs);
    return [
      { name: "Time", text: `${t.toFixed(1)}` },
      { name: "Flights", text: `${t.toFixed(1)}` },
      { name: "Shape β", text: knobs.weibBeta.toFixed(2) },
      { name: "Scale η", text: `${knobs.weibEta.toFixed(1)}` },
      { name: "h(t)", text: `${here.hazard.toFixed(3)} 1/flight`, column: "hazard" },
      { name: "Regime", text: hazardRegime(knobs.weibBeta) },
    ];
  }
  if (id === "weibSurvival") {
    const here = reliability2At(id, t, knobs);
    const b10 = weibB10(knobs.weibBeta, knobs.weibEta);
    return [
      { name: "Time", text: `${t.toFixed(1)}` },
      { name: "Flights", text: `${t.toFixed(1)}` },
      { name: "Survive R", text: `${here.survival.toFixed(1)}%`, column: "survival" },
      { name: "Failed F", text: `${here.failure.toFixed(1)}%`, column: "failure" },
      { name: "B10", text: `${b10.toFixed(2)} flights` },
    ];
  }
  if (id === "weibCensor") {
    const fit = censorEstimates(knobs.censorAt);
    return [
      { name: "Time", text: `${knobs.censorAt.toFixed(1)}` },
      { name: "Cutoff", text: `${knobs.censorAt.toFixed(1)}` },
      { name: "Failed", text: `${fit.failed}/20` },
      { name: "MLE η̂", text: `${fit.etaMle.toFixed(2)}`, column: "etaEst" },
      { name: "Naive mean", text: `${fit.naiveMean.toFixed(2)}`, column: "naiveEst" },
      { name: "True η", text: "22" },
    ];
  }
  if (id === "sysSeries") {
    const n = Math.round(knobs.chainLen);
    const chain = 100 * seriesRel(knobs.partRel, n);
    const drop = (knobs.partRel - seriesRel(knobs.partRel, n)) * 100;
    return [
      { name: "Time", text: `${n}` },
      { name: "Parts n", text: `${n}` },
      { name: "Part p", text: knobs.partRel.toFixed(3) },
      { name: "Chain R", text: `${chain.toFixed(2)}%`, column: "sysRel" },
      { name: "Drop", text: `${drop.toFixed(2)}%` },
    ];
  }
  if (id === "sysParallel") {
    const m = Math.round(knobs.redCount);
    const ideal = 100 * parallelIdeal(m);
    const withCcf = 100 * parallelCcf(m, knobs.ccfBeta);
    return [
      { name: "Time", text: `${m}` },
      { name: "Branches", text: `${m}` },
      { name: "Ideal R", text: `${ideal.toFixed(2)}%`, column: "reference" },
      { name: "With CCF", text: `${withCcf.toFixed(2)}%`, column: "sysRel" },
      { name: "CCF penalty", text: `${(ideal - withCcf).toFixed(2)}%` },
    ];
  }
  if (id === "sysKofN") {
    const k = Math.round(knobs.kReq);
    const mission = 100 * kOfNRel(k, 9, knobs.engRel);
    const all = 100 * Math.pow(knobs.engRel, 9);
    return [
      { name: "Time", text: knobs.engRel.toFixed(3) },
      { name: "Engines out", text: `${9 - k}` },
      { name: "Mission R", text: `${mission.toFixed(2)}%`, column: "sysRel" },
      { name: "All 9 req.", text: `${all.toFixed(2)}%`, column: "reference" },
      { name: "Engine p", text: knobs.engRel.toFixed(3) },
    ];
  }
  if (id === "diagRes") {
    const here = reliability2At(id, t, knobs);
    const alarm = here.resMag > knobs.diagGate ? "Tripped" : "Nominal";
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "|Residual|", text: `${here.resMag.toFixed(2)} m/s²`, column: "resMag" },
      { name: "Gate", text: `${knobs.diagGate.toFixed(2)} m/s²`, column: "reference" },
      { name: "Alarm", text: alarm },
    ];
  }
  if (id === "diagRoc") {
    const fit = rocMetrics(knobs.rocSep, knobs.rocTau);
    return [
      { name: "Time", text: knobs.rocTau.toFixed(2) },
      { name: "Gate τ", text: `${knobs.rocTau.toFixed(2)} σ` },
      { name: "Detect (TPR)", text: `${fit.tpr.toFixed(2)}%`, column: "tpr" },
      { name: "False (FPR)", text: `${fit.fpr.toFixed(2)}%`, column: "fpr" },
      { name: "Miss (FNR)", text: `${fit.fnr.toFixed(2)}%` },
    ];
  }
  const now = delayCountAt(t, knobs);
  const info = delayInfo(knobs);
  const persistN = Math.round(knobs.persistN);
  return [
    { name: "Time", text: `${t.toFixed(2)} s` },
    { name: "Count", text: `${now.count} / ${persistN}`, column: "persistCnt" },
    { name: "Glitch trip", text: info.glitchTrip ? "Yes" : "Filtered" },
    { name: "Delay", text: `${info.delayS.toFixed(1)} s` },
  ];
}

export function readout(id: SceneId, t: number, knobs: Knobs): ReadoutLine[] {
  if (isFrequencyScene(id)) return freqReadout(id, t, knobs);
  if (isReliabilityScene(id)) return reliabilityReadout(id, t, knobs);
  if (isReliability2Scene(id)) return reliability2Readout(id, t, knobs);
  if (id === "state") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${springHeight(t, knobs.x0, knobs.v0).toFixed(2)} m`, column: "height" },
      { name: "Rate", text: `${springRate(t, knobs.x0, knobs.v0).toFixed(2)} m/s`, column: "rate" },
    ];
  }
  if (id === "step") {
    const held = eulerHold(t, knobs.dt, knobs.method);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Step", text: `${held.height.toFixed(2)} m`, column: "stepped" },
      { name: "True", text: `${springHeight(t).toFixed(2)} m`, column: "truth" },
      { name: "Energy", text: `${springEnergy(held.height, held.rate).toFixed(2)} J` },
    ];
  }
  const row = rowAt(rowsFor(id, knobs), t);
  if (id === "mass") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
    ];
  }
  if (id === "desLoss") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
      { name: "Thrust", text: `${row.thrust.toFixed(0)} N`, column: "thrust" },
      { name: "Command", text: `${row.command.toFixed(0)} N`, column: "command" },
    ];
  }
  if (id === "vehAscent") {
    const tw = ascentTw(knobs.lift);
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
      { name: "T/W", text: tw.toFixed(2) },
    ];
  }
  if (id === "vehNose") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Downrange", text: `${row.downrange.toFixed(1)} m`, column: "downrange" },
      { name: "a_y", text: `${noseClimbAccel(knobs.lean).toFixed(2)} m/s²` },
    ];
  }
  if (id === "vehWind") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Attack", text: `${row.attack.toFixed(1)}°`, column: "attack" },
      { name: "Downrange", text: `${row.downrange.toFixed(1)} m`, column: "downrange" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
    ];
  }
  if (id === "desMiss") {
    const outcome = missOutcome(knobs);
    const status =
      outcome.status === "infeasible" ? "INFEASIBLE" : outcome.status === "soft" ? "soft" : "miss";
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
      { name: "Status", text: `${status} · |v|≤${TOUCH_SPEED}` },
    ];
  }
  if (id === "propEq") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Speed", text: `${row.rate.toFixed(0)} m/s`, column: "rate" },
      { name: "Accel", text: `${row.accel.toFixed(0)} m/s²`, column: "accel" },
      { name: "Mass", text: `${row.mass.toFixed(0)} kg`, column: "mass" },
    ];
  }
  if (id === "propNozzle") {
    const flow = nozzleFlow(knobs.expand);
    const separated = row.isp > 0 && propAt(id, t, knobs).separated > 0;
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Altitude", text: `${(row.height / 1000).toFixed(1)} km`, column: "height" },
      { name: "Isp", text: `${row.isp.toFixed(0)} s`, column: "isp" },
      { name: "Pressure", text: `${(row.push / 1000).toFixed(1)} kN`, column: "push" },
      { name: "Bell", text: separated ? "separates" : `match ${flow.matchKm.toFixed(1)} km` },
    ];
  }
  if (id === "propStage") {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Staged", text: `${row.rate.toFixed(0)} m/s`, column: "rate" },
      { name: "One stage", text: `${row.ideal.toFixed(0)} m/s`, column: "ideal" },
    ];
  }
  if (id === "propLoss") {
    const here = propAt(id, t, knobs);
    const held = here.thrust > 0 && here.thrust <= here.mass * 9.81 + 1 && here.height < 1;
    return [
      { name: "Time", text: `${t.toFixed(0)} s` },
      { name: "Speed", text: `${here.rate.toFixed(0)} m/s`, column: "rate" },
      { name: "Ideal", text: `${here.ideal.toFixed(0)} m/s`, column: "ideal" },
      { name: "Height", text: held ? "on the pad" : `${(here.height / 1000).toFixed(1)} km`, column: "height" },
    ];
  }
  if (isTurnScene(id) || isVehicleScene(id) || isDescentScene(id)) {
    const live = sceneById(id).live;
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: columnName(live[0]), text: formatReadout(row[live[0]], live[0]), column: live[0] },
      { name: columnName(live[1]), text: formatReadout(row[live[1]], live[1]), column: live[1] },
    ];
  }
  if (isLoopScene(id)) {
    return [
      { name: "Time", text: `${t.toFixed(2)} s` },
      { name: "Height", text: `${row.height.toFixed(2)} m`, column: "height" },
      { name: "Rate", text: `${row.rate.toFixed(2)} m/s`, column: "rate" },
    ];
  }
  return [
    { name: "Time", text: `${t.toFixed(2)} s` },
    { name: "Height", text: `${row.height.toFixed(1)} m`, column: "height" },
    { name: "Rate", text: `${row.rate.toFixed(1)} m/s`, column: "rate" },
    { name: "Actual", text: `${row.actual.toFixed(0)} N`, column: "actual" },
  ];
}

function knob(
  key: KnobKey,
  label: string,
  value: number,
  min: number,
  max: number,
  step: number,
  show: string,
  aside?: string,
): KnobControl {
  return { key, label, value, min, max, step, show, aside };
}

export function knobsOf(id: SceneId, knobs: Knobs): KnobControl[] {
  if (id === "state") {
    return [
      knob("x0", "x0", knobs.x0, LIMITS.x0.min, LIMITS.x0.max, 0.05, `${knobs.x0.toFixed(2)} m`, "height at t=0"),
      knob("v0", "v0", knobs.v0, LIMITS.v0.min, LIMITS.v0.max, 0.05, `${knobs.v0.toFixed(2)} m/s`, "rate at t=0"),
    ];
  }
  if (id === "step") {
    const semi = knobs.method >= 0.5;
    return [
      knob("dt", "Step", knobs.dt, LIMITS.dt.min, LIMITS.dt.max, 0.05, `${knobs.dt.toFixed(2)} s`),
      knob("method", "Method", knobs.method, LIMITS.method.min, LIMITS.method.max, 1, semi ? "semi" : "Euler", semi ? "rate then height" : "explicit Euler"),
    ];
  }
  if (id === "mass") {
    return [knob("thrust", "Thrust", knobs.thrust, LIMITS.thrust.min, LIMITS.thrust.max, 1, `${knobs.thrust.toFixed(0)} N`)];
  }
  if (id === "engine") {
    const leading = knobs.lead >= 0.5;
    return [
      knob("ask", "Command", knobs.ask, LIMITS.ask.min, LIMITS.ask.max, 1, `${knobs.ask.toFixed(0)} N`, "ceiling 50 N"),
      knob("tau", "Lag", knobs.tau, LIMITS.tau.min, LIMITS.tau.max, 0.01, `${knobs.tau.toFixed(2)} s`),
      knob(
        "lead",
        "Lead",
        knobs.lead,
        LIMITS.lead.min,
        LIMITS.lead.max,
        1,
        leading ? "on" : "off",
        leading ? `ask at ${engineStepAt(knobs.tau, 1).toFixed(2)} s (need ${ASK_AT.toFixed(1)} s)` : `ask at need ${ASK_AT.toFixed(1)} s`,
      ),
    ];
  }
  if (id === "loopOpen") {
    return [knob("extraThrust", "Extra", knobs.extraThrust, LIMITS.extraThrust.min, LIMITS.extraThrust.max, 1, `${knobs.extraThrust.toFixed(0)} N`)];
  }
  if (id === "loopError") {
    return [
      knob("kp", "Kp", knobs.kp, LIMITS.kp.min, LIMITS.kp.max, 1, knobs.kp.toFixed(0), "proportional"),
      knob("ki", "Ki", knobs.ki, LIMITS.ki.min, LIMITS.ki.max, 1, knobs.ki.toFixed(0), "integral"),
      knob("kd", "Kd", knobs.kd, LIMITS.kd.min, LIMITS.kd.max, 1, knobs.kd.toFixed(0), "derivative"),
    ];
  }
  if (id === "loopEquil") {
    return [knob("perturb", "Offset", knobs.perturb, LIMITS.perturb.min, LIMITS.perturb.max, 0.02, `${knobs.perturb.toFixed(2)} m`)];
  }
  if (id === "loopHover") {
    const mu2 = knobs.unstable * knobs.unstable;
    const margin = LOOP_HOVER_KP / LOOP_M - mu2;
    return [
      knob(
        "unstable",
        "μ",
        knobs.unstable,
        LIMITS.unstable.min,
        LIMITS.unstable.max,
        0.1,
        `${knobs.unstable.toFixed(1)} /s`,
        `open-loop growth · μ² ${mu2.toFixed(2)} · Kp/m ${((LOOP_HOVER_KP / LOOP_M).toFixed(2))} · margin ${margin.toFixed(2)}`,
      ),
    ];
  }
  if (id === "loopMode") {
    return [knob("coupling", "Coupling", knobs.coupling, LIMITS.coupling.min, LIMITS.coupling.max, 0.02, `${knobs.coupling.toFixed(2)}`)];
  }
  if (id === "loopSample") {
    return [
      knob("dt", "Sample", knobs.dt, LIMITS.dt.min, LIMITS.dt.max, 0.01, `${knobs.dt.toFixed(2)} s`),
      knob(
        "tau",
        "Delay",
        knobs.tau,
        LIMITS.tau.min,
        LIMITS.tau.max,
        0.01,
        `${knobs.tau.toFixed(2)} s`,
        `mark ~${LOOP_SAMPLE_DELAY_MARK.toFixed(2)} s`,
      ),
    ];
  }
  if (id === "turnFrames") return [knob("yaw", "Yaw", knobs.yaw, LIMITS.yaw.min, LIMITS.yaw.max, 1, `${knobs.yaw.toFixed(0)}°`)];
  if (id === "turnLock") return [knob("pitch", "Pitch", knobs.pitch, LIMITS.pitch.min, LIMITS.pitch.max, 1, `${knobs.pitch.toFixed(0)}°`)];
  if (id === "turnQuat") return [knob("tumble", "Pitch", knobs.tumble, LIMITS.tumble.min, LIMITS.tumble.max, 1, `${knobs.tumble.toFixed(0)}°`)];
  if (id === "turnSpin") return [knob("rate", "Spin", knobs.rate, LIMITS.rate.min, LIMITS.rate.max, 1, `${knobs.rate.toFixed(0)}°/s`)];
  if (id === "turnInertia") return [knob("inertia", "Inertia", knobs.inertia, LIMITS.inertia.min, LIMITS.inertia.max, 0.1, `${knobs.inertia.toFixed(1)} kg·m²`)];
  if (id === "turnGimbal") {
    const rows = turnRows("turnGimbal", knobs);
    const end = rows[rows.length - 1];
    const hit = Math.abs(end.pitch) >= 14.9 || Math.abs(end.angle) >= 14.9;
    const aside = `δ₁ ${end.pitch.toFixed(1)}° · δ₂ ${end.angle.toFixed(1)}°${hit ? " · limit" : ""}`;
    return [
      knob("gimbal", "Side Fy", knobs.gimbal, LIMITS.gimbal.min, LIMITS.gimbal.max, 1, `${knobs.gimbal.toFixed(0)} N`, aside),
      knob("twist", "Moment M", knobs.twist, LIMITS.twist.min, LIMITS.twist.max, 1, `${knobs.twist.toFixed(0)} N·m`, "±15° actuators"),
    ];
  }
  if (id === "turnAir") {
    return [
      knob(
        "margin",
        "Margin",
        knobs.margin,
        LIMITS.margin.min,
        LIMITS.margin.max,
        0.1,
        `${knobs.margin.toFixed(1)} cal`,
        knobs.margin < 0 ? "unstable" : "restoring",
      ),
    ];
  }
  if (id === "turnSlosh") return [knob("slosh", "Swing", knobs.slosh, LIMITS.slosh.min, LIMITS.slosh.max, 1, `${knobs.slosh.toFixed(0)}°`)];
  if (id === "vehAscent") {
    const weight = ascentWeight();
    const tw = ascentTw(knobs.lift);
    return [
      knob(
        "lift",
        "Thrust",
        knobs.lift,
        LIMITS.lift.min,
        LIMITS.lift.max,
        1,
        `${knobs.lift.toFixed(0)} N`,
        `T/W ${tw.toFixed(2)} · weight ${weight.toFixed(1)} N`,
      ),
    ];
  }
  if (id === "vehNose") {
    const ay = noseClimbAccel(knobs.lean);
    const breakEven = noseBreakEvenDeg();
    const aside =
      ay <= 0
        ? `a_y ${ay.toFixed(2)} · pad · θ* ${breakEven.toFixed(1)}°`
        : `a_y ${ay.toFixed(2)} · a_x ${noseSideAccel(knobs.lean).toFixed(2)} · θ* ${breakEven.toFixed(1)}°`;
    return [knob("lean", "Tilt", knobs.lean, LIMITS.lean.min, LIMITS.lean.max, 1, `${knobs.lean.toFixed(0)}°`, aside)];
  }
  if (id === "vehWind") {
    const side = 0.1 * knobs.wind;
    return [
      knob(
        "wind",
        "Wind",
        knobs.wind,
        LIMITS.wind.min,
        LIMITS.wind.max,
        1,
        `${knobs.wind.toFixed(0)} m/s`,
        `a_x ${side.toFixed(2)} m/s² · α→90° at liftoff`,
      ),
    ];
  }
  if (id === "vehEstimate") {
    return [
      knob("trust", "Gain", knobs.trust, LIMITS.trust.min, LIMITS.trust.max, 0.1, knobs.trust.toFixed(1), "fixed-gain filter"),
      knob("noise", "Noise", knobs.noise, LIMITS.noise.min, LIMITS.noise.max, 0.5, `${knobs.noise.toFixed(1)} m`, "sensor wave"),
    ];
  }
  if (id === "vehGuide") {
    return [knob("kick", "Target", knobs.kick, LIMITS.kick.min, LIMITS.kick.max, 5, `${knobs.kick.toFixed(0)} m`, "ground target x")];
  }
  if (id === "vehAuto") {
    const scheduled = knobs.schedule >= 0.5;
    return [
      knob("hold", "Gain", knobs.hold, LIMITS.hold.min, LIMITS.hold.max, 0.5, knobs.hold.toFixed(1), scheduled ? "base K₀" : "fixed K"),
      knob(
        "schedule",
        "Schedule",
        knobs.schedule,
        LIMITS.schedule.min,
        LIMITS.schedule.max,
        1,
        scheduled ? "K(m)" : "fixed",
        "0 fixed · 1 K∝m",
      ),
    ];
  }
  if (id === "desCost") {
    const gains = costGains(knobs.care, knobs.spend);
    return [
      knob(
        "care",
        "Weight q",
        knobs.care,
        LIMITS.care.min,
        LIMITS.care.max,
        0.05,
        knobs.care.toFixed(2),
        `kp ${gains.kp.toFixed(2)}  kd ${gains.kd.toFixed(2)}`,
      ),
      knob("spend", "Weight r", knobs.spend, LIMITS.spend.min, LIMITS.spend.max, 0.05, knobs.spend.toFixed(2), "thrust cost"),
    ];
  }
  if (id === "desPath") {
    return [
      knob(
        "cone",
        "Cone",
        knobs.cone,
        LIMITS.cone.min,
        LIMITS.cone.max,
        1,
        `${knobs.cone.toFixed(0)}°`,
        "T 6–55 N",
      ),
    ];
  }
  if (id === "desLoss") {
    return [
      knob(
        "floor",
        "Floor",
        knobs.floor,
        LIMITS.floor.min,
        LIMITS.floor.max,
        1,
        `${knobs.floor.toFixed(0)} N`,
        `σ = |T| · ceiling ${55} N`,
      ),
    ];
  }
  if (id === "desScvx") {
    const infos = scvxPassInfo();
    const index = Math.min(infos.length, Math.max(1, Math.round(knobs.pass))) - 1;
    const info = infos[index];
    const aside = info
      ? `err ${info.error.toFixed(2)} m · Δ ${info.radius.toFixed(1)} N · ${info.accepted ? "accept" : "reject"}`
      : undefined;
    return [knob("pass", "Pass", knobs.pass, LIMITS.pass.min, LIMITS.pass.max, 1, `${Math.round(knobs.pass)}`, aside)];
  }
  if (id === "desGusto") {
    // Force the GuSTO iterate so the aside matches the knob.
    descentRows("desGusto", knobs);
    const info = gustoInfo();
    const aside = info
      ? `err ${info.error.toFixed(2)} m · Δ ${info.radius.toFixed(1)} N · ${info.accepts}↑ ${info.rejects}↓`
      : undefined;
    return [knob("region", "Trust", knobs.region, LIMITS.region.min, LIMITS.region.max, 0.5, `${knobs.region.toFixed(1)} N`, aside)];
  }
  if (id === "desReplan") {
    const rows = descentRows("desReplan", knobs);
    const end = rows[rows.length - 1];
    const missed = Math.abs(end.downrange) > 1.2 || (end.height < 0.5 && Math.abs(end.rate) > 0.8);
    const aside = missed
      ? `miss · |x| ${Math.abs(end.downrange).toFixed(1)} m · T≤40 N · cone 12°`
      : `ok · T≤40 N · cone 12°`;
    return [knob("gust", "Gust", knobs.gust, LIMITS.gust.min, LIMITS.gust.max, 0.5, `${knobs.gust.toFixed(1)} m/s`, aside)];
  }
  if (id === "desMiss") {
    const hard = knobs.cause >= 0.5;
    const outcome = missOutcome(knobs);
    const status =
      outcome.status === "infeasible" ? "INFEASIBLE" : outcome.status === "soft" ? "soft" : "miss";
    return [
      knob(
        "cause",
        "Cause",
        knobs.cause,
        LIMITS.cause.min,
        LIMITS.cause.max,
        1,
        hard ? "ceiling" : "fuel",
        hard ? `T≤${MISS_HARD_CEILING} N · ${status}` : `${status} · |v|≤${TOUCH_SPEED} m/s`,
      ),
      ...(hard
        ? []
        : [knob("fuel", "Fuel", knobs.fuel, LIMITS.fuel.min, LIMITS.fuel.max, 0.05, `${knobs.fuel.toFixed(2)} kg`)]),
    ];
  }
  if (id === "propEq") {
    const end = eqBurnout(knobs);
    return [
      knob(
        "ratio",
        "Ratio",
        knobs.ratio,
        LIMITS.ratio.min,
        LIMITS.ratio.max,
        0.1,
        knobs.ratio.toFixed(2),
        `mf ${end.mf.toFixed(0)} kg · Δv ${end.speed.toFixed(0)} m/s`,
      ),
      knob(
        "isp",
        "Isp",
        knobs.isp,
        LIMITS.isp.min,
        LIMITS.isp.max,
        5,
        `${knobs.isp.toFixed(0)} s`,
        `ve ${end.ve.toFixed(0)} m/s`,
      ),
    ];
  }
  if (id === "propNozzle") {
    const flow = nozzleFlow(knobs.expand);
    const where = flow.separatesAtSea
      ? `separates at the pad · sea ${flow.seaIsp.toFixed(0)} s`
        : flow.matchKm <= 0
          ? `exit above the air · vac ${flow.vacIsp.toFixed(0)} s`
          : `sea ${flow.seaIsp.toFixed(0)} s · vac ${flow.vacIsp.toFixed(0)} s · ${flow.matchKm.toFixed(1)} km`;
    return [
      knob("expand", "Expand", knobs.expand, LIMITS.expand.min, LIMITS.expand.max, 1, `ε ${knobs.expand.toFixed(0)}`, where),
    ];
  }
  if (id === "propStage") {
    const score = stageScore(knobs);
    const splitAside = score.flat
      ? `every split · ${score.staged.toFixed(0)} m/s`
      : `staged ${score.staged.toFixed(0)} · one ${score.single.toFixed(0)} · best ${score.best.toFixed(2)}`;
    return [
      knob("split", "Split", knobs.split, LIMITS.split.min, LIMITS.split.max, 0.01, knobs.split.toFixed(2), splitAside),
      knob(
        "structure",
        "Structure",
        knobs.structure,
        LIMITS.structure.min,
        LIMITS.structure.max,
        0.01,
        knobs.structure.toFixed(2),
        "kg dry per kg propellant",
      ),
    ];
  }
  if (id === "propLoss") {
    const score = lossScore(knobs);
    const aside = score.onPad
      ? `on the pad through 240 s · liftoff ${score.liftoff.toFixed(0)} s`
      : `burnout ${score.speed.toFixed(0)} m/s · loss ${score.loss.toFixed(0)} m/s · ${score.burnout.toFixed(0)} s`;
    return [
      knob(
        "throttle",
        "Throttle",
        knobs.throttle,
        LIMITS.throttle.min,
        LIMITS.throttle.max,
        0.05,
        `${(knobs.throttle * 100).toFixed(0)}%`,
        aside,
      ),
    ];
  }
  if (isFrequencyScene(id)) return freqKnobs(id, knobs);
  if (isReliabilityScene(id)) return reliabilityKnobs(id, knobs);
  if (isReliability2Scene(id)) return reliability2Knobs(id, knobs);
  return [];
}

function reliability2Knobs(id: Reliability2Id, knobs: Knobs): KnobControl[] {
  if (id === "weibHazard" || id === "weibSurvival") {
    const b10 = weibB10(knobs.weibBeta, knobs.weibEta);
    return [
      knob("weibBeta", "Shape β", knobs.weibBeta, LIMITS.weibBeta.min, LIMITS.weibBeta.max, 0.05, knobs.weibBeta.toFixed(2), hazardRegime(knobs.weibBeta)),
      knob("weibEta", "Scale η", knobs.weibEta, LIMITS.weibEta.min, LIMITS.weibEta.max, 0.5, `${knobs.weibEta.toFixed(1)}`, `B10 ${b10.toFixed(2)}`),
    ];
  }
  if (id === "weibCensor") {
    const fit = censorEstimates(knobs.censorAt);
    return [
      knob("censorAt", "Cutoff", knobs.censorAt, LIMITS.censorAt.min, LIMITS.censorAt.max, 0.5, `${knobs.censorAt.toFixed(1)}`, `failed ${fit.failed}/20`),
    ];
  }
  if (id === "sysSeries") {
    const n = Math.round(knobs.chainLen);
    const chain = 100 * seriesRel(knobs.partRel, n);
    return [
      knob("partRel", "Part p", knobs.partRel, LIMITS.partRel.min, LIMITS.partRel.max, 0.005, knobs.partRel.toFixed(3), `chain ${chain.toFixed(1)}%`),
      knob("chainLen", "Parts n", knobs.chainLen, LIMITS.chainLen.min, LIMITS.chainLen.max, 1, `${n}`, `R ${chain.toFixed(1)}%`),
    ];
  }
  if (id === "sysParallel") {
    const m = Math.round(knobs.redCount);
    const ideal = 100 * parallelIdeal(m);
    const withCcf = 100 * parallelCcf(m, knobs.ccfBeta);
    return [
      knob("redCount", "Branches", knobs.redCount, LIMITS.redCount.min, LIMITS.redCount.max, 1, `${m}`, `R ${withCcf.toFixed(1)}%`),
      knob("ccfBeta", "CCF β", knobs.ccfBeta, LIMITS.ccfBeta.min, LIMITS.ccfBeta.max, 0.01, knobs.ccfBeta.toFixed(2), `penalty ${(ideal - withCcf).toFixed(2)}%`),
    ];
  }
  if (id === "sysKofN") {
    const k = Math.round(knobs.kReq);
    const mission = 100 * kOfNRel(k, 9, knobs.engRel);
    return [
      knob("kReq", "Require k", knobs.kReq, LIMITS.kReq.min, LIMITS.kReq.max, 1, `${k}`, `${9 - k} out OK`),
      knob("engRel", "Engine p", knobs.engRel, LIMITS.engRel.min, LIMITS.engRel.max, 0.005, knobs.engRel.toFixed(3), `R ${mission.toFixed(1)}%`),
    ];
  }
  if (id === "diagRes") {
    return [
      knob("diagDrop", "Drop", knobs.diagDrop, LIMITS.diagDrop.min, LIMITS.diagDrop.max, 0.01, knobs.diagDrop.toFixed(2), `step ${(16 * knobs.diagDrop).toFixed(1)} m/s²`),
      knob("diagGate", "Gate", knobs.diagGate, LIMITS.diagGate.min, LIMITS.diagGate.max, 0.05, `${knobs.diagGate.toFixed(2)} m/s²`, "χ² gate"),
    ];
  }
  if (id === "diagRoc") {
    const fit = rocMetrics(knobs.rocSep, knobs.rocTau);
    return [
      knob("rocSep", "Separation", knobs.rocSep, LIMITS.rocSep.min, LIMITS.rocSep.max, 0.05, `${knobs.rocSep.toFixed(2)} σ`, `TPR ${fit.tpr.toFixed(1)}%`),
      knob("rocTau", "Gate τ", knobs.rocTau, LIMITS.rocTau.min, LIMITS.rocTau.max, 0.05, `${knobs.rocTau.toFixed(2)} σ`, `FPR ${fit.fpr.toFixed(1)}%`),
    ];
  }
  const persistN = Math.round(knobs.persistN);
  return [
    knob("persistN", "Persist N", knobs.persistN, LIMITS.persistN.min, LIMITS.persistN.max, 1, `${persistN}`, `${((persistN - 1) * 0.1).toFixed(1)} s delay`),
    knob("diagGate", "Gate", knobs.diagGate, 0.5, 3, 0.05, knobs.diagGate.toFixed(2), persistN <= 2 ? "glitch trips" : "glitch filtered"),
  ];
}

function reliabilityKnobs(id: ReliabilityId, knobs: Knobs): KnobControl[] {
  if (id === "loadMaxQ") {
    const info = maxQInfo(knobs);
    const bucket = knobs.qBucket >= 0.5;
    return [
      knob(
        "climbAcc",
        "Climb",
        knobs.climbAcc,
        LIMITS.climbAcc.min,
        LIMITS.climbAcc.max,
        0.5,
        `${knobs.climbAcc.toFixed(1)} m/s²`,
        `peak q ${info.peakQ.toFixed(1)} kPa`,
      ),
      knob(
        "qBucket",
        "Bucket",
        knobs.qBucket,
        LIMITS.qBucket.min,
        LIMITS.qBucket.max,
        1,
        bucket ? "on" : "off",
        bucket ? "0.62× from 25 s to 48 s" : "full climb",
      ),
    ];
  }
  if (id === "loadQAlpha") {
    const info = qAlphaInfo(knobs);
    const gust = knobs.relGust >= 0.5;
    return [
      knob(
        "relWind",
        "Wind",
        knobs.relWind,
        LIMITS.relWind.min,
        LIMITS.relWind.max,
        0.5,
        `${knobs.relWind.toFixed(1)} m/s`,
        `peak q·α ${info.peakQa.toFixed(1)}`,
      ),
      knob(
        "relGust",
        "Gust",
        knobs.relGust,
        LIMITS.relGust.min,
        LIMITS.relGust.max,
        1,
        gust ? "on" : "off",
        gust ? "+12 m/s at 40 s" : "steady",
      ),
    ];
  }
  if (id === "loadEnv") {
    const info = envInfo(knobs);
    return [
      knob(
        "entrySpeed",
        "Entry",
        knobs.entrySpeed,
        LIMITS.entrySpeed.min,
        LIMITS.entrySpeed.max,
        1,
        `${knobs.entrySpeed.toFixed(0)} m/s`,
        `peak ${info.peakG.toFixed(2)} g`,
      ),
      knob(
        "shieldCap",
        "Shield",
        knobs.shieldCap,
        LIMITS.shieldCap.min,
        LIMITS.shieldCap.max,
        0.05,
        knobs.shieldCap.toFixed(2),
        info.exceed ? "heat exceeds 1" : `heat ${info.heatFrac.toFixed(2)}`,
      ),
    ];
  }
  if (id === "fatSN") {
    const life = snLifeFlights(knobs.relStress, knobs.snSlope);
    return [
      knob(
        "relStress",
        "Stress",
        knobs.relStress,
        LIMITS.relStress.min,
        LIMITS.relStress.max,
        1,
        `${knobs.relStress.toFixed(0)} MPa`,
        `N ${life.toFixed(0)} flights`,
      ),
      knob(
        "snSlope",
        "Slope",
        knobs.snSlope,
        LIMITS.snSlope.min,
        LIMITS.snSlope.max,
        0.1,
        knobs.snSlope.toFixed(1),
        "Basquin b",
      ),
    ];
  }
  if (id === "fatMiner") {
    const info = minerInfo(knobs);
    return [
      knob(
        "hardCount",
        "Hard",
        knobs.hardCount,
        LIMITS.hardCount.min,
        LIMITS.hardCount.max,
        1,
        `${Math.round(knobs.hardCount)}`,
        `D ${info.damage.toFixed(3)}`,
      ),
      knob(
        "hardStress",
        "Hard S",
        knobs.hardStress,
        LIMITS.hardStress.min,
        LIMITS.hardStress.max,
        1,
        `${knobs.hardStress.toFixed(0)} MPa`,
        `${info.hardEq.toFixed(2)} nominal each`,
      ),
    ];
  }
  const fit = interferencePf(knobs.relFS, knobs.relScatter);
  return [
    knob(
      "relScatter",
      "Scatter",
      knobs.relScatter,
      LIMITS.relScatter.min,
      LIMITS.relScatter.max,
      0.5,
      `${knobs.relScatter.toFixed(1)} MPa`,
      `P(fail) ${formatPf(fit.pf)}`,
    ),
    knob(
      "relFS",
      "FS",
      knobs.relFS,
      LIMITS.relFS.min,
      LIMITS.relFS.max,
      0.05,
      knobs.relFS.toFixed(2),
      `Z ${fit.z.toFixed(2)}`,
    ),
  ];
}

function phaseText(pm: number | null): string {
  if (pm === null) return "no crossover";
  const rounded = Math.round(pm);
  if (rounded === 0) return "0°";
  return `${rounded}°`;
}

function spent(degrees: number): string {
  if (degrees < 0.5) return "0°";
  return `−${degrees.toFixed(0)}°`;
}

function freqKnobs(id: FreqId, knobs: Knobs): KnobControl[] {
  const margins = freqBode(id, knobs).margins;
  const phase = margins.pm === null ? "no crossover" : `PM ${phaseText(margins.pm)}`;
  const gainAside = `GM ${margins.gmDb.toFixed(1)} dB`;
  if (id === "freqMargin") {
    return [
      knob("gain", "Kp", knobs.gain, LIMITS.gain.min, LIMITS.gain.max, 0.1, knobs.gain.toFixed(1), gainAside),
      knob("damp", "Kd", knobs.damp, LIMITS.damp.min, LIMITS.damp.max, 0.1, knobs.damp.toFixed(1), phase),
      knob("lag", "Delay", knobs.lag, LIMITS.lag.min, LIMITS.lag.max, 0.01, `${knobs.lag.toFixed(2)} s`, spent(margins.delayDeg)),
    ];
  }
  if (id === "freqDelay") {
    return [
      knob("lag", "Delay", knobs.lag, LIMITS.lag.min, LIMITS.lag.max, 0.01, `${knobs.lag.toFixed(2)} s`, spent(margins.delayDeg)),
      knob(
        "sample",
        "Sample",
        knobs.sample,
        LIMITS.sample.min,
        LIMITS.sample.max,
        0.01,
        `${knobs.sample.toFixed(2)} s`,
        spent(margins.holdDeg),
      ),
    ];
  }
  const peak = margins.covered ? "peak gone" : `peak ${margins.peakDb.toFixed(0)} dB`;
  const tuned = Math.abs(knobs.bend - 8) < 0.35 ? "on the notch" : "off the notch";
  return [
    knob("bend", "Bend", knobs.bend, LIMITS.bend.min, LIMITS.bend.max, 0.1, `${knobs.bend.toFixed(1)} rad/s`, knobs.notch >= 0.5 ? tuned : peak),
    knob("notch", "Notch", knobs.notch, LIMITS.notch.min, LIMITS.notch.max, 1, knobs.notch >= 0.5 ? "on" : "off", peak),
  ];
}

function allowedList(id: SceneId): string {
  return chartColumns(id).join(", ");
}

export function chatBrief(id: SceneId, knobs: Knobs): string {
  const scene = sceneById(id);
  if (id === "state") {
    return String.raw`${scene.title}. Undamped spring, mass ${SPRING_M} kg, stiffness ${SPRING_K} N/m. Start height $x_0 = ${knobs.x0.toFixed(2)}\,\mathrm{m}$, start rate $v_0 = ${knobs.v0.toFixed(2)}\,\mathrm{m/s}$. Height is $x_0 \cos t + v_0 \sin t$. Rate is $-x_0 \sin t + v_0 \cos t$. Acceleration is $-x$. Drag sets $x_0$ (keeps the current rate as $v_0$ and resets time). The live chart is a phase loop of rate against height. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "step") {
    const method = knobs.method >= 0.5 ? "semi-implicit Euler (rate then height)" : "explicit Euler (both updates from the old state)";
    return String.raw`${scene.title}. True height is $\cos t$. Stepped height uses ${method} with $\Delta t = ${knobs.dt.toFixed(2)}\,\mathrm{s}$ on a unit spring ($m = k = 1$). Explicit Euler grows mechanical energy and the phase orbit spirals out; semi-implicit stays nearer the true ellipse. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "mass") {
    return `${scene.title}. Thrust input is ${knobs.thrust.toFixed(0)} N until t = ${BURN} s, then zero. Dry mass ${DRY} kg, fuel ${FUEL} kg. Height and rate integrate acceleration. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "engine") {
    const stepAt = engineStepAt(knobs.tau, knobs.lead);
    const leadNote =
      knobs.lead >= 0.5
        ? `Lead is on: command steps at ${stepAt.toFixed(2)} s (one $\\tau$ early) so actual thrust is farther along by the need mark at ${ASK_AT} s.`
        : `Lead is off: command steps at the need time ${ASK_AT} s.`;
    return String.raw`${scene.title}. Command steps to ${knobs.ask.toFixed(0)} N. ${leadNote} Lag $\tau = ${knobs.tau.toFixed(2)}\,\mathrm{s}$. Thrust is clamped to ${LIMIT} N on a 2.5 kg vehicle. Height and rate integrate actual thrust. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopOpen") {
    return `${scene.title}. Hover thrust is ${LOOP_T0.toFixed(1)} N on a ${LOOP_M} kg rocket. Extra thrust ${knobs.extraThrust.toFixed(0)} N after 1 s with no feedback. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopError") {
    return String.raw`${scene.title}. Target steps to 2 m at 2 s. Gains $K_p = ${knobs.kp}$, $K_i = ${knobs.ki}$, $K_d = ${knobs.kd}$ for the three single-mode runs. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopEquil") {
    return `${scene.title}. Start offset ${knobs.perturb.toFixed(2)} m with closed-loop hover law. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopHover") {
    const mu2 = knobs.unstable * knobs.unstable;
    return String.raw`${scene.title}. Open loop $\ddot{x} = \mu^2 x$ with $\mu = ${knobs.unstable.toFixed(1)}$ ($\mu^2 = ${mu2.toFixed(2)}$). Closed loop adds $(K_p e - K_d \dot{x})/m$ with $K_p = ${LOOP_HOVER_KP}$, $K_d = ${LOOP_HOVER_KD}$; needs $K_p/m > \mu^2$ (${(LOOP_HOVER_KP / LOOP_M).toFixed(2)} > ${mu2.toFixed(2)}). Pad clamp at height 0. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopMode") {
    return String.raw`${scene.title}. Hidden mode $\ddot{q} = \lambda^2 q$ with $\lambda = ${LOOP_HIDDEN_LAMBDA}$, coupling $\varepsilon = ${knobs.coupling.toFixed(2)}$ into height. Measured height can look calm while $q$ grows. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (id === "loopSample") {
    return String.raw`${scene.title}. Sample time $\Delta t = ${knobs.dt.toFixed(2)}\,\mathrm{s}$ and measurement delay $\tau = ${knobs.tau.toFixed(2)}\,\mathrm{s}$ versus continuous PID ($K_p = 12$, $K_i = 4$, $K_d = 15$). Delay near ${LOOP_SAMPLE_DELAY_MARK.toFixed(2)} s starts to pull discrete away from continuous. Allowed chart columns: ${allowedList(id)}.`;
  }
  if (isTurnScene(id)) return turnBrief(id, knobs);
  if (isVehicleScene(id)) return vehicleBrief(id, knobs);
  if (isDescentScene(id)) return `${descentBrief(id, knobs)} Allowed chart columns: ${allowedList(id)}.`;
  if (isPropellantScene(id)) return `${propBrief(id, knobs)} Allowed chart columns: ${allowedList(id)}.`;
  if (isFrequencyScene(id)) return `${freqBrief(id, knobs)} Allowed chart columns: ${allowedList(id)}. The live chart is a Bode plot, so a click on it does not set the time.`;
  if (isReliabilityScene(id)) {
    const clock =
      id === "fatMargin"
        ? " The live chart is load and strength against stress, so a click on it does not set a flight time."
        : id === "fatSN" || id === "fatMiner"
          ? " The horizontal axis is flights."
          : "";
    return `${reliabilityBrief(id, knobs)} Allowed chart columns: ${allowedList(id)}.${clock}`;
  }
  if (isReliability2Scene(id)) {
    const clock = isStaticChart(id)
      ? " The live chart is a full-domain curve, so a click on it does not set a flight time."
      : id === "weibHazard" || id === "weibSurvival"
        ? " The horizontal axis is flights."
        : "";
    return `${reliability2Brief(id, knobs)} Allowed chart columns: ${allowedList(id)}.${clock}`;
  }
  return `${scene.title}. Allowed chart columns: ${allowedList(id)}.`;
}
