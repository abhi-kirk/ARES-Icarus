import { reliabilityAt, interferencePf } from "../reliabilityPlant";
import {
  censorEstimates,
  delayCountAt,
  delayInfo,
  fleetCounts,
  hazardRegime,
  kOfNRel,
  parallelCcf,
  residualMag,
  rocMetrics,
  seriesRel,
  weibB10,
} from "../reliabilityPlant2";
import { loopRowAt, loopRowsFor } from "../loopPlant";
import { turnAt } from "../turnPlant";
import { descentAt, missOutcome } from "../descentPlant";
import { freqBode } from "../frequencyPlant";
import { nozzleFlow, propAt } from "../propellantPlant";
import { ascentTw, ascentWeight } from "../vehiclePlant";
import { useKnobs, useScene, useTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const PALE = "#cbd5e1";

type Pill = {
  label: string;
  color?: string;
  dashed?: boolean;
  muted?: boolean;
  active?: boolean;
  danger?: boolean;
};

function HudPill({ label, color, dashed, muted, active, danger }: Pill) {
  const cls = ["scene-tag", muted ? "is-muted" : "", active ? "is-active" : "", danger ? "is-danger" : ""]
    .filter(Boolean)
    .join(" ");
  return (
    <span className={cls}>
      {dashed ? (
        <span className="scene-tag-dash" style={{ borderColor: color ?? PALE }} />
      ) : color ? (
        <span className="scene-tag-dot" style={{ background: color }} />
      ) : null}
      <span>{label}</span>
    </span>
  );
}

/** Fixed frosted-glass legend dock for the active 3D scene. Zero WebGL portal overlap. */
export function StageHud() {
  const scene = useScene();
  const knobs = useKnobs();
  const time = useTime();

  const pills: Pill[] = [];

  if (scene === "engine") {
    const leadOn = knobs.lead >= 0.5;
    pills.push(
      { label: "Command", color: PALE },
      { label: "Actual", color: SKY, active: true },
      { label: "50 N Max", color: FAIL, muted: true },
      { label: leadOn ? "Lead On" : "Test Stand", color: leadOn ? SKY : AMBER, active: leadOn },
    );
  } else if (scene === "loopError") {
    pills.push(
      { label: "P Only", color: PALE },
      { label: "D Only", color: AMBER },
      { label: "PID", color: SKY, active: true },
      { label: "I Rail", color: AMBER, muted: true },
      { label: "Target", color: PALE, dashed: true, muted: true },
    );
  } else if (scene === "loopHover") {
    const rows = loopRowsFor("loopHover", knobs);
    const row = loopRowAt(rows, time);
    const runaway = Math.abs(row.openHeight) > 4;
    pills.push(
      { label: runaway ? "Open Loop · Runaway" : "Open Loop", color: runaway ? FAIL : PALE, danger: runaway },
      { label: "Closed Loop", color: SKY, active: true },
      { label: "Target", color: PALE, dashed: true, muted: true },
    );
  } else if (scene === "loopSample") {
    const isTick = knobs.dt > 1e-6 && Math.abs(time / knobs.dt - Math.round(time / knobs.dt)) < 0.08;
    pills.push(
      { label: "Continuous", color: PALE },
      { label: isTick ? "Discrete · Sample" : "Discrete · Hold", color: isTick ? "#ffffff" : AMBER, active: isTick },
      { label: "Target", color: PALE, dashed: true, muted: true },
    );
  } else if (scene === "loopMode") {
    pills.push(
      { label: "Measured Height", color: PALE, muted: true },
      { label: "Flexible Spine", color: AMBER },
    );
  } else if (scene === "freqNotch") {
    const notchOn = knobs.notch >= 0.5;
    pills.push(
      { label: notchOn ? "Notch On" : "Notch Off", color: notchOn ? SKY : FAIL, active: notchOn, danger: !notchOn },
      { label: `Bend ${knobs.bend.toFixed(1)} rad/s`, color: PALE, muted: true },
    );
  } else if (scene === "turnLock") {
    const pose = turnAt("turnLock", time, knobs);
    const locked = Math.abs(90 - pose.pitch) <= 5;
    if (locked) {
      pills.push(
        { label: "Yaw = Roll Locked", color: FAIL, danger: true },
        { label: "Pitch Ring", color: AMBER },
      );
    } else {
      pills.push(
        { label: "Yaw Ring", color: PALE },
        { label: "Pitch Ring", color: AMBER },
        { label: "Roll Ring", color: SKY },
      );
    }
  } else if (scene === "turnQuat") {
    const pose = turnAt("turnQuat", time, knobs);
    pills.push(
      { label: "Pitch Past 90°", color: SKY },
      { label: `(w ${pose.quatW.toFixed(2)}, z ${pose.quatZ.toFixed(2)})`, color: PALE, muted: true },
    );
  } else if (scene === "turnGimbal") {
    const pose = turnAt("turnGimbal", time, knobs);
    const sat1 = Math.abs(pose.pitch) >= 14.85;
    const sat2 = Math.abs(pose.angle) >= 14.85;
    pills.push(
      { label: `δ₁ ${pose.pitch.toFixed(1)}°${sat1 ? " Max" : ""}`, color: sat1 ? FAIL : SKY, danger: sat1 },
      { label: `δ₂ ${pose.angle.toFixed(1)}°${sat2 ? " Max" : ""}`, color: sat2 ? FAIL : SKY, danger: sat2 },
    );
  } else if (scene === "mass" || scene === "propEq") {
    pills.push(
      { label: "Cutaway Tank", color: PALE, muted: true },
      { label: "Fuel", color: AMBER },
    );
  } else if (scene === "desMiss") {
    const outcome = missOutcome(knobs);
    pills.push(
      { label: "Fuel", color: AMBER },
      { label: outcome.status === "miss" ? "Miss / Empty" : outcome.status === "infeasible" ? "Infeasible" : "Soft Landing", color: outcome.status === "soft" ? SKY : FAIL, danger: outcome.status !== "soft" },
    );
  } else if (scene === "loadMaxQ") {
    const s = reliabilityAt("loadMaxQ", time, knobs);
    const over = s.qKpa > 35;
    pills.push(
      { label: `q ${s.qKpa.toFixed(1)} kPa`, color: over ? FAIL : SKY, danger: over },
      { label: "Streamlines", color: PALE, muted: true },
      { label: knobs.qBucket >= 0.5 ? "Bucket On" : "Bucket Off", color: knobs.qBucket >= 0.5 ? SKY : PALE, active: knobs.qBucket >= 0.5, muted: knobs.qBucket < 0.5 },
    );
  } else if (scene === "loadQAlpha") {
    const s = reliabilityAt("loadQAlpha", time, knobs);
    const over = s.qAlpha > 90;
    pills.push(
      { label: `q·α ${s.qAlpha.toFixed(1)} kPa·deg`, color: over ? FAIL : SKY, danger: over },
      { label: "Crosswind", color: knobs.relGust >= 0.5 ? AMBER : PALE },
    );
  } else if (scene === "loadEnv") {
    const s = reliabilityAt("loadEnv", time, knobs);
    const exceed = s.heatFrac > 1;
    pills.push(
      { label: `Heat ${s.heatFrac.toFixed(2)}${exceed ? " Exceed" : ""}`, color: exceed ? FAIL : AMBER, danger: exceed },
      { label: `Axial ${s.gAxial.toFixed(2)} g`, color: s.gAxial > 4 ? AMBER : SKY },
    );
  } else if (scene === "fatSN") {
    const s = reliabilityAt("fatSN", time, knobs);
    const frac = s.damage / 100;
    pills.push(
      { label: frac >= 1 ? "Snapped" : `Crack ${Math.min(100, frac * 100).toFixed(0)}%`, color: frac >= 0.6 ? FAIL : frac >= 0.2 ? AMBER : SKY, danger: frac >= 1 },
      { label: "Cyclic Stress", color: PALE, muted: true },
    );
  } else if (scene === "fatMiner") {
    const s = reliabilityAt("fatMiner", time, knobs);
    pills.push(
      { label: s.damage >= 1 ? "Snapped" : `Damage ${s.damage.toFixed(2)}`, color: s.damage >= 1 ? FAIL : s.damage >= 0.5 ? AMBER : SKY, danger: s.damage >= 1 },
      { label: "Nominal", color: SKY },
      { label: "Hard", color: AMBER },
    );
  } else if (scene === "fatMargin") {
    const fit = interferencePf(knobs.relFS, knobs.relScatter);
    const pct = fit.pf * 100;
    pills.push(
      { label: "Load Band (±2σ)", color: SKY },
      { label: "Strength Rods", color: AMBER },
      { label: `P(fail) ${pct < 0.01 ? pct.toFixed(3) : pct.toFixed(2)}%`, color: FAIL, danger: pct >= 5 },
    );
  } else if (scene === "weibHazard") {
    const counts = fleetCounts(time, knobs.weibBeta, knobs.weibEta);
    pills.push(
      { label: `β ${knobs.weibBeta.toFixed(2)} · ${hazardRegime(knobs.weibBeta)}`, color: SKY, active: true },
      { label: `Surviving ${counts.surviving}`, color: SKY },
      { label: `Failed ${counts.failed}`, color: counts.failed > 0 ? FAIL : PALE, danger: counts.failed > 0 },
    );
  } else if (scene === "weibSurvival") {
    const counts = fleetCounts(time, knobs.weibBeta, knobs.weibEta);
    const b10 = weibB10(knobs.weibBeta, knobs.weibEta);
    pills.push(
      { label: `Surviving ${counts.surviving}`, color: SKY, active: true },
      { label: `Failed ${counts.failed}`, color: counts.failed > 0 ? FAIL : PALE, danger: counts.failed > 0 },
      { label: `B10 ${b10.toFixed(2)}`, color: AMBER },
    );
  } else if (scene === "weibCensor") {
    const fit = censorEstimates(knobs.censorAt);
    pills.push(
      { label: `Failed ${fit.failed}/20`, color: FAIL },
      { label: `Censored ${fit.censored}`, color: SKY, active: true },
      { label: `Cutoff ${knobs.censorAt.toFixed(1)}`, color: AMBER },
    );
  } else if (scene === "sysSeries") {
    const n = Math.round(knobs.chainLen);
    const chain = 100 * seriesRel(knobs.partRel, n);
    pills.push(
      { label: `n ${n}`, color: SKY, active: true },
      { label: `Chain R ${chain.toFixed(1)}%`, color: chain < 90 ? AMBER : SKY },
      { label: "Weakest link", color: FAIL },
    );
  } else if (scene === "sysParallel") {
    const m = Math.round(knobs.redCount);
    const withCcf = 100 * parallelCcf(m, knobs.ccfBeta);
    pills.push(
      { label: `${m} lanes`, color: SKY, active: true },
      { label: `CCF β ${knobs.ccfBeta.toFixed(2)}`, color: AMBER },
      { label: `R ${withCcf.toFixed(1)}%`, color: SKY },
    );
  } else if (scene === "sysKofN") {
    const k = Math.round(knobs.kReq);
    const mission = 100 * kOfNRel(k, 9, knobs.engRel);
    pills.push(
      { label: `${k}-of-9`, color: SKY, active: true },
      { label: `${9 - k} out OK`, color: AMBER },
      { label: `R ${mission.toFixed(1)}%`, color: SKY },
    );
  } else if (scene === "diagRes") {
    const mag = residualMag(time, knobs.diagDrop);
    const tripped = mag > knobs.diagGate;
    pills.push(
      { label: `|r| ${mag.toFixed(2)}`, color: tripped ? FAIL : SKY, danger: tripped, active: true },
      { label: `Gate ${knobs.diagGate.toFixed(2)}`, color: PALE, dashed: true },
      { label: tripped ? "Tripped" : "Nominal", color: tripped ? FAIL : SKY, danger: tripped },
    );
  } else if (scene === "diagRoc") {
    const fit = rocMetrics(knobs.rocSep, knobs.rocTau);
    pills.push(
      { label: "Healthy", color: "#94a3b8" },
      { label: "Faulted", color: SKY, active: true },
      { label: `Gate τ ${knobs.rocTau.toFixed(2)}`, color: AMBER },
      { label: `TP ${fit.tpr.toFixed(1)}%`, color: SKY },
      { label: `FP ${fit.fpr.toFixed(1)}%`, color: AMBER },
    );
  } else if (scene === "diagDelay") {
    const now = delayCountAt(time, knobs);
    const info = delayInfo(knobs);
    const persistN = Math.round(knobs.persistN);
    pills.push(
      { label: `Count ${Math.min(now.count, persistN)}/${persistN}`, color: now.tripped ? FAIL : AMBER, active: true, danger: now.tripped },
      { label: info.glitchTrip ? "Glitch trips" : "Glitch filtered", color: info.glitchTrip ? FAIL : SKY, danger: info.glitchTrip },
      { label: now.tripped ? "Alarm" : "Watching", color: now.tripped ? FAIL : SKY, danger: now.tripped },
    );
  } else if (scene === "loopOpen") {
    const row = loopRowAt(loopRowsFor("loopOpen", knobs), time);
    pills.push(
      { label: "Target", color: PALE, dashed: true, muted: true },
      { label: time >= 1 ? `Error ${(row.height - row.reference).toFixed(2)} m` : "Error", color: AMBER, active: time >= 1 },
    );
  } else if (scene === "loopEquil") {
    pills.push(
      { label: "Nonlinear", color: SKY, active: true },
      { label: "Linear", color: PALE },
    );
  } else if (scene === "freqMargin" || scene === "freqDelay") {
    const margins = freqBode(scene, knobs).margins;
    const pm = margins.pm;
    const color = pm === null || pm < 10 ? FAIL : pm < 30 ? AMBER : SKY;
    pills.push({
      label: pm === null ? "PM none" : `PM ${pm.toFixed(0)}°`,
      color,
      active: true,
      danger: pm === null || pm < 10,
    });
    if (scene === "freqDelay") {
      pills.push(
        { label: `Delay ${margins.delayDeg.toFixed(0)}°`, color: AMBER },
        { label: `Hold ${margins.holdDeg.toFixed(0)}°`, color: SKY },
      );
    }
  } else if (scene === "turnInertia") {
    pills.push(
      { label: "Mass Collars", color: PALE },
      { label: "Torque", color: AMBER, active: true },
    );
  } else if (scene === "turnAir") {
    pills.push(
      { label: knobs.margin < 0 ? "Side Force · Flip" : "Side Force · Restore", color: knobs.margin < 0 ? FAIL : "#8ec8e8", danger: knobs.margin < 0 },
      { label: "CP", color: "#8ec8e8" },
    );
  } else if (scene === "vehAscent") {
    const tw = ascentTw(knobs.lift);
    pills.push(
      { label: `Thrust ${knobs.lift.toFixed(0)} N`, color: AMBER, active: true },
      { label: `Weight ${ascentWeight().toFixed(1)} N`, color: PALE },
      { label: `T/W ${tw.toFixed(2)}`, color: tw > 1 ? SKY : FAIL, danger: tw <= 1 },
    );
  } else if (scene === "vehGuide") {
    pills.push({ label: `Target ${knobs.kick.toFixed(0)} m`, color: SKY, active: true });
  } else if (scene === "desCost") {
    const row = descentAt("desCost", time, knobs);
    pills.push(
      { label: "Pad", color: PALE, dashed: true, muted: true },
      { label: row.height < 0 ? "Below Pad" : "Path", color: row.height < 0 ? FAIL : SKY, danger: row.height < 0, active: true },
    );
  } else if (scene === "desLoss") {
    const row = descentAt("desLoss", time, knobs);
    pills.push(
      { label: `Floor ${knobs.floor.toFixed(0)} N`, color: FAIL },
      { label: `Command ${row.command.toFixed(0)} N`, color: PALE, dashed: true },
      { label: `Thrust ${row.thrust.toFixed(0)} N`, color: SKY, active: true },
    );
  } else if (scene === "desScvx") {
    pills.push(
      { label: "Previous Pass", color: PALE, dashed: true },
      { label: `Pass ${Math.round(knobs.pass)}`, color: SKY, active: true },
    );
  } else if (scene === "desGusto") {
    const row = descentAt("desGusto", time, knobs);
    const band = Math.max(1.2, knobs.region * 2.2);
    const outside = Math.abs(row.height - row.reference) > band;
    pills.push(
      { label: `Trust ${knobs.region.toFixed(1)} N`, color: outside ? AMBER : PALE, danger: outside },
      { label: "Path", color: SKY, active: true },
    );
  } else if (scene === "desReplan") {
    pills.push(
      { label: time >= 2.2 ? `Gust ${knobs.gust.toFixed(1)} m/s` : "Gust", color: AMBER, active: time >= 2 && time <= 4 },
      { label: "Pre-Gust", color: PALE, dashed: true },
      { label: "Replan", color: SKY, active: true },
    );
  } else if (scene === "propNozzle") {
    const sample = propAt("propNozzle", time, knobs);
    const flow = nozzleFlow(knobs.expand);
    const matched = Math.abs(sample.push) < 800;
    const label = sample.separated > 0 ? "Separated" : matched ? "Matched" : sample.push < 0 ? "Overexpanded" : "Underexpanded";
    pills.push(
      { label, color: sample.separated > 0 ? FAIL : matched ? SKY : AMBER, danger: sample.separated > 0, active: matched },
      { label: `Match ${flow.matchKm.toFixed(1)} km`, color: PALE, muted: true },
    );
  } else if (scene === "propLoss") {
    pills.push(
      { label: "Ideal", color: PALE },
      { label: "Gravity Loss", color: SKY, active: true },
    );
  }

  if (pills.length === 0) return null;
  return (
    <div className="stage-hud" aria-label="3D model legend">
      {pills.map((pill) => (
        <HudPill key={pill.label} {...pill} />
      ))}
    </div>
  );
}
