import { reliabilityAt, interferencePf } from "../reliabilityPlant";
import { loopRowAt, loopRowsFor } from "../loopPlant";
import { turnAt } from "../turnPlant";
import { missOutcome } from "../descentPlant";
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
