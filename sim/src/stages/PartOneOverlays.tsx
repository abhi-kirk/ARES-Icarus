import { useFrame } from "@react-three/fiber";
import { Line } from "@react-three/drei";
import { useMemo, useRef } from "react";
import { DoubleSide, Quaternion, Vector3, type Group, type Mesh, type MeshPhysicalMaterial } from "three";
import { NOZZLE_Y } from "../Rocket";
import { descentRows, type DescentSample } from "../descentPlant";
import { freqBode } from "../frequencyPlant";
import { loopRowAt, loopRowsFor } from "../loopPlant";
import { nozzleFlow, propAt } from "../propellantPlant";
import { bodyAt, viewSpan, type Knobs, type SceneId } from "../scenes";
import { getKnobs, getScene, getTime, useKnobs, useScene } from "../sceneStore";
import { turnAt } from "../turnPlant";
import { vehicleAt } from "../vehiclePlant";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const PALE = "#cbd5e1";
const GHOST = "#94a3b8";
const HOLE = "#7f1d1d";

const ROCKET_SCALE = 0.4;
const NOZZLE_LIFT = -NOZZLE_Y * ROCKET_SCALE;
const GAUGE_X = 0.62;
const GAUGE_Y = 0.35;
const GAUGE_R = 0.34;
const LOSS_BAR_X = 0.65;
const LOSS_BAR_BASE = -0.72;
const LOSS_BAR_H = 1.42;
const LOSS_TMAX = 55;

const AIM_UP = new Vector3(0, 1, 0);
const AIM_DIR = new Vector3();
const AIM_QUAT = new Quaternion();

type Point = [number, number, number];

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function viewY(height: number, scene: SceneId, knobs: Knobs): number {
  const span = viewSpan(scene, knobs);
  const spanSize = Math.max(span.max - span.min, 1e-6);
  const fraction = (height - span.min) / spanSize;
  return -1.0 + fraction * 1.9;
}

function picturedHeight(scene: SceneId, height: number): number {
  return scene === "propLoss" ? Math.log10(1 + Math.max(0, height)) : height;
}

function reachOf(scene: SceneId, knobs: Knobs): number {
  const span = viewSpan(scene, knobs);
  return Math.max(span.max - span.min, 1);
}

function pathX(drift: number, scene: SceneId, knobs: Knobs): number {
  return (drift / reachOf(scene, knobs)) * 1.1;
}

function rocketY(height: number, scene: SceneId, knobs: Knobs): number {
  return viewY(picturedHeight(scene, height), scene, knobs) + NOZZLE_LIFT;
}

function aimArrow(group: Group | null, x: number, y: number, z: number, length: number): void {
  if (!group) return;
  AIM_DIR.set(x, y, z);
  if (AIM_DIR.lengthSq() < 1e-8) AIM_DIR.set(0, 1, 0);
  AIM_DIR.normalize();
  AIM_QUAT.setFromUnitVectors(AIM_UP, AIM_DIR);
  group.quaternion.copy(AIM_QUAT);
  group.scale.set(1, Math.max(0.08, length), 1);
}

function pmTint(pm: number | null): string {
  if (pm === null || pm < 10) return FAIL;
  if (pm < 30) return AMBER;
  return SKY;
}

function arcPoints(cx: number, cy: number, radius: number, a0: number, a1: number, steps = 36): Point[] {
  const points: Point[] = [];
  const count = Math.max(2, steps);
  for (let i = 0; i <= count; i++) {
    const a = a0 + ((a1 - a0) * i) / count;
    points.push([cx + radius * Math.cos(a), cy + radius * Math.sin(a), 0.02]);
  }
  return points;
}

function subsample<T>(rows: T[], stride: number): T[] {
  if (rows.length <= 2) return rows;
  const out: T[] = [];
  for (let i = 0; i < rows.length; i += stride) out.push(rows[i]);
  const last = rows[rows.length - 1];
  if (out[out.length - 1] !== last) out.push(last);
  return out;
}

function descentRibbon(
  rows: DescentSample[],
  scene: SceneId,
  knobs: Knobs,
  heightOf: (row: DescentSample) => number,
  driftOf: (row: DescentSample) => number,
): Point[] {
  return subsample(rows, 2).map((row) => [
    pathX(driftOf(row), scene, knobs),
    viewY(heightOf(row), scene, knobs),
    -0.08,
  ]);
}

function gravityFreeHeight(t: number, knobs: Knobs): number {
  const end = Math.max(0, t);
  const step = 0.25;
  let height = 0;
  let prevT = 0;
  let prevV = propAt("propLoss", 0, knobs).ideal;
  for (let clock = step; clock < end + 1e-9; clock += step) {
    const sampleT = Math.min(clock, end);
    const speed = propAt("propLoss", sampleT, knobs).ideal;
    height += 0.5 * (prevV + speed) * (sampleT - prevT);
    prevT = sampleT;
    prevV = speed;
    if (sampleT >= end) break;
  }
  if (end > prevT) {
    const speed = propAt("propLoss", end, knobs).ideal;
    height += 0.5 * (prevV + speed) * (end - prevT);
  }
  return height;
}

function ArrowMesh({ color }: { color: string }) {
  return (
    <group>
      <mesh position={[0, 0.5, 0]}>
        <cylinderGeometry args={[0.028, 0.028, 1, 10]} />
        <meshBasicMaterial color={color} />
      </mesh>
      <mesh position={[0, 1.08, 0]}>
        <coneGeometry args={[0.07, 0.16, 10]} />
        <meshBasicMaterial color={color} />
      </mesh>
    </group>
  );
}

function GhostRocket() {
  return (
    <group>
      <mesh position={[0, 0.08, 0]}>
        <cylinderGeometry args={[0.11, 0.11, 1.64, 16]} />
        <meshBasicMaterial color={GHOST} wireframe />
      </mesh>
      <mesh position={[0, 1.02, 0]}>
        <coneGeometry args={[0.11, 0.34, 14]} />
        <meshBasicMaterial color={GHOST} wireframe />
      </mesh>
      <mesh position={[0, -0.92, 0]}>
        <coneGeometry args={[0.08, 0.28, 12, 1, true]} />
        <meshBasicMaterial color={PALE} wireframe side={DoubleSide} />
      </mesh>
    </group>
  );
}

function LoopOverlays() {
  const open = useRef<Group>(null);
  const target = useRef<Group>(null);
  const error = useRef<Group>(null);
  const equil = useRef<Group>(null);
  const ghost = useRef<Group>(null);

  useFrame(() => {
    const scene = getScene();
    const knobs = getKnobs();
    const t = getTime();
    const onOpen = scene === "loopOpen";
    const onEquil = scene === "loopEquil";
    if (open.current) open.current.visible = onOpen;
    if (equil.current) equil.current.visible = onEquil;

    if (onOpen && target.current && error.current) {
      const row = loopRowAt(loopRowsFor("loopOpen", knobs), t);
      const yRef = viewY(row.reference, scene, knobs);
      const yNow = viewY(row.height, scene, knobs);
      target.current.position.y = yRef;
      const grown = t >= 1;
      const span = Math.max(0.02, Math.abs(yNow - yRef));
      error.current.visible = grown;
      error.current.position.set(0.42, Math.min(yRef, yNow), 0.04);
      error.current.scale.set(1, span, 1);
    }

    if (onEquil && ghost.current) {
      const row = loopRowAt(loopRowsFor("loopEquil", knobs), t);
      ghost.current.position.set(0.55, rocketY(row.linear, scene, knobs), 0);
      ghost.current.scale.setScalar(ROCKET_SCALE);
    }
  });

  return (
    <group>
      <group ref={open} visible={false}>
        <group ref={target}>
          <Line
            points={[
              [-0.95, 0, 0.02],
              [0.95, 0, 0.02],
            ]}
            color={PALE}
            dashed
            dashSize={0.07}
            gapSize={0.045}
            lineWidth={1.2}
          />
        </group>
        <group ref={error} visible={false}>
          <Line points={[[0, 0, 0], [0, 1, 0]]} color={AMBER} lineWidth={1.6} />
          <Line points={[[-0.05, 0, 0], [0.05, 0, 0]]} color={AMBER} lineWidth={1.4} />
          <group position={[0, 1, 0]}>
            <Line points={[[-0.05, 0, 0], [0.05, 0, 0]]} color={AMBER} lineWidth={1.4} />
          </group>
        </group>
      </group>
      <group ref={equil} visible={false}>
        <group ref={ghost}>
          <GhostRocket />
        </group>
      </group>
    </group>
  );
}

function FrequencyOverlays() {
  const scene = useScene();
  const knobs = useKnobs();
  const root = useRef<Group>(null);
  const delayWedge = useRef<Mesh>(null);
  const holdWedge = useRef<Mesh>(null);

  const gauge = useMemo(() => {
    if (scene !== "freqMargin" && scene !== "freqDelay") {
      return {
        base: arcPoints(GAUGE_X, GAUGE_Y, GAUGE_R, Math.PI, 0),
        pm: arcPoints(GAUGE_X, GAUGE_Y, GAUGE_R, Math.PI, Math.PI),
        color: SKY,
        delay: 0,
        hold: 0,
      };
    }
    const margins = freqBode(scene, knobs).margins;
    const pm = margins.pm;
    const sweep = clamp(pm ?? 0, 0, 180);
    const start = Math.PI;
    const end = Math.PI - (sweep * Math.PI) / 180;
    return {
      base: arcPoints(GAUGE_X, GAUGE_Y, GAUGE_R, Math.PI, 0),
      pm: arcPoints(GAUGE_X, GAUGE_Y, GAUGE_R * 0.92, start, end),
      color: pmTint(pm),
      delay: clamp(margins.delayDeg, 0, 180),
      hold: clamp(margins.holdDeg, 0, 180),
    };
  }, [scene, knobs]);

  useFrame(() => {
    const id = getScene();
    const on = id === "freqMargin" || id === "freqDelay";
    if (root.current) root.current.visible = on;
    if (!on) return;
    const delayOn = id === "freqDelay";
    if (delayWedge.current) delayWedge.current.visible = delayOn && gauge.delay > 0.4;
    if (holdWedge.current) holdWedge.current.visible = delayOn && gauge.hold > 0.4;
    if (delayOn && delayWedge.current) {
      delayWedge.current.rotation.z = 0;
    }
    if (delayOn && holdWedge.current) {
      holdWedge.current.rotation.z = 0;
    }
  });

  const delayTheta = (gauge.delay * Math.PI) / 180;
  const holdTheta = (gauge.hold * Math.PI) / 180;

  return (
    <group ref={root} visible={false}>
      <Line points={gauge.base} color={PALE} lineWidth={1.35} />
      <Line points={gauge.pm} color={gauge.color} lineWidth={2.4} />
      <mesh ref={delayWedge} position={[GAUGE_X, GAUGE_Y, 0.01]} visible={false}>
        <ringGeometry args={[GAUGE_R * 0.78, GAUGE_R * 1.08, 28, 1, Math.PI - delayTheta, delayTheta]} />
        <meshBasicMaterial color={AMBER} transparent opacity={0.55} side={DoubleSide} depthWrite={false} />
      </mesh>
      <mesh ref={holdWedge} position={[GAUGE_X, GAUGE_Y, 0.012]} visible={false}>
        <ringGeometry args={[GAUGE_R * 0.78, GAUGE_R * 1.08, 28, 1, 0, holdTheta]} />
        <meshBasicMaterial color={SKY} transparent opacity={0.42} side={DoubleSide} depthWrite={false} />
      </mesh>
    </group>
  );
}

function TurnOverlays() {
  const inertia = useRef<Group>(null);
  const leftCollar = useRef<Mesh>(null);
  const rightCollar = useRef<Mesh>(null);
  const torque = useRef<Group>(null);
  const air = useRef<Group>(null);
  const sideForce = useRef<Group>(null);
  const torqueArc = useMemo(() => {
    const points: Point[] = [];
    for (let i = 0; i <= 28; i++) {
      const a = -0.35 + (i / 28) * Math.PI * 1.35;
      points.push([0.28 * Math.cos(a), 0.34, 0.28 * Math.sin(a)]);
    }
    return points;
  }, []);

  useFrame(() => {
    const scene = getScene();
    const knobs = getKnobs();
    const t = getTime();
    const onInertia = scene === "turnInertia";
    const onAir = scene === "turnAir";
    if (inertia.current) inertia.current.visible = onInertia;
    if (torque.current) torque.current.visible = onInertia;
    if (air.current) air.current.visible = onAir;

    if (onInertia && inertia.current && leftCollar.current && rightCollar.current && torque.current) {
      const pose = turnAt("turnInertia", t, knobs);
      const reach = 0.18 + 0.14 * knobs.inertia;
      inertia.current.rotation.set(0, pose.yaw, 0);
      inertia.current.scale.setScalar(ROCKET_SCALE);
      leftCollar.current.position.set(-reach, 0.06, 0);
      rightCollar.current.position.set(reach, 0.06, 0);
      torque.current.rotation.y = pose.yaw;
    }

    if (onAir && sideForce.current) {
      const pose = bodyAt("turnAir", t, knobs);
      const sample = turnAt("turnAir", t, knobs);
      const localY = -0.2 - pose.cp * 0.4;
      const scaledY = localY * ROCKET_SCALE;
      const tilt = pose.tilt;
      const worldX = -scaledY * Math.sin(tilt);
      const worldY = scaledY * Math.cos(tilt);
      const restoring = knobs.margin >= 0;
      const sign = sample.attack >= 0 ? 1 : -1;
      const dir = restoring ? -sign : sign;
      sideForce.current.position.set(worldX + dir * 0.08, worldY, 0.12);
      aimArrow(sideForce.current, dir, 0, 0, 0.38 + 0.12 * Math.abs(knobs.margin));
    }
  });

  return (
    <group>
      <group ref={inertia} visible={false}>
        <mesh ref={leftCollar} rotation={[0, 0, Math.PI / 2]}>
          <torusGeometry args={[0.13, 0.022, 10, 28]} />
          <meshPhysicalMaterial color={PALE} metalness={0.72} roughness={0.22} />
        </mesh>
        <mesh ref={rightCollar} rotation={[0, 0, Math.PI / 2]}>
          <torusGeometry args={[0.13, 0.022, 10, 28]} />
          <meshPhysicalMaterial color={PALE} metalness={0.72} roughness={0.22} />
        </mesh>
      </group>
      <group ref={torque} visible={false}>
        <Line points={torqueArc} color={AMBER} lineWidth={2} />
        <mesh
          position={[0.28 * Math.cos(-0.35 + Math.PI * 1.35), 0.34, 0.28 * Math.sin(-0.35 + Math.PI * 1.35)]}
          rotation={[0.4, -0.35 + Math.PI * 1.35, 1.2]}
        >
          <coneGeometry args={[0.04, 0.1, 8]} />
          <meshBasicMaterial color={AMBER} />
        </mesh>
      </group>
      <group ref={air} visible={false}>
        <group ref={sideForce}>
          <ArrowMesh color="#8ec8e8" />
        </group>
      </group>
    </group>
  );
}

function VehicleOverlays() {
  const ascent = useRef<Group>(null);
  const thrust = useRef<Group>(null);
  const weight = useRef<Group>(null);
  const guide = useRef<Group>(null);
  const ring = useRef<Mesh>(null);
  const glow = useRef<Mesh>(null);

  useFrame(() => {
    const scene = getScene();
    const knobs = getKnobs();
    const t = getTime();
    const onAscent = scene === "vehAscent";
    const onGuide = scene === "vehGuide";
    if (ascent.current) ascent.current.visible = onAscent;
    if (guide.current) guide.current.visible = onGuide;

    if (onAscent && thrust.current && weight.current) {
      const pose = vehicleAt("vehAscent", t, knobs);
      const y = rocketY(pose.height, scene, knobs);
      thrust.current.position.set(-0.16, y, 0.1);
      weight.current.position.set(0.16, y, 0.1);
      aimArrow(thrust.current, 0, 1, 0, clamp(knobs.lift / 40, 0.18, 1.35));
      aimArrow(weight.current, 0, -1, 0, clamp(19.6 / 40, 0.18, 1.35));
    }

    if (onGuide && ring.current && glow.current) {
      const x = pathX(knobs.kick, scene, knobs);
      const y = viewY(0, scene, knobs);
      ring.current.position.set(x, y + 0.006, 0);
      glow.current.position.set(x, y + 0.01, 0);
    }
  });

  return (
    <group>
      <group ref={ascent} visible={false}>
        <group ref={thrust}>
          <ArrowMesh color={AMBER} />
        </group>
        <group ref={weight}>
          <ArrowMesh color={PALE} />
        </group>
      </group>
      <group ref={guide} visible={false}>
        <mesh ref={ring} rotation={[-Math.PI / 2, 0, 0]}>
          <ringGeometry args={[0.16, 0.22, 40]} />
          <meshBasicMaterial color={SKY} transparent opacity={0.85} side={DoubleSide} />
        </mesh>
        <mesh ref={glow} rotation={[-Math.PI / 2, 0, 0]}>
          <torusGeometry args={[0.19, 0.012, 8, 36]} />
          <meshPhysicalMaterial color={SKY} metalness={0.2} roughness={0.28} emissive={SKY} emissiveIntensity={0.55} />
        </mesh>
      </group>
    </group>
  );
}

function DescentOverlays() {
  const scene = useScene();
  const knobs = useKnobs();
  const cost = useRef<Group>(null);
  const loss = useRef<Group>(null);
  const hole = useRef<Mesh>(null);
  const flown = useRef<Mesh>(null);
  const command = useRef<Group>(null);
  const gusto = useRef<Group>(null);
  const bandMat = useRef<MeshPhysicalMaterial>(null);
  const replan = useRef<Group>(null);
  const gust = useRef<Group>(null);

  const ribbons = useMemo(() => {
    const empty: Point[] = [
      [0, 0, 0],
      [0, 0.01, 0],
    ];
    if (scene === "desCost") {
      const rows = descentRows("desCost", knobs);
      return {
        cost: descentRibbon(rows, scene, knobs, (row) => row.height, (row) => row.drift),
        groundY: viewY(0, scene, knobs),
        scvxNow: empty,
        scvxPrev: empty,
        gustoNow: empty,
        gustoNom: empty,
        gustoHi: empty,
        gustoLo: empty,
        gustoOut: false,
        replanNow: empty,
        replanOld: empty,
      };
    }
    if (scene === "desScvx") {
      const now = descentRows("desScvx", knobs);
      const prevPass = Math.max(1, Math.round(knobs.pass) - 1);
      const prev = descentRows("desScvx", { ...knobs, pass: prevPass });
      return {
        cost: empty,
        groundY: viewY(0, scene, knobs),
        scvxNow: descentRibbon(now, scene, knobs, (row) => row.height, (row) => row.drift),
        scvxPrev: descentRibbon(prev, scene, knobs, (row) => row.height, (row) => row.drift),
        gustoNow: empty,
        gustoNom: empty,
        gustoHi: empty,
        gustoLo: empty,
        gustoOut: false,
        replanNow: empty,
        replanOld: empty,
      };
    }
    if (scene === "desGusto") {
      const rows = descentRows("desGusto", knobs);
      const band = Math.max(1.2, knobs.region * 2.2);
      let outside = false;
      for (const row of rows) {
        if (Math.abs(row.height - row.reference) > band) outside = true;
      }
      return {
        cost: empty,
        groundY: viewY(0, scene, knobs),
        scvxNow: empty,
        scvxPrev: empty,
        gustoNow: descentRibbon(rows, scene, knobs, (row) => row.height, (row) => row.drift),
        gustoNom: descentRibbon(rows, scene, knobs, (row) => row.reference, (row) => row.drift),
        gustoHi: descentRibbon(rows, scene, knobs, (row) => row.reference + band, (row) => row.drift),
        gustoLo: descentRibbon(rows, scene, knobs, (row) => row.reference - band, (row) => row.drift),
        gustoOut: outside,
        replanNow: empty,
        replanOld: empty,
      };
    }
    if (scene === "desReplan") {
      const now = descentRows("desReplan", knobs);
      const old = descentRows("desReplan", { ...knobs, gust: 0 });
      return {
        cost: empty,
        groundY: viewY(0, scene, knobs),
        scvxNow: empty,
        scvxPrev: empty,
        gustoNow: empty,
        gustoNom: empty,
        gustoHi: empty,
        gustoLo: empty,
        gustoOut: false,
        replanNow: descentRibbon(now, scene, knobs, (row) => row.height, (row) => row.drift),
        replanOld: descentRibbon(old, scene, knobs, (row) => row.height, (row) => row.drift),
      };
    }
    return {
      cost: empty,
      groundY: 0,
      scvxNow: empty,
      scvxPrev: empty,
      gustoNow: empty,
      gustoNom: empty,
      gustoHi: empty,
      gustoLo: empty,
      gustoOut: false,
      replanNow: empty,
      replanOld: empty,
    };
  }, [scene, knobs]);

  useFrame(() => {
    const id = getScene();
    const live = getKnobs();
    const t = getTime();
    if (cost.current) cost.current.visible = id === "desCost";
    if (loss.current) loss.current.visible = id === "desLoss";
    if (gusto.current) gusto.current.visible = id === "desGusto";
    if (replan.current) replan.current.visible = id === "desReplan";

    if (id === "desLoss" && hole.current && flown.current && command.current) {
      const rows = descentRows("desLoss", live);
      let row = rows[0];
      for (const sample of rows) {
        if (sample.t <= t + 1e-9) row = sample;
        else break;
      }
      const holeH = (clamp(live.floor, 0, LOSS_TMAX) / LOSS_TMAX) * LOSS_BAR_H;
      hole.current.scale.y = Math.max(0.02, holeH);
      hole.current.position.set(LOSS_BAR_X, LOSS_BAR_BASE + holeH / 2, 0.02);
      const thrustH = (clamp(row.thrust, 0, LOSS_TMAX) / LOSS_TMAX) * LOSS_BAR_H;
      flown.current.scale.y = Math.max(0.02, thrustH);
      flown.current.position.set(LOSS_BAR_X, LOSS_BAR_BASE + thrustH / 2, 0.04);
      const cmdH = (clamp(row.command, 0, LOSS_TMAX) / LOSS_TMAX) * LOSS_BAR_H;
      command.current.position.set(LOSS_BAR_X, LOSS_BAR_BASE + cmdH, 0.05);
    }

    if (id === "desGusto" && bandMat.current) {
      const tint = ribbons.gustoOut ? AMBER : PALE;
      bandMat.current.color.set(tint);
      bandMat.current.emissive.set(tint);
    }

    if (id === "desReplan" && gust.current) {
      const show = t >= 2 && t <= 4;
      gust.current.visible = show;
      if (show) {
        const pose = bodyAt("desReplan", t, live);
        const x = pathX(pose.drift, id, live);
        const y = rocketY(pose.height, id, live);
        gust.current.position.set(x - 0.12, y + 0.08, 0.1);
        aimArrow(gust.current, 1, 0, 0, 0.18 + (live.gust / 14) * 0.55);
      }
    }
  });

  const scvxOn = scene === "desScvx";
  const gustoOn = scene === "desGusto";
  const replanOn = scene === "desReplan";
  const costOn = scene === "desCost";

  return (
    <group>
      <group ref={cost} visible={false}>
        {costOn ? (
          <>
            <Line
              points={[
                [-1.05, ribbons.groundY, 0.18],
                [1.05, ribbons.groundY, 0.18],
              ]}
              color={PALE}
              dashed
              dashSize={0.07}
              gapSize={0.045}
              lineWidth={1.15}
            />
            <Line points={ribbons.cost} color={SKY} lineWidth={1.8} />
          </>
        ) : null}
      </group>

      <group ref={loss} visible={false}>
        <mesh position={[LOSS_BAR_X, LOSS_BAR_BASE + LOSS_BAR_H / 2, 0]}>
          <boxGeometry args={[0.07, LOSS_BAR_H, 0.03]} />
          <meshPhysicalMaterial color="#1f2933" metalness={0.2} roughness={0.55} />
        </mesh>
        <mesh ref={hole}>
          <boxGeometry args={[0.078, 1, 0.034]} />
          <meshBasicMaterial color={HOLE} transparent opacity={0.72} />
        </mesh>
        <mesh ref={flown}>
          <boxGeometry args={[0.05, 1, 0.036]} />
          <meshBasicMaterial color={SKY} />
        </mesh>
        <group ref={command}>
          <Line
            points={[
              [-0.07, 0, 0],
              [0.07, 0, 0],
            ]}
            color={PALE}
            dashed
            dashSize={0.02}
            gapSize={0.012}
            lineWidth={1.4}
          />
        </group>
        <Line
          points={[
            [LOSS_BAR_X, LOSS_BAR_BASE, 0.03],
            [LOSS_BAR_X, LOSS_BAR_BASE + LOSS_BAR_H, 0.03],
          ]}
          color={GHOST}
          lineWidth={1}
        />
      </group>

      <group visible={scvxOn}>
        {scvxOn ? (
          <>
            <Line points={ribbons.scvxPrev} color={PALE} dashed dashSize={0.06} gapSize={0.04} lineWidth={1.35} />
            <Line points={ribbons.scvxNow} color={SKY} lineWidth={1.9} />
          </>
        ) : null}
      </group>

      <group ref={gusto} visible={false}>
        {gustoOn ? (
          <>
            <Line points={ribbons.gustoNom} color={PALE} dashed dashSize={0.055} gapSize={0.035} lineWidth={1.2} />
            <Line points={ribbons.gustoHi} color={ribbons.gustoOut ? AMBER : PALE} lineWidth={1.15} transparent opacity={0.7} />
            <Line points={ribbons.gustoLo} color={ribbons.gustoOut ? AMBER : PALE} lineWidth={1.15} transparent opacity={0.7} />
            <Line points={ribbons.gustoNow} color={SKY} lineWidth={1.9} />
            <mesh position={[0.92, 0.05, -0.12]}>
              <cylinderGeometry args={[0.035, 0.035, 0.42, 12, 1, true]} />
              <meshPhysicalMaterial
                ref={bandMat}
                color={ribbons.gustoOut ? AMBER : PALE}
                transparent
                opacity={0.28}
                metalness={0.1}
                roughness={0.4}
                side={DoubleSide}
                emissive={ribbons.gustoOut ? AMBER : PALE}
                emissiveIntensity={0.2}
              />
            </mesh>
          </>
        ) : null}
      </group>

      <group ref={replan} visible={false}>
        {replanOn ? (
          <>
            <Line points={ribbons.replanOld} color={PALE} dashed dashSize={0.06} gapSize={0.04} lineWidth={1.3} />
            <Line points={ribbons.replanNow} color={SKY} lineWidth={1.9} />
          </>
        ) : null}
        <group ref={gust} visible={false}>
          <ArrowMesh color={AMBER} />
        </group>
      </group>
    </group>
  );
}

function PropellantOverlays() {
  const nozzle = useRef<Group>(null);
  const collar = useRef<Mesh>(null);
  const loss = useRef<Group>(null);
  const ghost = useRef<Group>(null);

  useFrame(() => {
    const scene = getScene();
    const knobs = getKnobs();
    const t = getTime();
    const onNozzle = scene === "propNozzle";
    const onLoss = scene === "propLoss";
    if (nozzle.current) nozzle.current.visible = onNozzle;
    if (loss.current) loss.current.visible = onLoss;

    if (onNozzle && collar.current) {
      const pose = bodyAt("propNozzle", t, knobs);
      const sample = propAt("propNozzle", t, knobs);
      const flow = nozzleFlow(knobs.expand);
      const width = 0.16 * Math.max(0.55, pose.cp);
      collar.current.scale.set(width / 0.16, width / 0.16, width / 0.16);
      collar.current.position.set(0, viewY(pose.height, scene, knobs) + 0.03, 0);
      const mat = collar.current.material as MeshPhysicalMaterial;
      const matched = Math.abs(sample.push) < 800;
      const color = sample.separated > 0 ? FAIL : matched ? SKY : AMBER;
      mat.color.set(color);
      mat.emissive.set(color);
      mat.opacity = flow.separatesAtSea && sample.separated > 0 ? 0.55 : 0.38;
    }

    if (onLoss && ghost.current) {
      const idealH = gravityFreeHeight(t, knobs);
      const pictured = picturedHeight("propLoss", idealH);
      const y = Math.min(1.22, viewY(pictured, "propLoss", knobs) + NOZZLE_LIFT);
      ghost.current.position.set(-0.68, y, 0);
      ghost.current.scale.setScalar(ROCKET_SCALE);
    }
  });

  return (
    <group>
      <group ref={nozzle} visible={false}>
        <mesh ref={collar} rotation={[Math.PI / 2, 0, 0]}>
          <torusGeometry args={[0.16, 0.018, 10, 32]} />
          <meshPhysicalMaterial color={PALE} transparent opacity={0.4} metalness={0.15} roughness={0.35} emissive={PALE} emissiveIntensity={0.25} />
        </mesh>
      </group>
      <group ref={loss} visible={false}>
        <group ref={ghost}>
          <GhostRocket />
        </group>
      </group>
    </group>
  );
}

/** Part I physics overlays: forces, margins, ribbons, and ghosts locked to the rocket. */
export function PartOneOverlays() {
  return (
    <group>
      <LoopOverlays />
      <FrequencyOverlays />
      <TurnOverlays />
      <VehicleOverlays />
      <DescentOverlays />
      <PropellantOverlays />
    </group>
  );
}
