import { useFrame } from "@react-three/fiber";
import { Line } from "@react-three/drei";
import { useEffect, useMemo, useRef, type ComponentRef } from "react";
import {
  CatmullRomCurve3,
  Color,
  DoubleSide,
  LatheGeometry,
  Vector2,
  Vector3,
  type Group,
  type Mesh,
  type MeshBasicMaterial,
  type MeshPhysicalMaterial,
} from "three";
import { NOZZLE_Y } from "../Rocket";
import { reliabilityAt } from "../reliabilityPlant";
import { bodyAt, viewSpan, type Knobs, type SceneId } from "../scenes";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const PALE = "#94a3b8";
const STEEL = "#475569";

const ROCKET_SCALE = 0.4;
const NOZZLE_LIFT = -NOZZLE_Y * ROCKET_SCALE;
const SCALE_H = 8500;
const FLOW_LAYERS = [1, 2, 3, 4] as const;

const tint = new Color();
const sky = new Color(SKY);
const amber = new Color(AMBER);
const fail = new Color(FAIL);
const pale = new Color(PALE);
const steel = new Color(STEEL);

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function viewY(height: number, scene: SceneId, knobs: Knobs): number {
  const span = viewSpan(scene, knobs);
  const spanSize = Math.max(span.max - span.min, 1e-6);
  const fraction = (height - span.min) / spanSize;
  return -1.0 + fraction * 1.9;
}

function buildStreamline(side: -1 | 1, layer: number, inverted: boolean): [number, number, number][] {
  // Smooth laminar curve parting around the nosecone (or aft heat shield when inverted)
  const rLead = 0.055 * layer;
  const rBody = 0.16 + 0.085 * layer;
  const rWake = 0.145 + 0.075 * layer;
  const anchors = inverted
    ? [
        new Vector3(side * rLead, -1.78, 0),
        new Vector3(side * (rLead + 0.05 * layer), -1.32, 0),
        new Vector3(side * rBody, -0.94, 0),
        new Vector3(side * (rBody + 0.015), -0.35, 0),
        new Vector3(side * rBody, 0.35, 0),
        new Vector3(side * (rWake + 0.02), 1.05, 0),
        new Vector3(side * rWake, 1.55, 0),
      ]
    : [
        new Vector3(side * rLead, 2.02, 0),
        new Vector3(side * (rLead + 0.045 * layer), 1.56, 0),
        new Vector3(side * rBody, 1.12, 0),
        new Vector3(side * (rBody + 0.015), 0.45, 0),
        new Vector3(side * rBody, -0.35, 0),
        new Vector3(side * (rWake + 0.02), -0.98, 0),
        new Vector3(side * rWake, -1.5, 0),
      ];
  const curve = new CatmullRomCurve3(anchors);
  return curve.getPoints(28).map((p) => [p.x, p.y, p.z]);
}

function qTint(qKpa: number): Color {
  if (qKpa <= 35) return sky;
  if (qKpa >= 42) return fail;
  const u = (qKpa - 35) / 7;
  return tint.copy(sky).lerp(amber, u);
}

function bendTint(qAlpha: number): Color {
  if (qAlpha < 75) return sky;
  if (qAlpha <= 90) return amber;
  return fail;
}

function heatTint(heatFrac: number): Color {
  if (heatFrac <= 0) return steel;
  if (heatFrac < 0.65) return tint.copy(steel).lerp(amber, heatFrac / 0.65);
  if (heatFrac < 1) return tint.copy(amber).lerp(fail, (heatFrac - 0.65) / 0.35);
  return fail;
}

function bowGeometry(): LatheGeometry {
  const profile = [
    new Vector2(0.0, 0.22),
    new Vector2(0.05, 0.2),
    new Vector2(0.1, 0.14),
    new Vector2(0.145, 0.06),
    new Vector2(0.16, 0.0),
    new Vector2(0.155, -0.04),
  ];
  return new LatheGeometry(profile, 28);
}

function collarGeometry(): LatheGeometry {
  const profile = [
    new Vector2(0.118, -0.045),
    new Vector2(0.138, -0.03),
    new Vector2(0.142, 0.0),
    new Vector2(0.138, 0.03),
    new Vector2(0.118, 0.045),
  ];
  return new LatheGeometry(profile, 28);
}

function shieldGeometry(): LatheGeometry {
  const profile = [
    new Vector2(0.0, -0.07),
    new Vector2(0.05, -0.064),
    new Vector2(0.11, -0.042),
    new Vector2(0.155, -0.012),
    new Vector2(0.168, 0.016),
    new Vector2(0.14, 0.028),
  ];
  return new LatheGeometry(profile, 28);
}

export function AeroShellStage() {
  const root = useRef<Group>(null);
  const lock = useRef<Group>(null);
  const ascentFlow = useRef<Group>(null);
  const entryFlow = useRef<Group>(null);
  const ascentLines = useRef<(ComponentRef<typeof Line> | null)[]>([]);
  const entryLines = useRef<(ComponentRef<typeof Line> | null)[]>([]);
  const bow = useRef<Mesh>(null);
  const waist = useRef<Mesh>(null);
  const arrow = useRef<Group>(null);
  const bend = useRef<Mesh>(null);
  const shield = useRef<Mesh>(null);
  const gBand = useRef<Mesh>(null);
  const bowCap = useMemo(bowGeometry, []);
  const collar = useMemo(collarGeometry, []);
  const shieldShell = useMemo(shieldGeometry, []);
  useEffect(() => {
    return () => {
      bowCap.dispose();
      collar.dispose();
      shieldShell.dispose();
    };
  }, [bowCap, collar, shieldShell]);
  const ascentCurves = useMemo(
    () =>
      FLOW_LAYERS.flatMap((layer) => [
        { key: `a-l-${layer}`, layer, points: buildStreamline(-1, layer, false) },
        { key: `a-r-${layer}`, layer, points: buildStreamline(1, layer, false) },
      ]),
    [],
  );
  const entryCurves = useMemo(
    () =>
      FLOW_LAYERS.flatMap((layer) => [
        { key: `e-l-${layer}`, layer, points: buildStreamline(-1, layer, true) },
        { key: `e-r-${layer}`, layer, points: buildStreamline(1, layer, true) },
      ]),
    [],
  );

  useFrame((state) => {
    const scene = getScene();
    const onMaxQ = scene === "loadMaxQ";
    const onQAlpha = scene === "loadQAlpha";
    const onEnv = scene === "loadEnv";
    const on = onMaxQ || onQAlpha || onEnv;
    if (root.current) root.current.visible = on;
    if (!on) return;

    const knobs = getKnobs();
    const t = getTime();
    const body = bodyAt(scene, t, knobs);
    const sample = reliabilityAt(scene, t, knobs);
    const y = viewY(body.height, scene, knobs) + NOZZLE_LIFT;
    const x = onQAlpha ? clamp(body.drift * 0.004, -0.45, 0.45) : 0;
    const tilt = onQAlpha ? body.tilt : 0;

    if (lock.current) {
      lock.current.position.set(x, y, 0);
      lock.current.rotation.set(0, 0, tilt);
      lock.current.scale.setScalar(ROCKET_SCALE);
    }

    const dens = Math.exp(-Math.max(0, sample.height) / SCALE_H);
    const speedNorm = clamp(Math.max(0, sample.rate) * 0.008, 0.15, 2.2);
    const flowPhase = -state.clock.elapsedTime * speedNorm;
    if (ascentFlow.current) {
      ascentFlow.current.visible = onMaxQ || onQAlpha;
      if (onMaxQ || onQAlpha) {
        const load = onQAlpha ? clamp(sample.qAlpha / 90, 0.1, 1) : clamp(sample.qKpa / 45, 0.1, 1);
        const col = onQAlpha ? bendTint(sample.qAlpha) : qTint(sample.qKpa);
        for (let i = 0; i < ascentCurves.length; i++) {
          const line = ascentLines.current[i];
          if (!line) continue;
          const layerFade = 1 - (ascentCurves[i].layer - 1) * 0.18;
          const mat = line.material as { color: Color; opacity: number; dashOffset: number };
          mat.color.copy(col);
          mat.opacity = clamp((0.12 + 0.68 * dens * (0.35 + 0.65 * load)) * layerFade, 0.05, 0.82);
          mat.dashOffset = flowPhase;
        }
      }
    }
    if (entryFlow.current) {
      entryFlow.current.visible = onEnv;
      if (onEnv) {
        const col = heatTint(sample.heatFrac);
        for (let i = 0; i < entryCurves.length; i++) {
          const line = entryLines.current[i];
          if (!line) continue;
          const layerFade = 1 - (entryCurves[i].layer - 1) * 0.18;
          const mat = line.material as { color: Color; opacity: number; dashOffset: number };
          mat.color.copy(col);
          mat.opacity = clamp((0.18 + 0.65 * dens * clamp(sample.rate / 70, 0.15, 1)) * layerFade, 0.08, 0.85);
          mat.dashOffset = flowPhase * 1.15;
        }
      }
    }

    if (bow.current && waist.current) {
      bow.current.visible = onMaxQ;
      waist.current.visible = onMaxQ;
      if (onMaxQ) {
        const grow = clamp(sample.qKpa / 45, 0.08, 0.85);
        const bucket = knobs.qBucket >= 0.5 && t >= 25 && t <= 48;
        const cool = bucket ? 0.72 : 1;
        const radius = (0.92 + grow * 0.55) * cool;
        bow.current.scale.set(radius, 0.7 + grow * 0.7, radius);
        bow.current.position.set(0, 1.22, 0);
        waist.current.scale.set(0.95 + grow * 0.45, 0.55 + grow * 0.9, 0.95 + grow * 0.45);
        waist.current.position.set(0, 0.42, 0);
        const color = qTint(sample.qKpa);
        const bowMat = bow.current.material as MeshPhysicalMaterial;
        const waistMat = waist.current.material as MeshPhysicalMaterial;
        bowMat.color.copy(color);
        waistMat.color.copy(color);
        bowMat.opacity = 0.12 + grow * 0.55;
        waistMat.opacity = 0.16 + grow * 0.5;
        bowMat.emissive.copy(color);
        waistMat.emissive.copy(color);
        bowMat.emissiveIntensity = 0.15 + grow * 0.55;
        waistMat.emissiveIntensity = 0.12 + grow * 0.45;
      }
    }

    if (arrow.current) {
      arrow.current.visible = onQAlpha;
      if (onQAlpha) {
        const wind = sample.drift / 4;
        const length = clamp(wind / 25, 0.25, 1.35);
        const gust =
          knobs.relGust >= 0.5 ? Math.exp(-0.5 * ((t - 40) / 6) * ((t - 40) / 6)) : 0;
        arrow.current.position.set(x + 0.28, y + 0.42, 0.12);
        arrow.current.rotation.set(0, 0, -Math.PI / 2);
        arrow.current.scale.set(1, length, 1);
        const color = tint.copy(pale).lerp(amber, gust);
        arrow.current.traverse((child) => {
          const meshChild = child as Mesh;
          const material = meshChild.material as MeshBasicMaterial | undefined;
          if (material && "color" in material) material.color.copy(color);
        });
      }
    }

    if (bend.current) {
      bend.current.visible = onQAlpha;
      if (onQAlpha) {
        const load = clamp(sample.qAlpha / 90, 0.08, 1.35);
        bend.current.scale.set(1 + load * 0.18, 0.55 + load * 0.9, 1 + load * 0.18);
        bend.current.rotation.set(0.35 + body.tilt * 0.4, 0, 0.22);
        const color = bendTint(sample.qAlpha);
        const mat = bend.current.material as MeshPhysicalMaterial;
        mat.color.copy(color);
        mat.emissive.copy(color);
        mat.emissiveIntensity = 0.2 + load * 0.85;
        mat.opacity = 0.35 + load * 0.5;
      }
    }

    if (shield.current && gBand.current) {
      shield.current.visible = onEnv;
      gBand.current.visible = onEnv;
      if (onEnv) {
        const pulse = sample.heatFrac > 1 ? 0.12 * Math.sin(state.clock.elapsedTime * 8) : 0;
        const color = heatTint(sample.heatFrac);
        const shieldMat = shield.current.material as MeshPhysicalMaterial;
        shieldMat.color.copy(color);
        shieldMat.emissive.copy(color);
        shieldMat.emissiveIntensity = 0.28 + clamp(sample.heatFrac, 0, 1.4) * 0.95 + pulse;
        shield.current.scale.setScalar(1.08 + pulse);
        const gLoad = clamp(sample.gAxial / 5, 0.08, 1.4);
        gBand.current.scale.set(1.05 + gLoad * 0.22, 0.7 + gLoad * 1.15, 1.05 + gLoad * 0.22);
        const gColor = sample.gAxial > 4 ? amber : sky;
        const gMat = gBand.current.material as MeshPhysicalMaterial;
        gMat.color.set(gColor);
        gMat.emissive.set(gColor);
        gMat.emissiveIntensity = 0.12 + gLoad * 0.45;
      }
    }
  });

  return (
    <group ref={root} visible={false}>
      <group ref={lock}>
        <group ref={ascentFlow} visible={false}>
          {ascentCurves.map((item, idx) => (
            <Line
              key={item.key}
              ref={(node) => {
                ascentLines.current[idx] = node;
              }}
              points={item.points}
              color={SKY}
              lineWidth={1.35}
              dashed
              dashSize={0.28}
              gapSize={0.14}
              transparent
              opacity={0.5}
              depthWrite={false}
            />
          ))}
        </group>
        <group ref={entryFlow} visible={false}>
          {entryCurves.map((item, idx) => (
            <Line
              key={item.key}
              ref={(node) => {
                entryLines.current[idx] = node;
              }}
              points={item.points}
              color={AMBER}
              lineWidth={1.35}
              dashed
              dashSize={0.28}
              gapSize={0.14}
              transparent
              opacity={0.5}
              depthWrite={false}
            />
          ))}
        </group>
        <mesh ref={bow} geometry={bowCap} visible={false}>
          <meshPhysicalMaterial
            color={SKY}
            metalness={0.18}
            roughness={0.28}
            transparent
            opacity={0.35}
            side={DoubleSide}
            depthWrite={false}
            emissive={SKY}
            emissiveIntensity={0.3}
          />
        </mesh>
        <mesh ref={waist} geometry={collar} visible={false}>
          <meshPhysicalMaterial
            color={SKY}
            metalness={0.22}
            roughness={0.26}
            transparent
            opacity={0.4}
            side={DoubleSide}
            depthWrite={false}
            emissive={SKY}
            emissiveIntensity={0.25}
          />
        </mesh>
        <mesh ref={bend} geometry={collar} position={[0, -0.86, 0]} visible={false}>
          <meshPhysicalMaterial
            color={SKY}
            metalness={0.35}
            roughness={0.24}
            transparent
            opacity={0.55}
            side={DoubleSide}
            depthWrite={false}
            emissive={SKY}
            emissiveIntensity={0.4}
          />
        </mesh>
        <mesh ref={shield} geometry={shieldShell} position={[0, -0.94, 0]} visible={false}>
          <meshPhysicalMaterial
            color={STEEL}
            metalness={0.55}
            roughness={0.32}
            emissive={STEEL}
            emissiveIntensity={0.2}
          />
        </mesh>
        <mesh ref={gBand} geometry={collar} position={[0, 0.08, 0]} visible={false}>
          <meshPhysicalMaterial
            color={SKY}
            metalness={0.62}
            roughness={0.26}
            emissive={SKY}
            emissiveIntensity={0.18}
          />
        </mesh>
      </group>

      <group ref={arrow} visible={false}>
        <mesh position={[0, 0.5, 0]}>
          <cylinderGeometry args={[0.018, 0.018, 1, 10]} />
          <meshBasicMaterial color={PALE} />
        </mesh>
        <mesh position={[0, 1.08, 0]}>
          <coneGeometry args={[0.045, 0.12, 10]} />
          <meshBasicMaterial color={PALE} />
        </mesh>
      </group>
    </group>
  );
}
