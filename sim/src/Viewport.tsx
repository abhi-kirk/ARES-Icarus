import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { Environment, Lightformer, OrbitControls, RoundedBox } from "@react-three/drei";
import { useEffect, useLayoutEffect, useMemo, useRef, useState, type RefObject } from "react";
import {
  AdditiveBlending,
  CatmullRomCurve3,
  ExtrudeGeometry,
  Path,
  Quaternion,
  ShaderMaterial,
  Shape,
  TubeGeometry,
  Vector3,
} from "three";
import type { Group, Mesh } from "three";
import type { OrbitControls as OrbitRig } from "three-stdlib";
import { NOZZLE_Y, Rocket } from "./Rocket";
import {
  bodyAt,
  clampKnob,
  clampNamed,
  isDescentScene,
  isReliability2Scene,
  isTurnScene,
  isVehicleScene,
  springHeight,
  springRate,
  viewSpan,
  type SceneId,
  type Knobs,
} from "./scenes";
import { ActuatorLagRig } from "./stages/ActuatorLagRig";
import { AeroShellStage } from "./stages/AeroShellStage";
import { FatigueCouponRig } from "./stages/FatigueCouponRig";
import { FlexBendingRocket } from "./stages/FlexBendingRocket";
import { GimbalRingRig } from "./stages/GimbalRingRig";
import { BlockDiagramRig } from "./stages/BlockDiagramRig";
import { DiagnosticsRig } from "./stages/DiagnosticsRig";
import { LoadStrengthScale } from "./stages/LoadStrengthScale";
import { WeibullFleetRig } from "./stages/WeibullFleetRig";
import { PartOneOverlays } from "./stages/PartOneOverlays";
import { TankCutawayRocket } from "./stages/TankCutawayRocket";
import { ThreeLaneRockets } from "./stages/ThreeLaneRockets";
import { TwinNozzleRig } from "./stages/TwinNozzleRig";
import { vehicleAt } from "./vehiclePlant";
import { getKnobs, getScene, getTime, setKnob, setTime, useKnobs, useScene } from "./sceneStore";
import { unlock } from "./sound";

const NIGHT = "#090b0e";
const GOLD = "#f0c15a";
const PALE = "#d7ded8";
const METAL = "#d7dfda";
const SLEEVE = "#8b9690";

const CEILING = 1.62;
const MASS_H = 0.3;
const DAMPER_X = 0.28;
const SLEEVE_LEN = 0.72;
const ROCKET_SCALE = 0.4;
// NOZZLE_Y is below the mesh origin. Lifting the drawing by this amount puts the
// nozzle on height 0. The state itself stays the center of mass.
const NOZZLE_LIFT = -NOZZLE_Y * ROCKET_SCALE;
const CAMERA = { position: [3.65, 0.42, 5.4] as [number, number, number], fov: 35 };
const TARGET: [number, number, number] = [0, 0.05, 0];
const POLAR = Math.acos(
  (CAMERA.position[1] - TARGET[1]) / Math.hypot(CAMERA.position[0], CAMERA.position[1] - TARGET[1], CAMERA.position[2]),
);

function altitudeTicks(min: number, max: number): number[] {
  const span = Math.max(max - min, 1);
  const raw = span / 3;
  const exp = Math.pow(10, Math.floor(Math.log10(raw)));
  const base = raw / exp;
  let step = exp;
  if (base > 5) step = 10 * exp;
  else if (base > 2) step = 5 * exp;
  else if (base > 1) step = 2 * exp;
  const ticks: number[] = [];
  const start = Math.ceil((min - step * 0.01) / step) * step;
  for (let value = start; value <= max + step * 0.01; value += step) {
    const rounded = Math.round(value * 100) / 100;
    if (rounded < min - step * 0.05 || rounded > max + step * 0.05) continue;
    ticks.push(rounded);
    if (ticks.length >= 5) break;
  }
  return ticks;
}

function viewY(height: number, scene: SceneId, knobs: Knobs): number {
  const span = viewSpan(scene, knobs);
  const spanSize = Math.max(span.max - span.min, 1e-6);
  const fraction = (height - span.min) / spanSize;
  // Keep vertical motion comfortably inside the pulled-back frustum so neither
  // the spring ceiling/mass nor the rocket nose/plume clip at top or bottom.
  if (scene === "state" || scene === "step") return -1.05 + fraction * 1.0;
  return -1.0 + fraction * 1.9;
}

function dragValue(dy: number, scene: SceneId): void {
  const knobs = getKnobs();
  if (scene === "state") {
    // dy is upward pointer motion. A downward pull lowers the mass.
    // Capture the live state as new initial conditions and reset the clock.
    const t = getTime();
    const height = springHeight(t, knobs.x0, knobs.v0);
    const rate = springRate(t, knobs.x0, knobs.v0);
    setKnob("x0", clampNamed("x0", height + dy * 0.012));
    setKnob("v0", clampNamed("v0", rate));
    setTime(0);
    return;
  }
  if (scene === "step") setKnob("dt", clampKnob("step", knobs.dt + dy * 0.004));
  if (scene === "mass") setKnob("thrust", clampKnob("mass", knobs.thrust + dy * 0.15));
  if (scene === "engine") setKnob("tau", clampKnob("engine", knobs.tau + dy * 0.004));
  if (scene === "loopOpen") setKnob("extraThrust", clampKnob("loopOpen", knobs.extraThrust + dy * 0.12));
  if (scene === "loopError") setKnob("kp", clampKnob("loopError", knobs.kp + dy * 0.08));
  if (scene === "loopEquil") setKnob("perturb", clampKnob("loopEquil", knobs.perturb + dy * 0.002));
  if (scene === "loopHover") setKnob("unstable", clampKnob("loopHover", knobs.unstable + dy * 0.015));
  if (scene === "loopMode") setKnob("coupling", clampKnob("loopMode", knobs.coupling + dy * 0.003));
  if (scene === "loopSample") setKnob("tau", clampKnob("loopSample", knobs.tau + dy * 0.004));
  if (scene === "turnFrames") setKnob("yaw", clampKnob(scene, knobs.yaw + dy * 0.35));
  if (scene === "turnLock") setKnob("pitch", clampKnob(scene, knobs.pitch + dy * 0.25));
  if (scene === "turnQuat") setKnob("tumble", clampKnob(scene, knobs.tumble + dy * 0.35));
  if (scene === "turnSpin") setKnob("rate", clampKnob(scene, knobs.rate + dy * 0.25));
  if (scene === "turnInertia") setKnob("inertia", clampKnob(scene, knobs.inertia + dy * 0.01));
  if (scene === "turnGimbal") setKnob("gimbal", clampKnob(scene, knobs.gimbal + dy * 0.12));
  if (scene === "turnAir") setKnob("margin", clampKnob(scene, knobs.margin + dy * 0.004));
  if (scene === "turnSlosh") setKnob("slosh", clampKnob(scene, knobs.slosh + dy * 0.08));
  if (scene === "vehAscent") setKnob("lift", clampKnob(scene, knobs.lift + dy * 0.12));
  if (scene === "vehNose") setKnob("lean", clampKnob(scene, knobs.lean + dy * 0.1));
  if (scene === "vehWind") setKnob("wind", clampKnob(scene, knobs.wind + dy * 0.06));
  if (scene === "vehEstimate") setKnob("trust", clampKnob(scene, knobs.trust + dy * 0.012));
  if (scene === "vehGuide") setKnob("kick", clampKnob(scene, knobs.kick + dy * 0.4));
  if (scene === "vehAuto") setKnob("hold", clampKnob(scene, knobs.hold + dy * 0.03));
  if (scene === "desCost") setKnob("care", clampKnob(scene, knobs.care + dy * 0.012));
  if (scene === "desPath") setKnob("cone", clampKnob(scene, knobs.cone + dy * 0.08));
  if (scene === "desLoss") setKnob("floor", clampKnob(scene, knobs.floor + dy * 0.06));
  if (scene === "desScvx") setKnob("pass", Math.round(clampKnob(scene, knobs.pass + dy * 0.02)));
  if (scene === "desGusto") setKnob("region", clampKnob(scene, knobs.region + dy * 0.05));
  if (scene === "desReplan") setKnob("gust", clampKnob(scene, knobs.gust + dy * 0.04));
  if (scene === "desMiss") setKnob("fuel", clampKnob(scene, knobs.fuel + dy * 0.003));
  if (scene === "propEq") setKnob("ratio", clampKnob(scene, knobs.ratio + dy * 0.012));
  if (scene === "propNozzle") setKnob("expand", clampKnob(scene, knobs.expand + dy * 0.12));
  if (scene === "propStage") setKnob("split", clampKnob(scene, knobs.split + dy * 0.0016));
  if (scene === "propLoss") setKnob("throttle", clampKnob(scene, knobs.throttle + dy * 0.002));
  if (scene === "freqMargin") setKnob("lag", clampKnob(scene, knobs.lag + dy * 0.004));
  if (scene === "freqDelay") setKnob("sample", clampKnob(scene, knobs.sample + dy * 0.0025));
  if (scene === "freqNotch") setKnob("bend", clampKnob(scene, knobs.bend + dy * 0.04));
  if (scene === "loadMaxQ") setKnob("climbAcc", clampKnob(scene, knobs.climbAcc + dy * 0.08));
  if (scene === "loadQAlpha") setKnob("relWind", clampKnob(scene, knobs.relWind + dy * 0.08));
  if (scene === "loadEnv") setKnob("entrySpeed", clampKnob(scene, knobs.entrySpeed + dy * 0.2));
  if (scene === "fatSN") setKnob("relStress", clampKnob(scene, knobs.relStress + dy * 0.3));
  if (scene === "fatMiner") setKnob("hardCount", Math.round(clampKnob(scene, knobs.hardCount + dy * 0.04)));
  if (scene === "fatMargin") setKnob("relScatter", clampKnob(scene, knobs.relScatter + dy * 0.08));
  if (scene === "weibHazard" || scene === "weibSurvival") setKnob("weibBeta", clampKnob(scene, knobs.weibBeta + dy * 0.012));
  if (scene === "weibCensor") setKnob("censorAt", clampKnob(scene, knobs.censorAt + dy * 0.08));
  if (scene === "sysSeries") setKnob("partRel", clampKnob(scene, knobs.partRel + dy * 0.0006));
  if (scene === "sysParallel") setKnob("redCount", Math.round(clampKnob(scene, knobs.redCount + dy * 0.02)));
  if (scene === "sysKofN") setKnob("kReq", Math.round(clampKnob(scene, knobs.kReq + dy * 0.02)));
  if (scene === "diagRes") setKnob("diagDrop", clampKnob(scene, knobs.diagDrop + dy * 0.002));
  if (scene === "diagRoc") setKnob("rocSep", clampKnob(scene, knobs.rocSep + dy * 0.012));
  if (scene === "diagDelay") setKnob("persistN", Math.round(clampKnob(scene, knobs.persistN + dy * 0.03)));
}

// Coil from the mount down to the mass. The ends pull in to the center line
// so the wire meets the bar and the block instead of stopping in midair.
function springGeometry(top: number, bottom: number): TubeGeometry {
  const length = Math.max(0.22, top - bottom);
  const lead = Math.min(0.07, length * 0.12);
  const coilTop = top - lead;
  const coilBottom = bottom + lead;
  const coilLength = Math.max(0.1, coilTop - coilBottom);
  const turns = 7;
  const radius = 0.085;
  const points: Vector3[] = [];

  points.push(new Vector3(0, top, 0));
  points.push(new Vector3(0, top - lead * 0.4, 0));

  const samples = turns * 12;
  for (let i = 0; i <= samples; i++) {
    const along = i / samples;
    const angle = along * turns * Math.PI * 2;
    const turnsFromEnd = Math.min(along * turns, (1 - along) * turns);
    const open = Math.min(1, turnsFromEnd / 0.45);
    const y = coilTop - coilLength * along;
    points.push(new Vector3(Math.cos(angle) * radius * open, y, Math.sin(angle) * radius * open));
  }

  points.push(new Vector3(0, bottom + lead * 0.35, 0));
  points.push(new Vector3(0, bottom, 0));

  const curve = new CatmullRomCurve3(points);
  return new TubeGeometry(curve, samples + 12, 0.011, 6, false);
}

// A tube, so the rod can sit in the bore. Extrude runs along Z. The mesh turns it upright.
function sleeveGeometry(length: number, outer: number, inner: number): ExtrudeGeometry {
  const wall = new Shape();
  wall.absarc(0, 0, outer, 0, Math.PI * 2, false);
  const bore = new Path();
  bore.absarc(0, 0, inner, 0, Math.PI * 2, true);
  wall.holes.push(bore);
  const geometry = new ExtrudeGeometry(wall, { depth: length, bevelEnabled: false, curveSegments: 24, steps: 1 });
  geometry.translate(0, 0, -length / 2);
  return geometry;
}

const FLAME_VERT = `
  varying vec2 vUv;
  varying vec3 vLocal;
  void main() {
    vUv = uv;
    vLocal = position;
    gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  }
`;

const FLAME_FRAG = `
  varying vec2 vUv;
  varying vec3 vLocal;
  uniform float uTime;
  uniform float uPower;

  float hash(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
  }

  float noise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    float a = hash(i);
    float b = hash(i + vec2(1.0, 0.0));
    float c = hash(i + vec2(0.0, 1.0));
    float d = hash(i + vec2(1.0, 1.0));
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(a, b, u.x) + (c - a) * u.y * (1.0 - u.x) + (d - b) * u.x * u.y;
  }

  void main() {
    float tip = clamp(vLocal.y / 0.85 + 0.5, 0.0, 1.0);
    float n = noise(vec2(vUv.x * 7.0, tip * 4.0 - uTime * 2.6));
    float radial = length(vLocal.xz);
    float edge = smoothstep(0.17, 0.02, radial * (0.45 + tip));
    float alpha = (1.0 - tip) * (0.35 + 0.65 * n) * edge * uPower;
    vec3 hot = vec3(1.0, 0.82, 0.42);
    vec3 plume = vec3(0.89, 0.45, 0.1);
    vec3 color = mix(plume, hot, (1.0 - tip) * n);
    gl_FragColor = vec4(color, alpha);
  }
`;

function Picture({ orbit, onBodyDrag }: { orbit: RefObject<OrbitRig | null>; onBodyDrag?: () => void }) {
  const rig = useRef<Group>(null);
  const spring = useRef<Mesh>(null);
  const piston = useRef<Mesh>(null);
  const mass = useRef<Mesh>(null);
  const ghost = useRef<Mesh>(null);
  const rocket = useRef<Group>(null);
  const flame = useRef<Mesh>(null);
  const ground = useRef<Group>(null);
  const drag = useRef<{ y: number } | null>(null);
  const release = useRef<(() => void) | null>(null);
  const sprung = useRef(Number.NaN);
  const sleeve = useMemo(() => sleeveGeometry(SLEEVE_LEN, 0.05, 0.03), []);
  const gl = useThree((state) => state.gl);
  const flameMat = useMemo(
    () =>
      new ShaderMaterial({
        transparent: true,
        depthWrite: false,
        toneMapped: false,
        blending: AdditiveBlending,
        uniforms: {
          uTime: { value: 0 },
          uPower: { value: 1 },
        },
        vertexShader: FLAME_VERT,
        fragmentShader: FLAME_FRAG,
      }),
    [],
  );

  useEffect(() => {
    return () => {
      sleeve.dispose();
      flameMat.dispose();
    };
  }, [sleeve, flameMat]);

  useFrame((state) => {
    const scene = getScene();
    const knobs = getKnobs();
    const body = bodyAt(scene, getTime(), knobs);
    const y = viewY(body.height, scene, knobs);
    const showRig = scene === "state" || scene === "step";
    const isFatigue = scene === "fatSN" || scene === "fatMiner" || scene === "fatMargin";
    const isRig2 = isReliability2Scene(scene);
    const hideRocket =
      isFatigue ||
      isRig2 ||
      scene === "mass" ||
      scene === "propEq" ||
      scene === "desMiss" ||
      scene === "engine" ||
      scene === "loopError" ||
      scene === "loopHover" ||
      scene === "loopSample" ||
      scene === "loopMode" ||
      scene === "freqNotch" ||
      scene === "turnLock" ||
      scene === "turnQuat" ||
      scene === "turnGimbal";
    const hideGround =
      isFatigue ||
      isRig2 ||
      scene === "engine" ||
      scene === "loopError" ||
      scene === "loopHover" ||
      scene === "loopSample" ||
      scene === "turnLock" ||
      scene === "turnQuat" ||
      scene === "turnGimbal";

    if (rig.current) rig.current.visible = showRig;
    if (showRig && mass.current && spring.current && piston.current && ghost.current) {
      mass.current.position.y = y;
      ghost.current.visible = scene === "step";
      ghost.current.position.y = viewY(body.truth, scene, knobs);

      const massTop = y + MASS_H / 2;
      if (Number.isNaN(sprung.current) || Math.abs(sprung.current - massTop) > 0.001) {
        sprung.current = massTop;
        const nextSpring = springGeometry(CEILING - 0.04, massTop);
        const previous = spring.current.geometry;
        spring.current.geometry = nextSpring;
        previous.dispose();
      }

      const sleeveBottom = CEILING - 0.05 - SLEEVE_LEN;
      const pistonTop = Math.min(CEILING - 0.08, Math.max(massTop + 0.04, sleeveBottom + 0.16));
      const length = Math.max(0.08, pistonTop - massTop);
      piston.current.scale.y = length;
      piston.current.position.y = massTop + length / 2;
    }

    if (rocket.current) {
      const turn = isTurnScene(scene);
      const vehicle = isVehicleScene(scene) || isDescentScene(scene);
      rocket.current.visible = !showRig && !hideRocket;
      rocket.current.scale.setScalar(ROCKET_SCALE);
      if (turn) {
        // Center turn scenes symmetrically about y = 0 so the nose arrow and
        // aft skirt stay framed with even margin top and bottom.
        rocket.current.position.set(0, 0, 0);
        rocket.current.rotation.set(0, body.yaw, body.tilt);
      } else if (vehicle) {
        const span = viewSpan(scene, knobs);
        const reach = Math.max(span.max - span.min, 1);
        rocket.current.position.set((body.drift / reach) * 1.1, y + NOZZLE_LIFT, 0);
        rocket.current.rotation.set(0, 0, body.tilt);
      } else if (scene === "propStage") {
        const attached = body.drift < 0.02;
        rocket.current.position.set(0, y + NOZZLE_LIFT + (attached ? 0.28 : 0), 0);
        rocket.current.rotation.set(0, 0, 0);
      } else if (scene === "loadQAlpha") {
        rocket.current.position.set(Math.max(-0.45, Math.min(0.45, body.drift * 0.004)), y + NOZZLE_LIFT, 0);
        rocket.current.rotation.set(0, 0, body.tilt);
      } else {
        rocket.current.position.set(0, y + NOZZLE_LIFT, 0);
        rocket.current.rotation.set(0, 0, 0);
      }
    }
    if (flame.current) {
      const burning = !showRig && !hideRocket && body.flame > 0.02;
      flame.current.visible = burning;
      const flare = scene === "propNozzle" ? Math.max(0.55, body.cp) : 1;
      const width = (0.55 + body.flame * 0.45) * flare;
      const height = 0.45 + body.flame * 0.9;
      flame.current.scale.set(width, height, width);
      flameMat.uniforms.uTime.value = state.clock.elapsedTime;
      flameMat.uniforms.uPower.value = burning ? 0.45 + body.flame * 0.55 : 0;
    }
    if (ground.current) {
      const freeSpace = scene === "propEq" || scene === "propStage";
      ground.current.visible = !showRig && !hideGround && !freeSpace;
      ground.current.position.y = viewY(0, scene, knobs);
    }
  });

  useEffect(() => {
    return () => release.current?.();
  }, []);

  function onPointerDown(event: { clientY: number; stopPropagation: () => void }) {
    void unlock();
    event.stopPropagation();
    onBodyDrag?.();
    gl.domElement.style.cursor = "ns-resize";
    release.current?.();
    const controls = orbit.current;
    if (controls) controls.enabled = false;
    drag.current = { y: event.clientY };

    const move = (pointer: PointerEvent) => {
      if (!drag.current) return;
      const dy = drag.current.y - pointer.clientY;
      drag.current.y = pointer.clientY;
      if (dy !== 0) dragValue(dy, getScene());
    };
    const up = () => {
      drag.current = null;
      window.removeEventListener("pointermove", move);
      window.removeEventListener("pointerup", up);
      if (controls) controls.enabled = true;
      gl.domElement.style.cursor = "grab";
      if (release.current === up) release.current = null;
    };
    release.current = up;
    window.addEventListener("pointermove", move);
    window.addEventListener("pointerup", up);
  }

  return (
    <group>
      <group ref={rig}>
        <RoundedBox args={[1.2, 0.08, 0.46]} radius={0.02} smoothness={3} position={[0.12, CEILING, 0]}>
          <meshPhysicalMaterial color={METAL} metalness={0.55} roughness={0.32} />
        </RoundedBox>
        <mesh ref={spring}>
          <boxGeometry args={[0.02, 0.02, 0.02]} />
          <meshPhysicalMaterial color={METAL} metalness={0.62} roughness={0.24} />
        </mesh>
        <mesh geometry={sleeve} position={[DAMPER_X, CEILING - 0.05 - SLEEVE_LEN / 2, 0]} rotation={[-Math.PI / 2, 0, 0]}>
          <meshPhysicalMaterial color={SLEEVE} metalness={0.5} roughness={0.36} />
        </mesh>
        <mesh ref={piston} position={[DAMPER_X, CEILING - 0.9, 0]}>
          <cylinderGeometry args={[0.016, 0.016, 1, 16]} />
          <meshPhysicalMaterial color="#e7eeea" metalness={0.7} roughness={0.18} />
        </mesh>
        <mesh ref={ghost} visible={false}>
          <boxGeometry args={[0.86, 0.4, 0.5]} />
          <meshBasicMaterial color="#d7ded8" wireframe />
        </mesh>
        <RoundedBox
          ref={mass}
          args={[0.78, MASS_H, 0.4]}
          radius={0.035}
          smoothness={3}
          onPointerDown={onPointerDown}
          onPointerOver={(event) => {
            event.stopPropagation();
            gl.domElement.style.cursor = "ns-resize";
          }}
          onPointerOut={() => {
            gl.domElement.style.cursor = "grab";
          }}
        >
          <meshPhysicalMaterial color={GOLD} metalness={0.48} roughness={0.32} />
          <mesh position={[DAMPER_X, MASS_H / 2, 0]}>
            <cylinderGeometry args={[0.028, 0.028, 0.045, 12]} />
            <meshPhysicalMaterial color={SLEEVE} metalness={0.5} roughness={0.32} />
          </mesh>
        </RoundedBox>
      </group>

      <group
        ref={rocket}
        visible={false}
        scale={ROCKET_SCALE}
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      >
        <Rocket flameRef={flame} flameMat={flameMat} />
        <TurnBodyMarks />
      </group>
      <TurnWorldMarks />
      <VehicleWorldMarks />
      <DescentCone />
      <PropellantMarks />
      <PartOneOverlays />
      <AeroShellStage />
      <FatigueCouponRig
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <LoadStrengthScale
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <WeibullFleetRig
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <BlockDiagramRig
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <DiagnosticsRig
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <TankCutawayRocket
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <ActuatorLagRig
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <ThreeLaneRockets
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <FlexBendingRocket
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <GimbalRingRig
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />
      <TwinNozzleRig
        onPointerDown={onPointerDown}
        onPointerOver={(event) => {
          event.stopPropagation();
          gl.domElement.style.cursor = "ns-resize";
        }}
        onPointerOut={() => {
          gl.domElement.style.cursor = "grab";
        }}
      />

      <group ref={ground} visible={false}>
        <mesh rotation={[-Math.PI / 2, 0, 0]}>
          <circleGeometry args={[0.42, 40]} />
          <meshStandardMaterial color="#1a1c1b" roughness={1} metalness={0} />
        </mesh>
        <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.004, 0]}>
          <ringGeometry args={[0.42, 0.62, 48]} />
          <meshBasicMaterial color="#6d7c76" />
        </mesh>
      </group>
    </group>
  );
}

const AIM_UP = new Vector3(0, 1, 0);
const AIM_DIR = new Vector3();
const AIM_QUAT = new Quaternion();

function aimArrow(group: Group | null, x: number, y: number, z: number, length: number): void {
  if (!group) return;
  AIM_DIR.set(x, y, z);
  if (AIM_DIR.lengthSq() < 1e-8) AIM_DIR.set(0, 1, 0);
  AIM_DIR.normalize();
  AIM_QUAT.setFromUnitVectors(AIM_UP, AIM_DIR);
  group.quaternion.copy(AIM_QUAT);
  group.scale.set(1, length, 1);
}

function ArrowMesh({ color }: { color: string }) {
  return (
    <group>
      <mesh position={[0, 0.5, 0]}>
        <cylinderGeometry args={[0.035, 0.035, 1, 10]} />
        <meshBasicMaterial color={color} />
      </mesh>
      <mesh position={[0, 1.08, 0]}>
        <coneGeometry args={[0.08, 0.18, 10]} />
        <meshBasicMaterial color={color} />
      </mesh>
    </group>
  );
}

function TurnBodyMarks() {
  const side = useRef<Group>(null);
  const nose = useRef<Group>(null);
  const thrust = useRef<Group>(null);
  const cg = useRef<Mesh>(null);
  const cp = useRef<Mesh>(null);
  const tank = useRef<Mesh>(null);
  const slug = useRef<Mesh>(null);

  useFrame(() => {
    const id = getScene();
    const turn = isTurnScene(id);
    const pose = turn ? bodyAt(id, getTime(), getKnobs()) : null;
    if (side.current) side.current.visible = id === "turnFrames";
    if (nose.current) nose.current.visible = id === "turnLock" || id === "turnQuat";
    if (thrust.current) thrust.current.visible = id === "turnGimbal";
    if (cg.current) cg.current.visible = id === "turnAir";
    if (cp.current) cp.current.visible = id === "turnAir";
    if (tank.current) tank.current.visible = id === "turnSlosh";
    if (slug.current) slug.current.visible = id === "turnSlosh";
    if (!pose) return;
    if (id === "turnFrames") {
      aimArrow(side.current, 1, 0, 0, 1.35);
      if (side.current) side.current.position.set(0, 0.15, 0);
    }
    if (id === "turnLock" || id === "turnQuat") {
      aimArrow(nose.current, 0, 1, 0, 1.45);
      if (nose.current) nose.current.position.set(0, 0.1, 0);
    }
    if (id === "turnGimbal") {
      aimArrow(thrust.current, -Math.sin(pose.gimbal), -Math.cos(pose.gimbal), 0, 1.2);
      if (thrust.current) thrust.current.position.set(0, -1.2, 0);
    }
    if (id === "turnAir" && cg.current && cp.current) {
      cg.current.position.set(0, 0.05, 0.2);
      cp.current.position.set(0, -0.2 - pose.cp * 0.4, 0.2);
    }
    if (id === "turnSlosh" && slug.current && tank.current) {
      const full = (16 * Math.PI) / 180;
      tank.current.position.set(0, 0.05, 0.34);
      slug.current.position.set((pose.slosh / full) * 0.14, -0.25 + (1 - pose.fill) * 0.55, 0.34);
    }
  });

  return (
    <group>
      <group ref={side} visible={false}>
        <ArrowMesh color={GOLD} />
      </group>
      <group ref={nose} visible={false}>
        <ArrowMesh color={GOLD} />
      </group>
      <group ref={thrust} visible={false}>
        <ArrowMesh color={GOLD} />
      </group>
      <mesh ref={cg} visible={false}>
        <sphereGeometry args={[0.07, 16, 12]} />
        <meshBasicMaterial color={GOLD} />
      </mesh>
      <mesh ref={cp} visible={false}>
        <sphereGeometry args={[0.07, 16, 12]} />
        <meshBasicMaterial color="#8ec8e8" />
      </mesh>
      <mesh ref={tank} visible={false}>
        <cylinderGeometry args={[0.2, 0.2, 0.85, 18, 1, true]} />
        <meshBasicMaterial color={PALE} wireframe />
      </mesh>
      <mesh ref={slug} visible={false}>
        <sphereGeometry args={[0.08, 16, 12]} />
        <meshBasicMaterial color={GOLD} />
      </mesh>
    </group>
  );
}

function PropellantMarks() {
  const booster = useRef<Mesh>(null);
  const companion = useRef<Mesh>(null);
  const bell = useRef<Mesh>(null);

  useFrame(() => {
    const id = getScene();
    const stage = id === "propStage";
    const nozzle = id === "propNozzle";
    if (booster.current) booster.current.visible = stage;
    if (companion.current) companion.current.visible = stage;
    if (bell.current) bell.current.visible = nozzle;
    if (!stage && !nozzle) return;
    const knobs = getKnobs();
    const pose = bodyAt(id, getTime(), knobs);
    if (stage && booster.current && companion.current) {
      const attached = pose.drift < 0.02;
      const lift = attached ? 0.28 : 0;
      const rocketY = viewY(pose.height, id, knobs) + NOZZLE_LIFT + lift;
      if (attached) booster.current.position.set(0, rocketY - 0.36, 0);
      else booster.current.position.set(0.15 + pose.drift * 0.45, viewY(pose.estimate, id, knobs) + NOZZLE_LIFT, 0);
      companion.current.position.set(-0.72, viewY(pose.truth, id, knobs) + NOZZLE_LIFT, 0);
    }
    if (nozzle && bell.current) {
      const width = 0.16 * Math.max(0.55, pose.cp);
      bell.current.scale.set(width, width, width);
      bell.current.position.set(0, viewY(pose.height, id, knobs) + 0.03, 0);
    }
  });

  return (
    <group>
      <mesh ref={booster} visible={false}>
        <cylinderGeometry args={[0.07, 0.09, 0.42, 16]} />
        <meshStandardMaterial color={PALE} metalness={0.45} roughness={0.38} />
      </mesh>
      <mesh ref={companion} visible={false}>
        <cylinderGeometry args={[0.045, 0.055, 0.72, 12]} />
        <meshBasicMaterial color={PALE} wireframe />
      </mesh>
      <mesh ref={bell} visible={false}>
        <coneGeometry args={[1, 0.7, 20, 1, true]} />
        <meshStandardMaterial color="#8d8478" metalness={0.55} roughness={0.36} side={2} />
      </mesh>
    </group>
  );
}

function TurnWorldMarks() {
  const root = useRef<Group>(null);
  const axis = useRef<Group>(null);

  useFrame(() => {
    const id = getScene();
    const on = id === "turnFrames";
    if (root.current) {
      root.current.visible = on;
      root.current.position.y = 0;
      root.current.scale.setScalar(ROCKET_SCALE);
    }
    if (!on) return;
    if (id === "turnFrames") {
      aimArrow(axis.current, 1, 0, 0, 1.35);
      if (axis.current) axis.current.position.set(0, 0.15, 0);
    } else {
      aimArrow(axis.current, 0, 1, 0, 1.45);
      if (axis.current) axis.current.position.set(0, 0.1, 0);
    }
  });

  return (
    <group ref={root} visible={false}>
      <group ref={axis}>
        <ArrowMesh color={PALE} />
      </group>
    </group>
  );
}

function VehicleWorldMarks() {
  const wind = useRef<Group>(null);
  const thrust = useRef<Group>(null);
  const up = useRef<Group>(null);
  const side = useRef<Group>(null);
  const ghost = useRef<Mesh>(null);
  const aim = useRef<Group>(null);

  useFrame(() => {
    const id = getScene();
    const vehicle = isVehicleScene(id);
    const knobs = getKnobs();
    const pose = vehicle ? bodyAt(id, getTime(), knobs) : null;
    const nose = id === "vehNose";
    if (wind.current) wind.current.visible = id === "vehWind";
    if (thrust.current) thrust.current.visible = nose;
    if (up.current) up.current.visible = nose;
    if (side.current) side.current.visible = nose;
    if (ghost.current) ghost.current.visible = id === "vehEstimate";
    if (aim.current) aim.current.visible = id === "vehGuide" || id === "vehAuto";
    if (!pose || !vehicle) return;
    const span = viewSpan(id, knobs);
    const reach = Math.max(span.max - span.min, 1);
    const x = (pose.drift / reach) * 1.1;
    const y = viewY(pose.height, id, knobs) + NOZZLE_LIFT;
    if (wind.current && id === "vehWind") {
      // Relative wind in the climb plane: side W, down the path −v (nose stays vertical).
      const climb = Math.max(vehicleAt(id, getTime(), knobs).rate, 0);
      wind.current.position.set(x + 0.42, y + 0.4, 0.2);
      aimArrow(wind.current, knobs.wind, -climb, 0, 0.45 + knobs.wind / 30 + climb / 80);
    }
    if (nose) {
      const tilt = (knobs.lean * Math.PI) / 180;
      const cos = Math.cos(tilt);
      const sin = Math.sin(tilt);
      // Thrust along the nose; pale arrows are the vertical and side shares.
      if (thrust.current) {
        thrust.current.position.set(x, y + 0.35, 0.18);
        aimArrow(thrust.current, sin, cos, 0, 1.15);
      }
      if (up.current) {
        up.current.position.set(x - 0.22, y + 0.2, 0.12);
        aimArrow(up.current, 0, 1, 0, 0.35 + 0.7 * Math.max(cos, 0));
      }
      if (side.current) {
        side.current.position.set(x + 0.08, y + 0.12, 0.12);
        aimArrow(side.current, 1, 0, 0, 0.2 + 0.85 * Math.abs(sin));
      }
    }
    if (ghost.current) {
      ghost.current.position.set(x + 0.32, viewY(pose.estimate, id, knobs) + NOZZLE_LIFT, 0.16);
    }
    if (aim.current) {
      aim.current.position.set(x, y + 0.25, 0.16);
      aimArrow(aim.current, Math.sin(pose.aim), Math.cos(pose.aim), 0, 1.15);
    }
  });

  return (
    <group>
      <group ref={wind} visible={false}>
        <ArrowMesh color={PALE} />
      </group>
      <group ref={thrust} visible={false}>
        <ArrowMesh color={GOLD} />
      </group>
      <group ref={up} visible={false}>
        <ArrowMesh color={PALE} />
      </group>
      <group ref={side} visible={false}>
        <ArrowMesh color={PALE} />
      </group>
      <mesh ref={ghost} visible={false}>
        <sphereGeometry args={[0.07, 16, 12]} />
        <meshBasicMaterial color="#8ec8e8" />
      </mesh>
      <group ref={aim} visible={false}>
        <ArrowMesh color={PALE} />
      </group>
    </group>
  );
}

function DescentCone() {
  const left = useRef<Mesh>(null);
  const right = useRef<Mesh>(null);

  useFrame(() => {
    const id = getScene();
    const on = id === "desPath";
    if (left.current) left.current.visible = on;
    if (right.current) right.current.visible = on;
    if (!on || !left.current || !right.current) return;
    const knobs = getKnobs();
    const span = viewSpan(id, knobs);
    const reach = Math.max(span.max - span.min, 1);
    const top = Math.max(span.max, 1);
    const tan = Math.tan((knobs.cone * Math.PI) / 180);
    const x = ((top * tan) / reach) * 1.1;
    const y0 = viewY(0, id, knobs);
    const y1 = viewY(top, id, knobs);
    placeConeWall(left.current, -x, y0, y1);
    placeConeWall(right.current, x, y0, y1);
  });

  return (
    <group>
      <mesh ref={left} visible={false}>
        <boxGeometry args={[0.012, 1, 0.012]} />
        <meshBasicMaterial color={PALE} transparent opacity={0.55} />
      </mesh>
      <mesh ref={right} visible={false}>
        <boxGeometry args={[0.012, 1, 0.012]} />
        <meshBasicMaterial color={PALE} transparent opacity={0.55} />
      </mesh>
    </group>
  );
}

function placeConeWall(mesh: Mesh, x: number, y0: number, y1: number): void {
  const dx = x;
  const dy = y1 - y0;
  const length = Math.max(0.2, Math.hypot(dx, dy));
  mesh.position.set(x / 2, (y0 + y1) / 2, -0.2);
  mesh.scale.set(1, length, 1);
  mesh.rotation.z = Math.atan2(dx, dy);
}

function StageGuide() {
  const scene = useScene();
  const knobs = useKnobs();
  const rig = scene === "state" || scene === "step";
  const span = viewSpan(scene, knobs);
  const restY = viewY(0, scene, knobs);
  const groundY = viewY(0, scene, knobs);
  const topY = viewY(span.max, scene, knobs);
  const ticks = altitudeTicks(span.min, span.max);
  const now = useRef<Mesh>(null);

  useFrame(() => {
    if (!now.current) return;
    const current = getScene();
    const show = current !== "state" && current !== "step" && !isTurnScene(current);
    now.current.visible = show;
    if (!show) return;
    const height = bodyAt(current, getTime(), getKnobs()).height;
    now.current.position.y = viewY(height, current, getKnobs());
  });

  if (isTurnScene(scene)) return null;
  if (scene === "fatSN" || scene === "fatMiner" || scene === "fatMargin") return null;
  if (isReliability2Scene(scene)) return null;
  if (
    scene === "engine" ||
    scene === "loopError" ||
    scene === "loopHover" ||
    scene === "loopSample" ||
    scene === "freqNotch" ||
    scene === "propEq"
  ) {
    return null;
  }

  if (rig) {
    return (
      <group position={[0, restY, 0.28]}>
        <mesh>
          <boxGeometry args={[1.8, 0.008, 0.008]} />
          <meshBasicMaterial color="#6d7c76" />
        </mesh>
      </group>
    );
  }

  const spanY = Math.max(0.2, topY - groundY);
  return (
    <group>
      <mesh position={[-1.15, groundY + spanY / 2, 0]}>
        <boxGeometry args={[0.008, spanY, 0.008]} />
        <meshBasicMaterial color="#6d7c76" />
      </mesh>
      {ticks.map((meter) => {
        const y = viewY(meter, scene, knobs);
        return (
          <group key={meter} position={[-1.15, y, 0]}>
            <mesh position={[0.08, 0, 0]}>
              <boxGeometry args={[0.14, 0.008, 0.008]} />
              <meshBasicMaterial color="#6d7c76" />
            </mesh>
          </group>
        );
      })}
      <mesh ref={now} position={[-1.15, groundY, 0]}>
        <boxGeometry args={[0.28, 0.016, 0.012]} />
        <meshBasicMaterial color="#e2a43a" />
      </mesh>
    </group>
  );
}

function FirstFrame({ target }: { target: [number, number, number] }) {
  const { gl, scene, camera, size, setSize } = useThree();
  useLayoutEffect(() => {
    const parent = gl.domElement.parentElement;
    const rect = parent ? parent.getBoundingClientRect() : null;
    if (rect && rect.width > 1 && (Math.abs(rect.width - size.width) > 1 || Math.abs(rect.height - size.height) > 1)) {
      setSize(rect.width, rect.height);
    }
    camera.lookAt(target[0], target[1], target[2]);
    const width = parent?.clientWidth || size.width;
    const height = parent?.clientHeight || size.height;
    gl.setSize(width, height, false);
    gl.render(scene, camera);
  }, [camera, gl, scene, setSize, size.width, size.height, target]);
  return null;
}

/** Keep the orbit target calm and centered so chapter switches do not jolt. */
function FollowCam({ orbit }: { orbit: RefObject<OrbitRig | null> }) {
  useFrame(() => {
    const controls = orbit.current;
    if (!controls) return;
    const scene = getScene();
    const knobs = getKnobs();
    const body = bodyAt(scene, getTime(), knobs);
    const y = viewY(body.height, scene, knobs);
    const span = viewSpan(scene, knobs);
    const reach = Math.max(span.max - span.min, 1);
    const isFatigue = scene === "fatSN" || scene === "fatMiner" || scene === "fatMargin";
    const isRig2 = isReliability2Scene(scene);
    const calmRig =
      isFatigue ||
      isRig2 ||
      scene === "engine" ||
      scene === "loopError" ||
      scene === "loopHover" ||
      scene === "loopSample" ||
      scene === "freqNotch" ||
      scene === "turnLock" ||
      scene === "turnQuat" ||
      scene === "turnGimbal" ||
      scene === "propEq";
    const x = calmRig ? 0 : isVehicleScene(scene) || isDescentScene(scene) ? (body.drift / reach) * 0.8 : 0;
    let aimY = 0.05;
    if (scene === "state" || scene === "step") {
      // Midpoint of the hanging mass range and top mount bar (CEILING = 1.62).
      aimY = 0.23;
    } else if (isTurnScene(scene) || calmRig) {
      aimY = 0.05;
    } else {
      // Stay on a steady horizon while inside the frustum; gently follow only near edges.
      const center = y + NOZZLE_LIFT;
      aimY = Math.max(-0.25, Math.min(0.45, center * 0.35));
    }
    controls.target.x += (x - controls.target.x) * 0.1;
    controls.target.y += (aimY - controls.target.y) * 0.1;
    controls.target.z += (0 - controls.target.z) * 0.1;
    controls.update();
  });
  return null;
}

function webglOk(): boolean {
  try {
    const canvas = document.createElement("canvas");
    return Boolean(canvas.getContext("webgl") || canvas.getContext("experimental-webgl"));
  } catch {
    return false;
  }
}

export function Viewport({ onBodyDrag }: { onBodyDrag?: () => void }) {
  const orbit = useRef<OrbitRig | null>(null);
  const [ok] = useState(webglOk);

  if (!ok) {
    return (
      <div className="stage-fallback" role="img" aria-label="3D view unavailable">
        <p>This browser cannot draw the 3D stage.</p>
        <p>The chart and knobs still run the lesson.</p>
      </div>
    );
  }

  return (
    <Canvas
      camera={CAMERA}
      gl={{ antialias: true, alpha: false }}
      style={{ cursor: "grab" }}
      onCreated={({ gl }) => {
        gl.setClearColor(NIGHT, 1);
        gl.domElement.style.cursor = "grab";
      }}
    >
      <color attach="background" args={[NIGHT]} />
      <ambientLight intensity={0.38} />
      <directionalLight position={[4, 6, 3]} intensity={3.4} color="#fff6ea" />
      <directionalLight position={[-3.5, 1.2, -2]} intensity={0.55} color="#9aafc2" />
      <Environment resolution={256} frames={1} environmentIntensity={1.15}>
        <Lightformer form="rect" intensity={2.4} color="#fff3df" position={[2.4, 2.4, 2.6]} scale={[3.2, 2.2, 1]} />
        <Lightformer form="rect" intensity={0.9} color="#8ea6bb" position={[-3.2, 1, -2]} scale={[4, 1.6, 1]} />
        <Lightformer form="rect" intensity={1.3} color="#ffffff" position={[0, 3.4, -2]} scale={[5, 1.4, 1]} />
      </Environment>
      <FirstFrame target={TARGET} />
      <FollowCam orbit={orbit} />
      <Picture orbit={orbit} onBodyDrag={onBodyDrag} />
      <StageGuide />
      <OrbitControls ref={orbit} enablePan={false} minPolarAngle={POLAR} maxPolarAngle={POLAR} target={TARGET} />
    </Canvas>
  );
}
