import { useFrame } from "@react-three/fiber";
import { useEffect, useMemo, useRef } from "react";
import {
  AdditiveBlending,
  DoubleSide,
  LatheGeometry,
  Vector2,
  type Group,
  type Mesh,
  type MeshBasicMaterial,
  type MeshPhysicalMaterial,
} from "three";
import { descentAt, missOutcome } from "../descentPlant";
import { propAt } from "../propellantPlant";
import { bodyAt, viewSpan, type Knobs, type SceneId } from "../scenes";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const STEEL = "#94a3b8";
const GLASS = "#cbd5e1";
const BURN = 4;
const EQ_MASS = 4000;

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function viewY(height: number, scene: SceneId, knobs: Knobs): number {
  const span = viewSpan(scene, knobs);
  const fraction = (height - span.min) / Math.max(span.max - span.min, 1e-6);
  return -1.0 + fraction * 1.9;
}

function raoBell(): LatheGeometry {
  const profile: Vector2[] = [];
  for (let i = 0; i <= 18; i++) {
    const u = i / 18;
    const radius = 0.02 + 0.048 * Math.sqrt(u);
    profile.push(new Vector2(radius, -0.13 * u));
  }
  return new LatheGeometry(profile, 22);
}

function noseCone(): LatheGeometry {
  return new LatheGeometry(
    [new Vector2(0.0, 0.22), new Vector2(0.04, 0.16), new Vector2(0.09, 0.06), new Vector2(0.105, 0.0)],
    20,
  );
}

export function TankCutawayRocket({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const fuel = useRef<Mesh>(null);
  const flame = useRef<Mesh>(null);
  const ring = useRef<Mesh>(null);
  const bell = useMemo(raoBell, []);
  const nose = useMemo(noseCone, []);
  useEffect(() => {
    return () => {
      bell.dispose();
      nose.dispose();
    };
  }, [bell, nose]);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame((state) => {
    const scene = getScene();
    const on = scene === "mass" || scene === "propEq" || scene === "desMiss";
    if (root.current) root.current.visible = on;
    if (!on) return;

    const knobs = getKnobs();
    const t = getTime();
    const body = bodyAt(scene, t, knobs);
    let fuelFrac = 1;
    let tankScale = 1;
    let y = 0.05;

    if (scene === "mass") {
      fuelFrac = Math.max(0, 1 - t / BURN);
      y = viewY(body.height, scene, knobs) + 0.52;
    } else if (scene === "propEq") {
      const sample = propAt("propEq", t, knobs);
      const mf = EQ_MASS / Math.max(knobs.ratio, 1e-6);
      const prop0 = Math.max(EQ_MASS - mf, 1e-6);
      fuelFrac = clamp((sample.mass - mf) / prop0, 0, 1);
      tankScale = 0.72 + ((clamp(knobs.ratio, 1.5, 8) - 1.5) / 6.5) * 0.7;
      y = 0.02;
    } else {
      const sample = descentAt("desMiss", t, knobs);
      const start = knobs.cause >= 0.5 ? 2 : Math.max(knobs.fuel, 1e-6);
      fuelFrac = clamp(sample.reference / start, 0, 1);
      y = viewY(body.height, scene, knobs) + 0.52;
    }

    if (root.current) {
      root.current.position.set(0, y, 0);
      root.current.scale.set(1, tankScale, 1);
    }
    if (fuel.current) {
      const height = Math.max(0.04, 0.62 * fuelFrac);
      fuel.current.scale.y = height / 0.62;
      fuel.current.position.y = -0.28 + height / 2;
      fuel.current.visible = fuelFrac > 0.01;
    }
    if (flame.current) {
      const power = body.flame;
      flame.current.visible = power > 0.02;
      flame.current.scale.set(0.7 + power * 0.5, 0.45 + power * 0.9, 0.7 + power * 0.5);
      const mat = flame.current.material as MeshBasicMaterial;
      mat.opacity = 0.25 + power * 0.55;
    }
    if (ring.current) {
      const outcome = scene === "desMiss" ? missOutcome(knobs) : null;
      const flash = Boolean(outcome && outcome.status !== "soft" && body.height <= 0.05);
      ring.current.visible = flash;
      if (flash) {
        const pulse = 0.55 + 0.45 * Math.sin(state.clock.elapsedTime * 7);
        const mat = ring.current.material as MeshPhysicalMaterial;
        mat.opacity = 0.35 + 0.5 * pulse;
        ring.current.scale.setScalar(0.9 + 0.12 * pulse);
        ring.current.position.y = viewY(0, scene, knobs) - y + 0.02;
      }
    }
  });

  return (
    <group ref={root} visible={false}>
      <mesh {...handlers}>
        <cylinderGeometry args={[0.11, 0.11, 0.78, 28, 1, true]} />
        <meshPhysicalMaterial
          color={GLASS}
          metalness={0.12}
          roughness={0.18}
          transparent
          opacity={0.22}
          side={DoubleSide}
          depthWrite={false}
        />
      </mesh>
      <mesh position={[0, 0.02, 0]}>
        <cylinderGeometry args={[0.078, 0.078, 0.62, 20, 1, true]} />
        <meshPhysicalMaterial color={STEEL} metalness={0.45} roughness={0.34} transparent opacity={0.18} side={DoubleSide} />
      </mesh>
      <mesh ref={fuel} position={[0, 0.03, 0]} {...handlers}>
        <cylinderGeometry args={[0.07, 0.07, 0.62, 20]} />
        <meshPhysicalMaterial color={AMBER} metalness={0.35} roughness={0.32} emissive={AMBER} emissiveIntensity={0.18} />
      </mesh>
      <mesh geometry={nose} position={[0, 0.39, 0]} {...handlers}>
        <meshPhysicalMaterial color={STEEL} metalness={0.62} roughness={0.26} />
      </mesh>
      <mesh position={[0, -0.42, 0]}>
        <cylinderGeometry args={[0.118, 0.11, 0.1, 24]} />
        <meshPhysicalMaterial color="#64748b" metalness={0.58} roughness={0.3} />
      </mesh>
      <mesh geometry={bell} position={[0, -0.47, 0]}>
        <meshPhysicalMaterial color="#8d8478" metalness={0.7} roughness={0.28} side={DoubleSide} />
      </mesh>
      {[0, Math.PI / 2, Math.PI, (3 * Math.PI) / 2].map((angle) => (
        <mesh key={angle} position={[Math.cos(angle) * 0.13, -0.28, Math.sin(angle) * 0.13]} rotation={[0, -angle, 0]}>
          <boxGeometry args={[0.05, 0.16, 0.012]} />
          <meshPhysicalMaterial color={SKY} metalness={0.5} roughness={0.32} />
        </mesh>
      ))}
      <mesh ref={flame} position={[0, -0.68, 0]} rotation={[Math.PI, 0, 0]}>
        <coneGeometry args={[0.045, 0.28, 16]} />
        <meshBasicMaterial color={AMBER} transparent opacity={0.7} blending={AdditiveBlending} depthWrite={false} />
      </mesh>
      <mesh ref={ring} rotation={[-Math.PI / 2, 0, 0]} visible={false}>
        <ringGeometry args={[0.28, 0.4, 36]} />
        <meshPhysicalMaterial color={FAIL} metalness={0.2} roughness={0.35} transparent opacity={0.7} emissive={FAIL} emissiveIntensity={0.8} />
      </mesh>
    </group>
  );
}
