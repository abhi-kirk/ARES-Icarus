import { useFrame } from "@react-three/fiber";
import { Line, RoundedBox } from "@react-three/drei";
import { useEffect, useMemo, useRef } from "react";
import { Color, ExtrudeGeometry, Shape, type Group, type Mesh, type MeshPhysicalMaterial } from "three";
import { hardFlights, reliabilityAt } from "../reliabilityPlant";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const STEEL = "#94a3b8";
const JAW = "#475569";
const JAW_LIT = "#64748b";
const BOLT = "#94a3b8";
const NOM_DIM = "#1e293b";
const HARD_DIM = "#78350f";
const CRACK = "#1e293b";

const tint = new Color();
const steel = new Color(STEEL);
const amber = new Color(AMBER);

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function couponHalf(upper: boolean): ExtrudeGeometry {
  const grip = 0.21;
  const gauge = 0.12;
  const shape = new Shape();
  if (upper) {
    shape.moveTo(-gauge, 0);
    shape.lineTo(gauge, 0);
    shape.lineTo(gauge, 0.28);
    shape.quadraticCurveTo(gauge + 0.02, 0.4, grip, 0.5);
    shape.lineTo(grip, 0.675);
    shape.lineTo(-grip, 0.675);
    shape.lineTo(-grip, 0.5);
    shape.quadraticCurveTo(-(gauge + 0.02), 0.4, -gauge, 0.28);
    shape.closePath();
  } else {
    shape.moveTo(-grip, -0.675);
    shape.lineTo(grip, -0.675);
    shape.lineTo(grip, -0.5);
    shape.quadraticCurveTo(grip - 0.02, -0.4, gauge, -0.28);
    shape.lineTo(gauge, 0);
    shape.lineTo(-gauge, 0);
    shape.lineTo(-gauge, -0.28);
    shape.quadraticCurveTo(-(grip - 0.02), -0.4, -grip, -0.5);
    shape.closePath();
  }
  const geometry = new ExtrudeGeometry(shape, {
    depth: 0.12,
    bevelEnabled: true,
    bevelThickness: 0.012,
    bevelSize: 0.01,
    bevelSegments: 3,
    curveSegments: 14,
    steps: 1,
  });
  geometry.translate(0, 0, -0.06);
  return geometry;
}

function Jaw({ y, handlers }: { y: number; handlers: DragHandlers }) {
  return (
    <group position={[0, y, 0]}>
      <RoundedBox args={[0.78, 0.1, 0.28]} radius={0.018} smoothness={3} {...handlers}>
        <meshPhysicalMaterial color={JAW} metalness={0.62} roughness={0.28} />
      </RoundedBox>
      <RoundedBox args={[0.62, 0.06, 0.22]} radius={0.012} smoothness={3} position={[0, y > 0 ? -0.07 : 0.07, 0]} {...handlers}>
        <meshPhysicalMaterial color={JAW_LIT} metalness={0.58} roughness={0.3} />
      </RoundedBox>
      {[-0.28, 0.28].map((x) => (
        <mesh key={x} position={[x, 0, 0.15]} rotation={[Math.PI / 2, 0, 0]}>
          <cylinderGeometry args={[0.028, 0.028, 0.05, 12]} />
          <meshPhysicalMaterial color={BOLT} metalness={0.7} roughness={0.22} />
        </mesh>
      ))}
    </group>
  );
}

export function FatigueCouponRig({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const upperJaw = useRef<Group>(null);
  const upperHalf = useRef<Group>(null);
  const lowerMesh = useRef<Mesh>(null);
  const upperMesh = useRef<Mesh>(null);
  const crack = useRef<Mesh>(null);
  const tip = useRef<Group>(null);
  const faceLo = useRef<Mesh>(null);
  const faceHi = useRef<Mesh>(null);
  const fleet = useRef<Group>(null);
  const bars = useRef<(Mesh | null)[]>([]);
  const lowerGeo = useMemo(() => couponHalf(false), []);
  const upperGeo = useMemo(() => couponHalf(true), []);
  useEffect(() => {
    return () => {
      lowerGeo.dispose();
      upperGeo.dispose();
    };
  }, [lowerGeo, upperGeo]);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame(() => {
    const scene = getScene();
    const onSN = scene === "fatSN";
    const onMiner = scene === "fatMiner";
    const on = onSN || onMiner;
    if (root.current) root.current.visible = on;
    if (!on) return;

    const knobs = getKnobs();
    const t = getTime();
    const here = reliabilityAt(scene, t, knobs);
    const damageFrac = onSN ? here.damage / 100 : here.damage;
    const crackFrac = clamp(damageFrac, 0, 1);
    const failed = damageFrac >= 1;
    const flags = onMiner ? hardFlights(knobs.hardCount) : null;
    const hardNow = Boolean(flags && flags[Math.min(20, Math.max(1, Math.ceil(t)))]);
    const stress = onSN ? knobs.relStress : hardNow ? knobs.hardStress : 100;
    const stressFrac = clamp((stress - 80) / 140, 0, 1);
    const amp = 0.015 + 0.04 * stressFrac;
    const stretch = failed ? 0 : Math.sin(t * 2.4) * amp;
    const lift = failed ? 0.22 : stretch;
    const hot = onSN ? knobs.relStress >= 180 : hardNow;

    if (upperJaw.current) upperJaw.current.position.y = 0.78 + lift;
    if (upperHalf.current) upperHalf.current.position.y = lift;

    const metal = tint.copy(steel).lerp(amber, hot ? 0.45 + 0.25 * stressFrac : 0.12 * stressFrac);
    if (lowerMesh.current) (lowerMesh.current.material as MeshPhysicalMaterial).color.copy(metal);
    if (upperMesh.current) (upperMesh.current.material as MeshPhysicalMaterial).color.copy(metal);

    if (crack.current) {
      crack.current.visible = crackFrac > 0.01 && !failed;
      const width = Math.max(0.02, 0.24 * crackFrac);
      crack.current.scale.set(width / 0.24, 1, 1);
      crack.current.position.set(0.12 - width / 2, 0, 0.078);
    }
    if (tip.current) {
      tip.current.visible = crackFrac > 0.01 && !failed;
      tip.current.position.set(0.12 - 0.24 * crackFrac, 0, 0.075);
    }
    if (faceLo.current) faceLo.current.visible = failed;
    if (faceHi.current) {
      faceHi.current.visible = failed;
      faceHi.current.position.y = lift;
    }

    if (fleet.current) fleet.current.visible = onMiner;
    if (onMiner && flags) {
      const flown = Math.floor(t + 1e-9);
      for (let i = 0; i < 20; i++) {
        const bar = bars.current[i];
        if (!bar) continue;
        const hard = flags[i + 1];
        const done = i + 1 <= flown;
        const height = hard ? 0.28 : 0.1;
        bar.scale.y = height / 0.28;
        bar.position.y = -1.1 + height / 2;
        const mat = bar.material as MeshPhysicalMaterial;
        if (hard) mat.color.set(done ? AMBER : HARD_DIM);
        else mat.color.set(done ? SKY : NOM_DIM);
      }
    }
  });

  return (
    <group ref={root} position={[0, 0.05, 0]} visible={false}>
      <group ref={upperJaw}>
        <Jaw y={0} handlers={handlers} />
      </group>
      <Jaw y={-0.78} handlers={handlers} />

      <mesh ref={lowerMesh} geometry={lowerGeo} {...handlers}>
        <meshPhysicalMaterial color={STEEL} metalness={0.64} roughness={0.26} />
      </mesh>
      <group ref={upperHalf}>
        <mesh ref={upperMesh} geometry={upperGeo} {...handlers}>
          <meshPhysicalMaterial color={STEEL} metalness={0.64} roughness={0.26} />
        </mesh>
      </group>

      <mesh ref={crack} visible={false}>
        <boxGeometry args={[0.24, 0.032, 0.05]} />
        <meshPhysicalMaterial color={CRACK} metalness={0.2} roughness={0.55} />
      </mesh>
      <group ref={tip} visible={false}>
        <Line points={[[0, -0.055, 0], [0, 0.055, 0]]} color={FAIL} lineWidth={3} />
      </group>
      <mesh ref={faceLo} position={[0, -0.01, 0.02]} visible={false}>
        <boxGeometry args={[0.26, 0.02, 0.14]} />
        <meshPhysicalMaterial color={FAIL} metalness={0.35} roughness={0.3} emissive={FAIL} emissiveIntensity={1.1} />
      </mesh>
      <mesh ref={faceHi} position={[0, 0.01, 0.02]} visible={false}>
        <boxGeometry args={[0.26, 0.02, 0.14]} />
        <meshPhysicalMaterial color={FAIL} metalness={0.35} roughness={0.3} emissive={FAIL} emissiveIntensity={1.1} />
      </mesh>

      <group ref={fleet} position={[0, -0.18, 0]} visible={false}>
        <mesh position={[0, -1.1, 0]}>
          <boxGeometry args={[2.16, 0.012, 0.04]} />
          <meshPhysicalMaterial color={JAW} metalness={0.5} roughness={0.34} />
        </mesh>
        {Array.from({ length: 20 }, (_, i) => {
          const x = -1.05 + (i / 19) * 2.1;
          return (
            <mesh
              key={i}
              ref={(node) => {
                bars.current[i] = node;
              }}
              position={[x, -1.05, 0]}
            >
              <boxGeometry args={[0.07, 0.28, 0.05]} />
              <meshPhysicalMaterial color={NOM_DIM} metalness={0.35} roughness={0.36} />
            </mesh>
          );
        })}
      </group>
    </group>
  );
}
