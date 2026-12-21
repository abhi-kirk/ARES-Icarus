import { useFrame } from "@react-three/fiber";
import { RoundedBox } from "@react-three/drei";
import { useRef } from "react";
import type { Group, Mesh, MeshPhysicalMaterial } from "three";
import { interferencePf, sampleInverseNormal24 } from "../reliabilityPlant";
import { getKnobs, getScene } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const RAIL = "#334155";
const RAIL_LIT = "#475569";
const GHOST = "#cbd5e1";

const MU_L = 100;
const SIGMA_R = 12;
const S0 = 50;
const S1 = 250;
const X0 = -1.25;
const X1 = 1.25;
const Z24 = sampleInverseNormal24();
// 7 and 24 are coprime, so this permutation is a fixed shuffle of the load quantiles.
const PERM = Array.from({ length: 24 }, (_, i) => (i * 7) % 24);

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function mpaToX(mpa: number): number {
  const u = clamp((mpa - S0) / (S1 - S0), 0, 1);
  return X0 + u * (X1 - X0);
}

export function LoadStrengthScale({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const zone = useRef<Mesh>(null);
  const ram = useRef<Mesh>(null);
  const failBar = useRef<Mesh>(null);
  const rods = useRef<(Group | null)[]>([]);
  const pulses = useRef<(Mesh | null)[]>([]);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame((state) => {
    const scene = getScene();
    const on = scene === "fatMargin";
    if (root.current) root.current.visible = on;
    if (!on) return;

    const knobs = getKnobs();
    const muR = MU_L * knobs.relFS;
    const loadTail = MU_L + 2 * knobs.relScatter;
    const pulse = 0.5 + 0.5 * Math.sin(state.clock.elapsedTime * 2.2);
    const left = mpaToX(MU_L - 2 * knobs.relScatter);
    const right = mpaToX(MU_L + 2 * knobs.relScatter);
    const mid = (left + right) / 2;
    const width = Math.max(0.08, right - left);

    if (zone.current) {
      zone.current.position.x = mid;
      zone.current.scale.x = width;
      const mat = zone.current.material as MeshPhysicalMaterial;
      mat.opacity = 0.16 + 0.12 * pulse;
    }
    if (ram.current) {
      ram.current.position.set(mid, 0.72 + 0.03 * pulse, 0);
      ram.current.scale.x = width;
    }

    for (let i = 0; i < 24; i++) {
      const rod = rods.current[i];
      if (!rod) continue;
      const strength = muR + SIGMA_R * Z24[i];
      const load = MU_L + knobs.relScatter * Z24[PERM[i]];
      const broken = loadTail > strength || load > strength;
      const radius = 0.022 + 0.02 * clamp((strength - 70) / 140, 0, 1);
      rod.position.x = mpaToX(strength);
      rod.scale.set(radius / 0.032, 1, radius / 0.032);
      const upper = rod.children[0] as Mesh;
      const lower = rod.children[1] as Mesh;
      if (upper) upper.position.y = broken ? 0.3 : 0.22;
      if (lower) lower.position.y = broken ? -0.3 : -0.22;
      const color = broken ? FAIL : AMBER;
      for (const child of [upper, lower]) {
        if (!child) continue;
        const mat = child.material as MeshPhysicalMaterial;
        mat.color.set(color);
        mat.emissive.set(broken ? FAIL : "#000000");
        mat.emissiveIntensity = broken ? 0.45 : 0;
      }
    }

    for (let i = 0; i < 12; i++) {
      const mark = pulses.current[i];
      if (!mark) continue;
      const u = (i + 0.5) / 12;
      mark.position.set(left + u * width, 0.02 + 0.04 * Math.sin(state.clock.elapsedTime * 2.2 + i * 0.4), 0.08);
      const mat = mark.material as MeshPhysicalMaterial;
      mat.opacity = 0.28 + 0.35 * pulse;
    }

    if (failBar.current) {
      const pf = clamp(interferencePf(knobs.relFS, knobs.relScatter).pf, 0, 1);
      const sliver = pf > 0.001 ? Math.max(pf, 0.012) : 0;
      failBar.current.scale.x = Math.max(0.001, sliver * (X1 - X0));
      failBar.current.position.x = X0 + failBar.current.scale.x / 2;
      failBar.current.visible = sliver > 0;
    }
  });

  return (
    <group ref={root} position={[0, 0.05, 0]} visible={false}>
      <RoundedBox args={[2.62, 0.08, 0.22]} radius={0.016} smoothness={3} position={[0, 0.65, 0]} {...handlers}>
        <meshPhysicalMaterial color={RAIL} metalness={0.58} roughness={0.3} />
      </RoundedBox>
      <RoundedBox args={[2.62, 0.08, 0.22]} radius={0.016} smoothness={3} position={[0, -0.55, 0]} {...handlers}>
        <meshPhysicalMaterial color={RAIL_LIT} metalness={0.56} roughness={0.32} />
      </RoundedBox>
      <RoundedBox args={[0.1, 1.28, 0.2]} radius={0.016} smoothness={3} position={[-1.25, 0.05, 0]} {...handlers}>
        <meshPhysicalMaterial color={RAIL} metalness={0.6} roughness={0.28} />
      </RoundedBox>
      <RoundedBox args={[0.1, 1.28, 0.2]} radius={0.016} smoothness={3} position={[1.25, 0.05, 0]} {...handlers}>
        <meshPhysicalMaterial color={RAIL} metalness={0.6} roughness={0.28} />
      </RoundedBox>

      <mesh ref={zone} position={[0, 0.05, -0.02]} {...handlers}>
        <boxGeometry args={[1, 1.05, 0.16]} />
        <meshPhysicalMaterial color={SKY} metalness={0.12} roughness={0.34} transparent opacity={0.22} depthWrite={false} />
      </mesh>
      <mesh ref={ram} position={[0, 0.72, 0]} {...handlers}>
        <boxGeometry args={[1, 0.05, 0.18]} />
        <meshPhysicalMaterial color={SKY} metalness={0.45} roughness={0.28} transparent opacity={0.7} />
      </mesh>

      {Array.from({ length: 12 }, (_, i) => (
        <mesh
          key={`p${i}`}
          ref={(node) => {
            pulses.current[i] = node;
          }}
        >
          <sphereGeometry args={[0.028, 10, 8]} />
          <meshPhysicalMaterial color={SKY} metalness={0.2} roughness={0.3} transparent opacity={0.45} />
        </mesh>
      ))}

      {Array.from({ length: 24 }, (_, i) => (
        <group
          key={`r${i}`}
          ref={(node) => {
            rods.current[i] = node;
          }}
        >
          <mesh position={[0, 0.22, 0]} {...handlers}>
            <cylinderGeometry args={[0.032, 0.032, 0.42, 12]} />
            <meshPhysicalMaterial color={AMBER} metalness={0.55} roughness={0.28} />
          </mesh>
          <mesh position={[0, -0.22, 0]} {...handlers}>
            <cylinderGeometry args={[0.032, 0.032, 0.42, 12]} />
            <meshPhysicalMaterial color={AMBER} metalness={0.55} roughness={0.28} />
          </mesh>
        </group>
      ))}

      <mesh position={[0, -0.78, 0]}>
        <boxGeometry args={[2.5, 0.018, 0.04]} />
        <meshPhysicalMaterial color={GHOST} metalness={0.2} roughness={0.4} transparent opacity={0.35} />
      </mesh>
      <mesh ref={failBar} position={[X0, -0.78, 0.01]}>
        <boxGeometry args={[1, 0.028, 0.05]} />
        <meshPhysicalMaterial color={FAIL} metalness={0.3} roughness={0.32} emissive={FAIL} emissiveIntensity={0.35} />
      </mesh>
    </group>
  );
}
