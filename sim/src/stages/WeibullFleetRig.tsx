import { useFrame } from "@react-three/fiber";
import { RoundedBox } from "@react-three/drei";
import { useRef } from "react";
import type { Group, Mesh, MeshPhysicalMaterial } from "three";
import { censorLives, fleetLives } from "../reliabilityPlant2";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const STEEL = "#64748b";
const STEEL_LIT = "#94a3b8";
const BAY = "#475569";
const GHOST = "#cbd5e1";
const DIM = "#1e293b";

const FLEET = 20;
const LIVES = censorLives();
const T_MAX = 42.3;
const BAR_X0 = -1.18;
const BAR_X1 = 1.18;
const WALL_C0 = 6;
const WALL_C1 = 28;

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function lifeToX(life: number): number {
  return BAR_X0 + (clamp(life, 0, T_MAX) / T_MAX) * (BAR_X1 - BAR_X0);
}

function cutoffToX(cutoff: number): number {
  const u = clamp((cutoff - WALL_C0) / (WALL_C1 - WALL_C0), 0, 1);
  return lifeToX(WALL_C0) + u * (lifeToX(WALL_C1) - lifeToX(WALL_C0));
}

function paint(mesh: Mesh | null, color: string, glow: number, opacity = 1) {
  if (!mesh) return;
  const mat = mesh.material as MeshPhysicalMaterial;
  mat.color.set(color);
  mat.emissive.set(glow > 0 ? color : "#000000");
  mat.emissiveIntensity = glow;
  mat.opacity = opacity;
  mat.transparent = opacity < 1;
}

export function WeibullFleetRig({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const rack = useRef<Group>(null);
  const wall = useRef<Group>(null);
  const tubes = useRef<(Group | null)[]>([]);
  const bodies = useRef<(Mesh | null)[]>([]);
  const bars = useRef<(Mesh | null)[]>([]);
  const dots = useRef<(Mesh | null)[]>([]);
  const opens = useRef<(Mesh | null)[]>([]);
  const cutoff = useRef<Mesh>(null);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame((state) => {
    const scene = getScene();
    const onRack = scene === "weibHazard" || scene === "weibSurvival";
    const onWall = scene === "weibCensor";
    const on = onRack || onWall;
    if (root.current) root.current.visible = on;
    if (rack.current) rack.current.visible = onRack;
    if (wall.current) wall.current.visible = onWall;
    if (!on) return;

    const knobs = getKnobs();
    const t = getTime();
    const pulse = 0.5 + 0.5 * Math.sin(state.clock.elapsedTime * 2.4);

    if (onRack) {
      const lives = fleetLives(knobs.weibBeta, knobs.weibEta);
      for (let i = 0; i < FLEET; i++) {
        const tube = tubes.current[i];
        if (!tube) continue;
        const failed = t >= lives[i];
        tube.position.y = (i < 10 ? 0.34 : -0.28) + (failed ? -0.08 : 0);
        paint(bodies.current[i], failed ? FAIL : SKY, failed ? 0.42 : 0.28 + 0.1 * pulse, failed ? 0.72 : 1);
      }
    }

    if (onWall) {
      const c = knobs.censorAt;
      const wallX = cutoffToX(c);
      if (cutoff.current) {
        cutoff.current.position.x = wallX;
        const mat = cutoff.current.material as MeshPhysicalMaterial;
        mat.emissiveIntensity = 0.5 + 0.28 * pulse;
      }
      for (let i = 0; i < FLEET; i++) {
        const life = LIVES[i];
        const y = 0.8 - i * 0.084;
        const failed = life <= c;
        const end = failed ? lifeToX(life) : BAR_X1;
        const width = Math.max(0.05, end - BAR_X0);
        const bar = bars.current[i];
        if (bar) {
          bar.position.set(BAR_X0 + width / 2, y, 0.02);
          bar.scale.x = width;
          paint(bar, failed ? AMBER : SKY, failed ? 0.16 : 0.22);
        }
        const dot = dots.current[i];
        if (dot) {
          dot.visible = failed;
          dot.position.set(lifeToX(life), y, 0.07);
        }
        const open = opens.current[i];
        if (open) {
          open.visible = !failed;
          open.position.set(BAR_X1 + 0.035, y, 0.04);
        }
      }
    }
  });

  return (
    <group ref={root} position={[0, 0.02, 0]} visible={false}>
      <group ref={rack} {...handlers}>
        <RoundedBox args={[2.46, 1.42, 0.08]} radius={0.02} smoothness={3} position={[0, 0.02, -0.38]}>
          <meshPhysicalMaterial color={BAY} metalness={0.58} roughness={0.3} />
        </RoundedBox>
        <RoundedBox args={[2.46, 0.08, 0.72]} radius={0.014} smoothness={3} position={[0, -0.7, 0.02]}>
          <meshPhysicalMaterial color={STEEL} metalness={0.6} roughness={0.28} />
        </RoundedBox>
        {Array.from({ length: FLEET }, (_, i) => {
          const col = i % 10;
          const row = Math.floor(i / 10);
          const x = -1.08 + col * 0.24;
          const y = row === 0 ? 0.34 : -0.28;
          const z = row === 0 ? 0.22 : -0.16;
          return (
            <group
              key={`u${i}`}
              position={[x, y, z]}
              ref={(node) => {
                tubes.current[i] = node;
              }}
            >
              <mesh
                ref={(node) => {
                  bodies.current[i] = node;
                }}
              >
                <cylinderGeometry args={[0.062, 0.07, 0.5, 16]} />
                <meshPhysicalMaterial color={SKY} metalness={0.58} roughness={0.28} emissive={SKY} emissiveIntensity={0.28} />
              </mesh>
              <mesh position={[0, 0.29, 0]}>
                <cylinderGeometry args={[0.03, 0.062, 0.09, 14]} />
                <meshPhysicalMaterial color={STEEL_LIT} metalness={0.62} roughness={0.26} />
              </mesh>
              <mesh position={[0, -0.29, 0]}>
                <cylinderGeometry args={[0.078, 0.078, 0.045, 14]} />
                <meshPhysicalMaterial color={DIM} metalness={0.5} roughness={0.34} />
              </mesh>
            </group>
          );
        })}
      </group>

      <group ref={wall} visible={false} {...handlers}>
        <RoundedBox args={[2.5, 1.82, 0.08]} radius={0.016} smoothness={3} position={[0, 0, -0.08]}>
          <meshPhysicalMaterial color={BAY} metalness={0.55} roughness={0.32} />
        </RoundedBox>
        {Array.from({ length: FLEET }, (_, i) => (
          <group key={`b${i}`}>
            <mesh
              ref={(node) => {
                bars.current[i] = node;
              }}
            >
              <boxGeometry args={[1, 0.046, 0.055]} />
              <meshPhysicalMaterial color={SKY} metalness={0.52} roughness={0.3} emissive={SKY} emissiveIntensity={0.18} />
            </mesh>
            <mesh
              ref={(node) => {
                dots.current[i] = node;
              }}
            >
              <sphereGeometry args={[0.034, 12, 10]} />
              <meshPhysicalMaterial color={FAIL} metalness={0.35} roughness={0.28} emissive={FAIL} emissiveIntensity={0.5} />
            </mesh>
            <mesh
              ref={(node) => {
                opens.current[i] = node;
              }}
            >
              <boxGeometry args={[0.05, 0.046, 0.055]} />
              <meshPhysicalMaterial color={GHOST} metalness={0.3} roughness={0.34} transparent opacity={0.85} />
            </mesh>
          </group>
        ))}
        <mesh ref={cutoff} position={[0, 0, 0.08]}>
          <boxGeometry args={[0.034, 1.76, 0.09]} />
          <meshPhysicalMaterial color={FAIL} metalness={0.28} roughness={0.3} emissive={FAIL} emissiveIntensity={0.6} transparent opacity={0.9} />
        </mesh>
      </group>
    </group>
  );
}
