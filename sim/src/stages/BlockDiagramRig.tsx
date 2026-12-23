import { useFrame } from "@react-three/fiber";
import { RoundedBox } from "@react-three/drei";
import { useEffect, useMemo, useRef } from "react";
import { DoubleSide, LatheGeometry, Vector2, type Group, type Mesh, type MeshPhysicalMaterial } from "three";
import { getKnobs, getScene } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const STEEL = "#64748b";
const STEEL_LIT = "#94a3b8";
const BAY = "#475569";
const DIM = "#334155";

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function raoBell(): LatheGeometry {
  const profile: Vector2[] = [];
  for (let i = 0; i <= 20; i++) {
    const u = i / 20;
    profile.push(new Vector2(0.028 + 0.078 * Math.sqrt(u), -0.16 * u));
  }
  return new LatheGeometry(profile, 22);
}

function paint(mesh: Mesh | null, color: string, glow: number) {
  if (!mesh) return;
  const mat = mesh.material as MeshPhysicalMaterial;
  mat.color.set(color);
  mat.emissive.set(glow > 0 ? color : "#000000");
  mat.emissiveIntensity = glow;
}

export function BlockDiagramRig({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const series = useRef<Group>(null);
  const parallel = useRef<Group>(null);
  const octa = useRef<Group>(null);
  const blocks = useRef<(Mesh | null)[]>([]);
  const seriesFlow = useRef<(Mesh | null)[]>([]);
  const downBus = useRef<Mesh>(null);
  const lanes = useRef<(Mesh | null)[]>([]);
  const laneFlow = useRef<(Mesh | null)[]>([]);
  const taps = useRef<(Mesh | null)[]>([]);
  const trunk = useRef<Mesh>(null);
  const bells = useRef<(Mesh | null)[]>([]);
  const bell = useMemo(raoBell, []);
  useEffect(() => {
    return () => {
      bell.dispose();
    };
  }, [bell]);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame((state) => {
    const scene = getScene();
    const onSeries = scene === "sysSeries";
    const onParallel = scene === "sysParallel";
    const onKofN = scene === "sysKofN";
    const on = onSeries || onParallel || onKofN;
    if (root.current) root.current.visible = on;
    if (series.current) series.current.visible = onSeries;
    if (parallel.current) parallel.current.visible = onParallel;
    if (octa.current) octa.current.visible = onKofN;
    if (!on) return;

    const knobs = getKnobs();
    const pulse = 0.5 + 0.5 * Math.sin(state.clock.elapsedTime * 3.2);

    if (onSeries) {
      const n = Math.max(1, Math.min(20, Math.round(knobs.chainLen)));
      const compact = n > 12;
      const span = 2.08;
      const width = compact ? span / n - 0.01 : Math.min(0.2, span / n - 0.028);
      const mid = Math.floor((n - 1) / 2);
      for (let i = 0; i < 20; i++) {
        const block = blocks.current[i];
        if (!block) continue;
        const live = i < n;
        block.visible = live;
        if (!live) continue;
        const x = -span / 2 + (i + 0.5) * (span / n);
        block.position.set(x, 0.04, 0.04);
        block.scale.set(width / 0.16, compact ? 0.78 : 1, 1);
        const broken = i === mid;
        const downstream = i > mid;
        if (broken) paint(block, pulse > 0.55 ? FAIL : AMBER, 0.32 + 0.42 * pulse);
        else if (downstream) paint(block, STEEL, 0.04);
        else paint(block, SKY, 0.26);
      }
      for (let i = 0; i < 21; i++) {
        const flow = seriesFlow.current[i];
        if (!flow) continue;
        const live = i <= n;
        flow.visible = live;
        if (!live) continue;
        const left = i === 0 ? -1.18 : -span / 2 + i * (span / n);
        const right = i === n ? 1.18 : -span / 2 + i * (span / n);
        const x0 = i === 0 ? -1.11 : left;
        const x1 = i === n ? 1.11 : right;
        const widthFlow = Math.max(0.04, x1 - x0);
        flow.position.set((x0 + x1) / 2, 0.04, 0.24);
        flow.scale.set(widthFlow, 1.6, 1.6);
        const livePower = i <= mid;
        paint(flow, livePower ? SKY : DIM, livePower ? 0.7 + 0.2 * pulse : 0.04);
      }
      paint(downBus.current, STEEL, 0.06);
    }

    if (onParallel) {
      const m = Math.max(1, Math.min(5, Math.round(knobs.redCount)));
      for (let i = 0; i < 5; i++) {
        const lane = lanes.current[i];
        const flow = laneFlow.current[i];
        const tap = taps.current[i];
        const live = i < m;
        if (lane) lane.visible = live;
        if (flow) flow.visible = live;
        if (tap) tap.visible = live;
        if (!live) continue;
        const y = ((m - 1) / 2 - i) * 0.3;
        if (lane) {
          lane.position.y = y;
          paint(lane, SKY, 0.24 + 0.1 * pulse);
        }
        if (flow) {
          flow.position.set(0, y, 0.16);
          paint(flow, SKY, 0.62 + 0.18 * pulse);
        }
        if (tap) {
          const top = 0.86;
          const height = Math.max(0.08, top - y);
          tap.position.set(0, y + height / 2, 0.08);
          tap.scale.y = height;
          paint(tap, AMBER, 0.22 + 1.1 * knobs.ccfBeta);
        }
      }
      if (trunk.current) {
        const mat = trunk.current.material as MeshPhysicalMaterial;
        mat.emissiveIntensity = 0.16 + 1.6 * knobs.ccfBeta;
        mat.opacity = 0.6 + 0.35 * knobs.ccfBeta;
      }
    }

    if (onKofN) {
      const k = Math.max(6, Math.min(9, Math.round(knobs.kReq)));
      const out = 9 - k;
      for (let i = 0; i < 9; i++) {
        const failed = i > 0 && i <= out;
        paint(bells.current[i], failed ? (out >= 3 ? FAIL : AMBER) : SKY, failed ? 0.34 + 0.18 * pulse : 0.28);
      }
    }
  });

  return (
    <group ref={root} position={[0, 0.04, 0]} visible={false}>
      <group ref={series} {...handlers}>
        <RoundedBox args={[0.14, 0.92, 0.34]} radius={0.018} smoothness={3} position={[-1.18, 0.04, 0]}>
          <meshPhysicalMaterial color={BAY} metalness={0.6} roughness={0.28} />
        </RoundedBox>
        <mesh ref={downBus} position={[1.18, 0.04, 0]}>
          <boxGeometry args={[0.14, 0.92, 0.34]} />
          <meshPhysicalMaterial color={STEEL} metalness={0.58} roughness={0.3} />
        </mesh>
        <mesh position={[0, 0.04, -0.1]}>
          <boxGeometry args={[2.3, 0.07, 0.1]} />
          <meshPhysicalMaterial color={STEEL_LIT} metalness={0.55} roughness={0.3} />
        </mesh>
        {Array.from({ length: 20 }, (_, i) => (
          <RoundedBox
            key={`s${i}`}
            args={[0.16, 0.38, 0.26]}
            radius={0.028}
            smoothness={3}
            ref={(node) => {
              blocks.current[i] = node;
            }}
          >
            <meshPhysicalMaterial color={SKY} metalness={0.56} roughness={0.28} emissive={SKY} emissiveIntensity={0.22} />
          </RoundedBox>
        ))}
        {Array.from({ length: 21 }, (_, i) => (
          <mesh
            key={`f${i}`}
            ref={(node) => {
              seriesFlow.current[i] = node;
            }}
          >
            <boxGeometry args={[1, 0.036, 0.036]} />
            <meshPhysicalMaterial color={SKY} metalness={0.35} roughness={0.28} emissive={SKY} emissiveIntensity={0.5} />
          </mesh>
        ))}
      </group>

      <group ref={parallel} visible={false} {...handlers}>
        <RoundedBox args={[0.14, 1.62, 0.34]} radius={0.018} smoothness={3} position={[-1.14, 0, 0]}>
          <meshPhysicalMaterial color={BAY} metalness={0.6} roughness={0.28} />
        </RoundedBox>
        <RoundedBox args={[0.14, 1.62, 0.34]} radius={0.018} smoothness={3} position={[1.14, 0, 0]}>
          <meshPhysicalMaterial color={BAY} metalness={0.6} roughness={0.28} />
        </RoundedBox>
        {Array.from({ length: 5 }, (_, i) => (
          <group key={`p${i}`}>
            <mesh
              ref={(node) => {
                lanes.current[i] = node;
              }}
            >
              <boxGeometry args={[1.92, 0.18, 0.24]} />
              <meshPhysicalMaterial color={SKY} metalness={0.54} roughness={0.28} emissive={SKY} emissiveIntensity={0.22} />
            </mesh>
            <mesh
              ref={(node) => {
                laneFlow.current[i] = node;
              }}
            >
              <boxGeometry args={[1.86, 0.03, 0.03]} />
              <meshPhysicalMaterial color={SKY} metalness={0.3} roughness={0.26} emissive={SKY} emissiveIntensity={0.6} />
            </mesh>
            <mesh
              ref={(node) => {
                taps.current[i] = node;
              }}
            >
              <boxGeometry args={[0.022, 1, 0.022]} />
              <meshPhysicalMaterial color={AMBER} metalness={0.35} roughness={0.28} emissive={AMBER} emissiveIntensity={0.3} />
            </mesh>
          </group>
        ))}
        <mesh ref={trunk} position={[0, 0.86, 0.04]}>
          <boxGeometry args={[2.24, 0.08, 0.14]} />
          <meshPhysicalMaterial color={AMBER} metalness={0.42} roughness={0.3} emissive={AMBER} emissiveIntensity={0.28} transparent opacity={0.85} />
        </mesh>
        <mesh position={[0, -0.86, 0.04]}>
          <boxGeometry args={[2.24, 0.06, 0.12]} />
          <meshPhysicalMaterial color={STEEL} metalness={0.55} roughness={0.32} />
        </mesh>
      </group>

      <group ref={octa} visible={false} {...handlers}>
        <mesh rotation={[Math.PI / 2, 0, 0]}>
          <cylinderGeometry args={[0.86, 0.9, 0.12, 36]} />
          <meshPhysicalMaterial color={BAY} metalness={0.6} roughness={0.28} />
        </mesh>
        {Array.from({ length: 9 }, (_, i) => {
          const outer = i > 0;
          const angle = outer ? ((i - 1) / 8) * Math.PI * 2 - Math.PI / 2 : 0;
          const radius = outer ? 0.54 : 0;
          return (
            <mesh
              key={`e${i}`}
              geometry={bell}
              rotation={[-Math.PI / 2, 0, 0]}
              position={[Math.cos(angle) * radius, Math.sin(angle) * radius, 0.1]}
              ref={(node) => {
                bells.current[i] = node;
              }}
            >
              <meshPhysicalMaterial color={SKY} metalness={0.64} roughness={0.26} side={DoubleSide} emissive={SKY} emissiveIntensity={0.24} />
            </mesh>
          );
        })}
      </group>
    </group>
  );
}
