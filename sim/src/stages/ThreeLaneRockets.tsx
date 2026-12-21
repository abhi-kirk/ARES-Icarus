import { useFrame } from "@react-three/fiber";
import { Line } from "@react-three/drei";
import { useRef } from "react";
import type { Group, Mesh, MeshBasicMaterial, MeshPhysicalMaterial } from "three";
import { loopRowAt, loopRowsFor } from "../loopPlant";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const PALE = "#cbd5e1";
const RAIL = "#94a3b8";

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function laneY(height: number, min: number, max: number): number {
  const fraction = (height - min) / Math.max(max - min, 1e-6);
  return -0.72 + clamp(fraction, -0.08, 1.08) * 1.42;
}

function MiniRocket({
  color,
  opacity,
  handlers,
}: {
  color: string;
  opacity: number;
  handlers: DragHandlers;
}) {
  return (
    <group {...handlers}>
      <mesh position={[0, 0.16, 0]}>
        <cylinderGeometry args={[0.055, 0.055, 0.34, 16]} />
        <meshPhysicalMaterial color={color} metalness={0.52} roughness={0.28} transparent opacity={opacity} />
      </mesh>
      <mesh position={[0, 0.38, 0]}>
        <coneGeometry args={[0.055, 0.12, 14]} />
        <meshPhysicalMaterial color={color} metalness={0.55} roughness={0.26} transparent opacity={opacity} />
      </mesh>
      <mesh position={[0, -0.04, 0]}>
        <cylinderGeometry args={[0.03, 0.048, 0.08, 14]} />
        <meshPhysicalMaterial color="#8d8478" metalness={0.68} roughness={0.28} transparent opacity={opacity} />
      </mesh>
    </group>
  );
}

export function ThreeLaneRockets({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const target = useRef<Group>(null);
  const lanes = useRef<(Group | null)[]>([]);
  const iTick = useRef<Mesh>(null);
  const led = useRef<Mesh>(null);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame(() => {
    const scene = getScene();
    const on = scene === "loopError" || scene === "loopHover" || scene === "loopSample";
    if (root.current) root.current.visible = on;
    if (!on) return;

    const knobs = getKnobs();
    const t = getTime();
    const rows = loopRowsFor(scene as "loopError" | "loopHover" | "loopSample", knobs);
    const row = loopRowAt(rows, t);
    let min = 0;
    let max = 0.4;
    for (const sample of rows) {
      if (scene === "loopError") {
        min = Math.min(min, sample.pHeight, sample.dHeight, sample.closedHeight, sample.reference);
        max = Math.max(max, sample.pHeight, sample.dHeight, sample.closedHeight, sample.reference);
      } else if (scene === "loopHover") {
        min = Math.min(min, sample.closedHeight, sample.reference);
        max = Math.max(max, sample.closedHeight, sample.reference, Math.min(sample.openHeight, 4));
      } else {
        min = Math.min(min, sample.continuous, sample.discrete, sample.reference);
        max = Math.max(max, sample.continuous, sample.discrete, sample.reference);
      }
    }
    if (max - min < 1.2) max = min + 1.2;

    if (target.current) target.current.position.y = laneY(row.reference, min, max);

    const heights =
      scene === "loopError"
        ? [row.pHeight, row.dHeight, row.closedHeight]
        : scene === "loopHover"
          ? [row.openHeight, row.closedHeight]
          : [row.continuous, row.discrete];
    const xs = scene === "loopError" ? [-0.82, 0, 0.82] : [-0.58, 0.58];

    for (let i = 0; i < 3; i++) {
      const lane = lanes.current[i];
      if (!lane) continue;
      const active = i < heights.length;
      lane.visible = active;
      if (!active) continue;
      lane.position.x = xs[i];
      const raw = heights[i];
      const runaway = scene === "loopHover" && i === 0 && (raw > max + 0.05 || raw < min - 0.05);
      lane.position.y = laneY(raw, min, max);
      const body = lane.children[0] as Group | undefined;
      const tint = runaway
        ? FAIL
        : scene === "loopError"
          ? i === 0
            ? PALE
            : i === 1
              ? AMBER
              : SKY
          : i === 0
            ? PALE
            : SKY;
      if (body) {
        const cyl = body.children[0] as Mesh | undefined;
        const cone = body.children[1] as Mesh | undefined;
        if (cyl) (cyl.material as MeshPhysicalMaterial).color.set(tint);
        if (cone) (cone.material as MeshPhysicalMaterial).color.set(tint);
      }
    }

    if (iTick.current) {
      iTick.current.visible = scene === "loopError";
      if (scene === "loopError") {
        let iMax = 0.2;
        for (const sample of rows) iMax = Math.max(iMax, Math.abs(sample.iHeight));
        const h = 0.12 + 0.7 * clamp(Math.abs(row.iHeight) / iMax, 0, 1);
        iTick.current.scale.y = h;
        iTick.current.position.y = -0.72 + h / 2;
      }
    }

    if (led.current) {
      led.current.visible = scene === "loopSample";
      if (scene === "loopSample") {
        const phase = knobs.dt > 1e-6 ? t / knobs.dt : 0;
        const onTick = Math.abs(phase - Math.round(phase)) < 0.08;
        const mat = led.current.material as MeshBasicMaterial;
        mat.color.set(onTick ? "#ffffff" : AMBER);
        mat.opacity = onTick ? 0.95 : 0.45;
        led.current.scale.setScalar(onTick ? 1.15 : 1);
      }
    }
  });

  return (
    <group ref={root} visible={false}>
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.92, 0]}>
        <circleGeometry args={[1.15, 40]} />
        <meshPhysicalMaterial color="#1a1c1b" metalness={0.1} roughness={0.85} />
      </mesh>
      <group ref={target}>
        <Line points={[[-1.15, 0, 0], [1.15, 0, 0]]} color={RAIL} dashed dashSize={0.06} gapSize={0.04} lineWidth={1.1} />
      </group>
      {[0, 1, 2].map((i) => (
        <group
          key={i}
          ref={(node) => {
            lanes.current[i] = node;
          }}
        >
          <MiniRocket color={SKY} opacity={i === 0 ? 0.55 : 1} handlers={handlers} />
        </group>
      ))}
      <mesh ref={iTick} position={[1.22, -0.4, 0]} visible={false}>
        <boxGeometry args={[0.035, 1, 0.035]} />
        <meshPhysicalMaterial color={AMBER} metalness={0.4} roughness={0.32} />
      </mesh>
      <mesh ref={led} position={[0.58, -0.86, 0.08]} rotation={[-Math.PI / 2, 0, 0]} visible={false}>
        <ringGeometry args={[0.07, 0.1, 24]} />
        <meshBasicMaterial color="#ffffff" transparent opacity={0.8} />
      </mesh>
    </group>
  );
}
